"""Bounded batch workers and ownership-scoped subprocess cancellation."""
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
import os
import signal
import subprocess
import threading
import time


class BatchInterrupted(Exception):
    """The batch was cancelled before its work could finish."""


class _Child:
    def __init__(self, process):
        self.process = process
        self.cleanup_lock = threading.Lock()
        self.state_lock = threading.Lock()
        self.deadline = None
        self.cleaned = False


class ProcessController:
    """Own subprocess groups until every direct child has been reaped.

    Starting and registering a child share the cancellation gate. A stop request
    therefore either precedes a start or sees the registered child to clean up.
    Individual cleanup locks let the waiting worker and coordinator safely race.
    """

    def __init__(self, terminate_grace_seconds=5):
        self.terminate_grace_seconds = terminate_grace_seconds
        self._stop = threading.Event()
        self._gate = threading.RLock()
        self._children = {}

    @property
    def stopped(self):
        return self._stop.is_set()

    def request_stop(self):
        with self._gate:
            self._stop.set()

    def raise_if_stopped(self):
        if self.stopped:
            raise BatchInterrupted('batch interrupted')

    @staticmethod
    def _signal(child, sig):
        try:
            os.killpg(child.process.pid, sig)
        except ProcessLookupError:
            pass

    @staticmethod
    def _group_exists(child):
        try:
            os.killpg(child.process.pid, 0)
        except ProcessLookupError:
            return False
        return True

    def _begin_termination(self, child):
        with child.state_lock:
            if child.cleaned or child.deadline is not None:
                return
            self._signal(child, signal.SIGTERM)
            child.deadline = time.monotonic() + self.terminate_grace_seconds

    def _group_running(self, child):
        if not self._group_exists(child):
            return False
        # Linux keeps orphaned zombies in the group until their new parent
        # reaps them. They have already closed their descriptors, so only live
        # states prevent cleanup from completing. /proc entries can disappear
        # between directory enumeration, opening stat, and reading it.
        group = str(child.process.pid)
        with os.scandir('/proc') as entries:
            for entry in entries:
                if not entry.name.isdigit():
                    continue
                try:
                    with open(os.path.join(entry.path, 'stat')) as handle:
                        fields = handle.read().rsplit(')', 1)[1].split()
                    if fields[2] == group and fields[0] not in ('Z', 'X'):
                        return True
                except (FileNotFoundError, ProcessLookupError, PermissionError):
                    continue
        return False

    def _drain_after_kill(self, child):
        # KILL delivery is asynchronous: reaping an exited parent alone does
        # not prove that its grandchildren have stopped or closed inherited
        # output-lock descriptors. Bound the final drain; if it fails, retain
        # registry ownership and report the failure instead of claiming cleanup.
        allowance = max(1.0, self.terminate_grace_seconds)
        deadline = time.monotonic() + allowance
        child.process.wait(timeout=allowance)
        while self._group_running(child):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError('process group {} did not exit after SIGKILL'.format(
                    child.process.pid))
            time.sleep(min(.01, remaining))

    def _cleanup(self, child):
        with child.cleanup_lock:
            with child.state_lock:
                if child.cleaned:
                    return
            try:
                self._begin_termination(child)
                # wait() alone is insufficient: a dead parent can leave live
                # grandchildren in its process group, including TERM ignorers.
                while self._group_exists(child):
                    child.process.poll()
                    remaining = child.deadline - time.monotonic()
                    if remaining <= 0:
                        break
                    time.sleep(min(.02, remaining))
            finally:
                with child.state_lock:
                    self._signal(child, signal.SIGKILL)
                self._drain_after_kill(child)
                with child.state_lock:
                    child.cleaned = True
                with self._gate:
                    self._children.pop(child.process.pid, None)

    def cancel(self):
        """Stop launches, terminate all owned groups, and reap direct children."""
        self.request_stop()
        with self._gate:
            children = list(self._children.values())
        failure = None
        # Start every group's grace period together; a stubborn first child
        # must not postpone termination of the other active tasks.
        for child in children:
            try:
                self._begin_termination(child)
            except BaseException as exc:
                if failure is None:
                    failure = exc
        for child in children:
            while True:
                try:
                    self._cleanup(child)
                except KeyboardInterrupt as exc:
                    if failure is None:
                        failure = exc
                    # An interrupt while acquiring another worker's cleanup
                    # lock must not let cancel return before that group drains.
                    continue
                except BaseException as exc:
                    if failure is None:
                        failure = exc
                break
        if failure is not None:
            raise failure

    def run_process(self, cmd, folder, env, timeout, log, lock_fd=None):
        """Run one command without changing the driver's cwd or environment."""
        self.raise_if_stopped()
        with log.open('a') as handle:
            handle.write('\n=== {} command: {!r} ===\n'.format(time.strftime('%F %T'), cmd))
            handle.flush()
            with self._gate:
                self.raise_if_stopped()
                process = subprocess.Popen(
                    cmd, cwd=folder, env=env, stdout=handle,
                    stderr=subprocess.STDOUT, start_new_session=True,
                    pass_fds=(() if lock_fd is None else (lock_fd,)))
                child = _Child(process)
                self._children[process.pid] = child
            try:
                try:
                    code = process.wait(timeout=timeout)
                finally:
                    self._cleanup(child)
                    handle.write('\n=== exit_code: {} ===\n'.format(process.returncode))
            except subprocess.TimeoutExpired:
                self.raise_if_stopped()
                raise
            self.raise_if_stopped()
            return code


def run_tasks(tasks, worker, max_workers, controller, resource_key=None, on_complete=None):
    """Run at most max_workers tasks; callbacks execute on this caller's thread.

    Non-None resource keys are exclusive while a task is in flight. Scanning
    beyond occupied keys keeps independent work filling the available slots.
    Worker exceptions are fatal; ordinary per-task failures belong in results.
    """
    if isinstance(max_workers, bool) or not isinstance(max_workers, int) or max_workers < 1:
        raise ValueError('max_workers must be a positive integer')
    active, busy, results = {}, set(), []
    executor = ThreadPoolExecutor(max_workers=max_workers)
    try:
        pending = list(tasks)
        while pending or active:
            controller.raise_if_stopped()
            index = 0
            while pending and len(active) < max_workers and index < len(pending):
                task = pending[index]
                key = resource_key(task) if resource_key is not None else None
                if key is not None and key in busy:
                    index += 1
                    continue
                controller.raise_if_stopped()
                pending.pop(index)
                future = executor.submit(worker, task)
                active[future] = (task, key)
                if key is not None:
                    busy.add(key)
            if not active:
                continue
            done, _ = wait(active, timeout=.05, return_when=FIRST_COMPLETED)
            for future in done:
                task, key = active.pop(future)
                if key is not None:
                    busy.remove(key)
                result = future.result()
                controller.raise_if_stopped()
                if on_complete is not None:
                    on_complete(task, result)
                results.append(result)
        controller.raise_if_stopped()
        executor.shutdown(wait=True)
    except BaseException:
        controller.request_stop()
        try:
            controller.cancel()
        except BaseException:
            # Preserve the original worker/coordinator exception after draining.
            pass
        for future in active:
            future.cancel()
        while True:
            try:
                executor.shutdown(wait=True)
                break
            except KeyboardInterrupt:
                # A repeated interrupt must not release the batch lock early.
                continue
        raise
    return results
