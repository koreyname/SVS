"""Classify terminal loss from complete, timestamped native tracking states."""
import re

import numpy as np


FRAME = re.compile(r'\[Tracking\] frame timestamp=(\S+) state=(\S+)\s*$')
STATES = {'NO_IMAGES_YET', 'NOT_INITIALIZED', 'OK', 'LOST'}


def analyze_tracking(log, expected, *, lost_timeout_seconds=3.0, require_complete=True):
    if (isinstance(lost_timeout_seconds, bool) or
            not isinstance(lost_timeout_seconds, (int, float)) or
            not np.isfinite(lost_timeout_seconds) or lost_timeout_seconds <= 0):
        raise ValueError('tracking_lost_timeout_seconds 必须为有限正数')
    dedicated = log.with_name('tracking_states.log')
    source = dedicated if dedicated.exists() else log
    text = source.read_text(errors='replace')
    if '[Tracking] state_reporting=2' not in text.splitlines():
        raise ValueError('ORB-SLAM2 日志缺少逐帧内部跟踪状态，请重新编译 ORB_SLAM2 共享库')
    times, states = [], []
    reset_count, last_reset = 0, 0
    for line in text.splitlines():
        # Tracking::Reset prints this before clearing the stored frame poses.
        # Its position identifies the surviving map epoch in the native stream.
        if 'System Reseting' in line:
            reset_count += 1
            last_reset = len(times)
        if '[Tracking] frame ' not in line:
            continue
        match = FRAME.search(line)
        if not match or match[2] not in STATES:
            raise ValueError(f'ORB-SLAM2 内部跟踪状态记录无效: {line}')
        times.append(float(match[1]))
        states.append(match[2])
    times = np.asarray(times)
    expected = np.asarray(expected)
    if (expected.ndim != 1 or not len(expected) or not np.isfinite(expected).all() or
            np.any(np.diff(expected) <= 0)):
        raise ValueError('内部跟踪状态检查需要严格递增的输入时间戳')
    if (not len(times) or len(times) > len(expected) or not np.isfinite(times).all() or
            np.any(np.diff(times) <= 0) or
            not np.allclose(times, expected[:len(times)], atol=1e-6, rtol=0)):
        raise ValueError('ORB-SLAM2 内部跟踪状态时间戳与输入帧不一致')
    complete = len(times) == len(expected)
    if require_complete and not complete:
        raise ValueError(f'ORB-SLAM2 内部跟踪状态记录不完整: {len(times)}/{len(expected)} 帧')

    start, pending = None, 0
    events, recovered, longest = 0, 0, 0.0
    for timestamp, state in zip(times, states):
        if state == 'LOST':
            if start is None:
                start = timestamp
                events += 1
                pending += 1
        else:
            if start is not None:
                longest = max(longest, timestamp - start)
                start = None
            if state == 'OK':
                recovered += pending
                pending = 0
    tail = float(times[-1] - start) if start is not None else 0.0
    longest = float(max(longest, tail))
    failed = bool(complete and states[-1] == 'LOST' and tail >= lost_timeout_seconds)
    tracked = np.asarray([state == 'OK' for state in states])
    exported = tracked & (np.arange(len(times)) >= last_reset)
    summary = dict(
        tracking_log=str(source),
        tracking_complete=complete, tracking_total_frames=len(times),
        tracking_tracked_frames=int(tracked.sum()),
        tracking_lost_frames=states.count('LOST'), tracking_lost_events=events,
        tracking_recovered_events=recovered, tracking_max_lost_seconds=longest,
        tracking_unrecovered_seconds=tail, tracking_final_state=states[-1],
        tracking_coverage=float(tracked.sum() / len(expected)),
        tracking_reset_count=reset_count,
        tracking_reset_requests=text.count('Track lost soon after initialisation, reseting...'),
        tracking_final_map_tracked_frames=int(exported.sum()),
        tracking_final_map_coverage=float(exported.sum() / len(expected)),
        tracking_loss_timeout_seconds=float(lost_timeout_seconds),
        tracking_failure=failed,
        tracking_failure_reason=(f'ORB-SLAM2 连续失跟踪 {tail:.6f} 秒，达到 '
            f'{lost_timeout_seconds:g} 秒门槛且直到序列结束仍未恢复' if failed else ''))
    return summary, times[exported]
