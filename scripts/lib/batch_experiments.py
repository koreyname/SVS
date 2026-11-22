#!/usr/bin/env python3
"""Resumable mono/stereo/RGB-D experiments with automatic EVO alignment and mode reports."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import shutil
import subprocess
import sys
import time
import threading

import numpy as np
import yaml

from batch_tracking import analyze_tracking
from batch_parallel import BatchInterrupted, ProcessController, run_tasks
from batch_modes import SUPPORTED, camera_value, explicit_modes, mode_specs, scene_name
from batch_inputs import (GT_INTERPOLATION_PROTOCOL, evaluation_gt, evaluation_protocol,
                          interpolated_evaluation, keyframe_evaluation, mono_timestamps, trajectory_columns,
                          valid_kitti_rotations, validate_ground_truth)
from batch_reports import *  # Preserve the public report helpers used by callers.

PROJECT = Path(__file__).resolve().parents[2]
TERMINAL = {'成功', '定位丢失', '初始化失败'}
BATCH_LOCK_FD = None
BATCH_CONTROL = None
LOSS = re.compile(r'定位丢失|位姿丢失|track(?:ing)?\s+(?:is\s+)?lost|fail(?:ed)?\s+to\s+(?:track|relocali[sz]e)|pose\s+(?:is\s+)?(?:lost|empty)|\bstate\s*[:=]\s*(?:recently_)?lost\b', re.I)


class SlamProcessError(RuntimeError):
    def __init__(self, returncode, log):
        self.returncode = returncode
        self.is_segfault = returncode in (-signal.SIGSEGV, 128 + signal.SIGSEGV)
        signal_note = '（SIGSEGV 段错误）' if self.is_segfault else ''
        super().__init__(f'SLAM 异常退出，退出码 {returncode}{signal_note}；见 {log}')


def atomic_json(path, data):
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    temp.replace(path)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stop_handler(*_):
    if BATCH_CONTROL is not None:
        # Let the coordinator observe cancellation at a safe boundary. Raising
        # here can interrupt ThreadPoolExecutor while it registers a new worker.
        BATCH_CONTROL.request_stop()
        return
    raise KeyboardInterrupt


def run_process(cmd, folder, env, timeout, log):
    controller = BATCH_CONTROL if BATCH_CONTROL is not None else ProcessController()
    return controller.run_process(cmd, folder, env, timeout, log, lock_fd=BATCH_LOCK_FD)


def acquire_output_lock(output):
    output.mkdir(parents=True, exist_ok=True)
    lock = (output/'batch.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise SystemExit('已有批量实验或其子程序运行，拒绝重复启动或并发改写报表')
    except BaseException:
        lock.close()
        raise
    return lock


def associations(dataset, destination):
    # Prefer known standard TUM index; never accept the old nonstandard pose index.
    for name in ('associations_tum.txt', 'associations.txt', 'association.txt'):
        source = dataset / name
        if source.is_file():
            rows = [s.split() for s in source.read_text().splitlines()
                    if s.strip() and not s.lstrip().startswith('#')]
            if rows and all(len(r) == 4 for r in rows):
                break
    else:
        from bisect import bisect_left, bisect_right
        indexes = []
        for name in ('rgb.txt', 'depth.txt'):
            rows_in = [s.split() for s in (dataset / name).read_text().splitlines()
                       if s.strip() and not s.lstrip().startswith('#')]
            indexes.append(sorted(rows_in, key=lambda r: float(r[0])))
        rgb, depth = indexes
        ts = [float(r[0]) for r in depth]
        candidates = []
        for i, row in enumerate(rgb):
            t = float(row[0])
            candidates.extend((abs(t-ts[j]), i, j) for j in
                              range(bisect_left(ts, t-.02), bisect_right(ts, t+.02)))
        used_r, used_d, matched = set(), set(), []
        for _, i, j in sorted(candidates):
            if i not in used_r and j not in used_d:
                used_r.add(i); used_d.add(j); matched.append((i, j))
        rows = [[*rgb[i][:2], *depth[j][:2]] for i, j in sorted(matched)]
    expected = np.array([float(r[0]) for r in rows])
    if not len(expected) or not np.isfinite(expected).all() or np.any(np.diff(expected) <= 0):
        raise ValueError(f'关联时间戳无效: {dataset}')
    for r in rows:
        if not (dataset / r[1]).is_file() or not (dataset / r[3]).is_file():
            raise ValueError(f'关联图片不存在: {r}')
        float(r[2])
    # Copy the index; native SLAM entries resolve image paths under the dataset root.
    destination.write_text(''.join(f'{r[0]} {r[1]} {r[2]} {r[3]}\n' for r in rows))
    return expected


def kitti_timestamps(dataset):
    rows = [line for line in (dataset / 'times.txt').read_text().splitlines() if line != '']
    expected = np.asarray([float(line) for line in rows])
    if not len(expected) or not np.isfinite(expected).all() or np.any(np.diff(expected) <= 0):
        raise ValueError(f'KITTI times.txt 须包含严格递增的有限时间戳: {dataset}')
    return expected


def prepare_inputs(task, folder):
    if task['input_mode'] == 'rgbd' and task['sensor_mode'] == 'mono':
        index = folder / 'rgb_index.txt'
        return mono_timestamps(task['dataset'], index), index
    if task['input_mode'] == 'rgbd':
        index = folder / 'associations.txt'
        return associations(task['dataset'], index), index
    expected = kitti_timestamps(task['dataset'])
    for name in (('image_0',) if task['sensor_mode'] == 'mono' else ('image_0', 'image_1')):
        for i in range(len(expected)):
            image = task['dataset'] / name / f'{i:06d}.png'
            if not image.is_file():
                raise FileNotFoundError(image)
    index = folder / 'times.txt'
    index.write_bytes((task['dataset'] / 'times.txt').read_bytes())
    return expected, index


def tracking_result(log, task, expected, state, cfg, *, require_complete=True):
    """Separate native tracking outcomes and the poses that can be evaluated."""
    if task['algorithm'] == 'ORBSLAM2':
        summary, valid_times = analyze_tracking(log, expected,
            lost_timeout_seconds=cfg.get('tracking_lost_timeout_seconds', 3.0),
            require_complete=require_complete)
        state.update(summary)
        # The native TUM frame exporter omits LOST and pre-initialization frames.
        pose_times = (valid_times if task['trajectory_kind'] == 'frame' and
                      task['trajectory_format'] == 'tum' else expected)
        return summary['tracking_failure_reason'], pose_times
    match = LOSS.search(log.read_text(errors='replace'))
    reason = f'{task["algorithm"]} 失跟踪记录：{match.group(0).strip()}' if match else ''
    return reason, expected


def initialization_failure(task, trajectory, log, expected):
    """Recognize native DynaSLAM mono non-initialization after a normal exit."""
    if (task['algorithm'] != 'DynaSLAM' or task['sensor_mode'] != 'mono' or
            task['trajectory_kind'] != 'keyframe' or task['trajectory_format'] != 'tum'):
        return ''
    # A missing export or an empty export after map creation is still an error.
    if not trajectory.is_file() or trajectory.stat().st_size != 0:
        return ''
    text = log.read_text(errors='replace')
    counts = re.findall(r'^Images in the sequence:\s*(\d+)\s*$', text, re.M)
    if counts != [str(len(expected))] or 'New Map created' in text or 'System Reseting' in text:
        return ''
    # The native entry emits these only after its complete input loop and shutdown.
    # Require the actual export name and ordered completion markers, not just exit 0.
    position = 0
    for marker in ('median tracking time:', 'mean tracking time:',
                   f'Saving keyframe trajectory to {trajectory.name} ...', 'trajectory saved!'):
        found = text.find(marker, position)
        if found < 0:
            return ''
        position = found + len(marker)
    return (f'DynaSLAM 单目初始化失败：完整处理 {len(expected)} 帧后未建立初始地图，'
            '关键帧轨迹为空，无法进行 EVO 评估')


def trajectory_loss(path, expected, log, trajectory_format='tum', trajectory_kind='frame'):
    """Validate trajectory output; an invalid file does not establish LOST."""
    if not path.is_file() or path.stat().st_size == 0:
        return ('没有输出关键帧相机轨迹' if trajectory_kind == 'keyframe' else '没有输出逐帧相机轨迹'), 0
    try:
        poses = np.loadtxt(path, ndmin=2)
        n = len(poses)
        if poses.shape[1] != trajectory_columns(trajectory_format) or not np.isfinite(poses).all():
            return '位姿格式错误或包含 NaN/Inf', n
        if trajectory_kind not in ('frame', 'keyframe'):
            return '未知轨迹采样类型', n
        if trajectory_kind == 'keyframe' and (trajectory_format != 'tum' or n < 3):
            return '关键帧轨迹须为至少三个位姿的 TUM 轨迹', n
        if trajectory_kind == 'frame' and n != len(expected):
            return f'缺失位姿：{n}/{len(expected)} 帧', n
        if trajectory_format == 'tum':
            timestamps = poses[:, 0]
            if np.any(np.diff(timestamps) <= 0):
                return '轨迹时间戳须严格递增且不得重复', n
            if trajectory_kind == 'keyframe':
                # Search neighbours rather than allocating an N×K timestamp matrix.
                expected = np.asarray(expected)
                indexes = np.searchsorted(expected, timestamps)
                right = np.minimum(indexes, len(expected)-1)
                left = np.maximum(indexes-1, 0)
                distances = np.minimum(abs(expected[right]-timestamps), abs(expected[left]-timestamps))
                if np.any(distances > 1e-6):
                    return '关键帧时间戳不属于输入序列', n
            elif not np.allclose(timestamps, expected, rtol=0, atol=1e-6):
                return '轨迹时间戳缺失、重复或偏移', n
            if not np.allclose(np.linalg.norm(poses[:, 4:8], axis=1), 1, atol=.001, rtol=0):
                return '无效四元数', n
        elif not valid_kitti_rotations(poses):
            return '无效 KITTI 旋转矩阵', n
        return '', n
    except (ValueError, OSError) as exc:
        return f'无法读取位姿: {exc}', 0


def load_plan(config):
    cfg = yaml.safe_load(config.read_text())

    def resolve(value):
        p = Path(value).expanduser()
        return (config.parent / p).resolve() if not p.is_absolute() else p.resolve()

    cfg['output_dir'] = resolve(cfg['output_dir'])
    cfg['args_yaml'] = resolve(cfg['args_yaml'])
    if cfg.get('evo_alignment', 'se3') not in ('se3', 'sim3'):
        raise ValueError('旧配置 evo_alignment 只支持 se3/sim3；实际按相机模式自动选择')
    for key, default in (('timeout_seconds', 1800), ('evo_timeout_seconds', 120),
                         ('max_timestamp_difference', .02), ('tracking_lost_timeout_seconds', 3.0)):
        value = cfg.get(key, default)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
            raise ValueError(f'{key} 必须为有限正数')
    concurrency = cfg.get('max_parallel', 1)
    if isinstance(concurrency, bool) or not isinstance(concurrency, int) or concurrency < 1:
        raise ValueError('max_parallel 必须为正整数')
    retries = cfg.get('segfault_retries', 2)
    if isinstance(retries, bool) or not isinstance(retries, int) or retries < 0:
        raise ValueError('segfault_retries 必须为非负整数')
    defense_modes = cfg.get('defense_modes', [0, 1])
    if not isinstance(defense_modes, list) or not defense_modes or any(
            not isinstance(value, int) or value not in (0, 1) for value in defense_modes):
        raise ValueError('defense_modes 须为非空的 0/1 列表')
    if len(set(defense_modes)) != len(defense_modes):
        raise ValueError('defense_modes 不得重复')
    tasks, names, checked_libraries, notices = [], set(), set(), set()
    for ds in cfg['datasets']:
        dataset = resolve(ds['path'])
        layout = ds.get('input_mode', 'rgbd')
        if layout not in SUPPORTED:
            raise ValueError('input_mode 只支持 rgbd 或 kitti')
        scene = ds.get('scene') or scene_name(dataset)
        if not re.fullmatch(r'[\w.-]+', scene) or scene in names:
            raise ValueError(f'场景名非法或重复: {scene}')
        names.add(scene)
        gt, gt_format = None, ds.get('gt_format', ds.get('trajectory_format',
                                                    'kitti' if layout == 'kitti' else 'tum'))
        for algo, count in ds['runs'].items():
            if isinstance(count, bool) or not isinstance(count, int) or count < 0:
                raise ValueError('运行次数必须是非负整数')
            if not count:
                continue
            if not re.fullmatch(r'[\w.-]+', algo):
                raise ValueError('算法名不能含路径分隔符')
            ac = cfg['algorithms'][algo]
            slam_timeout = ac.get('timeout_seconds', cfg.get('timeout_seconds', 1800))
            if (isinstance(slam_timeout, bool) or not isinstance(slam_timeout, (int, float))
                    or not np.isfinite(slam_timeout) or slam_timeout <= 0):
                raise ValueError(f'{algo}.timeout_seconds 必须为有限正数')
            specs = mode_specs(ac, ds)
            if explicit_modes(ac['executable']):
                for name, node in ac['executable'].items():
                    if node['enabled'] and name not in SUPPORTED[layout]:
                        notices.add(f'{scene}/{algo}: {layout} 布局不适用 {name}，不生成该模式任务')
            if not specs:
                continue
            if gt is None:
                if not ds.get('gt'):
                    raise ValueError(f'请为数据集手动指定 gt 路径: {dataset}')
                gt = resolve(ds['gt'])
                gt_poses = validate_ground_truth(gt, gt_format)
                if gt_format == 'tum':
                    duplicates = np.count_nonzero(np.diff(gt_poses[:, 0]) == 0)
                    if duplicates:
                        notices.add(f'{scene}: TUM GT 含 {duplicates} 条重复时间戳记录，'
                                    '评价时保留首条并写入任务目录，源文件不改写')
                if layout == 'kitti' and gt_format == 'kitti' and len(gt_poses) != len(kitti_timestamps(dataset)):
                    raise ValueError(f'KITTI GT 帧数必须与 times.txt 一致: {gt}')
            libroot = PROJECT / 'src' / algo
            env = dict(os.environ)
            env['LD_LIBRARY_PATH'] = ':'.join(str(p) for p in
                [libroot/'lib', libroot/'Thirdparty/DBoW2/lib', libroot/'Thirdparty/g2o/lib',
                 PROJECT/'.deps/pangolin-ubuntu2004/lib']) + ':' + env.get('LD_LIBRARY_PATH', '')
            env.update({str(k): str(v) for k, v in ac.get('env', {}).items()})
            vocab = resolve(ac['vocabulary'])
            for spec in specs:
                sensor = spec['sensor_mode']
                if cfg.get('evo_alignment') not in (None, spec['evo_alignment']):
                    notices.add(f'{scene}/{algo}/{sensor}: 忽略全局 evo_alignment={cfg["evo_alignment"]}，'
                                f'实际使用 {spec["evo_alignment"]}')
                if gt_format != spec['trajectory_format'] and (
                        gt_format, spec['trajectory_format'], layout) != ('kitti', 'tum', 'kitti'):
                    raise ValueError(f'{scene}/{sensor}: GT 与输出格式不匹配且不支持自动转换')
                executable = resolve(spec['path'])
                camera = resolve(camera_value(ds.get('camera'), algo, sensor))
                if not dataset.is_dir():
                    raise FileNotFoundError(dataset)
                for path in (executable, vocab, camera, cfg['args_yaml']):
                    if not path.is_file():
                        raise FileNotFoundError(path)
                if sensor == 'mono' and layout == 'rgbd':
                    # Validate the native reader's index before announcing a
                    # successful preflight or starting any experiment.
                    mono_timestamps(dataset)
                if not os.access(executable, os.X_OK):
                    raise ValueError(f'程序不可执行: {executable}')
                check_key = str(executable), env['LD_LIBRARY_PATH']
                if check_key not in checked_libraries:
                    check = subprocess.run(['ldd', str(executable)], env=env, capture_output=True, text=True)
                    if 'not found' in check.stdout:
                        raise ValueError(f'{algo} 动态库缺失:\n{check.stdout}')
                    checked_libraries.add(check_key)
                for defense in defense_modes:
                    for run in range(1, count+1):
                        # Cache arguments identify the dataset, not a mode, attempt,
                        # round or defense state, so neural masks can be reused.
                        replacements = {
                            '{project}': str(PROJECT), '{dataset}': str(dataset),
                            '{scene}': scene,
                            '{dataset_id}': hashlib.sha256(str(dataset).encode()).hexdigest()[:12],
                        }
                        extra_args = []
                        for value in spec['extra_args']:
                            value = str(value)
                            for token, replacement in replacements.items():
                                value = value.replace(token, replacement)
                            extra_args.append(value)
                        tasks.append(dict(scene=scene, algorithm=algo, round=run, defense=defense,
                            dataset=dataset, gt=gt, gt_format=gt_format, camera=camera,
                            executable=executable, vocabulary=vocab, input_mode=layout,
                            timeout_seconds=slam_timeout,
                            extra_args=extra_args,
                            **{key: value for key, value in spec.items() if key not in ('path', 'extra_args')},
                            env=env, configured_env={str(k): str(v) for k, v in ac.get('env', {}).items()}))
    if not tasks:
        raise ValueError('没有配置运行任务（请检查 runs 和各相机模式开关）')
    for notice in sorted(notices):
        print('配置提示：' + notice, flush=True)
    return cfg, tasks


def evaluate_task(cfg, task, folder, state, expected, assoc, env):
    trajectory_format = task['trajectory_format']
    gt = evaluation_gt(task, folder, expected)
    state.update(evaluation_gt=str(gt), evaluation_gt_format=trajectory_format)
    trajectory = folder / task['trajectory_file']
    log = folder / 'slam.log'
    if state.get('phase') != 'slam_done':
        attempt = state.get('attempt', 0) + 1
        state.update(attempt=attempt, status='运行中', phase='slam_running', rmse_m='', reason='',
                     frames=0, pose_count=0)
        state.pop('slam_exit_code', None)
        atomic_json(folder/'result.json', state)
        runfolder = folder / f'attempt_{attempt:03d}'; runfolder.mkdir()
        log = runfolder / 'slam.log'; trajectory = runfolder / task['trajectory_file']
        state.update(log=str(log), trajectory=str(trajectory))
        atomic_json(folder/'result.json', state)
        cmd = [str(task['executable']), str(task['vocabulary']), str(task['camera']),
               str(task['dataset'])]
        if task['sensor_mode'] == 'rgbd':
            cmd.append(str(assoc))
        cmd.extend(map(str, task['extra_args']))
        run_env = dict(env, ORB_SLAM_TRACKING_STDOUT='0') if task['algorithm'] == 'ORBSLAM2' else env
        try:
            code = run_process(cmd, runfolder, run_env,
                               task.get('timeout_seconds', cfg.get('timeout_seconds', 1800)), log)
        except subprocess.TimeoutExpired as timeout:
            try:
                reason, pose_times = tracking_result(log, task, expected, state, cfg,
                                                     require_complete=False)
            except (ValueError, OSError):
                raise timeout
            if not reason:
                raise
            state.update(status='定位丢失', phase='done', reason=reason, rmse_m='定位丢失')
            return
        state['slam_exit_code'] = code
        # A crash can precede creation of the tracking log. Detect SIGSEGV
        # before log validation so it remains eligible for an automatic retry.
        if code in (-signal.SIGSEGV, 128 + signal.SIGSEGV):
            raise SlamProcessError(code, log)
        reason, pose_times = tracking_result(log, task, expected, state, cfg,
                                             require_complete=code == 0)
        if reason:
            state.update(status='定位丢失', phase='done', reason=reason, rmse_m='定位丢失')
            return
        if code != 0:
            raise SlamProcessError(code, log)
        reason = initialization_failure(task, trajectory, log, expected)
        if reason:
            state.update(status='初始化失败', phase='done', reason=reason, rmse_m='初始化失败')
            return
        reason, frames = trajectory_loss(trajectory, pose_times, log, trajectory_format, task['trajectory_kind'])
        state.update(frames=frames, pose_count=frames)
        if reason:
            raise ValueError(f'轨迹输出校验失败: {reason}')
        state.update(phase='slam_done')
        atomic_json(folder/'result.json', state)
    else:
        trajectory = Path(state['trajectory'])
        try:
            reason, pose_times = tracking_result(Path(state['log']), task, expected, state, cfg)
            if reason:
                state.update(status='定位丢失', phase='done', reason=reason, rmse_m='定位丢失')
                return
            reason, frames = trajectory_loss(trajectory, pose_times, Path(state['log']), trajectory_format,
                                             task['trajectory_kind'])
            if reason:
                raise ValueError(f'续跑轨迹校验失败: {reason}')
        except (ValueError, OSError):
            state['phase'] = 'slam_invalid'
            raise
    evaluation_trajectory = trajectory
    protocol = evaluation_protocol(task)
    state['evaluation_protocol'] = protocol
    if protocol == GT_INTERPOLATION_PROTOCOL:
        try:
            evaluation_trajectory, gt, metadata = interpolated_evaluation(trajectory, gt, folder)
        except ValueError as exc:
            raise ValueError(f'GT 插值评估失败: {exc}') from exc
        state.update(metadata)
    elif task['trajectory_kind'] == 'keyframe':
        try:
            evaluation_trajectory, metadata = keyframe_evaluation(
                trajectory, gt, folder, cfg.get('max_timestamp_difference', .02))
        except ValueError as exc:
            raise ValueError(f'GT 关联校验失败: {exc}') from exc
        state.update(metadata)
    else:
        state.update(evaluation_trajectory=str(trajectory), evaluation_pose_count=frames,
                     evaluation_pose_ratio=1.0, gt_boundary_excluded_count=0, evaluation_note='')
    evolog = folder/f'evo_{state["attempt"]:03d}.log'
    resultzip = folder/'evo_result.zip';resultzip.unlink(missing_ok=True)
    evo = Path(sys.executable).parent/'evo_ape'
    cmd = [str(evo), trajectory_format, str(gt), str(evaluation_trajectory), '-a', '-r', 'trans_part',
           '--save_results', str(resultzip)]
    if trajectory_format == 'tum':
        cmd.extend(['--t_max_diff', str(cfg.get('max_timestamp_difference', .02))])
    alignment = task['evo_alignment']
    if alignment == 'sim3':cmd.append('-s')
    elif alignment != 'se3':raise ValueError('evo_alignment 必须是 se3 或 sim3')
    code = run_process(cmd, folder, env, cfg.get('evo_timeout_seconds',120), evolog)
    if code:raise RuntimeError(f'evo 评估失败，退出码 {code}；见 {evolog}')
    stats = read_evo_statistics(resultzip)
    if 'rmse' not in stats:raise ValueError('evo 返回无效或缺失的 RMSE')
    state.update(status='成功', phase='done', rmse_m=stats['rmse'], evo_stats=stats, reason='',
                 gt=str(task['gt']), gt_digest=digest(task['gt']))


def task_resource_key(task):
    # Same-cache DynaSLAM runs cannot write masks or infer missing frames together.
    arguments = task.get('extra_args', [])
    if task['algorithm'] == 'DynaSLAM' and arguments and Path(arguments[0]).is_absolute():
        return ('dynaslam_masks', str(Path(arguments[0]).resolve()))
    return None


def execute_task(cfg, task, output, template, log, controller):
    controller.raise_if_stopped()
    error = 0
    folder=output/'runs'/task['scene']/task['algorithm']/task['sensor_mode']/f'{task["round"]:03d}'/f'defense_{task["defense"]}'
    folder.mkdir(parents=True,exist_ok=True)
    state={k:task[k] for k in ('scene','algorithm','round','defense','sensor_mode',
                             'evo_alignment','trajectory_kind','gt_format')}
    state.update(status='准备中',rmse_m='',frames=0,reason='',log='',trajectory='',
                 gt=str(task['gt']), input_mode=task['input_mode'],
                 camera=str(task['camera']), executable=str(task['executable']), pose_count=0,
                 trajectory_format=task['trajectory_format'], trajectory_file=task['trajectory_file'])
    path=folder/'result.json'
    try:
        expected, assoc = prepare_inputs(task, folder)
        fingerprint=hashlib.sha256(json.dumps(dict(command=[str(task[k]) for k in ('executable','vocabulary','camera','dataset')],
            extra=task['extra_args'], camera=digest(task['camera']), args=digest(template), assoc=digest(assoc),
            executable_stat=[task['executable'].stat().st_size,task['executable'].stat().st_mtime_ns],
            alignment=task['evo_alignment'], sensor_mode=task['sensor_mode'],
            trajectory_kind=task['trajectory_kind'], gt_format=task['gt_format'],
            max_diff=cfg.get('max_timestamp_difference',.02),
            gt_path=str(task['gt']), gt_digest=digest(task['gt']),
            input_mode=task['input_mode'], trajectory_format=task['trajectory_format'],
            trajectory_file=task['trajectory_file'],
            loss_detection='orbslam2_persistent_v2' if task['algorithm']=='ORBSLAM2' else 'legacy',
            tracking_lost_timeout_seconds=cfg.get('tracking_lost_timeout_seconds', 3.0)
                if task['algorithm']=='ORBSLAM2' else None,
            env=dict(library_path=task['env'].get('LD_LIBRARY_PATH'), overrides=task['configured_env'])),
            sort_keys=True).encode()).hexdigest()
        if path.exists():
            previous=json.loads(path.read_text())
            if previous.get('fingerprint') is not None and previous['fingerprint']!=fingerprint:
                raise SystemExit(f'任务配置发生变化，避免混用结果，请换 output_dir: {folder}')
            state=previous
            if state['status'] == '成功' and state.get('gt_digest'):
                gt = task['gt']
                if not gt.is_file() or digest(gt) != state['gt_digest']:
                    raise SystemExit(f'真值文件发生变化，请换 output_dir 重新评估: {gt}')
            if (state['status'] == '成功' and
                    evaluation_protocol(task) == GT_INTERPOLATION_PROTOCOL and
                    state.get('evaluation_protocol') != GT_INTERPOLATION_PROTOCOL):
                backup = folder / 'evaluation_before_interpolation'
                backup.mkdir(exist_ok=True)
                for source in [path, folder/'evo_result.zip', *folder.glob('evo_*.log')]:
                    destination = backup / source.name
                    if source.is_file() and not destination.exists():
                        shutil.copy2(source, destination)
                state.update(status='准备中', phase='slam_done', rmse_m='', reason='')
                log('复用已有轨迹，按插值 GT 重新评估；旧评价已备份: '+str(backup))
            if state['status'] in TERMINAL:
                log(f'跳过已完成 {task["scene"]}/{task["algorithm"]}/{task["sensor_mode"]}/{task["round"]}/defense_{task["defense"]}')
                return None
        state.update(fingerprint=fingerprint, expected_frames=len(expected))
        argsfile=folder/'args.yaml'
        content=template.read_text()
        if not re.search(r'^use_patch_defense:\s*\d+',content,re.M):raise ValueError('参数模板缺少 use_patch_defense')
        content=re.sub(r'^(use_patch_defense:\s*)\d+',lambda m:m[1]+str(task['defense']),content,flags=re.M)
        argsfile.write_text(content)
        env=dict(task['env'],ORB_SLAM_ARGS=str(argsfile))
        log(f'开始 {task["scene"]}/{task["algorithm"]}/{task["sensor_mode"]}/{task["round"]}/defense_{task["defense"]} '
            f'对齐={task["evo_alignment"]} 轨迹={task["trajectory_kind"]} '
            f'程序={task["executable"]} 相机={task["camera"]}')
        retries = cfg.get('segfault_retries', 2)
        for retry in range(retries + 1):
            controller.raise_if_stopped()
            try:
                evaluate_task(cfg,task,folder,state,expected,assoc,env)
                break
            except SlamProcessError as exc:
                if not exc.is_segfault:
                    raise
                state.setdefault('segfault_history', []).append(dict(
                    attempt=state['attempt'], exit_code=exc.returncode, log=state['log']))
                state.update(status='运行异常', reason=str(exc), rmse_m='')
                atomic_json(path, state)
                if retry == retries:
                    raise RuntimeError(f'{exc}；已用完 {retries} 次段错误自动重试') from exc
                log(f'{task["scene"]}/{task["algorithm"]}/{task["sensor_mode"]}/{task["round"]}/'
                    f'defense_{task["defense"]} 段错误，自动重试 {retry+1}/{retries}；'
                    f'保留 {state["log"]}')
    except (BatchInterrupted, KeyboardInterrupt):
        state.update(status='中断',reason='手动中断；再次启动会续跑')
        atomic_json(path,state)
        raise BatchInterrupted('任务已中断') from None
    except Exception as exc:
        error=1
        state.update(status='评估异常' if state.get('phase')=='slam_done' else '运行异常',reason=str(exc),rmse_m='')
    atomic_json(path,state)
    log(f'{task["scene"]}/{task["algorithm"]}/{task["sensor_mode"]}/{task["round"]}/defense_{task["defense"]} '
        f'{state["status"]}: {state["reason"] or state["rmse_m"]}')
    return error


def main():
    global BATCH_LOCK_FD, BATCH_CONTROL
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=PROJECT/'scripts'/'batch_experiments.yaml')
    parser.add_argument('--check', action='store_true', help='检查配置及程序依赖，不启动实验')
    parser.add_argument('--report-only', action='store_true', help='仅从已保存状态重新生成表格')
    parser.add_argument('--jobs', type=int, help='最多同时执行的实验数；覆盖 YAML max_parallel')
    args = parser.parse_args()
    if args.jobs is not None and args.jobs < 1:
        parser.error('--jobs 必须为正整数')
    config = args.config.resolve()
    if args.report_only:
        cfg = yaml.safe_load(config.read_text());out = Path(cfg['output_dir'])
        if not out.is_absolute():out=(config.parent/out).resolve()
        counts=configured_report_counts(cfg, config)
        with acquire_output_lock(out):
            rows=export_tables(out, counts)
            print_rmse_summary(rows, expected_runs=counts)
            print(out/'tables')
        return
    cfg, tasks = load_plan(config)
    counts=configured_report_counts(cfg, config)
    concurrency = args.jobs if args.jobs is not None else cfg.get('max_parallel', 1)
    if not (Path(sys.executable).parent/'evo_ape').is_file():raise FileNotFoundError('当前虚拟环境未安装 evo')
    print(f'配置检查通过：{len(tasks)} 个任务；并行上限 {concurrency}；输出 {cfg["output_dir"]}', flush=True)
    if args.check:return
    output = cfg['output_dir']
    lock = acquire_output_lock(output)
    controller = ProcessController()
    BATCH_LOCK_FD, BATCH_CONTROL = lock.fileno(), controller
    previous_term = signal.signal(signal.SIGTERM, stop_handler)
    previous_int = signal.signal(signal.SIGINT, stop_handler)
    try:
        template=output/'args_template.yaml'
        if not template.exists():template.write_bytes(cfg['args_yaml'].read_bytes())
        summary=output/'batch.log'
        log_lock = threading.Lock()
        def log(message):
            text=f'{time.strftime("%F %T")} {message}'
            with log_lock:
                print(text,flush=True)
                with summary.open('a') as handle:handle.write(text+'\n')
        def completed(task, result):
            if result is not None:
                export_tables(output, counts)
        log(f'启动实验队列：最多并行 {concurrency} 个任务')
        try:
            outcomes = run_tasks(tasks,
                lambda task: execute_task(cfg, task, output, template, log, controller),
                max_workers=concurrency, controller=controller,
                resource_key=task_resource_key, on_complete=completed)
            controller.raise_if_stopped()
            errors = sum(result or 0 for result in outcomes)
            rows=export_tables(output, counts)
            print_rmse_summary(rows, log, counts)
            controller.raise_if_stopped()
            log(f'本次结束：{errors} 个异常任务（再次执行将重试），表格 {output/"tables"}')
            return 1 if errors else 0
        except (BatchInterrupted, KeyboardInterrupt):
            controller.cancel()
            rows=export_tables(output, counts);print_rmse_summary(rows, log, counts)
            log('已停止子进程并保存进度，退出。')
            return 130
    finally:
        try:
            controller.cancel()
        finally:
            BATCH_CONTROL, BATCH_LOCK_FD = None, None
            signal.signal(signal.SIGTERM, previous_term)
            signal.signal(signal.SIGINT, previous_int)
            lock.close()


if __name__=='__main__':
    raise SystemExit(main())
