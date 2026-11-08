#!/usr/bin/env python3
"""Resumable RGB-D/KITTI experiments with TUM/KITTI trajectories and evo reports."""
import argparse
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import zipfile

import numpy as np
import yaml

PROJECT = Path(__file__).resolve().parents[2]
FIELDS = ['scene', 'algorithm', 'round', 'defense', 'input_mode', 'trajectory_format', 'status', 'rmse_m',
          'frames', 'expected_frames', 'reason', 'trajectory', 'log']
TERMINAL = {'成功', '定位丢失'}
BATCH_LOCK_FD = None
LOSS = re.compile(r'定位丢失|位姿丢失|track(?:ing)?\s+(?:is\s+)?lost|fail(?:ed)?\s+to\s+(?:track|relocali[sz]e)|pose\s+(?:is\s+)?(?:lost|empty)|\bstate\s*[:=]\s*(?:recently_)?lost\b', re.I)


def atomic_json(path, data):
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    temp.replace(path)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stop_handler(*_):
    raise KeyboardInterrupt


def run_process(cmd, folder, env, timeout, log):
    with log.open('a') as handle:
        handle.write(f'\n=== {time.strftime("%F %T")} command: {cmd!r} ===\n')
        handle.flush()
        child = subprocess.Popen(cmd, cwd=folder, env=env, stdout=handle,
                                 stderr=subprocess.STDOUT, start_new_session=True,
                                 pass_fds=(() if BATCH_LOCK_FD is None else (BATCH_LOCK_FD,)))
        try:
            code = child.wait(timeout=timeout)
            handle.write(f'\n=== exit_code: {code} ===\n')
            return code
        finally:
            # Also clean up descendants after crashes, timeouts or Ctrl+C.
            try:
                os.killpg(child.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def scene_name(ds):
    parts = ds.parts
    kinds = [p.lower() for p in parts]
    kind = 'attack' if 'attack' in kinds else 'clean' if 'origin' in kinds else None
    if kind is None:
        raise ValueError(f'无法判断 Attack/Origin 场景，请在配置指定 scene: {ds}')
    return f'{ds.parent.name}_{ds.name}_{kind}'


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
    if task['input_mode'] == 'rgbd':
        index = folder / 'associations.txt'
        return associations(task['dataset'], index), index
    expected = kitti_timestamps(task['dataset'])
    for name in ('image_0', 'image_1'):
        for i in range(len(expected)):
            image = task['dataset'] / name / f'{i:06d}.png'
            if not image.is_file():
                raise FileNotFoundError(image)
    index = folder / 'times.txt'
    index.write_bytes((task['dataset'] / 'times.txt').read_bytes())
    return expected, index


def trajectory_columns(trajectory_format):
    if trajectory_format not in ('tum', 'kitti'):
        raise ValueError('trajectory_format 只支持 tum 或 kitti')
    return 8 if trajectory_format == 'tum' else 12


def valid_kitti_rotations(poses):
    rotations = poses.reshape(-1, 3, 4)[:, :, :3]
    return (np.allclose(np.matmul(rotations.transpose(0, 2, 1), rotations),
                        np.eye(3), rtol=0, atol=1e-3) and
            np.allclose(np.linalg.det(rotations), 1, rtol=0, atol=1e-3))


def trajectory_loss(path, expected, log, trajectory_format='tum'):
    if LOSS.search(log.read_text(errors='replace')):
        return '日志检测到丢失跟踪/定位', 0
    if not path.is_file() or path.stat().st_size == 0:
        return '没有输出逐帧相机轨迹', 0
    try:
        poses = np.loadtxt(path, ndmin=2)
        n = len(poses)
        if poses.shape[1] != trajectory_columns(trajectory_format) or not np.isfinite(poses).all():
            return '位姿格式错误或包含 NaN/Inf', n
        if n != len(expected):
            return f'缺失位姿：{n}/{len(expected)} 帧', n
        if trajectory_format == 'tum':
            if not np.allclose(poses[:, 0], expected, rtol=0, atol=1e-6):
                return '轨迹时间戳缺失、重复或偏移', n
            if not np.allclose(np.linalg.norm(poses[:, 4:8], axis=1), 1, atol=.001, rtol=0):
                return '无效四元数', n
        elif not valid_kitti_rotations(poses):
            return '无效 KITTI 旋转矩阵', n
        return '', n
    except (ValueError, OSError) as exc:
        return f'无法读取位姿: {exc}', 0


COMPARE_FIELDS = ['scene', 'algorithm', 'round', 'off_status', 'off_rmse_m',
                  'on_status', 'on_rmse_m', 'comparison', 'delta_rmse_m',
                  'change_percent', 'off_reason', 'on_reason', 'off_log', 'on_log']


def compare_rounds(items):
    pairs = {}
    for row in items:
        pairs.setdefault((row['scene'], row['algorithm'], int(row['round'])), {})[int(row['defense'])] = row
    output = []
    for (scene, algorithm, run), modes in sorted(pairs.items()):
        row = dict(scene=scene, algorithm=algorithm, round=run,
                   comparison='待完成/缺少配对', delta_rmse_m='', change_percent='')
        for mode, prefix in ((0, 'off'), (1, 'on')):
            source = modes.get(mode, {})
            row[prefix+'_status'] = source.get('status', '未运行')
            row[prefix+'_rmse_m'] = source.get('rmse_m', '')
            row[prefix+'_reason'] = source.get('reason', '')
            row[prefix+'_log'] = source.get('log', '')
        off, on = row['off_status'], row['on_status']
        if off == '定位丢失' and on == '成功':
            row['comparison'] = '恢复定位'
        elif off == '成功' and on == '定位丢失':
            row['comparison'] = '防御后定位丢失'
        elif off == on == '定位丢失':
            row['comparison'] = '均定位丢失'
        elif off == on == '成功':
            before, after = float(row['off_rmse_m']), float(row['on_rmse_m'])
            delta = after - before
            row['delta_rmse_m'] = delta
            row['change_percent'] = delta / before * 100 if before != 0 else ''
            row['comparison'] = 'RMSE下降' if delta < -1e-12 else 'RMSE上升' if delta > 1e-12 else 'RMSE不变'
        elif any(status in ('运行异常', '评估异常', '中断') for status in (off, on)):
            row['comparison'] = '异常/中断，无法比较'
        output.append(row)
    return output


def export_tables(output):
    rows = []
    for path in sorted((output / 'runs').glob('*/*/*/*/result.json')):
        rows.append(json.loads(path.read_text()))
    groups = {}
    for row in rows:
        groups.setdefault(row['scene'], []).append(row)
    tabledir = output / 'tables'; tabledir.mkdir(exist_ok=True)
    from openpyxl import Workbook
    book = Workbook(); book.remove(book.active)
    for scene, items in groups.items():
        items.sort(key=lambda r: (r['algorithm'], int(r['round']), int(r['defense'])))
        paired = compare_rounds(items)
        for name, columns, records in ((scene, COMPARE_FIELDS, paired),
                                       (scene+'_details', FIELDS, items)):
            path = tabledir / f'{name}.csv'
            temp = path.with_suffix('.csv.tmp')
            with temp.open('w', newline='', encoding='utf-8-sig') as handle:
                writer = csv.DictWriter(handle, fieldnames=columns, extrasaction='ignore')
                writer.writeheader(); writer.writerows(records)
            temp.replace(path)
        # One comparison sheet per scene; raw records remain in *_details.csv.
        title = scene if len(scene) <= 31 else scene[:22] + '_' + hashlib.sha256(scene.encode()).hexdigest()[:8]
        ws = book.create_sheet(title)
        ws.append(COMPARE_FIELDS)
        from openpyxl.styles import PatternFill, Font
        colors = {'恢复定位': 'FFF2CC', 'RMSE下降': 'E2F0D9',
                  'RMSE上升': 'FCE4D6', '防御后定位丢失': 'FCE4D6'}
        for row in paired:
            ws.append([row.get(k, '') for k in COMPARE_FIELDS])
            color = colors.get(row['comparison'])
            if color:
                for cell in ws[ws.max_row]:
                    cell.fill = PatternFill('solid', fgColor=color)
                    if row['comparison'] == '恢复定位':
                        cell.font = Font(bold=True)
        ws.freeze_panes = 'D2'; ws.auto_filter.ref = ws.dimensions
        for column in ('D', 'F', 'H'):
            ws.column_dimensions[column].width = 24
        for column in ('E', 'G', 'I', 'J'):
            ws.column_dimensions[column].width = 18
    if not groups:
        book.create_sheet('尚无结果')
    temp = tabledir / 'rmse_all.tmp.xlsx'; book.save(temp)
    temp.replace(tabledir / 'rmse_all.xlsx')
    return rows


def validate_ground_truth(path, trajectory_format='tum'):
    if not path.is_file():
        raise FileNotFoundError(path)
    poses = np.loadtxt(path, ndmin=2)
    columns = trajectory_columns(trajectory_format)
    if poses.shape[1] != columns or len(poses) < 3 or not np.isfinite(poses).all():
        raise ValueError(f'GT 须为至少三行的有限 {columns} 列 {trajectory_format.upper()} 轨迹: {path}')
    if trajectory_format == 'kitti' and not valid_kitti_rotations(poses):
        raise ValueError(f'GT 包含无效 KITTI 旋转矩阵: {path}')
    return poses


def input_value(value, input_mode):
    if isinstance(value, dict):
        if input_mode not in value:
            raise ValueError(f'算法配置缺少 {input_mode} 项')
        return value[input_mode]
    return value


def load_plan(config):
    cfg = yaml.safe_load(config.read_text())
    def resolve(value):
        p = Path(value).expanduser()
        return (config.parent / p).resolve() if not p.is_absolute() else p.resolve()
    cfg['output_dir'] = resolve(cfg['output_dir'])
    cfg['args_yaml'] = resolve(cfg['args_yaml'])
    if cfg.get('evo_alignment', 'se3') not in ('se3', 'sim3'):
        raise ValueError('evo_alignment 必须是 se3 或 sim3')
    for key, default in (('timeout_seconds', 1800), ('evo_timeout_seconds', 120),
                         ('max_timestamp_difference', .02)):
        if not isinstance(cfg.get(key, default), (int, float)) or cfg.get(key, default) <= 0:
            raise ValueError(f'{key} 必须大于零')
    tasks = []
    names = set()
    for ds in cfg['datasets']:
        dataset = resolve(ds['path'])
        input_mode = ds.get('input_mode', 'rgbd')
        if input_mode not in ('rgbd', 'kitti'):
            raise ValueError('input_mode 只支持 rgbd 或 kitti')
        trajectory_format = ds.get('trajectory_format', 'kitti' if input_mode == 'kitti' else 'tum')
        trajectory_columns(trajectory_format)
        trajectory_file = ds.get('trajectory_file', 'CameraTrajectory.txt')
        if (not isinstance(trajectory_file, str) or not trajectory_file or
                Path(trajectory_file).name != trajectory_file or trajectory_file in ('.', '..')):
            raise ValueError('trajectory_file 须为运行目录内的文件名')
        gt = None
        scene = ds.get('scene') or scene_name(dataset)
        if not re.fullmatch(r'[\w.-]+', scene) or scene in names:
            raise ValueError(f'场景名非法或重复: {scene}')
        names.add(scene)
        for algo, count in ds['runs'].items():
            if isinstance(count, bool) or not isinstance(count, int) or count < 0:
                raise ValueError('运行次数必须是非负整数')
            if not count:
                continue
            if gt is None:
                if not ds.get('gt'):
                    raise ValueError(f'请为数据集手动指定 gt 路径: {dataset}')
                gt = resolve(ds['gt'])
                gt_poses = validate_ground_truth(gt, trajectory_format)
                if (input_mode == 'kitti' and trajectory_format == 'kitti' and
                        len(gt_poses) != len(kitti_timestamps(dataset))):
                    raise ValueError(f'KITTI GT 帧数必须与 times.txt 一致: {gt}')
            if not re.fullmatch(r'[\w.-]+', algo):
                raise ValueError('算法名不能含路径分隔符')
            ac = cfg['algorithms'][algo]
            camera = ds['camera'][algo] if isinstance(ds['camera'], dict) else ds['camera']
            executable = resolve(input_value(ac['executable'], input_mode))
            vocab, camera = resolve(ac['vocabulary']), resolve(camera)
            extra_args = input_value(ac.get('extra_args', []), input_mode)
            if not isinstance(extra_args, list):
                raise ValueError('算法 extra_args 须为列表或按 input_mode 配置的列表')
            for p in (dataset, executable, vocab, camera, cfg['args_yaml']):
                if not p.exists(): raise FileNotFoundError(p)
            if not os.access(executable, os.X_OK): raise ValueError(f'程序不可执行: {executable}')
            libroot = PROJECT / 'src' / algo
            env = dict(os.environ)
            env['LD_LIBRARY_PATH'] = ':'.join(str(p) for p in
                [libroot/'lib', libroot/'Thirdparty/DBoW2/lib',libroot/'Thirdparty/g2o/lib',PROJECT/'.deps/pangolin-ubuntu2004/lib']) + ':' + env.get('LD_LIBRARY_PATH', '')
            env.update({str(k): str(v) for k, v in ac.get('env', {}).items()})
            check = subprocess.run(['ldd', str(executable)], env=env, capture_output=True, text=True)
            if 'not found' in check.stdout:
                raise ValueError(f'{algo} 动态库缺失:\n{check.stdout}')
            for mode in cfg.get('defense_modes', [0, 1]):
                if mode not in (0, 1):raise ValueError('defense_modes 只支持 0/1')
                for run in range(1, count+1):
                    tasks.append(dict(scene=scene, algorithm=algo, round=run, defense=mode,
                        dataset=dataset, gt=gt, camera=camera, executable=executable, vocabulary=vocab,
                        input_mode=input_mode, trajectory_format=trajectory_format,
                        trajectory_file=trajectory_file, extra_args=extra_args, env=env))
    if not tasks:raise ValueError('没有配置运行任务')
    return cfg, tasks


def evaluate_task(cfg, task, folder, state, expected, assoc, env):
    trajectory_format = task['trajectory_format']
    gt = task['gt']
    gt_poses = validate_ground_truth(gt, trajectory_format)
    if trajectory_format == 'kitti' and len(gt_poses) != len(expected):
        raise ValueError(f'KITTI GT/输入帧数不一致: {len(gt_poses)}/{len(expected)}')
    trajectory = folder / task['trajectory_file']
    log = folder / 'slam.log'
    if state.get('phase') != 'slam_done':
        attempt = state.get('attempt', 0) + 1
        state.update(attempt=attempt, status='运行中', phase='slam_running', rmse_m='', reason='')
        atomic_json(folder/'result.json', state)
        runfolder = folder / f'attempt_{attempt:03d}'; runfolder.mkdir()
        log = runfolder / 'slam.log'; trajectory = runfolder / task['trajectory_file']
        state.update(log=str(log), trajectory=str(trajectory))
        atomic_json(folder/'result.json', state)
        cmd = [str(task['executable']), str(task['vocabulary']), str(task['camera']),
               str(task['dataset'])]
        if task['input_mode'] == 'rgbd':
            cmd.append(str(assoc))
        cmd.extend(map(str, task['extra_args']))
        code = run_process(cmd, runfolder, env, cfg.get('timeout_seconds', 1800), log)
        if code != 0:
            raise RuntimeError(f'SLAM 异常退出，退出码 {code}；见 {log}')
        reason, frames = trajectory_loss(trajectory, expected, log, trajectory_format)
        state['frames'] = frames
        if reason:
            state.update(status='定位丢失', phase='done', reason=reason, rmse_m='定位丢失')
            return
        state.update(phase='slam_done')
        atomic_json(folder/'result.json', state)
    else:
        trajectory = Path(state['trajectory'])
        reason, frames = trajectory_loss(trajectory, expected, Path(state['log']), trajectory_format)
        if reason:raise ValueError(f'续跑轨迹校验失败: {reason}')
    evolog = folder/f'evo_{state["attempt"]:03d}.log'
    resultzip = folder/'evo_result.zip';resultzip.unlink(missing_ok=True)
    evo = Path(sys.executable).parent/'evo_ape'
    cmd = [str(evo), trajectory_format, str(gt), str(trajectory), '-a', '-r', 'trans_part',
           '--save_results', str(resultzip)]
    if trajectory_format == 'tum':
        cmd.extend(['--t_max_diff', str(cfg.get('max_timestamp_difference', .02))])
    alignment = cfg.get('evo_alignment', 'se3')
    if alignment == 'sim3':cmd.append('-s')
    elif alignment != 'se3':raise ValueError('evo_alignment 必须是 se3 或 sim3')
    code = run_process(cmd, folder, env, cfg.get('evo_timeout_seconds',120), evolog)
    if code:raise RuntimeError(f'evo 评估失败，退出码 {code}；见 {evolog}')
    with zipfile.ZipFile(resultzip) as archive:
        rmse = float(json.loads(archive.read('stats.json'))['rmse'])
    if not np.isfinite(rmse):raise ValueError('evo 返回非有限 RMSE')
    state.update(status='成功', phase='done', rmse_m=rmse, reason='',
                 gt=str(gt), gt_digest=digest(gt))


def main():
    global BATCH_LOCK_FD
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=PROJECT/'scripts'/'batch_experiments.yaml')
    parser.add_argument('--check', action='store_true', help='检查配置及程序依赖，不启动实验')
    parser.add_argument('--report-only', action='store_true', help='仅从已保存状态重新生成表格')
    args = parser.parse_args()
    config = args.config.resolve()
    if args.report_only:
        cfg = yaml.safe_load(config.read_text());out = Path(cfg['output_dir'])
        if not out.is_absolute():out=(config.parent/out).resolve()
        export_tables(out);print(out/'tables');return
    cfg, tasks = load_plan(config)
    if not (Path(sys.executable).parent/'evo_ape').is_file():raise FileNotFoundError('当前虚拟环境未安装 evo')
    print(f'配置检查通过：{len(tasks)} 个任务；输出 {cfg["output_dir"]}', flush=True)
    if args.check:return
    output = cfg['output_dir'];output.mkdir(parents=True,exist_ok=True)
    lock=(output/'batch.lock').open('w')
    try:fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('已有批量实验或其子程序运行，拒绝重复启动')
    BATCH_LOCK_FD = lock.fileno()
    # Freeze parameter template once. Resumes must never pick up optimizer changes.
    template=output/'args_template.yaml'
    if not template.exists():template.write_bytes(cfg['args_yaml'].read_bytes())
    signal.signal(signal.SIGTERM,stop_handler);signal.signal(signal.SIGINT,stop_handler)
    summary=output/'batch.log'
    def log(message):
        text=f'{time.strftime("%F %T")} {message}'
        print(text,flush=True)
        with summary.open('a') as handle:handle.write(text+'\n')
    errors=0
    for task in tasks:
        folder=output/'runs'/task['scene']/task['algorithm']/f'{task["round"]:03d}'/f'defense_{task["defense"]}'
        folder.mkdir(parents=True,exist_ok=True)
        state={k:task[k] for k in ('scene','algorithm','round','defense')}
        state.update(status='准备中',rmse_m='',frames=0,reason='',log='',trajectory='',
                     gt=str(task['gt']), input_mode=task['input_mode'],
                     trajectory_format=task['trajectory_format'], trajectory_file=task['trajectory_file'])
        path=folder/'result.json'
        try:
            expected, assoc = prepare_inputs(task, folder)
            fingerprint=hashlib.sha256(json.dumps(dict(command=[str(task[k]) for k in ('executable','vocabulary','camera','dataset')],
                extra=task['extra_args'], camera=digest(task['camera']), args=digest(template), assoc=digest(assoc),
                executable_stat=[task['executable'].stat().st_size,task['executable'].stat().st_mtime_ns],
                alignment=cfg.get('evo_alignment','se3'),max_diff=cfg.get('max_timestamp_difference',.02),
                gt_path=str(task['gt']), gt_digest=digest(task['gt']),
                input_mode=task['input_mode'], trajectory_format=task['trajectory_format'],
                trajectory_file=task['trajectory_file'],
                env=task['env'].get('LD_LIBRARY_PATH')),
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
                if state['status'] in TERMINAL:
                    log(f'跳过已完成 {task["scene"]}/{task["algorithm"]}/{task["round"]}/defense_{task["defense"]}')
                    continue
            state.update(fingerprint=fingerprint, expected_frames=len(expected))
            argsfile=folder/'args.yaml'
            content=template.read_text()
            if not re.search(r'^use_patch_defense:\s*\d+',content,re.M):raise ValueError('参数模板缺少 use_patch_defense')
            content=re.sub(r'^(use_patch_defense:\s*)\d+',lambda m:m[1]+str(task['defense']),content,flags=re.M)
            argsfile.write_text(content)
            env=dict(task['env'],ORB_SLAM_ARGS=str(argsfile))
            log(f'开始 {task["scene"]}/{task["algorithm"]}/{task["round"]}/defense_{task["defense"]}')
            evaluate_task(cfg,task,folder,state,expected,assoc,env)
        except KeyboardInterrupt:
            state.update(status='中断',reason='手动中断；再次启动会续跑')
            atomic_json(path,state);export_tables(output);log('已保存进度，退出。');return 130
        except Exception as exc:
            errors+=1
            state.update(status='评估异常' if state.get('phase')=='slam_done' else '运行异常',reason=str(exc),rmse_m='')
        atomic_json(path,state)
        export_tables(output)
        log(f'{state["status"]}: {state["reason"] or state["rmse_m"]}')
    rows=export_tables(output)
    log(f'本次结束：{errors} 个异常任务（再次执行将重试），表格 {output/"tables"}')
    return 1 if errors else 0


if __name__=='__main__':
    raise SystemExit(main())
