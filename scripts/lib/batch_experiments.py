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
EXPECTED_RUNS = 5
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


EVALUATION_FIELDS = ['evaluation_status', 'evaluation_message', 'evaluation_color',
                     'evaluation_reason', 'off_fluctuation', 'off_fluctuation_pct']
ROUND_REFERENCE_FIELDS = ['off_baseline_min', 'off_baseline_max', 'off_baseline_median',
                          'off_success_count', 'on_success_count', 'expected_runs',
                          'record_warning', 'warning', 'comparison_note']
ROUND_COMPARISON_NOTE = '按轮次编号展示独立重复运行的描述性差值，非严格配对统计比较'
COMPARE_FIELDS = ['scene', 'algorithm', 'round', 'off_status', 'off_rmse_m',
                  'on_status', 'on_rmse_m', 'comparison', 'delta_rmse_m',
                  'change_percent', 'off_reason', 'on_reason', 'off_log', 'on_log'] + EVALUATION_FIELDS + ROUND_REFERENCE_FIELDS
SUMMARY_FIELDS = ['scene', 'algorithm', 'comparison', 'change_summary'] + EVALUATION_FIELDS + [
                  'round_count', 'expected_runs', 'off_success_count',
                  'on_success_count', 'paired_success_count',
                  'off_rmse_median_m', 'off_rmse_min_m', 'off_rmse_max_m', 'off_rmse_std_m',
                  'on_rmse_median_m', 'on_rmse_min_m', 'on_rmse_max_m', 'on_rmse_std_m',
                  'delta_rmse_m', 'change_percent', 'delta_rmse_min_m', 'delta_rmse_max_m',
                  'change_percent_count',
                  'change_percent_min', 'change_percent_max',
                  'decreased_rounds', 'increased_rounds', 'unchanged_rounds', 'warning', 'comparison_note']
EVO_METRICS = [('rmse', 'RMSE', 'm'), ('mean', '平均误差', 'm'),
               ('median', '中位误差', 'm'), ('std', '误差标准差', 'm'),
               ('min', '最小误差', 'm'), ('max', '最大误差', 'm'),
               ('sse', '误差平方和', 'm²')]
METRIC_COMPARE_FIELDS = ['scene', 'algorithm', 'round', 'metric_name', 'comparison',
                         'unit', 'metric', 'off_status', 'off_value', 'on_status',
                         'on_value', 'delta', 'change_percent', 'off_reason',
                         'on_reason', 'off_log', 'on_log'] + EVALUATION_FIELDS + ROUND_REFERENCE_FIELDS
METRIC_SUMMARY_FIELDS = ['scene', 'algorithm', 'metric_name', 'comparison', 'change_summary'] + EVALUATION_FIELDS + [
                         'unit', 'metric', 'off_median', 'on_median', 'delta',
                         'change_percent', 'off_min', 'off_max', 'off_std', 'on_min', 'on_max', 'on_std',
                         'delta_min', 'delta_max', 'change_percent_min', 'change_percent_max',
                         'round_count', 'expected_runs', 'off_success_count', 'on_success_count',
                         'paired_success_count', 'change_percent_count',
                         'decreased_rounds', 'increased_rounds', 'unchanged_rounds', 'warning', 'comparison_note']


def valid_error(value):
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return value if np.isfinite(value) and value >= 0 else None


def read_evo_statistics(path):
    with zipfile.ZipFile(path) as archive:
        stats = json.loads(archive.read('stats.json'))
    return {metric: value for metric, _, _ in EVO_METRICS
            for value in [valid_error(stats.get(metric))] if value is not None}


def rmse_change(delta):
    return 'RMSE下降' if delta < 0 else 'RMSE上升' if delta > 0 else 'RMSE不变'


def expected_runs_for(scene, algorithm, expected_runs):
    count = expected_runs.get((scene, algorithm), EXPECTED_RUNS) if isinstance(expected_runs, dict) else expected_runs
    if isinstance(count, bool) or not isinstance(count, int) or count < 1:
        raise ValueError('统计期望运行次数 N 必须为正整数')
    return count


def configured_report_counts(cfg, config):
    """Read existing planned counts without loading data, changing it or running tasks."""
    counts = {}
    for dataset in cfg.get('datasets') or []:
        scene = dataset.get('scene')
        if not scene:
            path = Path(dataset['path']).expanduser()
            scene = scene_name((config.parent/path).resolve() if not path.is_absolute() else path.resolve())
        for algorithm, count in dataset.get('runs', {}).items():
            if count:
                counts[scene, algorithm] = count
    return counts


def evaluate_rmse_change(delta, off_fluctuation, off_count, on_count,
                         expected_runs=EXPECTED_RUNS, data_issue=''):
    """Classify an unrounded increase against the OFF-only range, for all outputs."""
    expected_runs_for('', '', expected_runs)
    problems = [data_issue] if data_issue else []
    for mode, count in (('OFF', off_count), ('ON', on_count)):
        if count != expected_runs:
            problems.append(f'{mode} 有效次数 {count}/{expected_runs}，未构成完整 N 次实验')
    if off_count < 2:
        problems.append('至少需要两次有效 OFF 运行计算波动参考')
    try:
        delta = float(delta)
        valid_delta = np.isfinite(delta)
    except (TypeError, ValueError, OverflowError):
        valid_delta = False
    fluctuation = valid_error(off_fluctuation)
    if not valid_delta or fluctuation is None:
        problems.append('缺少可比的有效 RMSE 或 OFF 波动参考')
    if problems:
        status, message, color = 'INSUFFICIENT_DATA', '数据不足或来源异常，无法正式评价', 'gray'
        reason = '；'.join(dict.fromkeys(problems))
    elif delta <= 0:
        status, color = 'IMPROVED_OR_EQUAL', 'green'
        message = 'RMSE下降' if delta < 0 else 'RMSE持平'
        reason = 'ON 的 RMSE 不高于所比较的 OFF；最终汇总比较两组中位数'
    elif delta <= fluctuation:
        status, message, color = 'WITHIN_BASELINE_FLUCTUATION', '在OFF自身波动幅度内', 'green'
        reason = 'RMSE增加量未超过原始OFF多次运行的极差；ON值不必落在OFF最小/最大区间内'
    else:
        status, message, color = 'EXCEEDS_BASELINE_FLUCTUATION', '超过OFF自身波动幅度', 'red'
        reason = 'RMSE增加量超过基线运行波动参考值，建议进一步检查；此结果不证明因果关系'
    return dict(evaluation_status=status, evaluation_message=message,
                evaluation_color=color, evaluation_reason=reason)


def successful_rmse(row, prefix):
    if row.get(prefix+'_status') != '成功':
        return None
    return valid_error(row.get(prefix+'_rmse_m'))


def compare_rounds(items, expected_runs=EXPECTED_RUNS, *, baseline_evaluation=True):
    """Join run numbers descriptively; the scheduler does not ensure strict pairing."""
    pairs = {}
    metadata, issues, incompatible, source_counts = {}, {}, set(), {}
    for row in items:
        group = row['scene'], row['algorithm']
        key = group+(int(row['round']),)
        mode = int(row['defense'])
        source_counts[group+(mode,)] = source_counts.get(group+(mode,), 0)+1
        modes = pairs.setdefault(key, {})
        if mode in modes:
            issues.setdefault(group, []).append(f'重复运行编号：round={key[2]} defense_{mode}；请检查记录来源')
        if mode not in (0, 1):
            issues.setdefault(group, []).append(f'出现无法比较的 defense_{mode} 记录')
        modes[mode] = row
        for field in ('fingerprint', 'gt', 'gt_digest', 'input_mode', 'trajectory_format'):
            if row.get(field) not in (None, ''):
                metadata.setdefault(group, {}).setdefault(field, set()).add(str(row[field]))
    for (scene, algorithm, mode), count in source_counts.items():
        expected = expected_runs_for(scene, algorithm, expected_runs)
        if count > expected:
            issues.setdefault((scene, algorithm), []).append(
                f'defense_{mode} 来源记录数 {count} 超过计划 N={expected}；请检查记录来源及重复记录')
    for group, fields in metadata.items():
        conflicts = [name for name, values in fields.items() if len(values) > 1]
        if conflicts:
            issues.setdefault(group, []).append('实验配置不一致：'+', '.join(conflicts)+'；禁止正式比较')
            incompatible.add(group)
    output = []
    for (scene, algorithm, run), modes in sorted(pairs.items()):
        row = dict(scene=scene, algorithm=algorithm, round=run,
                   comparison='待完成/缺少配对', delta_rmse_m='', change_percent='',
                   comparison_note=ROUND_COMPARISON_NOTE,
                   record_warning='；'.join(dict.fromkeys(issues.get((scene, algorithm), []))),
                   source_compatible=(scene, algorithm) not in incompatible)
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
            before, after = successful_rmse(row, 'off'), successful_rmse(row, 'on')
            if before is None or after is None:
                row['comparison'] = 'RMSE无效，无法比较'
            else:
                delta = after - before
                row['delta_rmse_m'] = delta
                row['change_percent'] = delta / before * 100 if before != 0 else ''
                row['comparison'] = rmse_change(delta)
        elif any(status in ('运行异常', '评估异常', '中断') for status in (off, on)):
            row['comparison'] = '异常/中断，无法比较'
        if not row['source_compatible']:
            row.update(comparison='实验配置不一致，无法比较', delta_rmse_m='', change_percent='')
        output.append(row)
    summaries = {(s['scene'], s['algorithm']): s for s in
                 summarize_rounds(output, expected_runs, baseline_evaluation=baseline_evaluation)}
    for row in output:
        summary = summaries[row['scene'], row['algorithm']]
        row.update(off_success_count=summary['off_success_count'], on_success_count=summary['on_success_count'],
                   expected_runs=summary['expected_runs'], warning=summary['warning'])
        row.update({field: summary[field] for field in ('off_fluctuation', 'off_fluctuation_pct')})
        for statistic in ('min', 'max', 'median'):
            row['off_baseline_'+statistic] = summary['off_rmse_'+statistic+'_m'] if baseline_evaluation else ''
        if baseline_evaluation:
            row.update(evaluate_rmse_change(row['delta_rmse_m'], summary['off_fluctuation'],
                       summary['off_success_count'], summary['on_success_count'], summary['expected_runs'],
                       summary['warning']))
        else:
            row.update({field: '' for field in EVALUATION_FIELDS})
    return output


def summarize_rounds(paired, expected_runs=EXPECTED_RUNS, *, baseline_evaluation=True):
    """Compare independent OFF/ON run medians; keep paired ranges as references."""
    groups = {}
    for row in paired:
        groups.setdefault((row['scene'], row['algorithm']), []).append(row)
    output = []
    for (scene, algorithm), rounds in sorted(groups.items()):
        count_expected = expected_runs_for(scene, algorithm, expected_runs)
        values = {}
        for prefix in ('off', 'on'):
            values[prefix] = [value for row in rounds
                              for value in [successful_rmse(row, prefix)]
                              if value is not None]
        deltas = [row['delta_rmse_m'] for row in rounds if row['delta_rmse_m'] != '']
        percentages = [row['change_percent'] for row in rounds if row['change_percent'] != '']
        row = dict(scene=scene, algorithm=algorithm, round_count=len(rounds), expected_runs=count_expected,
                   off_success_count=len(values['off']), on_success_count=len(values['on']),
                   paired_success_count=len(deltas), change_percent_count=len(percentages),
                   delta_rmse_m='', change_percent='')
        for prefix in ('off', 'on'):
            samples = values[prefix]
            for statistic, function in (('median', np.median), ('min', min), ('max', max), ('std', np.std)):
                row[f'{prefix}_rmse_{statistic}_m'] = float(function(samples)) if samples else ''
        for metric, suffix, samples in (('delta_rmse', '_m', deltas), ('change_percent', '', percentages)):
            for statistic, function in (('min', min), ('max', max)):
                row[f'{metric}_{statistic}{suffix}'] = float(function(samples)) if samples else ''
        warnings = []
        for prefix in ('off', 'on'):
            count = len(values[prefix])
            if count != count_expected:
                reason = '不足' if count < count_expected else '超过'
                target = '五次' if count_expected == 5 else f'{count_expected}次'
                warnings.append(f'{prefix.upper()} 有效运行 {count}/{count_expected} 次（{reason}{target}；'
                                '使用全部有效值统计，仅供参考；请检查记录来源及重复记录）')
        warnings.extend(dict.fromkeys(r['record_warning'] for r in rounds if r.get('record_warning')))
        row['warning'] = '；'.join(warnings)
        row['comparison_note'] = '最终比较独立OFF/ON运行的中位数；'+ROUND_COMPARISON_NOTE
        for field, comparison in (('decreased_rounds', 'RMSE下降'),
                                  ('increased_rounds', 'RMSE上升'),
                                  ('unchanged_rounds', 'RMSE不变')):
            row[field] = ', '.join(str(item['round']) for item in rounds
                                   if item['comparison'] == comparison)
        before, after = row['off_rmse_median_m'], row['on_rmse_median_m']
        compatible = all(r.get('source_compatible', True) for r in rounds)
        if before != '' and after != '' and compatible:
            delta = after-before
            row['delta_rmse_m'] = delta
            row['change_percent'] = delta / before * 100 if before != 0 else ''
            row['comparison'] = rmse_change(delta)
            row['change_summary'] = (f'OFF RMSE Median={before:.6f} m；ON RMSE Median={after:.6f} m；'
                                     f'中位数之差：{row["comparison"]} {abs(delta):.6f} m')
            if row['change_percent'] != '':
                row['change_summary'] += f'；变化率 {row["change_percent"]:+.6f}%'
            else:
                row['change_summary'] += '；OFF RMSE Median 为零，无法计算变化百分比'
        else:
            row['comparison'] = '无有效OFF/ON结果' if compatible else '实验配置不一致，无法比较'
            row['change_summary'] = '无法比较 OFF/ON RMSE 中位数'
        row['change_summary'] += (f'；有效次数 OFF {len(values["off"])}/{count_expected}、'
                                  f'ON {len(values["on"])}/{count_expected}')
        row.update({field: '' for field in EVALUATION_FIELDS})
        if baseline_evaluation:
            if values['off']:
                row['off_fluctuation'] = row['off_rmse_max_m']-row['off_rmse_min_m']
                row['off_fluctuation_pct'] = row['off_fluctuation']/before*100 if before > 0 else ''
            row.update(evaluate_rmse_change(row['delta_rmse_m'], row['off_fluctuation'],
                       len(values['off']), len(values['on']), count_expected, row['warning']))
        output.append(row)
    return output


def metric_reports(items, expected_runs=EXPECTED_RUNS):
    """Apply the same grouping and median comparison rules to each EVO statistic."""
    items = list(items)
    comparisons, summaries = [], []
    round_names = {'off_rmse_m': 'off_value', 'on_rmse_m': 'on_value', 'delta_rmse_m': 'delta'}
    summary_names = {f'{mode}_rmse_{stat}_m': f'{mode}_{stat}'
                     for mode in ('off', 'on') for stat in ('median', 'min', 'max', 'std')}
    summary_names.update(delta_rmse_m='delta', delta_rmse_min_m='delta_min', delta_rmse_max_m='delta_max')

    def convert(source, names, metric, label, unit):
        row = {names.get(key, key): value for key, value in source.items()}
        row.update(metric=metric, metric_name=label, unit=unit)
        row['comparison'] = row['comparison'].replace('RMSE', label)
        if 'change_summary' in row:
            row['change_summary'] = row['change_summary'].replace('RMSE', label).replace(' m', f' {unit}')
        return row

    for metric, label, unit in EVO_METRICS:
        # Adapt each statistic to the existing RMSE pairing implementation; exported
        # columns use generic value names, with explicit metric names and units.
        metric_items = [dict(item, rmse_m=(item.get('rmse_m', '') if metric == 'rmse'
                                          else item.get('evo_stats', {}).get(metric, '')))
                        for item in items]
        is_rmse = metric == 'rmse'
        paired = compare_rounds(metric_items, expected_runs, baseline_evaluation=is_rmse)
        comparisons.extend(convert(row, round_names, metric, label, unit) for row in paired)
        summaries.extend(convert(row, summary_names, metric, label, unit)
                         for row in summarize_rounds(paired, expected_runs, baseline_evaluation=is_rmse))
    order = {metric: i for i, (metric, _, _) in enumerate(EVO_METRICS)}
    comparisons.sort(key=lambda r: (r['scene'], r['algorithm'], int(r['round']), order[r['metric']]))
    summaries.sort(key=lambda r: (r['scene'], r['algorithm'], order[r['metric']]))
    return comparisons, summaries


def print_rmse_summary(rows, emit=print, expected_runs=EXPECTED_RUNS):
    """Use the same summaries for terminal/batch.log output and report tables."""
    for row in summarize_rounds(compare_rounds(rows, expected_runs), expected_runs):
        prefix = f'{row["scene"]}/{row["algorithm"]}'
        emit(f'RMSE Median 汇总 {prefix}: {row["change_summary"]}')
        fluctuation = row['off_fluctuation']
        reference = f'{fluctuation:.6f} m' if fluctuation != '' else '不可用'
        reference_pct = row['off_fluctuation_pct']
        if reference_pct != '':
            reference += f'（{reference_pct:.6f}%）'
        emit(f'OFF Fluctuation {prefix}: {reference}')
        delta, percent = row['delta_rmse_m'], row['change_percent']
        if delta != '':
            percentage = f'{percent:+.6f}%' if percent != '' else '不可计算（OFF Median=0）'
            emit(f'Median Delta RMSE {prefix}: {delta:+.6f} m；Median Delta (%): {percentage}')
        emit(f'Evaluation {prefix}: {row["evaluation_status"]} | '
             f'{row["evaluation_message"]} [{row["evaluation_color"].upper()}]；{row["evaluation_reason"]}')
        if row['warning']:
            emit(f'警告 {prefix}: {row["warning"]}')


def export_tables(output, expected_runs=EXPECTED_RUNS):
    rows = []
    for path in sorted((output / 'runs').glob('*/*/*/*/result.json')):
        row = json.loads(path.read_text())
        stats = row.get('evo_stats', {})
        if not isinstance(stats, dict):
            stats = {}
        # Older result.json files only saved RMSE. Read their original EVO ZIP
        # without changing saved task states or rerunning SLAM/EVO.
        archive = path.with_name('evo_result.zip')
        if row['status'] == '成功' and archive.is_file() and any(
                metric not in stats for metric, _, _ in EVO_METRICS):
            try:
                stats = dict(read_evo_statistics(archive), **stats)
            except (OSError, zipfile.BadZipFile, KeyError, ValueError, AttributeError):
                pass  # Missing/invalid metrics remain blank, never zero.
        row['evo_stats'] = stats
        # rmse is the per-trajectory EVO statistic. Never substitute EVO mean/median.
        if row['status'] == '成功' and valid_error(stats.get('rmse')) is not None:
            row['rmse_m'] = float(stats['rmse'])
        rows.append(row)
    groups = {}
    for row in rows:
        groups.setdefault(row['scene'], []).append(row)
    tabledir = output / 'tables'; tabledir.mkdir(exist_ok=True)
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, PatternFill, Font
    from openpyxl.utils import get_column_letter
    book = Workbook(); book.remove(book.active)
    summary_sheet = book.create_sheet('重复运行汇总')
    summary_sheet.append(METRIC_SUMMARY_FIELDS)
    metrics_sheet = book.create_sheet('EVO逐轮指标')
    metrics_sheet.append(METRIC_COMPARE_FIELDS)
    colors = {'green': ('C6EFCE', '006100'), 'red': ('FFC7CE', '9C0006'),
              'gray': ('E7E6E6', '595959'), 'warning': ('FFF2CC', '9C6500')}

    def style_cell(cell, color):
        fill, font = colors[color]
        cell.fill = PatternFill('solid', fgColor=fill)
        cell.font = Font(color=font, bold=True)

    def append_comparison(sheet, row, columns):
        sheet.append([row.get(k, '') for k in columns])
        cells = sheet[sheet.max_row]
        for field, cell in zip(columns, cells):
            value = row.get(field, '')
            if row.get('evaluation_color') and field in (
                    'comparison', 'change_summary', 'evaluation_status', 'evaluation_message',
                    'evaluation_color', 'delta', 'delta_rmse_m', 'change_percent'):
                style_cell(cell, row['evaluation_color'])
            elif field in ('warning', 'record_warning') and value:
                style_cell(cell, 'warning')

    comparison_sheets = []
    for scene, items in groups.items():
        items.sort(key=lambda r: (r['algorithm'], int(r['round']), int(r['defense'])))
        paired = compare_rounds(items, expected_runs)
        summaries = summarize_rounds(paired, expected_runs)
        metric_paired, metric_summaries = metric_reports(items, expected_runs)
        for name, columns, records in ((scene, COMPARE_FIELDS, paired),
                                       (scene+'_details', FIELDS, items),
                                       (scene+'_rmse_summary', SUMMARY_FIELDS, summaries),
                                       (scene+'_summary', METRIC_SUMMARY_FIELDS, metric_summaries),
                                       (scene+'_metrics', METRIC_COMPARE_FIELDS, metric_paired)):
            path = tabledir / f'{name}.csv'
            temp = path.with_suffix('.csv.tmp')
            with temp.open('w', newline='', encoding='utf-8-sig') as handle:
                writer = csv.DictWriter(handle, fieldnames=columns, extrasaction='ignore')
                writer.writeheader(); writer.writerows(records)
            temp.replace(path)
        for row in metric_summaries:
            append_comparison(summary_sheet, row, METRIC_SUMMARY_FIELDS)
        for row in metric_paired:
            append_comparison(metrics_sheet, row, METRIC_COMPARE_FIELDS)
        # One comparison sheet per scene; raw records remain in *_details.csv.
        title = scene if len(scene) <= 31 else scene[:22] + '_' + hashlib.sha256(scene.encode()).hexdigest()[:8]
        ws = book.create_sheet(title)
        comparison_sheets.append((ws, COMPARE_FIELDS, 'D2'))
        ws.append(COMPARE_FIELDS)
        for row in paired:
            append_comparison(ws, row, COMPARE_FIELDS)
        ws.freeze_panes = 'D2'; ws.auto_filter.ref = ws.dimensions
        for column in ('D', 'F', 'H'):
            ws.column_dimensions[column].width = 24
        for column in ('E', 'G', 'I', 'J'):
            ws.column_dimensions[column].width = 18
    for sheet, fields, freeze in [(summary_sheet, METRIC_SUMMARY_FIELDS, 'E2'),
                                  (metrics_sheet, METRIC_COMPARE_FIELDS, 'F2')]+comparison_sheets:
        sheet.freeze_panes = freeze; sheet.auto_filter.ref = sheet.dimensions
        for i, field in enumerate(fields, start=1):
            sheet.column_dimensions[get_column_letter(i)].width = max(18, len(field)+2)
            sheet.cell(1, i).font = Font(bold=True)
            if field in ('evaluation_status', 'evaluation_message'):
                sheet.column_dimensions[get_column_letter(i)].width = 34
            if field in ('change_summary', 'warning', 'record_warning', 'evaluation_reason', 'comparison_note'):
                sheet.column_dimensions[get_column_letter(i)].width = 64
        for cells in sheet.iter_rows(min_row=2):
            for field, cell in zip(fields, cells):
                if field in ('change_summary', 'warning', 'record_warning', 'evaluation_reason', 'comparison_note'):
                    cell.alignment = Alignment(wrap_text=True, vertical='center')
                    sheet.row_dimensions[cell.row].height = 76
                elif isinstance(cell.value, float):
                    if field.startswith('change_percent') and field != 'change_percent_count':
                        cell.number_format = '+0.000000" %";"−"0.000000" %";0.000000" %"'
                    elif field == 'off_fluctuation_pct':
                        cell.number_format = '0.000000" %"'
                    elif field.startswith('delta'):
                        cell.number_format = '+0.000000;"−"0.000000;0.000000'
                    else:
                        cell.number_format = '0.000000'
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
    stats = read_evo_statistics(resultzip)
    if 'rmse' not in stats:raise ValueError('evo 返回无效或缺失的 RMSE')
    state.update(status='成功', phase='done', rmse_m=stats['rmse'], evo_stats=stats, reason='',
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
        counts=configured_report_counts(cfg, config)
        rows=export_tables(out, counts);print_rmse_summary(rows, expected_runs=counts);print(out/'tables');return
    cfg, tasks = load_plan(config)
    counts=configured_report_counts(cfg, config)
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
            atomic_json(path,state);rows=export_tables(output, counts);print_rmse_summary(rows, log, counts)
            log('已保存进度，退出。');return 130
        except Exception as exc:
            errors+=1
            state.update(status='评估异常' if state.get('phase')=='slam_done' else '运行异常',reason=str(exc),rmse_m='')
        atomic_json(path,state)
        export_tables(output, counts)
        log(f'{state["status"]}: {state["reason"] or state["rmse_m"]}')
    rows=export_tables(output, counts)
    print_rmse_summary(rows, log, counts)
    log(f'本次结束：{errors} 个异常任务（再次执行将重试），表格 {output/"tables"}')
    return 1 if errors else 0


if __name__=='__main__':
    raise SystemExit(main())
