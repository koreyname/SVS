"""Saved-result reporting for independent sensor-mode batch experiments."""
import csv
from fractions import Fraction
import hashlib
import json
import zipfile

import numpy as np

EXPECTED_RUNS = 5
RMSE_TOLERANCE_RATIO = 0.11
LEGACY_UNKNOWN = 'legacy_unknown'
REPORT_METADATA_FIELDS = ['sensor_mode', 'evo_alignment', 'trajectory_kind']
FIELDS = ['scene', 'algorithm'] + REPORT_METADATA_FIELDS + [
          'round', 'defense', 'input_mode', 'trajectory_format', 'status', 'rmse_m',
          'pose_count', 'frames', 'expected_frames', 'sampling_note', 'camera', 'executable',
          'gt', 'gt_digest', 'gt_format', 'evaluation_gt', 'evaluation_gt_format',
          'evaluation_trajectory', 'evaluation_pose_count', 'evaluation_pose_ratio',
          'gt_boundary_excluded_count', 'evaluation_note',
          'evaluation_protocol', 'gt_interpolation_method', 'gt_source_pose_count',
          'gt_interpolated_pose_count', 'gt_source_max_gap_seconds',
          'gt_interpolation_max_gap_seconds',
          'reason', 'trajectory', 'log', 'tracking_log', 'tracking_complete', 'tracking_final_state',
          'tracking_total_frames', 'tracking_tracked_frames', 'tracking_lost_frames',
          'tracking_lost_events', 'tracking_recovered_events', 'tracking_max_lost_seconds',
          'tracking_unrecovered_seconds', 'tracking_reset_count', 'tracking_coverage',
          'tracking_loss_timeout_seconds', 'tracking_failure', 'tracking_reset_requests',
          'tracking_final_map_tracked_frames', 'tracking_final_map_coverage']
KEYFRAME_COMPARISON_NOTE = '关键帧采样评估不证明逐帧连续定位；不可视为逐帧采样结果'
__all__ = [
    'EXPECTED_RUNS', 'FIELDS', 'EVALUATION_FIELDS', 'ROUND_REFERENCE_FIELDS',
    'ROUND_COMPARISON_NOTE', 'COMPARE_FIELDS', 'SUMMARY_FIELDS', 'EVO_METRICS',
    'METRIC_COMPARE_FIELDS', 'METRIC_SUMMARY_FIELDS', 'valid_error',
    'read_evo_statistics', 'rmse_change', 'expected_runs_for', 'configured_report_counts',
    'evaluate_rmse_change', 'successful_rmse', 'compare_rounds', 'summarize_rounds',
    'metric_reports', 'print_rmse_summary', 'export_tables', 'normalize_result',
]


EVALUATION_FIELDS = ['evaluation_status', 'evaluation_message', 'evaluation_color',
                     'evaluation_reason', 'rmse_limit_m', 'rmse_tolerance_pct',
                     'off_fluctuation', 'off_fluctuation_pct']
ROUND_REFERENCE_FIELDS = ['off_baseline_mean', 'off_baseline_min', 'off_baseline_max', 'off_baseline_median',
                          'off_success_count', 'on_success_count', 'expected_runs',
                          'record_warning', 'warning', 'comparison_note']
ROUND_COMPARISON_NOTE = '按轮次编号展示独立重复运行的描述性差值，非严格配对统计比较'
COMPARE_FIELDS = ['scene', 'algorithm'] + REPORT_METADATA_FIELDS + ['round', 'off_status', 'off_rmse_m',
                  'on_status', 'on_rmse_m', 'comparison', 'delta_rmse_m',
                  'change_percent', 'off_reason', 'on_reason', 'off_log', 'on_log'] + EVALUATION_FIELDS + ROUND_REFERENCE_FIELDS
SUMMARY_FIELDS = ['scene', 'algorithm'] + REPORT_METADATA_FIELDS + ['comparison', 'change_summary', 'aggregation'] + EVALUATION_FIELDS + [
                  'round_count', 'expected_runs', 'off_success_count',
                  'on_success_count', 'paired_success_count',
                  'off_rmse_median_m', 'on_rmse_median_m', 'off_rmse_mean_m', 'on_rmse_mean_m',
                  'off_rmse_min_m', 'off_rmse_max_m', 'off_rmse_std_m',
                  'on_rmse_min_m', 'on_rmse_max_m', 'on_rmse_std_m',
                  'delta_rmse_m', 'change_percent', 'delta_rmse_min_m', 'delta_rmse_max_m',
                  'change_percent_count',
                  'change_percent_min', 'change_percent_max',
                  'decreased_rounds', 'increased_rounds', 'unchanged_rounds', 'warning', 'comparison_note']
EVO_METRICS = [('rmse', 'RMSE', 'm'), ('mean', '平均误差', 'm'),
               ('median', '中位误差', 'm'), ('std', '误差标准差', 'm'),
               ('min', '最小误差', 'm'), ('max', '最大误差', 'm'),
               ('sse', '误差平方和', 'm²')]
METRIC_COMPARE_FIELDS = ['scene', 'algorithm'] + REPORT_METADATA_FIELDS + ['round', 'metric_name', 'comparison',
                         'unit', 'metric', 'off_status', 'off_value', 'on_status',
                         'on_value', 'delta', 'change_percent', 'off_reason',
                         'on_reason', 'off_log', 'on_log'] + EVALUATION_FIELDS + ROUND_REFERENCE_FIELDS
METRIC_SUMMARY_FIELDS = ['scene', 'algorithm'] + REPORT_METADATA_FIELDS + ['metric_name', 'comparison', 'change_summary'] + EVALUATION_FIELDS + [
                         'unit', 'metric', 'aggregation', 'off_value', 'on_value', 'delta',
                         'off_median', 'on_median', 'off_mean', 'on_mean',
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


def _run_mean(samples):
    """Average saved decimal values exactly; convert to floats only for reports."""
    return sum((Fraction(str(value)) for value in samples), Fraction()) / len(samples)


def _run_median(samples):
    """Sort saved decimal values, averaging the middle pair exactly for even N."""
    ordered = sorted(Fraction(str(value)) for value in samples)
    middle = len(ordered) // 2
    return ordered[middle] if len(ordered) % 2 else (ordered[middle-1] + ordered[middle]) / 2


def read_evo_statistics(path):
    with zipfile.ZipFile(path) as archive:
        stats = json.loads(archive.read('stats.json'))
    return {metric: value for metric, _, _ in EVO_METRICS
            for value in [valid_error(stats.get(metric))] if value is not None}


def rmse_change(delta):
    return 'RMSE下降' if delta < 0 else 'RMSE上升' if delta > 0 else 'RMSE不变'


def normalize_result(row):
    """Copy saved metadata, preserving unknown historical alignment and sampling."""
    row = dict(row)
    # Only completed legacy evaluations establish the old protocol. A run that
    # never reached evaluation has no protocol to conflict with successful runs.
    row.setdefault('evaluation_protocol', 'nearest_timestamp_v1' if row.get('status') == '成功' else '')
    if not row.get('sensor_mode'):
        row['sensor_mode'] = {'rgbd': 'rgbd', 'kitti': 'stereo'}.get(row.get('input_mode'), LEGACY_UNKNOWN)
    for field in ('evo_alignment', 'trajectory_kind'):
        if not row.get(field):
            row[field] = LEGACY_UNKNOWN
    row.setdefault('sampling_note', KEYFRAME_COMPARISON_NOTE if row['trajectory_kind'] == 'keyframe' else '')
    return row


def report_group(row):
    row = normalize_result(row)
    return row['scene'], row['algorithm'], row['sensor_mode']


def common_report_metadata(rows):
    rows = [normalize_result(row) for row in rows]
    metadata = {}
    for field in REPORT_METADATA_FIELDS:
        values = {row[field] for row in rows}
        metadata[field] = next(iter(values)) if len(values) == 1 else 'mixed'
    return metadata


def comparison_note(rows, prefix=ROUND_COMPARISON_NOTE):
    if any(row.get('trajectory_kind') == 'keyframe' or
           KEYFRAME_COMPARISON_NOTE in row.get('comparison_note', '') for row in rows):
        return prefix+'；'+KEYFRAME_COMPARISON_NOTE
    return prefix


def expected_runs_for(scene, algorithm, expected_runs, sensor_mode=LEGACY_UNKNOWN):
    count = expected_runs.get((scene, algorithm, sensor_mode),
                              expected_runs.get((scene, algorithm), EXPECTED_RUNS)) \
        if isinstance(expected_runs, dict) else expected_runs
    if isinstance(count, bool) or not isinstance(count, int) or count < 1:
        raise ValueError('统计期望运行次数 N 必须为正整数')
    return count


def configured_report_counts(cfg, config):
    """Read existing planned counts without loading data, changing it or running tasks."""
    from batch_modes import report_counts
    return report_counts(cfg, config)


def evaluate_rmse_change(off_median, on_median, off_count, on_count,
                         expected_runs=EXPECTED_RUNS, data_issue=''):
    """Judge complete groups against the configured relative clean-median limit."""
    expected_runs_for('', '', expected_runs)
    problems = [data_issue] if data_issue else []
    for mode, count in (('OFF', off_count), ('ON', on_count)):
        if count != expected_runs:
            problems.append(f'{mode} 有效次数 {count}/{expected_runs}，未构成完整 N 次实验')
    before, after = valid_error(off_median), valid_error(on_median)
    tolerance_pct = RMSE_TOLERANCE_RATIO * 100
    exact_before = (off_median if isinstance(off_median, Fraction) else Fraction(str(before))) \
        if before is not None else None
    exact_after = (on_median if isinstance(on_median, Fraction) else Fraction(str(after))) \
        if after is not None else None
    exact_limit = exact_before * (1 + Fraction(str(RMSE_TOLERANCE_RATIO))) \
        if exact_before is not None else None
    try:
        limit = float(exact_limit) if exact_limit is not None else ''
    except OverflowError:
        limit = float('inf')
    if before is None or after is None:
        problems.append('缺少可比的有效 OFF/ON RMSE 中位数')
    if problems:
        status, message, color = 'INSUFFICIENT_DATA', '数据不足或来源异常，无法正式评价', 'gray'
        reason = '；'.join(dict.fromkeys(problems))
    elif exact_after <= exact_before:
        status, color = 'IMPROVED_OR_EQUAL', 'green'
        message = 'RMSE下降' if exact_after < exact_before else 'RMSE持平'
        reason = '同组 ON 的 RMSE 中位数不高于 Clean（OFF）RMSE 中位数'
    elif exact_after <= exact_limit:
        status, message, color = 'WITHIN_BASELINE_TOLERANCE', f'RMSE增幅不超过{tolerance_pct:g}%', 'green'
        reason = (f'同组 ON 的 RMSE 中位数不超过 Clean（OFF）RMSE 中位数的{100+tolerance_pct:g}%，'
                  f'包含{tolerance_pct:g}%边界')
    else:
        status, message, color = 'EXCEEDS_BASELINE_TOLERANCE', f'RMSE增幅超过{tolerance_pct:g}%', 'red'
        reason = f'同组 ON 的 RMSE 中位数超过 Clean（OFF）RMSE 中位数的{100+tolerance_pct:g}%'
    return dict(evaluation_status=status, evaluation_message=message,
                evaluation_color=color, evaluation_reason=reason,
                rmse_limit_m=limit, rmse_tolerance_pct=tolerance_pct)


def successful_rmse(row, prefix):
    if row.get(prefix+'_status') != '成功':
        return None
    return valid_error(row.get(prefix+'_rmse_m'))


def compare_rounds(items, expected_runs=EXPECTED_RUNS, *, baseline_evaluation=True):
    """Join run numbers descriptively; the scheduler does not ensure strict pairing."""
    pairs = {}
    metadata, issues, incompatible, source_counts = {}, {}, set(), {}
    grouped_sources = {}
    for row in map(normalize_result, items):
        group = report_group(row)
        grouped_sources.setdefault(group, []).append(row)
        key = group+(int(row['round']),)
        mode = int(row['defense'])
        source_counts[group+(mode,)] = source_counts.get(group+(mode,), 0)+1
        modes = pairs.setdefault(key, {})
        if mode in modes:
            issues.setdefault(group, []).append(f'重复运行编号：round={key[3]} defense_{mode}；请检查记录来源')
        if mode not in (0, 1):
            issues.setdefault(group, []).append(f'出现无法比较的 defense_{mode} 记录')
        modes[mode] = row
        for field in ('fingerprint', 'gt', 'gt_digest', 'input_mode', 'trajectory_format',
                      'evo_alignment', 'trajectory_kind', 'evaluation_protocol'):
            if row.get(field) not in (None, ''):
                metadata.setdefault(group, {}).setdefault(field, set()).add(str(row[field]))
    for (scene, algorithm, sensor_mode, mode), count in source_counts.items():
        expected = expected_runs_for(scene, algorithm, expected_runs, sensor_mode)
        if count > expected:
            issues.setdefault((scene, algorithm, sensor_mode), []).append(
                f'defense_{mode} 来源记录数 {count} 超过计划 N={expected}；请检查记录来源及重复记录')
    for group, fields in metadata.items():
        conflicts = [name for name, values in fields.items() if len(values) > 1]
        if conflicts:
            issues.setdefault(group, []).append('实验配置不一致：'+', '.join(conflicts)+'；禁止正式比较')
            incompatible.add(group)
    output = []
    for (scene, algorithm, sensor_mode, run), modes in sorted(pairs.items()):
        group = scene, algorithm, sensor_mode
        row = dict(scene=scene, algorithm=algorithm, round=run,
                   comparison='待完成/缺少配对', delta_rmse_m='', change_percent='',
                   comparison_note=comparison_note(grouped_sources[group]),
                   record_warning='；'.join(dict.fromkeys(issues.get(group, []))),
                   source_compatible=group not in incompatible,
                   **common_report_metadata(grouped_sources[group]))
        for mode, prefix in ((0, 'off'), (1, 'on')):
            source = modes.get(mode, {})
            row[prefix+'_status'] = source.get('status', '未运行')
            row[prefix+'_rmse_m'] = source.get('rmse_m', '')
            row[prefix+'_reason'] = source.get('reason', '')
            row[prefix+'_log'] = source.get('log', '')
        off, on = row['off_status'], row['on_status']
        failures = {'定位丢失', '初始化失败'}
        if off in failures and on == '成功':
            row['comparison'] = '防御后初始化成功' if off == '初始化失败' else '恢复定位'
        elif off == '成功' and on in failures:
            row['comparison'] = '防御后' + on
        elif off in failures and on in failures:
            row['comparison'] = '均' + off if off == on else '均定位失败'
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
    summaries = {report_group(s): s for s in
                 summarize_rounds(output, expected_runs, baseline_evaluation=baseline_evaluation)}
    for row in output:
        summary = summaries[report_group(row)]
        row.update(off_success_count=summary['off_success_count'], on_success_count=summary['on_success_count'],
                   expected_runs=summary['expected_runs'], warning=summary['warning'])
        row.update({field: summary[field] for field in ('off_fluctuation', 'off_fluctuation_pct')})
        for statistic in ('mean', 'min', 'max', 'median'):
            row['off_baseline_'+statistic] = summary['off_rmse_'+statistic+'_m'] if baseline_evaluation else ''
        if baseline_evaluation:
            # Round-number differences describe independent runs. Their evaluation
            # columns refer to the group's formal median decision, never a second policy.
            row.update({field: summary[field] for field in EVALUATION_FIELDS})
            row['comparison_note'] = comparison_note(grouped_sources[report_group(row)],
                '评价字段引用同组OFF/ON中位数判定；'+ROUND_COMPARISON_NOTE)
        else:
            row.update({field: '' for field in EVALUATION_FIELDS})
    return output


def summarize_rounds(paired, expected_runs=EXPECTED_RUNS, *, baseline_evaluation=True):
    """Compare run RMSE medians; other EVO metrics retain their across-run means."""
    groups = {}
    for row in map(normalize_result, paired):
        groups.setdefault(report_group(row), []).append(row)
    output = []
    for (scene, algorithm, sensor_mode), rounds in sorted(groups.items()):
        count_expected = expected_runs_for(scene, algorithm, expected_runs, sensor_mode)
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
                   delta_rmse_m='', change_percent='', **common_report_metadata(rounds))
        aggregation = 'median' if baseline_evaluation else 'mean'
        label = 'Median' if baseline_evaluation else 'Mean'
        description = '中位数' if baseline_evaluation else '均值'
        row['aggregation'] = aggregation
        exact_values = {}
        for prefix in ('off', 'on'):
            samples = values[prefix]
            for statistic, function in (('mean', _run_mean), ('median', _run_median)):
                exact = function(samples) if samples else ''
                row[f'{prefix}_rmse_{statistic}_m'] = float(exact) if samples else ''
                if statistic == aggregation:
                    exact_values[prefix] = exact
            for statistic, function in (('min', min), ('max', max), ('std', np.std)):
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
        row['comparison_note'] = comparison_note(rounds,
            f'最终比较独立OFF/ON运行数值的{description}；'+ROUND_COMPARISON_NOTE)
        for field, comparison in (('decreased_rounds', 'RMSE下降'),
                                  ('increased_rounds', 'RMSE上升'),
                                  ('unchanged_rounds', 'RMSE不变')):
            row[field] = ', '.join(str(item['round']) for item in rounds
                                   if item['comparison'] == comparison)
        before, after = (row[f'{prefix}_rmse_{aggregation}_m'] for prefix in ('off', 'on'))
        compatible = all(r.get('source_compatible', True) for r in rounds)
        if before != '' and after != '' and compatible:
            exact_delta = exact_values['on'] - exact_values['off']
            delta = float(exact_delta)
            row['delta_rmse_m'] = delta
            row['change_percent'] = float(exact_delta / exact_values['off'] * 100) if exact_values['off'] else ''
            row['comparison'] = rmse_change(delta)
            row['change_summary'] = (f'OFF RMSE {label}={before:.6f} m；ON RMSE {label}={after:.6f} m；'
                                     f'{description}之差：{row["comparison"]} {abs(delta):.6f} m')
            if row['change_percent'] != '':
                row['change_summary'] += f'；变化率 {row["change_percent"]:+.6f}%'
            else:
                row['change_summary'] += f'；OFF RMSE {label} 为零，无法计算变化百分比'
        else:
            row['comparison'] = '无有效OFF/ON结果' if compatible else '实验配置不一致，无法比较'
            row['change_summary'] = f'无法比较 OFF/ON RMSE {description}'
        row['change_summary'] += (f'；有效次数 OFF {len(values["off"])}/{count_expected}、'
                                  f'ON {len(values["on"])}/{count_expected}')
        row.update({field: '' for field in EVALUATION_FIELDS})
        if baseline_evaluation:
            if values['off']:
                row['off_fluctuation'] = row['off_rmse_max_m']-row['off_rmse_min_m']
                row['off_fluctuation_pct'] = row['off_fluctuation']/before*100 if before > 0 else ''
            row.update(evaluate_rmse_change(exact_values['off'], exact_values['on'],
                       len(values['off']), len(values['on']), count_expected, row['warning']))
        output.append(row)
    return output


def metric_reports(items, expected_runs=EXPECTED_RUNS):
    """Use run RMSE medians for evaluation and means for other EVO statistics."""
    items = list(items)
    comparisons, summaries = [], []
    round_names = {'off_rmse_m': 'off_value', 'on_rmse_m': 'on_value', 'delta_rmse_m': 'delta'}
    summary_names = {f'{mode}_rmse_{stat}_m': f'{mode}_{stat}'
                     for mode in ('off', 'on') for stat in ('mean', 'median', 'min', 'max', 'std')}
    summary_names.update(delta_rmse_m='delta', delta_rmse_min_m='delta_min', delta_rmse_max_m='delta_max')

    def convert(source, names, metric, label, unit):
        row = {names.get(key, key): value for key, value in source.items()}
        row.update(metric=metric, metric_name=label, unit=unit)
        row['comparison'] = row['comparison'].replace('RMSE', label)
        if 'change_summary' in row:
            row['change_summary'] = row['change_summary'].replace('RMSE', label).replace(' m', f' {unit}')
            for prefix in ('off', 'on'):
                row[prefix+'_value'] = row[prefix+'_'+row['aggregation']]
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
    comparisons.sort(key=lambda r: report_group(r)+(int(r['round']), order[r['metric']]))
    summaries.sort(key=lambda r: report_group(r)+(order[r['metric']],))
    return comparisons, summaries


def print_rmse_summary(rows, emit=print, expected_runs=EXPECTED_RUNS):
    """Use the same summaries for terminal/batch.log output and report tables."""
    for row in summarize_rounds(compare_rounds(rows, expected_runs), expected_runs):
        prefix = f'{row["scene"]}/{row["algorithm"]}'
        if row['sensor_mode'] != LEGACY_UNKNOWN:
            prefix += '/'+row['sensor_mode']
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
        if row['rmse_limit_m'] != '':
            emit(f'RMSE Limit {prefix}: ON Median <= {row["rmse_limit_m"]:.6f} m'
                 f'（OFF Median × {100+row["rmse_tolerance_pct"]:g}%）')
        emit(f'Evaluation {prefix}: {row["evaluation_status"]} | '
             f'{row["evaluation_message"]} [{row["evaluation_color"].upper()}]；{row["evaluation_reason"]}')
        if row['warning']:
            emit(f'警告 {prefix}: {row["warning"]}')


def export_tables(output, expected_runs=EXPECTED_RUNS):
    rows = []
    runs = output / 'runs'
    paths = list(runs.glob('*/*/*/*/result.json')) + list(runs.glob('*/*/*/*/*/result.json'))
    for path in sorted(paths):
        row = normalize_result(json.loads(path.read_text()))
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
            evaluation_field = field in ('evaluation_status', 'evaluation_message', 'evaluation_color')
            summary_field = 'round' not in row and field in (
                'comparison', 'change_summary', 'delta', 'delta_rmse_m', 'change_percent')
            if row.get('evaluation_color') and (evaluation_field or summary_field):
                style_cell(cell, row['evaluation_color'])
            elif field in ('warning', 'record_warning') and value:
                style_cell(cell, 'warning')

    comparison_sheets = []
    for scene, items in groups.items():
        items.sort(key=lambda r: (r['algorithm'], r['sensor_mode'], int(r['round']), int(r['defense'])))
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


