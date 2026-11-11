"""Repeated-run RMSE statistics and CSV/XLSX report-only regressions."""
import contextlib
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

from openpyxl import load_workbook
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'lib'))
import batch_experiments as batch


def result(run, defense, rmse, status='成功', scene='dataset_A', algorithm='ORBSLAM2'):
    return dict(scene=scene, algorithm=algorithm, round=run, defense=defense,
                status=status, rmse_m=rmse, log=f'{scene}/{algorithm}/{run}/{defense}.log')


def summarize(items):
    return batch.summarize_rounds(batch.compare_rounds(items))


def experiment(off, on, scene='dataset_A', algorithm='ORBSLAM2'):
    return [result(run, mode, value, scene=scene, algorithm=algorithm)
            for mode, values in ((0, off), (1, on))
            for run, value in enumerate(values, start=1)]


class BaselineFluctuationTest(unittest.TestCase):
    def test_off_range_and_median_classification_boundaries(self):
        off = [1, 2, 3, 4, 5]
        cases = [([0, 1, 2, 3, 4], 'IMPROVED_OR_EQUAL', 'RMSE下降', 'green'),
                 (off, 'IMPROVED_OR_EQUAL', 'RMSE持平', 'green'),
                 ([4, 5, 6, 7, 8], 'WITHIN_BASELINE_FLUCTUATION', '在OFF自身波动幅度内', 'green'),
                 ([5, 6, 7, 8, 9], 'WITHIN_BASELINE_FLUCTUATION', '在OFF自身波动幅度内', 'green'),
                 ([5.5, 6.5, 7.5, 8.5, 9.5], 'EXCEEDS_BASELINE_FLUCTUATION', '超过OFF自身波动幅度', 'red')]
        for on, status, message, color in cases:
            with self.subTest(status=status, on=on):
                summary, = summarize(experiment(off, on))
                self.assertEqual(summary['off_rmse_min_m'], 1)
                self.assertEqual(summary['off_rmse_max_m'], 5)
                self.assertEqual(summary['off_rmse_median_m'], 3)
                self.assertEqual(summary['off_fluctuation'], 4)
                self.assertAlmostEqual(summary['off_fluctuation_pct'], 400/3)
                self.assertEqual(summary['evaluation_status'], status)
                self.assertEqual(summary['evaluation_message'], message)
                self.assertEqual(summary['evaluation_color'], color)

    def test_increase_is_compared_to_range_not_membership_in_off_interval(self):
        summary, = summarize(experiment([1, 2, 3, 4, 5], [4, 5, 6, 7, 8]))
        self.assertGreater(summary['on_rmse_median_m'], summary['off_rmse_max_m'])
        self.assertEqual(summary['delta_rmse_m'], 3)
        self.assertEqual(summary['off_fluctuation'], 4)
        self.assertEqual(summary['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')

    def test_zero_range_and_zero_denominator(self):
        for before in (0, 1):
            for after in (before, before+.1):
                with self.subTest(before=before, after=after):
                    summary, = summarize(experiment([before]*5, [after]*5))
                    self.assertEqual(summary['off_fluctuation'], 0)
                    expected = 'IMPROVED_OR_EQUAL' if after == before else 'EXCEEDS_BASELINE_FLUCTUATION'
                    self.assertEqual(summary['evaluation_status'], expected)
                    if before == 0:
                        self.assertEqual(summary['off_fluctuation_pct'], '')
                        self.assertEqual(summary['change_percent'], '')

    def test_unrounded_boundary_and_tiny_positive_increase(self):
        for delta, reference, status in ((.4, .4, 'WITHIN_BASELINE_FLUCTUATION'),
                                          (.4000000000000001, .4, 'EXCEEDS_BASELINE_FLUCTUATION'),
                                          (1e-14, 0, 'EXCEEDS_BASELINE_FLUCTUATION')):
            with self.subTest(delta=delta, reference=reference):
                evaluation = batch.evaluate_rmse_change(delta, reference, 5, 5)
                self.assertEqual(evaluation['evaluation_status'], status)

    def test_partial_missing_and_excess_runs_are_never_green(self):
        for off_count, on_count in ((4, 5), (5, 4), (1, 5), (0, 5), (5, 6), (6, 5)):
            with self.subTest(off_count=off_count, on_count=on_count):
                summary, = summarize(experiment([2]*off_count, [1]*on_count))
                self.assertEqual(summary['off_success_count'], off_count)
                self.assertEqual(summary['on_success_count'], on_count)
                self.assertEqual(summary['evaluation_status'], 'INSUFFICIENT_DATA')
                self.assertEqual(summary['evaluation_color'], 'gray')
                self.assertTrue(summary['warning'])

    def test_configurable_n_and_minimum_reference_sample_count(self):
        for count in (3, 6):
            with self.subTest(count=count):
                items = experiment(list(range(1, count+1)), list(range(2, count+2)))
                rows = batch.compare_rounds(items, expected_runs=count)
                summary, = batch.summarize_rounds(rows, expected_runs=count)
                self.assertEqual(summary['expected_runs'], count)
                self.assertEqual(summary['off_fluctuation'], count-1)
                self.assertEqual(summary['warning'], '')
                self.assertEqual(summary['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
        self.assertEqual(batch.evaluate_rmse_change(-1, 0, 1, 1, 1)['evaluation_status'], 'INSUFFICIENT_DATA')

    def test_failed_and_invalid_runs_are_visible_and_not_zero_filled(self):
        items = experiment([1, float('nan'), float('inf'), 0, 0], [.5]*5)
        items[3]['status'] = '定位丢失'
        items[4]['status'] = '评估异常'
        rows = batch.compare_rounds(items)
        summary, = batch.summarize_rounds(rows)
        self.assertEqual(len(rows), 5)
        self.assertEqual(summary['off_success_count'], 1)
        self.assertEqual(summary['off_rmse_median_m'], 1)
        self.assertEqual(summary['evaluation_status'], 'INSUFFICIENT_DATA')
        self.assertEqual(rows[3]['off_status'], '定位丢失')
        self.assertEqual(rows[4]['off_status'], '评估异常')
        self.assertTrue(all(row['evaluation_status'] == 'INSUFFICIENT_DATA' for row in rows))

    def test_sequence_algorithm_and_attack_groups_have_independent_off_ranges(self):
        items = experiment([1, 2, 3, 4, 5], [4, 5, 6, 7, 8])
        items += experiment([1]*5, [2]*5, scene='dataset_B')
        items += experiment([1]*5, [.5]*5, algorithm='ORBSLAM3')
        items += experiment([2]*5, [3]*5, scene='dataset_A_attack')
        rows = summarize(items)
        summaries = {(r['scene'], r['algorithm']): r for r in rows}
        self.assertEqual(summaries['dataset_A', 'ORBSLAM2']['off_fluctuation'], 4)
        self.assertEqual(summaries['dataset_A', 'ORBSLAM2']['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
        self.assertEqual(summaries['dataset_B', 'ORBSLAM2']['evaluation_status'], 'EXCEEDS_BASELINE_FLUCTUATION')
        self.assertEqual(summaries['dataset_A_attack', 'ORBSLAM2']['evaluation_status'], 'EXCEEDS_BASELINE_FLUCTUATION')
        self.assertEqual(summaries['dataset_A', 'ORBSLAM3']['evaluation_status'], 'IMPROVED_OR_EQUAL')

    def test_configuration_conflicts_and_duplicate_records_cannot_pass(self):
        items = experiment([1, 2, 3, 4, 5], [.5]*5)
        for row in items:
            row['fingerprint'] = 'condition_A' if row['defense'] == 0 else 'condition_B'
        summary, = summarize(items)
        self.assertEqual(summary['evaluation_status'], 'INSUFFICIENT_DATA')
        self.assertEqual(summary['delta_rmse_m'], '')
        self.assertIn('fingerprint', summary['warning'])
        items = experiment([1, 2, 3, 4, 5], [.5]*5)
        items.append(dict(items[0]))
        original = json.dumps(items)
        summary, = summarize(items)
        self.assertEqual(summary['evaluation_status'], 'INSUFFICIENT_DATA')
        self.assertIn('重复运行编号', summary['warning'])
        self.assertEqual(json.dumps(items), original)

    def test_on_extremes_never_expand_the_off_reference(self):
        summary, = summarize(experiment([1, 2, 3, 4, 5], [1e6]*5))
        self.assertEqual(summary['off_fluctuation'], 4)
        self.assertEqual(summary['evaluation_status'], 'EXCEEDS_BASELINE_FLUCTUATION')

    def test_extra_failed_source_record_is_not_silently_mixed_into_a_complete_group(self):
        items = experiment([1, 2, 3, 4, 5], [.5]*5)
        items.append(result(6, 0, '', '评估异常'))
        summary, = summarize(items)
        self.assertEqual(summary['off_success_count'], 5)
        self.assertEqual(summary['on_success_count'], 5)
        self.assertEqual(summary['evaluation_status'], 'INSUFFICIENT_DATA')
        self.assertIn('来源记录数 6', summary['warning'])

    def test_effective_off_outlier_is_kept_and_range_is_traceable(self):
        items = experiment([1, 2, 3, 4, 1000], [11, 12, 13, 14, 15])
        original = json.dumps(items)
        summary, = summarize(items)
        self.assertEqual(summary['off_rmse_max_m'], 1000)
        self.assertEqual(summary['off_rmse_min_m'], 1)
        self.assertEqual(summary['off_fluctuation'], 999)
        self.assertEqual(summary['off_rmse_median_m'], 3)
        self.assertEqual(summary['delta_rmse_m'], 10)
        self.assertEqual(summary['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
        self.assertEqual(json.dumps(items), original)

    def test_only_rmse_uses_the_new_evaluation_and_rounds_are_descriptive(self):
        items = experiment([1, 2, 3, 4, 5], [4, 5, 6, 7, 8])
        for row in items:
            row['evo_stats'] = dict(rmse=row['rmse_m'], mean=1000*row['round'], median=2000*row['round'])
        paired, summaries = batch.metric_reports(items)
        rmse = next(row for row in summaries if row['metric'] == 'rmse')
        self.assertEqual(rmse['off_fluctuation'], 4)
        self.assertEqual(rmse['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
        for row in summaries+paired:
            if row['metric'] != 'rmse':
                self.assertEqual(row['evaluation_status'], '')
                self.assertEqual(row['off_fluctuation'], '')
        for row in paired:
            self.assertIn('非严格配对', row['comparison_note'])


class RepeatedRunStatisticsTest(unittest.TestCase):
    def test_five_rmse_values_use_each_modes_sorted_middle_value(self):
        off, on = (10, 2, 1000, 4, 6), (20, 5, 3000, 7, 9)
        items = [result(run, mode, value)
                 for run, pair in enumerate(zip(off, on), start=1)
                 for mode, value in enumerate(pair)]
        original = json.dumps(items)
        summary, = summarize(items)
        self.assertEqual(summary['expected_runs'], 5)
        self.assertEqual(summary['off_success_count'], 5)
        self.assertEqual(summary['on_success_count'], 5)
        self.assertEqual(summary['off_rmse_median_m'], 6)
        self.assertEqual(summary['on_rmse_median_m'], 9)
        self.assertEqual(summary['delta_rmse_m'], 3)
        self.assertEqual(summary['change_percent'], 50)
        self.assertEqual(summary['off_rmse_max_m'], 1000)
        self.assertEqual(summary['on_rmse_max_m'], 3000)
        self.assertEqual(summary['comparison'], 'RMSE上升')
        self.assertEqual(summary['warning'], '')
        self.assertEqual(json.dumps(items), original)
        self.assertFalse(any('mean' in field for field in batch.SUMMARY_FIELDS))

    def test_difference_and_percentage_are_computed_after_each_mode_median(self):
        pairs = ((1, 4), (2, 1), (100, 99), (3, 2), (200, 199))
        items = [result(run, mode, value)
                 for run, pair in enumerate(pairs, start=1)
                 for mode, value in enumerate(pair)]
        summary, = summarize(items)
        self.assertEqual(summary['off_rmse_median_m'], 3)
        self.assertEqual(summary['on_rmse_median_m'], 4)
        self.assertEqual(summary['delta_rmse_m'], 1)
        self.assertAlmostEqual(summary['change_percent'], 100/3)
        self.assertEqual(summary['decreased_rounds'], '2, 3, 4, 5')
        self.assertEqual(summary['comparison'], 'RMSE上升')
        self.assertEqual(summary['warning'], '')

    def test_independent_modes_do_not_require_matching_successful_round_numbers(self):
        items = [result(i+1, 0, value) for i, value in enumerate((2, 4, 8, 16, 32))]
        items += [result(i+6, 1, value) for i, value in enumerate((1, 3, 7, 9, 11))]
        summary, = summarize(items)
        self.assertEqual(summary['paired_success_count'], 0)
        self.assertEqual(summary['off_rmse_median_m'], 8)
        self.assertEqual(summary['on_rmse_median_m'], 7)
        self.assertEqual(summary['delta_rmse_m'], -1)
        self.assertEqual(summary['change_percent'], -12.5)
        self.assertEqual(summary['warning'], '')

    def test_more_than_five_valid_runs_are_all_used_and_explicitly_reported(self):
        items = [result(run, mode, value)
                 for run, pair in enumerate(((1, 2), (2, 3), (3, 4), (4, 5), (5, 6), (1e6, 2e6)), start=1)
                 for mode, value in enumerate(pair)]
        summary, = summarize(items)
        self.assertEqual(summary['off_success_count'], 6)
        self.assertEqual(summary['off_rmse_median_m'], 3.5)
        self.assertEqual(summary['on_rmse_median_m'], 4.5)
        self.assertEqual(summary['off_rmse_max_m'], 1e6)
        self.assertIn('6/5', summary['warning'])
        self.assertIn('超过五次', summary['warning'])
        self.assertIn('全部有效值', summary['warning'])

    def test_mode_medians_and_their_difference_with_per_round_ranges(self):
        items = [result(run, mode, value)
                 for run, values in enumerate(((1, .5), (2, 2.5), (4, 2)), start=1)
                 for mode, value in enumerate(values)]
        summary, = summarize(items)
        self.assertEqual(summary['round_count'], 3)
        self.assertEqual(summary['off_success_count'], 3)
        self.assertEqual(summary['on_success_count'], 3)
        self.assertEqual(summary['paired_success_count'], 3)
        self.assertEqual(summary['change_percent_count'], 3)
        self.assertEqual(summary['comparison'], 'RMSE不变')
        self.assertIn('OFF RMSE Median=2.000000 m', summary['change_summary'])
        self.assertIn('ON RMSE Median=2.000000 m', summary['change_summary'])
        self.assertIn('变化率 +0.000000%', summary['change_summary'])
        self.assertIn('OFF 3/5、ON 3/5', summary['change_summary'])
        self.assertIn('不足五次', summary['warning'])
        self.assertEqual(summary['decreased_rounds'], '1, 3')
        self.assertEqual(summary['increased_rounds'], '2')
        self.assertEqual(summary['unchanged_rounds'], '')
        expected = dict(off_rmse_median_m=2, off_rmse_min_m=1, off_rmse_max_m=4,
                        off_rmse_std_m=14**.5/3,
                        on_rmse_median_m=2, on_rmse_min_m=.5, on_rmse_max_m=2.5,
                        delta_rmse_m=0, delta_rmse_min_m=-2, delta_rmse_max_m=.5,
                        change_percent=0, change_percent_min=-50, change_percent_max=25)
        for field, value in expected.items():
            with self.subTest(field=field):
                self.assertAlmostEqual(summary[field], value)

    def test_each_mode_uses_all_its_valid_runs_and_reports_incompleteness(self):
        items = [result(1, 0, 1), result(1, 1, .5),
                 result(2, 0, '定位丢失', '定位丢失'), result(2, 1, .1),
                 result(3, 0, 8), result(3, 1, 99, '评估异常'),
                 result(4, 0, 2),
                 result(5, 0, 100, '中断'), result(5, 1, .3),
                 result(6, 0, '定位丢失', '定位丢失'),
                 result(6, 1, '定位丢失', '定位丢失'),
                 result(7, 0, 4), result(7, 1, 999, '运行中')]
        summary, = summarize(items)
        self.assertEqual(summary['round_count'], 7)
        self.assertEqual(summary['off_success_count'], 4)
        self.assertEqual(summary['on_success_count'], 3)
        self.assertEqual(summary['off_rmse_median_m'], 3)
        self.assertAlmostEqual(summary['on_rmse_median_m'], .3)
        self.assertEqual(summary['paired_success_count'], 1)
        self.assertAlmostEqual(summary['delta_rmse_m'], -2.7)
        self.assertEqual(summary['delta_rmse_min_m'], -.5)
        self.assertEqual(summary['delta_rmse_max_m'], -.5)
        self.assertEqual(summary['change_percent_count'], 1)
        self.assertEqual(summary['change_percent'], -90)
        self.assertIn('OFF 有效运行 4/5', summary['warning'])
        self.assertIn('ON 有效运行 3/5', summary['warning'])

    def test_single_mode_preserves_its_statistics_without_inventing_pairs(self):
        for mode, prefix, missing in ((0, 'off', 'on'), (1, 'on', 'off')):
            with self.subTest(mode=mode):
                summary, = summarize([result(1, mode, .25), result(2, mode, .75)])
                self.assertEqual(summary[prefix+'_success_count'], 2)
                self.assertEqual(summary[prefix+'_rmse_median_m'], .5)
                self.assertEqual(summary[prefix+'_rmse_min_m'], .25)
                self.assertEqual(summary[prefix+'_rmse_max_m'], .75)
                self.assertEqual(summary[missing+'_success_count'], 0)
                self.assertEqual(summary[missing+'_rmse_median_m'], '')
                self.assertEqual(summary['paired_success_count'], 0)
                self.assertEqual(summary['comparison'], '无有效OFF/ON结果')
                self.assertEqual(summary['delta_rmse_m'], '')
                self.assertEqual(summary['change_percent'], '')

    def test_zero_baseline_counts_for_absolute_change_only(self):
        for after in (0, .5):
            with self.subTest(after=after):
                summary, = summarize([result(1, 0, 0), result(1, 1, after)])
                self.assertEqual(summary['paired_success_count'], 1)
                self.assertEqual(summary['comparison'], 'RMSE不变' if after == 0 else 'RMSE上升')
                self.assertEqual(summary['unchanged_rounds'], '1' if after == 0 else '')
                self.assertEqual(summary['delta_rmse_m'], after)
                self.assertEqual(summary['change_percent'], '')
                for statistic in ('min', 'max'):
                    self.assertEqual(summary[f'delta_rmse_{statistic}_m'], after)
                    self.assertEqual(summary[f'change_percent_{statistic}'], '')
                self.assertEqual(summary['change_percent_count'], 0)

    def test_invalid_success_values_are_not_exported_as_statistics(self):
        for invalid in ('', None, 'invalid', float('nan'), float('inf'), -1):
            with self.subTest(invalid=invalid):
                pairs = batch.compare_rounds([result(1, 0, invalid), result(1, 1, .5)])
                self.assertEqual(pairs[0]['comparison'], 'RMSE无效，无法比较')
                summary, = batch.summarize_rounds(pairs)
                self.assertEqual(summary['off_success_count'], 0)
                self.assertEqual(summary['off_rmse_median_m'], '')
                self.assertEqual(summary['paired_success_count'], 0)
                self.assertEqual(summary['delta_rmse_m'], '')
                self.assertIn('OFF 有效运行 0/5', summary['warning'])

    def test_no_success_leaves_statistics_blank(self):
        summary, = summarize([result(1, 0, '定位丢失', '定位丢失'),
                              result(1, 1, '', '运行异常')])
        self.assertEqual(summary['round_count'], 1)
        self.assertEqual(summary['comparison'], '无有效OFF/ON结果')
        self.assertIn('无法比较', summary['change_summary'])
        for field in batch.SUMMARY_FIELDS:
            if field.endswith('_count') and field != 'round_count':
                self.assertEqual(summary[field], 0)
            elif field.endswith(('_m', '_mean', '_min', '_max', '_rounds')):
                self.assertEqual(summary[field], '')

    def test_scenes_and_algorithms_are_aggregated_separately(self):
        items = [result(1, 0, 1), result(1, 1, .5),
                 result(1, 0, 4, algorithm='ORBSLAM3'),
                 result(1, 1, 3, algorithm='ORBSLAM3'),
                 result(1, 0, 10, scene='dataset_B'),
                 result(1, 1, 12, scene='dataset_B')]
        rows = summarize(reversed(items))
        self.assertEqual([(r['scene'], r['algorithm'], r['delta_rmse_m']) for r in rows],
                         [('dataset_A', 'ORBSLAM2', -.5),
                          ('dataset_A', 'ORBSLAM3', -1),
                          ('dataset_B', 'ORBSLAM2', 2)])
        self.assertEqual(summarize([]), [])


class EvoMetricStatisticsTest(unittest.TestCase):
    def test_all_seven_metrics_have_independent_directions_and_units(self):
        off = [dict(rmse=2, mean=1, median=.8, std=.4, min=.1, max=5, sse=40),
               dict(rmse=4, mean=2, median=1.6, std=.6, min=.3, max=7, sse=80)]
        on = [dict(rmse=1, mean=.9, median=.9, std=.2, min=.2, max=3, sse=20),
              dict(rmse=3, mean=1.7, median=1.8, std=.4, min=.4, max=6, sse=70)]
        items = []
        for run in range(2):
            for mode, stats in ((0, off[run]), (1, on[run])):
                row = result(run+1, mode, stats['rmse'])
                row['evo_stats'] = stats
                items.append(row)
        paired, summaries = batch.metric_reports(items)
        self.assertEqual(len(paired), 14)
        self.assertEqual(len(summaries), 7)
        expected = {'rmse': (-1, -100/3, 'RMSE下降'),
                    'mean': (-.2, -40/3, '平均误差下降'),
                    'median': (.15, 12.5, '中位误差上升'),
                    'std': (-.2, -40, '误差标准差下降'),
                    'min': (.1, 50, '最小误差上升'),
                    'max': (-1.5, -25, '最大误差下降'),
                    'sse': (-15, -25, '误差平方和下降')}
        for row in summaries:
            with self.subTest(metric=row['metric']):
                delta, percent, comparison = expected[row['metric']]
                self.assertAlmostEqual(row['delta'], delta)
                self.assertAlmostEqual(row['change_percent'], percent)
                self.assertEqual(row['comparison'], comparison)
                self.assertEqual(row['paired_success_count'], 2)
                self.assertEqual(row['unit'], 'm²' if row['metric'] == 'sse' else 'm')
                self.assertIn(comparison, row['change_summary'])
        sse = next(row for row in summaries if row['metric'] == 'sse')
        self.assertIn('15.000000 m²', sse['change_summary'])
        self.assertEqual(sse['delta_min'], -20)
        self.assertEqual(sse['delta_max'], -10)
        self.assertEqual(sse['decreased_rounds'], '1, 2')
        median = next(row for row in paired if row['metric'] == 'median')
        self.assertEqual(median['off_value'], .8)
        self.assertEqual(median['on_value'], .9)
        self.assertAlmostEqual(median['delta'], .1)

    def test_missing_or_invalid_metrics_do_not_reuse_rmse_or_count_failed_runs(self):
        items = [result(1, 0, 1), result(1, 1, .5), result(2, 0, 2), result(2, 1, 3),
                 result(3, 0, 5), result(3, 1, '', '评估异常')]
        statistics = [dict(median=0, std=.2), dict(median=.5, std=float('nan')),
                      dict(median=2, std=.4), dict(median=1, std=.3),
                      dict(median=4, std=.8), dict(median=10, std=.9)]
        for row, stats in zip(items, statistics):
            row['evo_stats'] = stats
        _, summaries = batch.metric_reports(items)
        by_metric = {row['metric']: row for row in summaries}
        self.assertEqual(by_metric['std']['paired_success_count'], 1)
        self.assertAlmostEqual(by_metric['std']['delta'], -.1)
        self.assertEqual(by_metric['median']['paired_success_count'], 2)
        self.assertEqual(by_metric['median']['change_percent_count'], 1)
        self.assertEqual(by_metric['median']['change_percent'], -62.5)
        self.assertEqual(by_metric['mean']['paired_success_count'], 0)
        self.assertEqual(by_metric['mean']['comparison'], '无有效OFF/ON结果')
        self.assertEqual(by_metric['mean']['delta'], '')


class ReportExportTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='batch_reports_')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.output = self.root / 'out'
        self.output.mkdir()
        self.config = self.root / 'plan.yaml'
        # Report-only must work with just saved states, without GT or executables.
        self.config.write_text(yaml.safe_dump(dict(output_dir='out')))

    def save(self, row):
        path = (self.output / 'runs' / row['scene'] / row['algorithm'] /
                f'{int(row["round"]):03d}' / f'defense_{row["defense"]}' / 'result.json')
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(row, ensure_ascii=False))

    def report_only(self):
        terminal = io.StringIO()
        with patch.object(batch.sys, 'argv', ['batch', '--config', str(self.config), '--report-only']), \
                patch.object(batch, 'load_plan', side_effect=AssertionError('Unexpected preflight')), \
                patch.object(batch, 'run_process', side_effect=AssertionError('Unexpected SLAM/EVO')), \
                contextlib.redirect_stdout(terminal):
            batch.main()
        return terminal.getvalue()

    def csv_rows(self, name):
        with (self.output / 'tables' / name).open(encoding='utf-8-sig', newline='') as handle:
            return list(csv.DictReader(handle))

    def test_fluctuation_status_and_colors_match_terminal_csv_excel_and_rounds(self):
        items = experiment([1, 2, 3, 4, 5], [4, 5, 6, 7, 8])
        for row in items:
            self.save(row)
        before = {p: p.read_bytes() for p in self.output.rglob('result.json')}
        terminal = self.report_only()
        self.assertIn('OFF Fluctuation dataset_A/ORBSLAM2: 4.000000 m', terminal)
        self.assertIn('Median Delta RMSE dataset_A/ORBSLAM2: +3.000000 m', terminal)
        self.assertIn('WITHIN_BASELINE_FLUCTUATION | 在OFF自身波动幅度内 [GREEN]', terminal)
        summary = self.csv_rows('dataset_A_summary.csv')[0]
        legacy, = self.csv_rows('dataset_A_rmse_summary.csv')
        for row in (summary, legacy):
            self.assertEqual(row['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
            self.assertEqual(row['evaluation_message'], '在OFF自身波动幅度内')
            self.assertEqual(row['evaluation_color'], 'green')
            self.assertEqual(float(row['off_fluctuation']), 4)
            self.assertAlmostEqual(float(row['off_fluctuation_pct']), 400/3)
        rounds = self.csv_rows('dataset_A.csv')
        self.assertEqual(len(rounds), 5)
        self.assertTrue(all(row['evaluation_status'] == summary['evaluation_status'] for row in rounds))
        self.assertTrue(all('非严格配对' in row['comparison_note'] for row in rounds))
        book = load_workbook(self.output / 'tables/rmse_all.xlsx')
        try:
            for title in ('重复运行汇总', 'EVO逐轮指标', 'dataset_A'):
                sheet = book[title]
                fields = {cell.value: cell.column for cell in sheet[1]}
                for field in ('evaluation_status', 'evaluation_message', 'evaluation_color'):
                    self.assertEqual(sheet.cell(2, fields[field]).value, summary[field])
                    self.assertEqual(sheet.cell(2, fields[field]).fill.fgColor.rgb[-6:], 'C6EFCE')
                rate = sheet.cell(2, fields['change_percent'])
                self.assertEqual(rate.fill.fgColor.rgb[-6:], 'C6EFCE')
                self.assertIn('+', rate.number_format)
                self.assertIn('−', rate.number_format)
                self.assertIn('%', rate.number_format)
            self.assertIsNone(book['重复运行汇总'].cell(2, 1).fill.fill_type)
        finally:
            book.close()
        self.assertEqual(before, {p: p.read_bytes() for p in before})

    def test_report_only_uses_existing_plan_n_without_preflight_or_execution(self):
        self.config.write_text(yaml.safe_dump(dict(output_dir='out', datasets=[
            dict(scene='dataset_A', runs=dict(ORBSLAM2=3))])))
        for row in experiment([1, 2, 3], [2, 3, 4]):
            self.save(row)
        terminal = self.report_only()
        summary = self.csv_rows('dataset_A_summary.csv')[0]
        self.assertEqual(summary['expected_runs'], '3')
        self.assertEqual(summary['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
        self.assertEqual(summary['warning'], '')
        self.assertIn('OFF 3/3、ON 3/3', terminal)
        self.assertNotIn('警告', terminal)

    def test_failed_run_is_kept_in_all_raw_reports_and_blocks_green_evaluation(self):
        items = experiment([1, 2, 3, 4, 5], [.5]*5)
        items[2].update(status='定位丢失', rmse_m='定位丢失')
        for row in items:
            self.save(row)
        terminal = self.report_only()
        summary = self.csv_rows('dataset_A_summary.csv')[0]
        self.assertEqual(summary['off_success_count'], '4')
        self.assertEqual(summary['evaluation_status'], 'INSUFFICIENT_DATA')
        self.assertEqual(summary['evaluation_color'], 'gray')
        details = self.csv_rows('dataset_A_details.csv')
        self.assertEqual(len(details), 10)
        self.assertEqual(sum(row['status'] == '定位丢失' for row in details), 1)
        raw = self.csv_rows('dataset_A.csv')
        self.assertEqual(raw[2]['off_status'], '定位丢失')
        self.assertEqual(raw[2]['evaluation_status'], 'INSUFFICIENT_DATA')
        self.assertIn('INSUFFICIENT_DATA', terminal)
        self.assertIn('OFF 有效运行 4/5', terminal)

    def test_duplicate_source_files_are_retained_and_explicitly_flagged(self):
        items = experiment([1, 2, 3, 4, 5], [.5]*5)
        for row in items:
            self.save(row)
        duplicate = self.output/'runs/dataset_A/ORBSLAM2/006/defense_0/result.json'
        duplicate.parent.mkdir(parents=True)
        duplicate.write_text(json.dumps(items[0]))  # Source says round 1, despite a different directory.
        before = {p: p.read_bytes() for p in self.output.rglob('result.json')}
        self.report_only()
        summary = self.csv_rows('dataset_A_summary.csv')[0]
        self.assertEqual(summary['evaluation_status'], 'INSUFFICIENT_DATA')
        self.assertIn('重复运行编号', summary['warning'])
        self.assertEqual(len(self.csv_rows('dataset_A_details.csv')), 11)
        self.assertEqual(before, {p: p.read_bytes() for p in before})

    def test_five_run_evo_rmse_medians_match_csv_excel_and_terminal(self):
        pairs = ((10, 20), (2, 5), (1000, 3000), (4, 7), (6, 9))
        for run, pair in enumerate(pairs, start=1):
            for mode, value in enumerate(pair):
                row = result(run, mode, value)
                row['evo_stats'] = dict(rmse=value, mean=value+10, median=value+20,
                                        std=.1, min=0, max=value+30, sse=value**2)
                self.save(row)
        before = {p: p.read_bytes() for p in self.output.rglob('result.json')}
        terminal = self.report_only()
        self.assertIn('OFF RMSE Median=6.000000 m', terminal)
        self.assertIn('ON RMSE Median=9.000000 m', terminal)
        self.assertIn('变化率 +50.000000%', terminal)
        self.assertNotIn('警告', terminal)
        rmse = self.csv_rows('dataset_A_summary.csv')[0]
        self.assertEqual(float(rmse['off_median']), 6)
        self.assertEqual(float(rmse['on_median']), 9)
        self.assertEqual(float(rmse['delta']), 3)
        self.assertEqual(float(rmse['change_percent']), 50)
        self.assertEqual(rmse['off_success_count'], '5')
        self.assertEqual(rmse['on_success_count'], '5')
        self.assertEqual(rmse['warning'], '')
        self.assertFalse(any('mean' in field for field in rmse))
        legacy, = self.csv_rows('dataset_A_rmse_summary.csv')
        self.assertEqual(float(legacy['off_rmse_median_m']), 6)
        self.assertEqual(float(legacy['on_rmse_median_m']), 9)
        self.assertEqual(float(legacy['delta_rmse_m']), 3)
        self.assertEqual(float(legacy['change_percent']), 50)
        raw = self.csv_rows('dataset_A_details.csv')
        self.assertEqual([float(row['rmse_m']) for row in raw], [v for pair in pairs for v in pair])
        book = load_workbook(self.output / 'tables/rmse_all.xlsx')
        try:
            sheet = book['重复运行汇总']
            fields = {cell.value: cell.column for cell in sheet[1]}
            for field in ('off_median', 'on_median', 'delta', 'change_percent'):
                self.assertAlmostEqual(sheet.cell(2, fields[field]).value, float(rmse[field]))
            self.assertEqual(sheet.cell(2, fields['comparison']).fill.fgColor.rgb[-6:], 'C6EFCE')
            self.assertEqual(rmse['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
        finally:
            book.close()
        self.assertEqual(before, {p: p.read_bytes() for p in before})

    def test_excel_comparison_uses_difference_of_medians_not_median_of_differences(self):
        pairs = ((1, 4), (2, 1), (100, 99), (3, 2), (200, 199))
        for run, pair in enumerate(pairs, start=1):
            for mode, value in enumerate(pair):
                self.save(result(run, mode, value))
        self.report_only()
        row = self.csv_rows('dataset_A_summary.csv')[0]
        self.assertEqual(row['comparison'], 'RMSE上升')
        self.assertEqual(float(row['delta']), 1)
        self.assertAlmostEqual(float(row['change_percent']), 100/3)
        self.assertEqual(row['decreased_rounds'], '2, 3, 4, 5')
        book = load_workbook(self.output / 'tables/rmse_all.xlsx')
        try:
            sheet = book['重复运行汇总']
            fields = {cell.value: cell.column for cell in sheet[1]}
            for field in ('comparison', 'change_summary', 'delta', 'change_percent'):
                self.assertEqual(sheet.cell(2, fields[field]).fill.fgColor.rgb[-6:], 'C6EFCE')
            self.assertEqual(row['evaluation_status'], 'WITHIN_BASELINE_FLUCTUATION')
            self.assertIsNone(sheet.cell(2, fields['on_median']).fill.fill_type)
        finally:
            book.close()

    def test_report_only_writes_summary_csv_and_combined_excel_and_can_rebuild(self):
        items = [result(1, 0, 1), result(1, 1, .5),
                 result(2, 0, 2), result(2, 1, 2.5),
                 result(1, 0, .1, algorithm='ORBSLAM3'),
                 result(1, 0, '定位丢失', '定位丢失', scene='dataset_B')]
        for row in items:
            self.save(row)
        terminal = self.report_only()
        self.assertIn('警告 dataset_A/ORBSLAM2', terminal)
        self.assertIn('OFF 有效运行 2/5 次', terminal)
        for scene, count in (('dataset_A', 2), ('dataset_B', 1)):
            csv_summary = self.csv_rows(scene+'_summary.csv')
            self.assertEqual(len(csv_summary), count*7)
            self.assertEqual(list(csv_summary[0]), batch.METRIC_SUMMARY_FIELDS)
            legacy = self.csv_rows(scene+'_rmse_summary.csv')
            self.assertEqual(len(legacy), count)
            self.assertEqual(list(legacy[0]), batch.SUMMARY_FIELDS)
        summaries = self.csv_rows('dataset_A_summary.csv')
        self.assertEqual(float(summaries[0]['delta']), 0)
        self.assertEqual(float(summaries[0]['change_percent']), 0)
        self.assertEqual(summaries[0]['comparison'], 'RMSE不变')
        self.assertIn('中位数之差：RMSE不变', summaries[0]['change_summary'])
        self.assertIn('OFF 有效运行 2/5', summaries[0]['warning'])
        self.assertEqual(summaries[0]['decreased_rounds'], '1')
        self.assertEqual(summaries[0]['increased_rounds'], '2')
        self.assertEqual(summaries[1]['delta'], '')
        self.assertEqual(summaries[1]['comparison'], '无有效OFF/ON结果')
        self.assertEqual(len(self.csv_rows('dataset_A_metrics.csv')), 21)
        comparisons = self.csv_rows('dataset_A.csv')
        self.assertEqual(len(comparisons), 3)
        self.assertEqual(list(comparisons[0]), batch.COMPARE_FIELDS)
        self.assertEqual(float(comparisons[0]['delta_rmse_m']), -.5)
        self.assertEqual(len(self.csv_rows('dataset_A_details.csv')), 5)
        book = load_workbook(self.output / 'tables/rmse_all.xlsx')
        try:
            self.assertEqual(book.sheetnames[0], '重复运行汇总')
            sheet = book.worksheets[0]
            self.assertEqual(sheet.freeze_panes, 'E2')
            excel_rows = list(sheet.values)
            self.assertEqual(list(excel_rows[0]), batch.METRIC_SUMMARY_FIELDS)
            self.assertEqual(len(excel_rows), 22)
            combined_csv = summaries + self.csv_rows('dataset_B_summary.csv')
            for csv_row, excel_row in zip(combined_csv, excel_rows[1:]):
                for field, value in zip(batch.METRIC_SUMMARY_FIELDS, excel_row):
                    if isinstance(value, (int, float)):
                        self.assertAlmostEqual(float(csv_row[field]), value)
                    else:
                        self.assertEqual(csv_row[field], value or '')
            self.assertEqual(book['dataset_A'].max_row, 4)
            self.assertEqual(book['EVO逐轮指标'].max_row, 29)
        finally:
            book.close()
        # A newly completed pair updates the same summary row rather than appending duplicates.
        self.save(result(3, 0, 4))
        self.save(result(3, 1, 2))
        self.report_only()
        rebuilt = self.csv_rows('dataset_A_summary.csv')
        self.assertEqual(len(rebuilt), 14)
        self.assertEqual(rebuilt[0]['round_count'], '3')
        self.assertEqual(float(rebuilt[0]['delta']), 0)
        self.assertEqual(rebuilt[0]['comparison'], 'RMSE不变')
        self.assertEqual(rebuilt[0]['decreased_rounds'], '1, 3')

    def test_excel_colors_overall_direction_and_individual_changes(self):
        # Overall median difference is positive, while an individual round decreases.
        items = [result(1, 0, 1), result(1, 1, .5),
                 result(2, 0, 100), result(2, 1, 101),
                 result(1, 0, 1, scene='dataset_down'),
                 result(1, 1, .5, scene='dataset_down'),
                 result(1, 0, 1, scene='dataset_equal'),
                 result(1, 1, 1, scene='dataset_equal'),
                 result(1, 0, 1, scene='dataset_unpaired')]
        for row in items:
            if row['scene'] == 'dataset_A':
                row['evo_stats'] = dict(median=4 if row['defense'] else 4+row['round'],
                                        std=.1*row['round']+.2*row['defense'])
        for row in items:
            self.save(row)
        self.report_only()
        book = load_workbook(self.output / 'tables/rmse_all.xlsx')
        try:
            summary = book['重复运行汇总']
            fields = {cell.value: cell.column for cell in summary[1]}
            rows = {(summary.cell(i, fields['scene']).value,
                     summary.cell(i, fields['metric']).value): i
                    for i in range(2, summary.max_row+1)}

            def check_cell(scene, field, value, fill=None, font=None, metric='rmse'):
                cell = summary.cell(rows[scene, metric], fields[field])
                if isinstance(value, float):
                    self.assertAlmostEqual(cell.value, value)
                else:
                    self.assertEqual(cell.value, value)
                if fill is None:
                    self.assertIsNone(cell.fill.fill_type)
                else:
                    self.assertEqual(cell.fill.fgColor.rgb[-6:], fill)
                    self.assertEqual(cell.font.color.rgb[-6:], font)

            check_cell('dataset_A', 'comparison', 'RMSE上升', 'E7E6E6', '595959')
            check_cell('dataset_A', 'delta', .25, 'E7E6E6', '595959')
            check_cell('dataset_A', 'change_percent', 50/101, 'E7E6E6', '595959')
            check_cell('dataset_A', 'evaluation_status', 'INSUFFICIENT_DATA', 'E7E6E6', '595959')
            check_cell('dataset_A', 'delta_min', -.5)
            check_cell('dataset_A', 'delta_max', 1)
            check_cell('dataset_A', 'on_min', .5)
            check_cell('dataset_A', 'on_max', 101)
            check_cell('dataset_A', 'decreased_rounds', '1')
            check_cell('dataset_A', 'increased_rounds', '2')
            check_cell('dataset_down', 'comparison', 'RMSE下降', 'E7E6E6', '595959')
            check_cell('dataset_equal', 'comparison', 'RMSE不变', 'E7E6E6', '595959')
            check_cell('dataset_unpaired', 'comparison', '无有效OFF/ON结果', 'E7E6E6', '595959')
            check_cell('dataset_A', 'comparison', '中位误差下降', metric='median')
            check_cell('dataset_A', 'delta', -1.5, metric='median')
            check_cell('dataset_A', 'comparison', '误差标准差上升', metric='std')
            check_cell('dataset_A', 'delta', .2, metric='std')
            self.assertIsNone(summary.cell(2, fields['off_median']).fill.fill_type)
            self.assertEqual(summary.cell(2, fields['warning']).fill.fgColor.rgb[-6:], 'FFF2CC')
            self.assertTrue(summary.cell(2, fields['change_summary']).alignment.wrap_text)
            self.assertEqual(book['dataset_A']['H2'].fill.fgColor.rgb[-6:], 'E7E6E6')
            self.assertEqual(book['dataset_A']['H3'].fill.fgColor.rgb[-6:], 'E7E6E6')
            metrics = book['EVO逐轮指标']
            self.assertEqual(metrics['E4'].value, '中位误差下降')
            self.assertIsNone(metrics['E4'].fill.fill_type)
        finally:
            book.close()

    def test_empty_report_has_headers_without_fabricated_statistics(self):
        self.report_only()
        book = load_workbook(self.output / 'tables/rmse_all.xlsx')
        try:
            self.assertEqual(list(book['重复运行汇总'].values), [tuple(batch.METRIC_SUMMARY_FIELDS)])
            self.assertIn('尚无结果', book.sheetnames)
        finally:
            book.close()

    def test_legacy_evo_zip_backfills_all_metrics_without_editing_saved_states(self):
        stats = [dict(rmse=2, mean=1, median=.8, std=.4, min=.1, max=5, sse=40),
                 dict(rmse=1, mean=.9, median=.9, std=.2, min=.2, max=3, sse=20)]
        for mode in (0, 1):
            # The EVO ZIP rmse field is authoritative even if a legacy cached field differs.
            row = result(1, mode, 999)
            self.save(row)
            path = self.output / 'runs/dataset_A/ORBSLAM2/001' / f'defense_{mode}/evo_result.zip'
            with zipfile.ZipFile(path, 'w') as archive:
                archive.writestr('stats.json', json.dumps(stats[mode]))
        before = {p: p.read_bytes() for p in self.output.rglob('result.json')}
        self.report_only()
        rows = {row['metric']: row for row in self.csv_rows('dataset_A_summary.csv')}
        self.assertEqual(len(rows), 7)
        self.assertEqual(float(rows['rmse']['off_median']), 2)
        self.assertEqual(float(rows['rmse']['on_median']), 1)
        self.assertEqual(float(rows['rmse']['delta']), -1)
        self.assertEqual(float(rows['rmse']['change_percent']), -50)
        self.assertEqual(rows['median']['comparison'], '中位误差上升')
        self.assertAlmostEqual(float(rows['median']['delta']), .1)
        self.assertEqual(rows['std']['comparison'], '误差标准差下降')
        self.assertAlmostEqual(float(rows['std']['delta']), -.2)
        self.assertEqual(rows['sse']['unit'], 'm²')
        self.assertEqual(float(rows['sse']['delta']), -20)
        self.assertTrue(all(row['paired_success_count'] == '1' for row in rows.values()))
        self.assertEqual(before, {p: p.read_bytes() for p in before})

    def test_bad_or_missing_archives_leave_other_metrics_unavailable(self):
        self.save(result(1, 0, 1))
        self.save(result(1, 1, .5))
        archive = self.output / 'runs/dataset_A/ORBSLAM2/001/defense_0/evo_result.zip'
        archive.write_bytes(b'broken archive')
        self.report_only()
        rows = {row['metric']: row for row in self.csv_rows('dataset_A_summary.csv')}
        self.assertEqual(rows['rmse']['comparison'], 'RMSE下降')
        for metric in ('mean', 'median', 'std', 'min', 'max', 'sse'):
            self.assertEqual(rows[metric]['comparison'], '无有效OFF/ON结果')
            self.assertEqual(rows[metric]['delta'], '')


if __name__ == '__main__':
    unittest.main()
