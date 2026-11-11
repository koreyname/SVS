"""Manual-GT regressions; external SLAM/EVO processes are never launched."""
import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'lib'))
import batch_experiments as batch


TRAJECTORY = ('1 0 0 0 0 0 0 1\n'
              '2 1 0 0 0 0 0 1\n'
              '3 2 0 0 0 0 0 1\n')
KITTI_TRAJECTORY = ('1 0 0 0 0 1 0 0 0 0 1 0\n'
                    '1 0 0 1 0 1 0 0 0 0 1 0\n'
                    '1 0 0 2 0 1 0 0 0 0 1 0\n')
KITTI_TUM_TRAJECTORY = ('0.0 0 0 0 0 0 0 1\n'
                        '0.1 1 0 0 0 0 0 1\n'
                        '0.2 2 0 0 0 0 0 1\n')


class ManualGroundTruthTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='batch_manual_gt_')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.config = self.root / 'config' / 'plan.yaml'
        self.config.parent.mkdir()
        self.dataset = self.root / 'data'
        self.dataset.mkdir()
        for directory in ('rgb', 'depth'):
            (self.dataset / directory).mkdir()
            for index in range(1, 4):
                (self.dataset / directory / f'{index}.png').touch()
        (self.dataset / 'associations.txt').write_text(''.join(
            f'{i} rgb/{i}.png {i} depth/{i}.png\n' for i in range(1, 4)))
        self.gt = self.root / 'references' / 'chosen_reference.txt'
        self.gt.parent.mkdir()
        self.gt.write_text(TRAJECTORY)
        self.executable = self.root / 'bin' / 'slam'
        self.executable.parent.mkdir()
        self.executable.touch()
        self.executable.chmod(0o755)
        (self.root / 'camera.yaml').write_text('%YAML:1.0\nCamera.fx: 500\n')
        (self.root / 'args.yaml').write_text('%YAML:1.0\nuse_patch_defense: 0\n')
        (self.root / 'vocabulary.txt').touch()
        self.python = self.root / 'evaluation' / 'bin' / 'python'
        self.python.parent.mkdir(parents=True)
        self.python.with_name('evo_ape').touch()
        self.plan = dict(
            output_dir='../out', args_yaml='../args.yaml', defense_modes=[0],
            algorithms=dict(ORBSLAM2=dict(
                executable='../bin/slam', vocabulary='../vocabulary.txt')),
            datasets=[dict(path='../data', scene='sample',
                           gt='../references/chosen_reference.txt',
                           camera='../camera.yaml', runs=dict(ORBSLAM2=1))])
        self.write_plan()
        self.evo_commands = []
        self.slam_commands = []
        self.estimated_text = TRAJECTORY
        self.estimated_name = 'CameraTrajectory.txt'
        self.evo_stats = dict(rmse=.25, mean=.2, median=.18, std=.15,
                              min=.01, max=.5, sse=.1875)

    def write_plan(self):
        self.config.write_text(yaml.safe_dump(self.plan))

    def load_plan(self):
        with patch.object(batch.subprocess, 'run', return_value=
                          subprocess.CompletedProcess([], 0, stdout='', stderr='')):
            return batch.load_plan(self.config)

    def fake_external_process(self, command, folder, env, timeout, log):
        if command[0] == str(self.executable):
            self.slam_commands.append(command)
            (folder / self.estimated_name).write_text(self.estimated_text)
            log.write_text('Synthetic complete trajectory\n')
        elif command[0] == str(self.python.with_name('evo_ape')):
            self.evo_commands.append(command)
            archive_path = command[command.index('--save_results') + 1]
            with zipfile.ZipFile(archive_path, 'w') as archive:
                archive.writestr('stats.json', json.dumps(self.evo_stats))
            log.write_text('Synthetic EVO result\n')
        else:
            raise AssertionError(f'Unexpected external process: {command}')
        return 0

    def run_batch(self):
        original_open = Path.open
        with contextlib.ExitStack() as resources:
            # CLI process exit normally releases this lock; tests call main in-process.
            def tracked_open(path, *args, **kwargs):
                handle = original_open(path, *args, **kwargs)
                if path.name == 'batch.lock':
                    resources.callback(handle.close)
                return handle
            return self.run_batch_with_open(tracked_open)

    def run_batch_with_open(self, tracked_open):
        with patch.object(Path, 'open', new=tracked_open), \
                patch.object(batch.sys, 'argv', ['batch', '--config', str(self.config)]), \
                patch.object(batch.sys, 'executable', str(self.python)), \
                patch.object(batch.subprocess, 'run', return_value=
                             subprocess.CompletedProcess([], 0, stdout='', stderr='')), \
                patch.object(batch, 'run_process', side_effect=self.fake_external_process), \
                patch.object(batch, 'export_tables', return_value=[]), \
                contextlib.redirect_stdout(io.StringIO()):
            return batch.main()

    def test_explicit_relative_gt_loads_without_converter(self):
        try:
            _, tasks = self.load_plan()
        except KeyError as error:
            self.fail(f'Manual GT still requires a removed configuration field: {error}')
        self.assertEqual(tasks[0]['gt'], self.gt)

    def test_missing_gt_is_rejected_during_preflight(self):
        self.gt.unlink()
        with self.assertRaises(FileNotFoundError):
            self.load_plan()

    def test_gt_must_be_explicitly_configured(self):
        del self.plan['datasets'][0]['gt']
        self.write_plan()
        with self.assertRaises(ValueError):
            self.load_plan()

    def test_invalid_gt_is_rejected_during_preflight(self):
        for content in ('1 0 0 0 0 0 1\n' * 3,
                        '\n'.join(TRAJECTORY.splitlines()[:2]) + '\n',
                        TRAJECTORY.replace('2 1 0', '2 nan 0')):
            with self.subTest(content=content):
                self.gt.write_text(content)
                with self.assertRaises(ValueError):
                    self.load_plan()

    def test_evaluation_uses_selected_gt_without_writing_dataset(self):
        (self.dataset / 'CamGT.txt').write_text('Unselected legacy GT\n')
        (self.dataset / 'odom.txt').write_text('Do not convert this file\n')
        before = {str(path.relative_to(self.dataset)): path.read_bytes()
                  for path in self.dataset.rglob('*') if path.is_file()}
        self.assertEqual(self.run_batch(), 0)
        self.assertEqual(len(self.evo_commands), 1)
        self.assertEqual(self.evo_commands[0][2], str(self.gt))
        self.assertIn('-a', self.evo_commands[0])
        self.assertNotIn('-s', self.evo_commands[0])
        result = self.root / 'out/runs/sample/ORBSLAM2/001/defense_0/result.json'
        saved = json.loads(result.read_text())
        self.assertEqual(saved['gt'], str(self.gt))
        self.assertEqual(saved['evo_stats'], self.evo_stats)
        after = {str(path.relative_to(self.dataset)): path.read_bytes()
                 for path in self.dataset.rglob('*') if path.is_file()}
        self.assertEqual(after, before)
        self.assertEqual(self.gt.read_text(), TRAJECTORY)

    def test_singular_association_file_uses_color_paths_without_rgb_indexes(self):
        (self.dataset / 'rgb').rename(self.dataset / 'color')
        old = self.dataset / 'associations.txt'
        (self.dataset / 'association.txt').write_text(old.read_text().replace('rgb/', 'color/'))
        old.unlink()
        before = {str(p.relative_to(self.dataset)): p.read_bytes()
                  for p in self.dataset.rglob('*') if p.is_file()}
        self.assertEqual(self.run_batch(), 0)
        self.assertEqual(len(self.slam_commands), 1)
        selected = Path(self.slam_commands[0][-1]).read_text()
        self.assertEqual(selected.splitlines()[0], '1 color/1.png 1 depth/1.png')
        after = {str(p.relative_to(self.dataset)): p.read_bytes()
                 for p in self.dataset.rglob('*') if p.is_file()}
        self.assertEqual(before, after)

    def test_resume_rejects_a_different_gt_path_with_identical_contents(self):
        self.assertEqual(self.run_batch(), 0)
        other = self.gt.with_name('other_reference.txt')
        other.write_text(TRAJECTORY)
        self.plan['datasets'][0]['gt'] = '../references/other_reference.txt'
        self.write_plan()
        with self.assertRaises(SystemExit):
            self.run_batch()
        self.assertEqual(len(self.evo_commands), 1)

    def configure_kitti(self, trajectory_format='kitti'):
        for name in ('image_0', 'image_1'):
            (self.dataset / name).mkdir()
            for index in range(3):
                (self.dataset / name / f'{index:06d}.png').touch()
        (self.dataset / 'times.txt').write_text('0.0\n0.1\n0.2\n')
        (self.dataset / 'associations.txt').unlink()
        self.plan['datasets'][0].update(
            input_mode='kitti', trajectory_format=trajectory_format)
        self.plan['algorithms']['ORBSLAM2']['executable'] = dict(
            rgbd='../bin/unused_rgbd', kitti='../bin/slam')
        self.estimated_text = (KITTI_TRAJECTORY if trajectory_format == 'kitti'
                               else KITTI_TUM_TRAJECTORY)
        self.gt.write_text(self.estimated_text)
        self.write_plan()

    def test_kitti_sequence_runs_with_kitti_evaluator(self):
        self.configure_kitti()
        before = {str(p.relative_to(self.dataset)): p.read_bytes()
                  for p in self.dataset.rglob('*') if p.is_file()}
        try:
            code = self.run_batch()
        except ValueError as error:
            self.fail(f'Configured KITTI format is still rejected: {error}')
        self.assertEqual(code, 0)
        self.assertEqual(self.slam_commands[0], [
            str(self.executable), str(self.root / 'vocabulary.txt'),
            str(self.root / 'camera.yaml'), str(self.dataset)])
        self.assertEqual(self.evo_commands[0][1:3], ['kitti', str(self.gt)])
        self.assertNotIn('--t_max_diff', self.evo_commands[0])
        result = self.root / 'out/runs/sample/ORBSLAM2/001/defense_0/result.json'
        saved = json.loads(result.read_text())
        self.assertEqual(saved['input_mode'], 'kitti')
        self.assertEqual(saved['trajectory_format'], 'kitti')
        self.assertEqual((result.parent / 'times.txt').read_text(), '0.0\n0.1\n0.2\n')
        after = {str(p.relative_to(self.dataset)): p.read_bytes()
                 for p in self.dataset.rglob('*') if p.is_file()}
        self.assertEqual(after, before)

    def test_kitti_input_can_use_tum_output_and_manually_selected_tum_gt(self):
        self.configure_kitti('tum')
        self.estimated_name = 'CameraTrajectoryTUM.txt'
        self.plan['datasets'][0]['trajectory_file'] = self.estimated_name
        self.write_plan()
        self.assertEqual(self.run_batch(), 0)
        self.assertEqual(len(self.slam_commands[0]), 4)
        self.assertEqual(self.evo_commands[0][1], 'tum')
        self.assertEqual(Path(self.evo_commands[0][3]).name, 'CameraTrajectoryTUM.txt')
        self.assertIn('--t_max_diff', self.evo_commands[0])

    def test_kitti_gt_frame_count_mismatch_is_rejected_during_preflight(self):
        self.configure_kitti()
        self.gt.write_text(KITTI_TRAJECTORY + KITTI_TRAJECTORY.splitlines()[0] + '\n')
        with self.assertRaises(ValueError):
            self.load_plan()

    def test_missing_kitti_image_is_recorded_as_failure_before_slam(self):
        self.configure_kitti()
        (self.dataset / 'image_1/000002.png').unlink()
        self.assertEqual(self.run_batch(), 1)
        saved = json.loads((self.root / 'out/runs/sample/ORBSLAM2/001/defense_0/result.json').read_text())
        self.assertEqual(saved['status'], '运行异常')
        self.assertIn('000002.png', saved['reason'])
        self.assertFalse(self.slam_commands)

    def test_kitti_estimate_requires_complete_valid_pose_matrices(self):
        output = self.root / 'estimate.txt'
        log = self.root / 'tracking.log'
        log.write_text('')
        output.write_text(KITTI_TRAJECTORY)
        self.assertEqual(batch.trajectory_loss(output, (0.0, 0.1, 0.2), log, 'kitti'), ('', 3))
        for invalid in (TRAJECTORY,
                        '\n'.join(KITTI_TRAJECTORY.splitlines()[:2]) + '\n',
                        KITTI_TRAJECTORY.replace('1 0 0 0', '2 0 0 0', 1),
                        KITTI_TRAJECTORY.replace('1 0 0 0', 'nan 0 0 0', 1)):
            with self.subTest(invalid=invalid):
                output.write_text(invalid)
                reason, _ = batch.trajectory_loss(output, (0.0, 0.1, 0.2), log, 'kitti')
                self.assertTrue(reason)

    def test_declared_kitti_gt_rejects_tum_data(self):
        self.plan['datasets'][0]['trajectory_format'] = 'kitti'
        self.write_plan()
        with self.assertRaises(ValueError):
            self.load_plan()

    def test_rgbd_input_does_not_force_tum_evaluation(self):
        self.plan['datasets'][0]['trajectory_format'] = 'kitti'
        self.estimated_text = KITTI_TRAJECTORY
        self.gt.write_text(KITTI_TRAJECTORY)
        self.write_plan()
        self.assertEqual(self.run_batch(), 0)
        self.assertEqual(len(self.slam_commands[0]), 5)
        self.assertEqual(self.evo_commands[0][1], 'kitti')

    def test_resume_rejects_changed_output_trajectory_file(self):
        self.assertEqual(self.run_batch(), 0)
        self.plan['datasets'][0]['trajectory_file'] = 'OtherTrajectory.txt'
        self.write_plan()
        with self.assertRaises(SystemExit):
            self.run_batch()


if __name__ == '__main__':
    unittest.main()
