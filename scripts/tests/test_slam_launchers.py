"""Exercise the public single-run CLI with controlled external SLAM programs."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


PROJECT = Path(__file__).resolve().parents[2]
FAKE_SLAM = '''
import json, os, pathlib, sys
args = sys.argv[1:]
mode = os.environ['TEST_SLAM_INPUT']
record = dict(argv=args, args_yaml=os.environ['ORB_SLAM_ARGS'],
              library_path=os.environ.get('LD_LIBRARY_PATH', ''))
pathlib.Path('invocation.json').write_text(json.dumps(record))
if pathlib.Path(sys.argv[0]).name == 'gui_slam' and os.environ.get('TEST_GUI_ERROR'):
    print('Pangolin X11: cannot open display')
    sys.exit(1)
if mode == 'rgbd':
    rows = [line.split() for line in pathlib.Path(args[3]).read_text().splitlines()]
    poses = ['{} 0 0 0 0 0 0 1'.format(row[0]) for row in rows]
else:
    rows = pathlib.Path(args[2], 'times.txt').read_text().splitlines()
    poses = ['1 0 0 0 0 1 0 0 0 0 1 0' for row in rows]
pathlib.Path('CameraTrajectory.txt').write_text('\\n'.join(poses) + '\\n')
'''


class SingleLauncherTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='single_slam_')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name) / 'paths with spaces'
        self.root.mkdir()
        self.rgbd = self.root / 'rgbd'
        self.kitti = self.root / '04'
        for dataset, names in [(self.rgbd, ['rgb', 'depth']),
                               (self.kitti, ['image_0', 'image_1'])]:
            for name in names:
                (dataset / name).mkdir(parents=True)
                for index in range(3):
                    (dataset / name / f'{index:06d}.png').touch()
        (self.kitti / 'times.txt').write_text('0.0\n0.1\n0.2\n')
        (self.rgbd / 'associations.txt').write_text(''.join(
            f'{i+1} rgb/{i:06d}.png {i+1} depth/{i:06d}.png\n' for i in range(3)))
        self.camera = self.root / 'camera.yaml'
        self.camera.write_text('%YAML:1.0\nCamera.fx: 500.0\n')
        self.args = self.root / 'args.yaml'
        self.args.write_text('%YAML:1.0\n# retain this comment\nuse_patch_defense: 1\n')
        self.vocabulary = self.root / 'vocabulary.txt'
        self.vocabulary.touch()
        self.output = self.root / 'output'
        self.gui, self.headless = self.root / 'gui_slam', self.root / 'headless_slam'
        for file in [self.gui, self.headless]:
            file.write_text('#!' + sys.executable + '\n' + FAKE_SLAM)
            file.chmod(0o755)
        self.env = dict(os.environ, PYTHON_BIN=sys.executable)
        self.env.pop('DISPLAY', None)
        self.env.pop('WAYLAND_DISPLAY', None)
        self.env.pop('RGBD_DATASET', None)
        self.env.pop('RGBD_CAMERA_YAML', None)
        self.env.pop('KITTI_SEQUENCE', None)
        self.env.pop('TEST_GUI_ERROR', None)
        self.env.pop('ORB_SLAM_ARGS', None)

    def invoke(self, algorithm, mode, *extra, camera=True, gui=False):
        env = dict(self.env, TEST_SLAM_INPUT=mode)
        if gui:
            binary_dir = self.root / 'display_tools'
            binary_dir.mkdir(exist_ok=True)
            for name in ['xdpyinfo', 'glxinfo']:
                file = binary_dir / name
                file.write_text('#!/bin/sh\nexit 0\n')
                file.chmod(0o755)
            env.update(DISPLAY=':controlled', PATH=str(binary_dir) + ':' + env['PATH'])
        command = ['bash', str(PROJECT / f'scripts/run_{algorithm}.sh'), mode,
                   '--dataset', str(self.rgbd if mode == 'rgbd' else self.kitti),
                   '--args-yaml', str(self.args), '--vocabulary', str(self.vocabulary),
                   '--gui-executable', str(self.gui), '--headless-executable', str(self.headless),
                   '--output-root', str(self.output)]
        if camera:
            command += ['--camera-yaml', str(self.camera)]
        return subprocess.run(command + list(extra), env=env, cwd=self.root,
                              capture_output=True, text=True, timeout=15)

    def latest(self):
        folder = sorted(self.output.iterdir())[-1]
        return folder, json.loads((folder / 'run.json').read_text())

    def test_orbslam2_handles_both_modes_and_copies_args_without_changes(self):
        for mode in ['rgbd', 'kitti']:
            with self.subTest(mode=mode):
                result = self.invoke('orbslam2', mode, '--headless', '--max-frames', '2')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                folder, metadata = self.latest()
                self.assertEqual(metadata['algorithm'], 'ORBSLAM2')
                self.assertEqual(metadata['input_mode'], mode)
                self.assertEqual(metadata['trajectory_frames'], 2)
                self.assertEqual((folder / 'args.yaml').read_bytes(), self.args.read_bytes())
                invocation = json.loads((folder / '01_headless/invocation.json').read_text())
                self.assertEqual(len(invocation['argv']), 4 if mode == 'rgbd' else 3)
                self.assertNotIn('--no-viewer', invocation['argv'])
                self.assertIn('/src/ORBSLAM2/lib', invocation['library_path'])
        self.assertEqual((self.kitti / 'times.txt').read_text(), '0.0\n0.1\n0.2\n')

    def test_orbslam3_rgbd_headless_uses_supported_flag(self):
        # ORB-SLAM3 uses one binary for both viewer states.
        result = self.invoke('orbslam3', 'rgbd', '--headless',
                             '--headless-executable', str(self.gui))
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        folder, metadata = self.latest()
        self.assertEqual(metadata['algorithm'], 'ORBSLAM3')
        invocation = json.loads((folder / '01_headless/invocation.json').read_text())
        self.assertEqual(invocation['argv'][-1], '--no-viewer')
        self.assertIn('/src/ORBSLAM3/lib', invocation['library_path'])
        self.assertNotIn('/src/ORBSLAM2/lib', invocation['library_path'])

    def test_repeated_runs_keep_previous_outputs_and_include_run_kind(self):
        for algorithm in ['orbslam2', 'orbslam3']:
            with self.subTest(algorithm=algorithm):
                first = self.invoke(algorithm, 'rgbd', '--headless')
                self.assertEqual(first.returncode, 0, first.stdout + first.stderr)
                folder, _ = self.latest()
                self.assertIn(f'{algorithm}_rgbd_headless', folder.name)
                before = {str(p.relative_to(folder)): p.read_bytes()
                          for p in folder.rglob('*') if p.is_file()}
                second = self.invoke(algorithm, 'rgbd', '--headless')
                self.assertEqual(second.returncode, 0, second.stdout + second.stderr)
                later, _ = self.latest()
                self.assertNotEqual(folder, later)
                self.assertEqual(folder.parent, later.parent)
                after = {str(p.relative_to(folder)): p.read_bytes()
                         for p in folder.rglob('*') if p.is_file()}
                self.assertEqual(before, after)

    def test_rgbd_discovers_singular_association_and_color_directory(self):
        (self.rgbd / 'rgb').rename(self.rgbd / 'color')
        old = self.rgbd / 'associations.txt'
        association = self.rgbd / 'association.txt'
        association.write_text(old.read_text().replace('rgb/', 'color/'))
        old.unlink()
        result = self.invoke('orbslam3', 'rgbd', '--headless')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        folder, metadata = self.latest()
        self.assertEqual(metadata['trajectory_frames'], 3)
        self.assertEqual((folder / 'associations.txt').read_bytes(), association.read_bytes())

    def test_orbslam3_stereo_gui_has_no_unsupported_flag(self):
        result = self.invoke('orbslam3', 'kitti', gui=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        folder, metadata = self.latest()
        self.assertEqual(metadata['mode'], 'viewer')
        invocation = json.loads((folder / '01_viewer/invocation.json').read_text())
        self.assertEqual(len(invocation['argv']), 3)

    def test_orbslam3_stereo_rejects_headless_or_missing_display(self):
        for extra in [(), ('--headless',), ('--viewer', 'off')]:
            with self.subTest(extra=extra):
                result = self.invoke('orbslam3', 'kitti', *extra)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn('KITTI 双目', result.stderr)
                self.assertFalse(self.output.exists())

    def test_kitti_calibration_is_selected_for_each_algorithm(self):
        for algorithm in ['orbslam2', 'orbslam3']:
            with self.subTest(algorithm=algorithm):
                result = self.invoke(algorithm, 'kitti', '--check-only', camera=False,
                                     gui=algorithm == 'orbslam3')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertIn('/src/' + algorithm.upper() + '/Examples/Stereo/KITTI04-12.yaml', result.stdout)
                self.assertFalse(self.output.exists())

    def test_unknown_kitti_calibration_requires_explicit_camera(self):
        self.kitti = self.kitti.rename(self.root / '13')
        result = self.invoke('orbslam2', 'kitti', '--headless', '--check-only', camera=False)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('--camera-yaml', result.stderr)

    def test_graphics_failure_retries_orbslam2_with_headless(self):
        self.env['TEST_GUI_ERROR'] = '1'
        result = self.invoke('orbslam2', 'rgbd', gui=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        folder, metadata = self.latest()
        self.assertEqual([a['mode'] for a in metadata['attempts']], ['viewer', 'headless'])
        self.assertTrue((folder / '01_viewer/slam.log').exists())

    def test_graphics_failure_retries_orbslam3_rgbd_with_flag(self):
        self.env['TEST_GUI_ERROR'] = '1'
        # The fake reports a graphics error only without --no-viewer.
        text = self.gui.read_text().replace("and os.environ.get('TEST_GUI_ERROR'):",
                                           "and os.environ.get('TEST_GUI_ERROR') and '--no-viewer' not in args:")
        self.gui.write_text(text)
        result = self.invoke('orbslam3', 'rgbd', '--headless-executable', str(self.gui), gui=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        folder, metadata = self.latest()
        self.assertEqual(len(metadata['attempts']), 2)
        invocation = json.loads((folder / '02_headless/invocation.json').read_text())
        self.assertEqual(invocation['argv'][-1], '--no-viewer')


if __name__ == '__main__':
    unittest.main()
