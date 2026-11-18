"""DynaSLAM output layout tests use isolated copies and controlled executables."""
import json
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

PROJECT = Path(__file__).resolve().parents[2]


class ConcurrentRunDirectoryTest(unittest.TestCase):
    def test_same_time_runs_get_different_directories(self):
        path = PROJECT / 'scripts/lib/run_paths.py'
        spec = importlib.util.spec_from_file_location('run_paths', path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as temporary, patch.object(module, 'datetime') as clock:
            clock.now.return_value = datetime(2026, 11, 8, 13, 0, 0)
            root = Path(temporary) / 'same root'
            with ThreadPoolExecutor(max_workers=4) as pool:
                folders = list(pool.map(lambda _: module.create_run_directory(
                    root, 'DynaSLAM', 'kitti', 'headless'), range(8)))
            self.assertEqual(len(set(folders)), 8)
            self.assertTrue(all(p.parent == root and p.is_dir() for p in folders))


class DynaOutputDirectoryTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix='dynaslam_output_')
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name) / 'project with spaces'
        (self.root / 'scripts/lib').mkdir(parents=True)
        shutil.copy(PROJECT / 'scripts/run_dynaslam_full.sh', self.root / 'scripts')
        for helper in ['run_paths.py', 'prepare_rgbd.py', 'slam_runner.py', 'batch_experiments.py',
                       'batch_modes.py', 'batch_inputs.py', 'batch_reports.py', 'batch_tracking.py']:
            source = PROJECT / 'scripts/lib' / helper
            if source.exists():
                shutil.copy(source, self.root / 'scripts/lib' / helper)
        self.args = self.root / 'args.yaml'
        self.args.write_text('%YAML:1.0\nuse_patch_defense: 1\n')
        self.camera = self.root / 'camera.yaml'
        self.camera.write_text('%YAML:1.0\nCamera.fx: 500.0\n')
        self.dataset = self.root / 'sequence07'
        self.dataset.mkdir()
        for name in ['color', 'depth']:
            (self.dataset / name).mkdir()
            (self.dataset / name / '1.png').touch()
        (self.dataset / 'association.txt').write_text('1 color/1.png 1 depth/1.png\n')
        self.output = self.root / 'results'
        vocabulary = self.root / 'src/DynaSLAM/Vocabulary/ORBvoc.txt'
        vocabulary.parent.mkdir(parents=True)
        vocabulary.touch()
        for relative in ['RGB-D/rgbd_tum_headless', 'Stereo/stereo_kitti_headless']:
            executable = self.root / 'src/DynaSLAM/Examples' / relative
            executable.parent.mkdir(parents=True)
            executable.write_text('#!' + sys.executable + '\n' + '''
import json, os
from pathlib import Path
import sys
Path('invocation.json').write_text(json.dumps(dict(argv=sys.argv[1:], args_yaml=os.environ['ORB_SLAM_ARGS'])))
Path('CameraTrajectory.txt').write_text('controlled trajectory\\n')
print('controlled DynaSLAM run')
''')
            executable.chmod(0o755)

    def invoke(self, mode='kitti', option='--output-root', masks=None, associations=None):
        command = ['bash', str(self.root / 'scripts/run_dynaslam_full.sh'), mode,
                   '--dataset', str(self.dataset), '--camera-yaml', str(self.camera),
                   option, str(self.output)]
        if associations is not None:
            command += ['--associations', str(associations)]
        if masks:
            command += ['--masks', str(masks)]
        env = dict(os.environ, PYTHON_BIN=sys.executable)
        return subprocess.run(command, cwd=self.root, env=env, text=True,
                              capture_output=True, timeout=10)

    def runs(self):
        return sorted(p for p in self.output.iterdir() if p.is_dir() and (p / 'command.sh').exists())

    def test_repeated_output_root_creates_isolated_named_runs(self):
        for _ in range(2):
            result = self.invoke()
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        runs = self.runs()
        self.assertEqual(len(runs), 2)
        self.assertNotEqual(runs[0], runs[1])
        for folder in runs:
            self.assertIn('dynaslam_kitti_headless', folder.name)
            self.assertEqual((folder / 'CameraTrajectory.txt').read_text(), 'controlled trajectory\n')
            invocation = json.loads((folder / 'invocation.json').read_text())
            self.assertEqual(invocation['argv'][-1], str(folder / 'masks'))
        self.assertFalse((self.output / 'CameraTrajectory.txt').exists())

    def test_legacy_output_dir_alias_also_creates_a_child(self):
        result = self.invoke('rgbd', option='--output-dir')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        runs = self.runs()
        self.assertEqual(len(runs), 1)
        self.assertIn('dynaslam_rgbd_headless', runs[0].name)

    def test_new_runs_can_share_an_explicit_mask_cache(self):
        masks = self.root / 'previous/masks'
        masks.mkdir(parents=True)
        (masks / 'existing-cache.txt').write_text('preserve me')
        for _ in range(2):
            result = self.invoke(masks=masks)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertEqual(len(self.runs()), 2)
        for folder in self.runs():
            invocation = json.loads((folder / 'invocation.json').read_text())
            self.assertEqual(invocation['argv'][-1], str(masks))
        self.assertEqual((masks / 'existing-cache.txt').read_text(), 'preserve me')

    def test_rgbd_automatically_finds_each_standard_association_name(self):
        original = self.dataset / 'association.txt'
        rows = original.read_text()
        original.unlink()
        for name in ['associations_tum.txt', 'associations.txt', 'association.txt']:
            with self.subTest(name=name):
                source = self.dataset / name
                source.write_text(rows)
                result = self.invoke('rgbd')
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                folder = self.runs()[-1]
                invocation = json.loads((folder / 'invocation.json').read_text())
                self.assertEqual(invocation['argv'][3], str(folder / 'associations.txt'))
                self.assertEqual((folder / 'associations.txt').read_text(), rows)
                self.assertEqual(source.read_text(), rows)
                source.unlink()

    def test_rgbd_pairs_timestamp_indexes_without_modifying_dataset(self):
        (self.dataset / 'association.txt').unlink()
        (self.dataset / 'rgb.txt').write_text('# color index\n1 color/1.png\n')
        (self.dataset / 'depth.txt').write_text('# depth index\n1.005 depth/1.png\n')
        before = {str(p.relative_to(self.dataset)): p.read_bytes()
                  for p in self.dataset.rglob('*') if p.is_file()}
        result = self.invoke('rgbd')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        folder = self.runs()[-1]
        self.assertEqual((folder / 'associations.txt').read_text(),
                         '1 color/1.png 1.005 depth/1.png\n')
        self.assertEqual(before, {str(p.relative_to(self.dataset)): p.read_bytes()
                                 for p in self.dataset.rglob('*') if p.is_file()})

    def test_explicit_rgbd_index_overrides_auto_and_normalizes_absolute_paths(self):
        chosen = self.root / 'chosen.txt'
        # Use a directory without spaces in the index; TUM's whitespace format
        # cannot represent spaces inside individual image-path fields.
        dataset = self.root.parent / 'explicit_data'
        self.dataset.rename(dataset)
        self.dataset = dataset
        rows = f'2 {dataset}/color/1.png 2 {dataset}/depth/1.png\n'
        chosen.write_text(rows)
        result = self.invoke('rgbd', associations=chosen)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        folder = self.runs()[-1]
        self.assertEqual((folder / 'associations.txt').read_text(),
                         '2 color/1.png 2 depth/1.png\n')
        self.assertEqual(chosen.read_text(), rows)

    def test_missing_rgbd_index_fails_before_starting_slam(self):
        (self.dataset / 'association.txt').unlink()
        result = self.invoke('rgbd')
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(list(self.output.rglob('invocation.json')))


if __name__ == '__main__':
    unittest.main()
