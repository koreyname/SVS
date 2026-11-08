"""Allocate a new output directory for each single SLAM invocation."""
import argparse
from datetime import datetime
import os
from pathlib import Path
import tempfile


def create_run_directory(root, algorithm, input_mode, display_mode):
    root = Path(root).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    prefix = (f'{datetime.now():%Y%m%d_%H%M%S_%f}_{algorithm.lower()}_'
              f'{input_mode}_{display_mode}_{os.getpid()}_')
    # Atomic allocation also keeps simultaneous runs from sharing a directory.
    return Path(tempfile.mkdtemp(prefix=prefix, dir=str(root)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--algorithm', required=True, choices=('ORBSLAM2', 'ORBSLAM3', 'DynaSLAM'))
    parser.add_argument('--input-mode', required=True, choices=('rgbd', 'kitti'))
    parser.add_argument('--display-mode', required=True, choices=('viewer', 'headless'))
    args = parser.parse_args()
    print(create_run_directory(args.root, args.algorithm, args.input_mode, args.display_mode))
