#!/usr/bin/env python3
"""Prepare the shared RGB-D index for the DynaSLAM shell entry."""
import argparse
from pathlib import Path
import sys

from slam_runner import prepare_index


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--associations', type=Path)
    args = parser.parse_args()
    args.dataset = args.dataset.expanduser().resolve()
    args.output = args.output.expanduser().resolve()
    if args.associations is not None:
        args.associations = args.associations.expanduser().resolve()
    args.input_mode, args.max_frames = 'rgbd', 0
    expected = prepare_index(args, args.output)
    print(f'[INFO] RGB-D 关联准备完成：{len(expected)} 对图像；{args.output}')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as error:
        print(f'[ERROR] RGB-D 关联准备失败：{error}', file=sys.stderr)
        raise SystemExit(2)
