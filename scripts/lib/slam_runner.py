#!/usr/bin/env python3
"""Run ORB-SLAM2/3 RGB-D or KITTI stereo with isolated outputs and SVS args."""
import argparse
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile

import numpy as np
import yaml

from batch_experiments import associations as prepare_associations
from run_paths import create_run_directory

PROJECT = Path(__file__).resolve().parents[2]
GUI_ERROR = re.compile(
    r'Pangolin X11:|GLXBad\w*|could not (?:create|initialize).*OpenGL|'
    r'failed to (?:create|initialize).*(?:window|OpenGL|GLEW)|'
    r'cannot open display|could not connect to display', re.I)


def viewer_available(env):
    if not env.get('DISPLAY'):
        return False, '没有 DISPLAY，使用无窗口入口'
    for name, options in [('xdpyinfo', []), ('glxinfo', ['-B'])]:
        command = shutil.which(name)
        if command:
            try:
                result = subprocess.run([command, *options], env=env, capture_output=True, timeout=5)
                if result.returncode:
                    return False, f'{name} 检查未通过，使用无窗口入口'
            except subprocess.TimeoutExpired:
                return False, f'{name} 检查超时，使用无窗口入口'
    return True, '检测到显示环境，优先可视化'


def library_error(executable, env):
    if not executable.is_file() or not os.access(executable, os.X_OK):
        return f'可执行文件不可用: {executable}'
    result = subprocess.run(['ldd', str(executable)], env=env, capture_output=True, text=True)
    diagnostic = result.stdout + result.stderr
    missing = [line.strip() for line in diagnostic.splitlines()
               if 'not found' in line or 'undefined symbol' in line]
    if missing:
        return '; '.join(missing)
    # Script entry points are supported too; ldd cannot inspect their interpreter.
    if result.returncode and 'not a dynamic executable' not in diagnostic:
        return diagnostic.strip() or f'ldd 检查失败，退出码 {result.returncode}'
    return ''


def choose_executable(args, env):
    if args.algorithm == 'ORBSLAM3' and args.input_mode == 'kitti':
        if args.headless or args.viewer == 'off':
            raise RuntimeError('ORB-SLAM3 KITTI 双目入口当前只支持窗口，不能使用 --headless/--viewer off')
        available, reason = viewer_available(env)
        if not available:
            raise RuntimeError('ORB-SLAM3 KITTI 双目需要有效的 DISPLAY/OpenGL 显示环境')
        error = library_error(args.gui_executable, env)
        if error:
            raise RuntimeError(f'ORB-SLAM3 KITTI 双目入口不可用: {error}')
        return args.gui_executable, 'viewer', reason
    available, reason = viewer_available(env) if not args.headless and args.viewer == 'auto' else (False, '已指定无窗口运行')
    if available:
        error = library_error(args.gui_executable, env)
        if not error:
            return args.gui_executable, 'viewer', reason
        reason = f'可视化入口不可用 ({error})，使用无窗口入口'
    error = library_error(args.headless_executable, env)
    if error:
        raise RuntimeError(f'无窗口入口不可用: {error}')
    return args.headless_executable, 'headless', reason


def copy_args(source, target):
    # 保留所有字节（包括注释、换行、精度和开关），不重写任何参数。
    content = source.read_bytes()
    text = content.decode('utf-8-sig')
    body = '\n'.join(text.splitlines()[1:]) if text.startswith('%YAML') else text
    parsed = yaml.safe_load(body)
    if not isinstance(parsed, dict):
        raise ValueError('args.yaml 必须为 YAML 字典配置')
    target.write_bytes(content)
    return parsed.get('use_patch_defense')


def prepare_kitti(args, destination):
    source = args.dataset/'times.txt'
    rows = [line.strip() for line in source.read_text().splitlines()
            if line.strip() and not line.lstrip().startswith('#')]
    expected = np.asarray([float(line) for line in rows])
    if not len(expected) or not np.isfinite(expected).all() or np.any(np.diff(expected) <= 0):
        raise ValueError('KITTI times.txt 必须包含严格递增的有限时间戳')
    if args.max_frames:
        rows, expected = rows[:args.max_frames], expected[:args.max_frames]
    for name in (args.left_dir, args.right_dir):
        folder = args.dataset/name
        if not folder.is_dir():
            raise NotADirectoryError(folder)
        for i in range(len(expected)):
            image = folder/f'{i:06d}.png'
            if not image.is_file():
                raise FileNotFoundError(image)
    destination.write_text('\n'.join(rows)+'\n')
    return expected


def prepare_index(args, destination):
    if getattr(args, 'input_mode', 'rgbd') == 'kitti':
        return prepare_kitti(args, destination)
    if args.associations is None:
        expected = prepare_associations(args.dataset, destination)
    else:
        # Reuse standard-index validation while keeping the dataset read-only.
        rows = [line.split() for line in args.associations.read_text().splitlines()
                if line.strip() and not line.lstrip().startswith('#')]
        if not rows or not all(len(row) == 4 for row in rows):
            raise ValueError('关联文件须为四列：RGB时间戳 RGB路径 Depth时间戳 Depth路径')
        expected = np.array([float(row[0]) for row in rows])
        for row in rows:
            if not np.isfinite(float(row[2])):
                raise ValueError('Depth 时间戳无效')
            for i in (1, 3):
                if not (args.dataset/row[i]).is_file():
                    raise FileNotFoundError(args.dataset/row[i])
        destination.write_text(''.join(' '.join(row)+'\n' for row in rows))
    if not len(expected) or not np.isfinite(expected).all() or np.any(np.diff(expected) <= 0):
        raise ValueError('RGB 时间戳须为有限数值且严格递增')
    # 两种算法的 RGB-D 入口都会拼接数据目录，因此统一写相对路径。
    import os.path
    normalized = []
    for line in destination.read_text().splitlines():
        row = line.split()
        for i in (1, 3):
            row[i] = os.path.relpath((args.dataset/row[i]).resolve(), args.dataset)
        normalized.append(' '.join(row))
    destination.write_text('\n'.join(normalized)+'\n')
    if args.max_frames:
        lines = destination.read_text().splitlines()[:args.max_frames]
        destination.write_text('\n'.join(lines)+'\n')
        expected = expected[:args.max_frames]
    return expected


def terminate_group(child):
    try:
        os.killpg(child.pid, signal.SIGTERM)
    except ProcessLookupError:
        return
    try:
        child.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass
    try:
        os.killpg(child.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    child.wait()


def run_once(executable, folder, args, index, camera, env, mode):
    cmd = [str(executable), str(args.vocabulary), str(camera), str(args.dataset)]
    if getattr(args, 'input_mode', 'rgbd') == 'rgbd':
        cmd.append(str(index))
        if args.algorithm == 'ORBSLAM3' and mode == 'headless':
            cmd.append('--no-viewer')
    with (folder/'slam.log').open('w') as log:
        log.write(f'Command: {cmd!r}\nORB_SLAM_ARGS: {env["ORB_SLAM_ARGS"]}\n');log.flush()
        child = subprocess.Popen(cmd, cwd=folder, env=env, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, errors='replace',
                                 bufsize=1, start_new_session=True)
        try:
            for line in child.stdout:
                print(line, end='', flush=True)
                log.write(line);log.flush()
            code = child.wait()
            log.write(f'\nReturn code: {code}\n')
            return code
        finally:
            # Ctrl+C/SIGTERM first lets SLAM attempt to save partial trajectories.
            terminate_group(child)
            child.stdout.close()


def save_metadata(path, metadata):
    temp = path.with_suffix('.json.tmp')
    temp.write_text(json.dumps(metadata, ensure_ascii=False, indent=2)+'\n')
    temp.replace(path)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--algorithm', choices=('ORBSLAM2','ORBSLAM3'), default='ORBSLAM2')
    for name in ('dataset','camera-yaml','args-yaml','vocabulary','gui-executable','headless-executable','output-root'):
        parser.add_argument('--'+name, type=Path)
    parser.add_argument('--input-mode', choices=('rgbd','kitti'), default='rgbd')
    parser.add_argument('--sequence', help='KITTI 序列编号 00..21；13..21 需显式相机配置')
    parser.add_argument('--left-dir', default='image_0')
    parser.add_argument('--right-dir', default='image_1')
    parser.add_argument('--associations', type=Path)
    parser.add_argument('--viewer', choices=('auto','off'), default='auto')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--check-only', action='store_true')
    parser.add_argument('--max-frames', type=int, default=0, help='仅调试时限制帧数；0 表示全序列')
    args = parser.parse_args(argv)
    if args.max_frames < 0:parser.error('--max-frames 不能为负数')
    if args.input_mode == 'kitti' and args.associations is not None:
        parser.error('KITTI 双目不需要 --associations，使用 times.txt')
    orb = PROJECT/'src'/args.algorithm
    if args.input_mode == 'rgbd':
        if args.sequence is not None:
            parser.error('--sequence 仅适用于 KITTI 双目')
        args.dataset = args.dataset or Path(os.environ.get('RGBD_DATASET', str(Path.home()/'datasets/rgbd')))
        default_camera = PROJECT/'yaml'/('robot.yaml' if args.algorithm == 'ORBSLAM2' else 'ORBSLAM3.yaml')
        args.camera_yaml = args.camera_yaml or Path(os.environ.get('RGBD_CAMERA_YAML', str(default_camera)))
        default_executable = orb/'Examples/RGB-D/rgbd_tum'
    else:
        sequence = args.sequence
        if sequence is None and args.dataset is not None and re.fullmatch(r'[0-9]{1,2}', args.dataset.name):
            sequence = args.dataset.name
        if sequence is None:
            sequence = os.environ.get('KITTI_SEQUENCE', '00')
        if not re.fullmatch(r'[0-9]{1,2}', sequence) or int(sequence) > 21:
            parser.error('--sequence/KITTI_SEQUENCE 必须是 00..21')
        number = int(sequence)
        if number > 12 and args.camera_yaml is None:
            parser.error('KITTI 13..21 需要 --camera-yaml 指定匹配 calib.txt 的标定')
        root = Path(os.environ.get('KITTI_DATASET_ROOT', str(Path.home()/'datasets/dataset')))
        args.dataset = args.dataset or root/'sequences'/f'{number:02d}'
        preset = 'KITTI00-02.yaml' if number <= 2 else 'KITTI03.yaml' if number == 3 else 'KITTI04-12.yaml'
        args.camera_yaml = args.camera_yaml or orb/'Examples/Stereo'/preset
        default_executable = orb/'Examples/Stereo/stereo_kitti'
    args.args_yaml = args.args_yaml or PROJECT/'args.yaml'
    args.vocabulary = args.vocabulary or orb/'Vocabulary/ORBvoc.txt'
    args.gui_executable = args.gui_executable or default_executable
    if args.headless_executable is None:
        if args.algorithm == 'ORBSLAM2':
            args.headless_executable = default_executable.with_name(default_executable.name + '_headless')
        elif args.input_mode == 'rgbd':
            args.headless_executable = args.gui_executable
    args.output_root = args.output_root or PROJECT/'result/single_runs'
    for key, value in vars(args).items():
        if isinstance(value, Path):setattr(args,key,value.expanduser().resolve())
    return args


def main(argv=None):
    args = parse_args(argv)
    if not args.dataset.is_dir():raise NotADirectoryError(args.dataset)
    for path in (args.camera_yaml,args.args_yaml,args.vocabulary):
        if not path.is_file():raise FileNotFoundError(path)
    env = dict(os.environ)
    orb = PROJECT/'src'/args.algorithm
    env['LD_LIBRARY_PATH'] = ':'.join(map(str,[orb/'lib',orb/'Thirdparty/DBoW2/lib',
        orb/'Thirdparty/g2o/lib',PROJECT/'.deps/pangolin-dynaslam-ubuntu2004/lib',
        PROJECT/'.deps/pangolin-ubuntu2004/lib'])) + (':'+env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else '')
    executable, mode, reason = choose_executable(args, env)
    input_label = '双目' if args.input_mode == 'kitti' else 'RGB-D'
    print(f'[INFO] 算法: {args.algorithm}\n[INFO] {reason}\n[INFO] 数据集: {args.dataset}\n[INFO] 相机: {args.camera_yaml}\n[INFO] 参数文件: {args.args_yaml}',flush=True)
    if args.check_only:
        with tempfile.TemporaryDirectory(prefix=f'{args.algorithm.lower()}_check_') as temp:
            folder=Path(temp)
            expected=prepare_index(args,folder/'associations.txt')
            configured_defense=copy_args(args.args_yaml,folder/'args.yaml')
            print(f'[INFO] use_patch_defense（读取自 args.yaml）: {configured_defense}')
            print(f'[通过] {len(expected)} 对 {input_label}；运行模式 {mode}；程序 {executable}')
        return 0
    output=create_run_directory(args.output_root,args.algorithm,args.input_mode,mode)
    index=output/('times.txt' if args.input_mode=='kitti' else 'associations.txt')
    expected=prepare_index(args,index)
    run_args=argparse.Namespace(**vars(args))
    if args.input_mode=='kitti':
        # Create a read-only view, including a truncated times.txt for debug runs.
        sequence=output/'input_sequence';sequence.mkdir()
        (sequence/'times.txt').symlink_to(index)
        (sequence/'image_0').symlink_to((args.dataset/args.left_dir).resolve(),target_is_directory=True)
        (sequence/'image_1').symlink_to((args.dataset/args.right_dir).resolve(),target_is_directory=True)
        run_args.dataset=sequence
    snapshot=output/'args.yaml';configured_defense=copy_args(args.args_yaml,snapshot)
    print(f'[INFO] use_patch_defense（读取自 args.yaml）: {configured_defense}',flush=True)
    camera=output/'camera.yaml';shutil.copy2(args.camera_yaml,camera)
    env['ORB_SLAM_ARGS']=str(snapshot)
    metadata=dict(algorithm=args.algorithm,dataset=str(args.dataset),input_mode=args.input_mode,
                  trajectory_format='kitti' if args.input_mode=='kitti' else 'tum',
                  camera=str(args.camera_yaml),args_source=str(args.args_yaml),
                  defense=configured_defense,expected_frames=len(expected),mode=mode,selection_reason=reason,
                  status='running',attempts=[])
    print(f'[INFO] 输出: {output}\n[INFO] 输入 {len(expected)} 帧，Ctrl+C 停止。',flush=True)
    def stop(*_):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    save_metadata(output/'run.json',metadata)
    code=1
    for attempt in range(1,3):
        folder=output/f'{attempt:02d}_{mode}';folder.mkdir()
        metadata['mode']=mode
        metadata['attempts'].append(dict(mode=mode,executable=str(executable),directory=str(folder)))
        save_metadata(output/'run.json',metadata)
        try:
            code=run_once(executable,folder,run_args,index,camera,env,mode)
        except KeyboardInterrupt:
            code=130
        metadata['attempts'][-1]['returncode']=code
        # Only retry graphics failures; tracking/crash failures retain their actual error.
        if (code not in (0,130) and mode=='viewer' and args.headless_executable is not None
                and not (args.algorithm == 'ORBSLAM3' and args.input_mode == 'kitti')
                and GUI_ERROR.search((folder/'slam.log').read_text(errors='replace'))):
            error=library_error(args.headless_executable,env)
            if not error:
                print('[INFO] 窗口/OpenGL 初始化失败，自动重新以无窗口方式运行；原日志保留。',flush=True)
                executable,mode=args.headless_executable,'headless'
                continue
        for name in ('CameraTrajectory.txt','KeyFrameTrajectory.txt','CameraTrajectoryTUM.txt'):
            if (folder/name).is_file():shutil.copy2(folder/name,output/name)
        break
    metadata['status']='completed' if code==0 else 'interrupted' if code==130 else 'failed'
    metadata['returncode']=code
    trajectory=output/'CameraTrajectory.txt'
    if trajectory.exists():
        metadata['trajectory_frames']=sum(1 for line in trajectory.read_text().splitlines() if line.strip() and not line.startswith('#'))
        print(f'[INFO] 相机轨迹: {metadata["trajectory_frames"]}/{len(expected)} 帧；{trajectory}',flush=True)
    if code == 0 and (not trajectory.exists() or trajectory.stat().st_size == 0):
        code = 1
        metadata.update(status='no_trajectory', returncode=code)
        print('[INFO] SLAM 已退出，但没有有效相机轨迹，请检查本次 slam.log。',flush=True)
    elif code == 0 and metadata['trajectory_frames'] != len(expected):
        code = 1
        metadata.update(status='incomplete_trajectory', returncode=code)
        print(f'[ERROR] 相机轨迹不完整：{metadata["trajectory_frames"]}/{len(expected)} 帧；'
              '已保留轨迹和日志，请检查跟踪/初始化状态。', flush=True)
    save_metadata(output/'run.json',metadata)
    print(f'[INFO] 运行结束：{metadata["status"]}；退出码 {code}；输出 {output}',flush=True)
    return code if code>=0 else 128-code


if __name__=='__main__':
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError) as error:
        print(f'[ERROR] {error}', file=sys.stderr)
        raise SystemExit(2)
