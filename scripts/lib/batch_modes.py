"""Pure configuration normalization shared by scheduling and report-only."""
from pathlib import Path


SENSOR_MODES = ('mono', 'stereo', 'rgbd')
SUPPORTED = {'rgbd': ('mono', 'rgbd'), 'kitti': ('mono', 'stereo')}


def scene_name(dataset):
    kinds = [part.lower() for part in dataset.parts]
    kind = 'attack' if 'attack' in kinds else 'clean' if 'origin' in kinds else None
    if kind is None:
        raise ValueError(f'无法判断 Attack/Origin 场景，请在配置指定 scene: {dataset}')
    return f'{dataset.parent.name}_{dataset.name}_{kind}'


def input_value(value, input_mode):
    if isinstance(value, dict):
        if input_mode not in value:
            raise ValueError(f'算法配置缺少 {input_mode} 项')
        return value[input_mode]
    return value


def switch(value):
    if not isinstance(value, (bool, int)) or value not in (0, 1):
        raise ValueError('模式开关 enabled/modes 只支持 0/1 或布尔值')
    return bool(value)


def explicit_modes(executable):
    return isinstance(executable, dict) and (
        any(name in executable for name in ('mono', 'stereo')) or
        any(isinstance(value, dict) for value in executable.values()))


def mode_specs(algorithm, dataset):
    """Resolve applicable modes without accessing any user files."""
    layout = dataset.get('input_mode', 'rgbd')
    if layout not in SUPPORTED:
        raise ValueError('input_mode 只支持 rgbd 或 kitti（数据目录布局）')
    overrides = dataset.get('modes', {})
    if not isinstance(overrides, dict) or set(overrides) - set(SENSOR_MODES):
        raise ValueError('modes 只支持 mono、stereo、rgbd')
    for name, enabled in overrides.items():
        if switch(enabled) and name not in SUPPORTED[layout]:
            raise ValueError(f'{layout} 输入布局不支持显式启用 {name}')
    executable = algorithm.get('executable')
    if explicit_modes(executable):
        if set(executable) - set(SENSOR_MODES):
            raise ValueError('executable 模式只支持 mono、stereo、rgbd')
        nodes = executable
        for node in nodes.values():
            if not isinstance(node, dict) or 'enabled' not in node:
                raise ValueError('每个 executable 模式须配置 enabled: 0/1')
            switch(node['enabled'])
    else:
        name = 'stereo' if layout == 'kitti' else 'rgbd'
        nodes = {name: dict(enabled=1, path=executable)}
    specs = []
    for name in SENSOR_MODES:
        node = nodes.get(name, {})
        enabled = switch(overrides.get(name, node.get('enabled', 0)))
        if not enabled or name not in SUPPORTED[layout]:
            continue
        path = input_value(node.get('path'), layout)
        if not isinstance(path, str) or not path:
            raise ValueError(f'启用的 {name} 模式缺少有效 path')
        args = input_value(node.get('extra_args', algorithm.get('extra_args', [])), layout)
        if not isinstance(args, list):
            raise ValueError('算法/模式 extra_args 须为列表或按 input_mode 配置的列表')
        default_format = 'kitti' if layout == 'kitti' else 'tum'
        fmt = node.get('trajectory_format', 'tum' if name == 'mono' else
                       dataset.get('trajectory_format', default_format))
        filename = node.get('trajectory_file', 'KeyFrameTrajectory.txt' if name == 'mono' else
                            dataset.get('trajectory_file', 'CameraTrajectory.txt'))
        kind = node.get('trajectory_kind', 'keyframe' if name == 'mono' else 'frame')
        if fmt not in ('tum', 'kitti'):
            raise ValueError('trajectory_format 只支持 tum 或 kitti')
        if kind not in ('frame', 'keyframe') or (kind == 'keyframe' and fmt != 'tum'):
            raise ValueError('trajectory_kind 只支持 frame/keyframe；关键帧须为 TUM 格式')
        if (not isinstance(filename, str) or not filename or
                Path(filename).name != filename or filename in ('.', '..')):
            raise ValueError('trajectory_file 须为运行目录内的文件名')
        specs.append(dict(sensor_mode=name, path=path, extra_args=args,
                          trajectory_format=fmt, trajectory_file=filename,
                          trajectory_kind=kind, evo_alignment='sim3' if name == 'mono' else 'se3'))
    return specs


def camera_value(value, algorithm, sensor_mode):
    selected = value.get(algorithm) if isinstance(value, dict) else value
    if isinstance(selected, dict):
        selected = selected.get(sensor_mode, selected.get('default'))
    if not isinstance(selected, str) or not selected:
        raise ValueError(f'缺少 {algorithm}/{sensor_mode} 相机 YAML（可提供 default）')
    return selected


def report_counts(cfg, config):
    """Resolve counts without touching data, GT, programs or libraries."""
    counts = {}
    for dataset in cfg.get('datasets') or []:
        scene = dataset.get('scene')
        if not scene:
            path = Path(dataset['path']).expanduser()
            scene = scene_name((config.parent / path).resolve() if not path.is_absolute() else path)
        for algorithm, count in dataset.get('runs', {}).items():
            if isinstance(count, bool) or not isinstance(count, int) or count < 0:
                raise ValueError('运行次数必须是非负整数')
            if not count:
                continue
            spec = cfg.get('algorithms', {}).get(algorithm)
            if spec is None:
                # Old report-only configurations need not declare programs.
                mode = 'stereo' if dataset.get('input_mode') == 'kitti' else 'rgbd'
                counts[scene, algorithm] = count
                counts[scene, algorithm, mode] = count
            else:
                for mode in mode_specs(spec, dataset):
                    counts[scene, algorithm, mode['sensor_mode']] = count
                if not explicit_modes(spec.get('executable')):
                    # Older states have no input_mode; keep configured N too.
                    counts[scene, algorithm] = count
    return counts
