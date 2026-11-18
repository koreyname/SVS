"""Read-only monocular indexes and explicit ground-truth format conversion."""
import numpy as np

GT_INTERPOLATION_PROTOCOL = 'tum_linear_slerp_v1'


def evaluation_protocol(task):
    if task['trajectory_format'] == 'tum' and task['sensor_mode'] in ('mono', 'rgbd'):
        return GT_INTERPOLATION_PROTOCOL
    return 'nearest_timestamp_v1'


def trajectory_columns(trajectory_format):
    if trajectory_format not in ('tum', 'kitti'):
        raise ValueError('trajectory_format/gt_format 只支持 tum 或 kitti')
    return 8 if trajectory_format == 'tum' else 12


def valid_kitti_rotations(poses):
    rotations = poses.reshape(-1, 3, 4)[:, :, :3]
    return (np.allclose(np.matmul(rotations.transpose(0, 2, 1), rotations),
                        np.eye(3), rtol=0, atol=1e-3) and
            np.allclose(np.linalg.det(rotations), 1, rtol=0, atol=1e-3))


def validate_ground_truth(path, trajectory_format='tum'):
    if not path.is_file():
        raise FileNotFoundError(path)
    poses = np.loadtxt(path, ndmin=2)
    columns = trajectory_columns(trajectory_format)
    if poses.shape[1] != columns or len(poses) < 3 or not np.isfinite(poses).all():
        raise ValueError(f'GT 须为至少三行的有限 {columns} 列 {trajectory_format.upper()} 轨迹: {path}')
    if trajectory_format == 'kitti':
        if not valid_kitti_rotations(poses):
            raise ValueError(f'GT 包含无效 KITTI 旋转矩阵: {path}')
    else:
        deltas = np.diff(poses[:, 0])
        if np.any(deltas < 0):
            raise ValueError(f'GT 时间戳须按非递减顺序排列: {path}')
        if np.count_nonzero(deltas > 0) < 2:
            raise ValueError(f'GT 须至少包含三个不同时间戳: {path}')
        if not np.allclose(np.linalg.norm(poses[:, 4:8], axis=1), 1, atol=.001, rtol=0):
            raise ValueError(f'GT 包含无效四元数: {path}')
    return poses


def mono_timestamps(dataset, destination=None):
    index = dataset / 'rgb.txt'
    if not index.is_file():
        raise ValueError(f'TUM 单目需要 rgb.txt: {index}')
    lines = index.read_text().splitlines()
    # All three native mono_tum examples skip exactly three header lines.
    if len(lines) < 4 or any(not line.lstrip().startswith('#') for line in lines[:3]):
        raise ValueError(f'原生 mono_tum 需要 rgb.txt 前三行为 TUM 标准注释头: {index}')
    # The native loader ignores only empty lines after those three headers.
    rows = [line.split() for line in lines[3:] if line != '']
    if not rows or any(len(row) != 2 or row[0].startswith('#') for row in rows):
        raise ValueError(f'rgb.txt 须包含时间戳与图像路径两列: {index}')
    expected = np.asarray([float(row[0]) for row in rows])
    if not np.isfinite(expected).all() or np.any(np.diff(expected) <= 0):
        raise ValueError(f'rgb.txt 时间戳须为严格递增的有限值: {index}')
    for _, name in rows:
        if not (dataset / name).is_file():
            raise FileNotFoundError(dataset / name)
    if destination is not None:
        destination.write_text(''.join(f'{row[0]} {row[1]}\n' for row in rows))
    return expected


def rotation_quaternion(rotation):
    """Convert a validated rotation to normalized xyzw, including half turns."""
    trace = np.trace(rotation)
    if trace > 0:
        s = 2 * np.sqrt(trace + 1)
        q = np.array([(rotation[2, 1] - rotation[1, 2]) / s,
                      (rotation[0, 2] - rotation[2, 0]) / s,
                      (rotation[1, 0] - rotation[0, 1]) / s, s / 4])
    else:
        i = int(np.argmax(np.diag(rotation)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(max(0, 1 + rotation[i, i] - rotation[j, j] - rotation[k, k]))
        q = np.zeros(4)
        q[i] = s / 4
        q[j] = (rotation[j, i] + rotation[i, j]) / s
        q[k] = (rotation[k, i] + rotation[i, k]) / s
        q[3] = (rotation[k, j] - rotation[j, k]) / s
    return q / np.linalg.norm(q)


def evaluation_gt(task, folder, expected):
    source = task['gt']
    source_format = task['gt_format']
    target_format = task['trajectory_format']
    poses = validate_ground_truth(source, source_format)
    if source_format == 'kitti' and task['input_mode'] == 'kitti' and len(poses) != len(expected):
        raise ValueError(f'KITTI GT/输入帧数不一致: {len(poses)}/{len(expected)}')
    if source_format == target_format:
        if source_format != 'tum':
            return source
        # TUM references may repeat timestamps; retain the first measured pose.
        keep = np.r_[True, np.diff(poses[:, 0]) > 0]
        if keep.all():
            return source
        output = poses[keep]
    elif (source_format, target_format, task['input_mode']) == ('kitti', 'tum', 'kitti'):
        matrices = poses.reshape(-1, 3, 4)
        quaternions = np.asarray([rotation_quaternion(matrix[:, :3]) for matrix in matrices])
        output = np.column_stack((expected, matrices[:, :, 3], quaternions))
    else:
        raise ValueError(f'不支持 GT {source_format} → {target_format} 转换；请提供匹配格式的真值')
    destination = folder / 'groundtruth_tum.txt'
    np.savetxt(destination, output, fmt='%.12f')
    return destination


def interpolated_evaluation(trajectory, gt, folder):
    """Sample GT at each in-range estimated timestamp, without extrapolation."""
    from scipy.spatial.transform import Rotation, Slerp

    reference = validate_ground_truth(gt, 'tum')
    reference = reference[np.r_[True, np.diff(reference[:, 0]) > 0]]
    poses = np.loadtxt(trajectory, ndmin=2)
    if (poses.shape[1] != 8 or len(poses) < 3 or not np.isfinite(poses).all() or
            np.any(np.diff(poses[:, 0]) <= 0) or
            not np.allclose(np.linalg.norm(poses[:, 4:8], axis=1), 1, atol=.001, rtol=0)):
        raise ValueError('估计轨迹须包含至少三个有效 TUM 位姿，且时间戳严格递增')
    timestamps = poses[:, 0]
    covered = (timestamps >= reference[0, 0]) & (timestamps <= reference[-1, 0])
    kept = int(np.count_nonzero(covered))
    if kept < 3:
        raise ValueError(f'GT 覆盖范围内只有 {kept} 个位姿，至少需要三个；'
                         f'原始 {len(poses)} 个，边界排除 {int((~covered).sum())} 个')
    selected_poses = poses[covered]
    target_times = selected_poses[:, 0]
    # Subtract the epoch first to preserve precision for subsecond timestamps.
    source_times = reference[:, 0]
    origin = source_times[0]
    relative_source = source_times - origin
    relative_target = target_times - origin
    xyz = np.column_stack([np.interp(relative_target, relative_source, reference[:, k])
                           for k in range(1, 4)])
    quaternions = Slerp(relative_source, Rotation.from_quat(reference[:, 4:8]))(
        relative_target).as_quat()
    sampled = np.column_stack((target_times, xyz, quaternions))
    reference_output = folder / 'groundtruth_interpolated.txt'
    selected = (folder / f'{trajectory.stem}_evaluation.txt') if not covered.all() else trajectory
    inputs = {trajectory.resolve(), gt.resolve()}
    if reference_output.resolve() in inputs or (selected != trajectory and selected.resolve() in inputs):
        raise ValueError('评价输出路径与源 GT 或原始轨迹冲突')
    # Preserve float timestamps exactly, including unusually fine relative clocks.
    np.savetxt(reference_output, sampled, fmt='%.17g')
    if selected != trajectory:
        np.savetxt(selected, selected_poses, fmt='%.17g')

    right = np.searchsorted(source_times, target_times)
    interpolated = source_times[right] != target_times
    gaps = source_times[right[interpolated]] - source_times[right[interpolated] - 1]
    excluded = int((~covered).sum())
    metadata = dict(
        evaluation_protocol=GT_INTERPOLATION_PROTOCOL,
        evaluation_gt=str(reference_output), evaluation_gt_format='tum',
        evaluation_trajectory=str(selected), evaluation_pose_count=kept,
        evaluation_pose_ratio=kept / len(poses), gt_boundary_excluded_count=excluded,
        gt_boundary_excluded_timestamps=timestamps[~covered].tolist(),
        gt_interpolation_method='linear_position_slerp_orientation',
        gt_source_pose_count=len(reference),
        gt_interpolated_pose_count=int(interpolated.sum()),
        gt_source_max_gap_seconds=float(np.diff(source_times).max()),
        gt_interpolation_max_gap_seconds=float(gaps.max()) if len(gaps) else 0.0,
        evaluation_note=(f'GT 按 {kept} 个估计位姿的时间戳进行位置线性插值和姿态 SLERP；'
                         f'排除覆盖范围外 {excluded}/{len(poses)} 个位姿，不外推；原始文件保留'))
    return selected, reference_output, metadata


def keyframe_gt_loss(trajectory, gt, max_diff):
    """Require EVO to associate every keyframe to a distinct source GT pose."""
    timestamps = np.loadtxt(trajectory, ndmin=2)[:, 0]
    reference = np.loadtxt(gt, ndmin=2)[:, 0]
    indexes = np.searchsorted(reference, timestamps)
    right = np.minimum(indexes, len(reference)-1)
    left = np.maximum(indexes-1, 0)
    # EVO picks the earlier reference when the distances tie.
    nearest = np.where(abs(reference[left]-timestamps) <= abs(reference[right]-timestamps), left, right)
    if (np.any(abs(reference[nearest]-timestamps) > max_diff) or
            len(np.unique(nearest)) != len(timestamps)):
        missing = int(np.count_nonzero(abs(reference[nearest]-timestamps) > max_diff))
        repeated = len(nearest) - len(np.unique(nearest))
        return (f'关键帧与 GT 时间戳关联失败：{missing} 个关键帧超过 {max_diff:g} 秒容差，'
                f'{repeated} 个重复关联；拒绝让 EVO 静默丢弃/重复匹配位姿')
    return ''


def keyframe_evaluation(trajectory, gt, folder, max_diff):
    """Trim only unmatchable GT-boundary poses in a separate evaluation copy."""
    poses = np.loadtxt(trajectory, ndmin=2)
    reference = validate_ground_truth(gt, 'tum')[:, 0]
    timestamps = poses[:, 0]
    before = (timestamps < reference[0]) & (reference[0] - timestamps > max_diff)
    after = (timestamps > reference[-1]) & (timestamps - reference[-1] > max_diff)
    excluded = before | after
    kept = int(np.count_nonzero(~excluded))
    if kept < 3:
        raise ValueError(f'GT 可关联时间范围内只有 {kept} 个关键帧，至少需要三个；'
                         f'原始 {len(poses)} 个，边界排除 {int(excluded.sum())} 个')
    selected = trajectory
    if excluded.any():
        selected = folder / 'KeyFrameTrajectory_evaluation.txt'
        np.savetxt(selected, poses[~excluded], fmt='%.12f')
    reason = keyframe_gt_loss(selected, gt, max_diff)
    if reason:
        raise ValueError(reason)
    count = int(excluded.sum())
    metadata = dict(evaluation_trajectory=str(selected), evaluation_pose_count=kept,
        evaluation_pose_ratio=kept / len(poses), gt_boundary_excluded_count=count,
        gt_boundary_excluded_timestamps=timestamps[excluded].tolist(),
        evaluation_note=(f'仅排除 GT 覆盖范围外且超过 {max_diff:g} 秒容差的 '
                         f'{count}/{len(poses)} 个边界关键帧；原始轨迹保留' if count else ''))
    return selected, metadata
