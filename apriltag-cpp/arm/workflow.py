"""Compile a Windows SO-ARM101 workflow into the board's read-only runtime table.

Lookup geometry and interpolation are from the Windows arm project. This
program runs only when importing a workflow. It never opens a serial port.
"""
import argparse
from functools import cached_property
from itertools import product
import json
import math
import os
from pathlib import Path
from uuid import uuid4

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import least_squares
from scipy.spatial import Delaunay, QhullError
from scipy.spatial.transform import Rotation

STANDARD_ARM_TAG_MM = (-67.723, 42.160, 242.690)
STANDARD_AIRCRAFT_TAG_MM = (52.447, 55.730, 277.496)
AIRCRAFT_OFFSET_MM = math.dist(STANDARD_ARM_TAG_MM, STANDARD_AIRCRAFT_TAG_MM)



def axis_bounds(record):
    return sorted(record[end]['ticks'] for end in ('left', 'right'))


def tracking_home(capture):
    """Keep the archived geometry intact and use the operator's saved home for motion."""
    origin = capture['origin']
    home = capture.get('home_ticks')
    if home is None:
        home = [origin['fixed_ticks'][0], *origin['ticks'], *origin['fixed_ticks'][1:]]
    if not isinstance(home, list) or len(home) != 6:
        raise ValueError('已保存的六轴关节原点无效')
    for axis, (tick, record) in enumerate(zip(home, origin['signature']), 1):
        lo, hi = axis_bounds(record)
        if type(tick) is not int or not lo <= tick <= hi or not 0 <= tick < 4096:
            raise ValueError(f'ID {axis} 的关节原点超出已标定范围')
    return home[:4]


def fit_recorded_pitch(samples, home):
    """Regress the zero intercept in encoder space, independent of the tracker mount."""
    ticks = np.asarray([row['ticks'] for row in samples], dtype=float)
    pitch = np.asarray([row['pitch_deg'] for row in samples], dtype=float)
    if (ticks.shape != (len(samples), 3) or pitch.shape != (len(samples),)
            or not np.isfinite(ticks).all() or not np.isfinite(pitch).all()
            or np.any((ticks < 0) | (ticks >= 4096))):
        raise ValueError('水平采样中存在无效的关节回读或俯仰角')
    if not pitch.min() < 0 < pitch.max():
        return None
    choices = []
    for signs in product((-1, 1), repeat=2):
        motion = (ticks - home[1:4]) @ (*signs, 1)
        centered = motion - motion.mean()
        span = centered @ centered
        if span < 1:
            continue
        gain = float(centered @ (pitch-pitch.mean()) / span)
        if not .055 <= abs(gain) <= .14:
            continue
        zero = round(home[3] + float(motion.mean() - pitch.mean()/gain))
        residual = gain * (motion + home[3] - zero) - pitch
        rms = float(np.sqrt(np.mean(residual**2)))
        if rms <= 3.:
            choices.append((rms, signs, zero, abs(gain)))
    if not choices:
        return None
    rms, signs, zero, gain = min(choices)
    return dict(signs=signs, wrist_zero_ticks=zero, degrees_per_tick=gain, rms_deg=rms)


def fit_level_model(capture):
    """Use the pitch recorded during the sweep. Later mounts cannot reconstruct it."""
    samples = capture['samples']
    if len(samples) < 12:
        return None
    origin = capture['origin']
    home = tracking_home(capture)
    if all(row.get('pitch_deg') is not None for row in samples):
        measured = fit_recorded_pitch(samples, home)
        if measured is not None:
            return measured
    # Legacy captures may have only relative quaternions.
    reference = Rotation.from_quat(capture['level']['quaternion'])
    base = Rotation.from_quat(origin['quaternion'])
    rotations = Rotation.from_quat([row['quaternion'] for row in samples])
    if capture['coordinate_frame'] == 'legacy_rotated_z_180':
        local = np.diag([-1., -1., 1.])
        rotations = Rotation.from_matrix(local @ rotations.as_matrix() @ local.T)
    vertical = (rotations * base * reference.inv()).apply([0, 0, 1])
    _, _, horizontal = np.linalg.svd(vertical[:, :2], full_matrices=False)
    direction = horizontal[0]
    pitch = np.degrees(np.arctan2(vertical[:, :2] @ direction, vertical[:, 2]))
    home_vertical = (base * reference.inv()).apply([0, 0, 1])
    home_pitch = math.degrees(math.atan2(home_vertical[:2] @ direction, home_vertical[2]))
    offsets = np.asarray([row['ticks'] for row in samples], dtype=float) - origin['ticks']
    candidates = []
    for signs in product((-1, 1), repeat=2):
        motion = offsets @ (*signs, 1)
        span = float(motion @ motion)
        if span < 1:
            continue
        gain = float(motion @ (pitch - home_pitch)) / span
        if not .055 <= abs(gain) <= .14:
            continue
        rms = float(np.sqrt(np.mean((home_pitch + gain * motion - pitch) ** 2)))
        candidates.append((rms, signs, gain))
    if not candidates:
        return None
    rms, signs, gain = min(candidates)
    if rms > 3.:
        return None
    # C++ measures shoulder and elbow offsets from the exported home.
    shift = sum(sign * (new-old) for sign, new, old in zip(signs, home[1:3], origin['ticks'][:2]))
    return dict(signs=signs, wrist_zero_ticks=round(origin['ticks'][2] - home_pitch / gain) - shift,
                degrees_per_tick=abs(gain), rms_deg=rms)


def project(positions, plane):
    return (np.asarray(positions) - plane['origin_xyz_mm']) @ np.array(
        [plane['u_axis'], plane['v_axis']]).T


def smooth_limit(values, minimum, maximum):
    # One-tick soft saturation retains a smooth continuous command at both limits.
    bounded = minimum + np.logaddexp(0, values - minimum) - np.logaddexp(0, values - maximum)
    return np.clip(bounded, minimum, maximum)


def moving_fit(points, commands, query, bandwidth, ridge):
    delta = (points - np.asarray(query)[..., None, :]) / bandwidth
    u, v = np.moveaxis(delta, -1, 0)
    design = np.stack((np.ones_like(u), u, v, u*u, u*v, v*v), axis=-1)
    log_weights = -(u*u + v*v) / 2
    weights = np.exp(log_weights - log_weights.max(axis=-1, keepdims=True))
    weights /= weights.sum(axis=-1, keepdims=True)
    weighted = design.swapaxes(-1, -2) * weights[..., None, :]
    penalty = ridge * np.diag([0., .1, .1, 1., 1., 1.])
    coefficients = np.linalg.solve(weighted @ design + penalty, weighted @ commands)
    return coefficients[..., 0, :]


def automatic_reference(capture):
    return [capture['origin'].get('timestamp_us'), capture['level'].get('timestamp_us'),
            capture['samples'][-1]['timestamp_us'], capture['coordinate_frame']]


class PlaneInverse:
    def __init__(self, model):
        if model.get('version') not in (1, 2):
            raise ValueError('逆映射模型版本不受支持')
        self.model = model
        self.points = np.array([row['uv_mm'] for row in model['sources']])
        self.commands = np.array([row['commanded_ticks'] for row in model['sources']])
        domain = model['domain']
        self.halfspaces = [np.array(part['halfspaces']) for part in domain.get('parts', [domain])]
        self.anchors = {tuple(round(value, 8) for value in row['uv_mm']): row['command_ticks']
                        for row in domain.get('verified_points', [])}
        self.lo, self.hi = np.array(model['command_limits_ticks']).T

    def fit_commands(self, uv):
        params = self.model['mls']
        return moving_fit(self.points, self.commands, uv, params['gaussian_bandwidth_mm'], params['ridge'])


class PlaneLookup:
    """Precompute the planar MLS on a regular grid for continuous tracking."""

    def __init__(self, inverse, spacing=2.):
        low, high = np.asarray(inverse.model['domain']['bounds_uv_mm']).T
        self.low, self.spacing = low, spacing
        nu, nv = np.maximum(1, np.ceil((high - low) / spacing)).astype(int)
        grid = low + spacing * np.indices((nu + 1, nv + 1)).reshape(2, -1).T
        # Bound temporary MLS arrays on the board for dense calibration sets.
        batch = min(256, max(32, 100000 // len(inverse.points)))
        batches = [inverse.fit_commands(grid[i:i + batch]) for i in range(0, len(grid), batch)]
        values = np.concatenate(batches).reshape(nu + 1, nv + 1, 3)
        self.values = smooth_limit(values, inverse.lo, inverse.hi)


def rotate_xy(xy, angle):
    c, s = math.cos(angle), math.sin(angle)
    x, y = xy
    return np.array([c * x - s * y, s * x + c * y])


def corrected_yaw_pivot(model, pairs, samples):
    """Use repeat observations to correct the reference point's yaw lever arm."""
    reference = {row['timestamp_us']: row for row in samples}
    matched = [(row, reference[row['reference_timestamp_us']]) for row in pairs
               if 'mocap_timestamp_us' in row and row.get('reference_timestamp_us') in reference]
    if len(matched) < 8:
        return model
    rows = sorted(model['slices'], key=lambda row: row['command_ticks'])
    grid = [row['command_ticks'] for row in rows]
    degrees = [row['angle_deg'] for row in rows]
    home = model['reference']['origin']['fixed_ticks'][0]
    zero = np.radians(np.interp(home, grid, degrees))
    ticks = np.array([sample['command_ticks'][0] for _, sample in matched])
    angles = np.radians(np.interp(ticks, grid, degrees)) - zero
    if len(set(ticks)) < 4 or np.ptp(angles) < math.radians(15.):
        return model
    rotations = Rotation.from_rotvec(angles[:, None] * [0., 0., 1.]).as_matrix()[:, :2, :2]
    design = np.eye(2) - rotations
    measured = np.array([np.subtract(row['arm_xyz_mm'], sample['position'])[:2] for row, sample in matched])

    def fit(select):
        return least_squares(lambda value: (design[select] @ value - measured[select]).ravel(),
                             np.zeros(2), loss='soft_l1', f_scale=5.).x

    held_out = np.empty_like(measured)
    for tick in set(ticks):
        held = ticks == tick
        held_out[held] = design[held] @ fit(~held)
    before = float(np.sqrt(np.mean(np.sum(measured**2, axis=1))))
    after = float(np.sqrt(np.mean(np.sum((measured - held_out)**2, axis=1))))
    if after > min(10., .7 * before) or before < 5.:
        return model
    delta = fit(np.ones(len(ticks), dtype=bool))
    unrotated = rotate_xy(delta, -zero)
    tangent = np.asarray(model['plane']['u_axis'][:2])
    normal = np.array([-tangent[1], tangent[0]])
    along_change, offset_change = unrotated @ tangent, unrotated @ normal
    corrected = [dict(row, along_mm=row['along_mm'] - along_change,
                      offset_mm=row['offset_mm'] - offset_change,
                      plane_offset_mm=row['plane_offset_mm'] + np.asarray(row['normal_xy']) @ delta - offset_change)
                 for row in rows]
    return dict(model, pivot_xy_mm=(np.asarray(model['pivot_xy_mm']) + delta).tolist(), slices=corrected,
                pivot_correction=dict(delta_xy_mm=delta.tolist(), anchor_deg=math.degrees(zero), samples=len(ticks),
                                      original_rms_mm=before, held_out_rms_mm=after))


class SpaceInverse:
    def __init__(self, model, planar, lookup=None):
        self.model, self.planar = model, planar
        self.lookup = lookup
        rows = sorted(model['slices'], key=lambda row: row['angle_deg'])
        self.angles = np.radians([row['angle_deg'] for row in rows])
        self.yaw_ticks = PchipInterpolator(self.angles, [row['command_ticks'] for row in rows], extrapolate=False)
        self.pivot = np.asarray(model['pivot_xy_mm'])
        self.offsets = [row['offset_mm'] for row in rows]
        self.along = [row['along_mm'] for row in rows]
        self.height = [row['height_mm'] for row in rows]
        plane, target = model['plane'], planar.model['plane']
        self.tangent = np.array(plane['u_axis'][:2])
        self.vertical_scale = plane['v_axis'][2]
        basis = np.array([plane['u_axis'], plane['v_axis']])
        self.base_to_planar = basis @ np.array([target['u_axis'], target['v_axis']]).T
        self.reference_uv = project(np.asarray(plane['origin_xyz_mm']) + np.asarray(model['reference_uv_mm']) @ basis,
                                    target)
        self.fixed_ticks = model['reference']['origin']['fixed_ticks'][1:]
        signature = model['reference']['origin']['signature']
        self.ends = [[record[end]['ticks'] for end in ('left', 'right')] for record in signature[:4]]


class PoseTable:
    def __init__(self, samples, limits):
        # A repeated readback represents one table coordinate. Prefer the latest
        # measured pose, while preserving all measurements in the capture file.
        self.samples = {tuple(sample['ticks']): sample for sample in samples}
        self.dimension = len(limits)
        self.scale = np.maximum(1, np.ptp(limits, axis=1))
        self.lower = np.asarray(limits)[:, 0]
        self.mesh = None
        if len(self.samples) <= self.dimension:
            return
        rows = list(self.samples.values())
        points = (np.asarray(list(self.samples)) - self.lower) / self.scale
        if np.linalg.matrix_rank(points - points[0]) < self.dimension:
            return
        try:
            self.mesh = Delaunay(points)
        except QhullError:
            return
        self.positions = np.asarray([row['position'] for row in rows])
        self.quaternions = Rotation.from_quat([row['quaternion'] for row in rows]).as_quat()

    def lookup(self, ticks):
        exact = self.samples.get(tuple(ticks))
        if exact is not None:
            return {key: exact[key] for key in ('position', 'quaternion')}
        if self.mesh is None:
            return None
        point = (np.asarray(ticks) - self.lower) / self.scale
        simplex = self.mesh.find_simplex(point).item()
        if simplex < 0:
            return None
        transform = self.mesh.transform[simplex]
        weights = transform[:-1] @ (point - transform[-1])
        weights = np.r_[weights, 1 - weights.sum()].clip(0, 1)
        weights /= weights.sum()
        indices = self.mesh.simplices[simplex]
        quaternions = self.quaternions[indices]
        # Align equivalent q/-q representations before normalized blending.
        signs = np.where(quaternions @ quaternions[weights.argmax()] < 0, -1, 1)
        quaternion = (weights * signs) @ quaternions
        return dict(position=(weights @ self.positions[indices]).tolist(),
                    quaternion=(quaternion / np.linalg.norm(quaternion)).tolist())


def dense_reference_samples(samples, capture, planar, automatic):
    origin = capture['origin']
    base, *fixed = origin['fixed_ticks']
    static = [(capture['samples'][row['sample_index']], row['commanded_ticks'])
              for row in planar.model['sources'] if not row.get('supplemental')]
    extra = [(row, row['command_ticks']) for row in automatic['samples']] if automatic else []
    poses = {tuple(row['command_ticks']): row for row in samples}
    limits = [axis_bounds(record) for record in origin['signature'][:4]]
    for sample, commands in [*extra, *static]:
        goals = (base, *commands)
        if all(low <= tick <= high for tick, (low, high) in zip(goals, limits)):
            poses.setdefault(goals, dict(sample, command_ticks=list(goals), ticks=[base, *sample['ticks'], *fixed]))
    return list(poses.values())


def visual_yaw_model(model, record, samples):
    if record['model'].get('pose_source') != 'mocap':
        return model
    rejected = set(record.get('rejected_pairs', []))
    pairs = [row for i, row in enumerate(record['pairs']) if i not in rejected]
    return corrected_yaw_pivot(model, pairs, samples)


def xyz(value):
    if (not isinstance(value, list) or len(value) != 3
            or any(type(q) not in (int, float) or not -math.inf < q < math.inf for q in value)):
        raise ValueError('需要三个有限的 XYZ 坐标，单位 mm')
    try:
        return np.asarray(value, dtype=float)
    except OverflowError:
        raise ValueError('XYZ 数值超出可表示范围') from None


def depth_terms(points):
    x, y, z = np.moveaxis(points, -1, 0)
    return np.stack((x*x, y*y, z*z, x*y, x*z, y*z), axis=-1)


def validate_quadratic(correction):
    center = xyz(correction['center_mm'])
    radius = correction['radius_mm']
    bounds = np.asarray(correction['bounds_mm'], dtype=float)
    coefficients = np.asarray(correction['depth_mm'], dtype=float)
    if (type(radius) not in (int, float) or not 0 < radius < math.inf or bounds.shape != (3, 2)
            or coefficients.shape != (6,) or not np.all(np.isfinite(coefficients))
            or not np.all(np.isfinite(bounds)) or np.any(bounds[:, 0] >= bounds[:, 1])):
        raise ValueError('二次深度修正参数无效')
    corners = (np.array(list(product(*bounds))) - center) / radius
    derivative = coefficients[[4, 5, 2]] * [1., 1., 2.]
    z_slope = correction['scale'] + corners @ derivative / radius
    extent = np.max(np.abs(corners), axis=0)
    if (np.min(z_slope) < .35 or np.max(z_slope) > 2.5
            or depth_terms(extent) @ np.abs(coefficients) > 60.):
        raise ValueError('二次深度修正在标定范围内变化过大')


class VisionTransform:
    def __init__(self, model):
        self.frame_id = model['frame_id']
        if not isinstance(self.frame_id, str) or not self.frame_id:
            raise ValueError('视觉参考系标识无效')
        quat = model['rotation_xyzw']
        if not isinstance(quat, list) or len(quat) != 4 or not all(
                type(q) in (int, float) and -math.inf < q < math.inf for q in quat):
            raise ValueError('视觉旋转四元数格式无效')
        self.rotation = Rotation.from_quat(quat)
        self.translation = xyz(model['translation_mm'])
        self.correction = model.get('correction')
        if self.correction is not None:
            scale = self.correction.get('scale') if isinstance(self.correction, dict) else None
            if type(scale) not in (int, float) or not .5 <= scale <= 2.:
                raise ValueError('视觉尺度修正无效')
            if 'depth_mm' in self.correction:
                validate_quadratic(self.correction)

class VisionWorkspace:
    def __init__(self, model, space, feedback_table=None):
        self.space = space
        self.feedback_table = feedback_table
        self.tag_offset = xyz(model.get('tag_offset_body_mm', [0, 0, 0]))
        transform = self.transform = VisionTransform(model)
        self.origin = transform.translation
        camera_x, camera_y = transform.rotation.as_matrix()[:2, :2].T
        horizontal = camera_x if np.linalg.norm(camera_x) >= .1 else camera_y
        u = horizontal / np.linalg.norm(horizontal)
        self.axes = np.array([[*u, 0.], [-u[1], u[0], 0.], [0., 0., 1.]])
        self.camera_axes = transform.rotation.inv().apply(self.axes)
        low, high = self.coverage_bounds(space)
        self.step = max(2., math.ceil(max((high - low)[:2]) / 64))
        self.low = np.floor(low[:2] / self.step) * self.step
        self.size = np.maximum(1, np.ceil((high[:2] - self.low) / self.step)).astype(int)
        self.heights = [float(low[2]), float(high[2])]
        self.key = uuid4().hex

    def coverage_bounds(self, space):
        domain = space.planar.model['domain']
        uv = np.array(list(product(*domain['bounds_uv_mm'])))
        offsets = (uv - space.reference_uv) @ np.linalg.inv(space.base_to_planar)
        # Intermediate slice centroids vary linearly while their axes rotate.
        angles = np.concatenate([np.linspace(a, b, 1 + math.ceil((b - a) / .025))
                                 for a, b in zip(space.angles[:-1], space.angles[1:])])
        heading = angles + math.atan2(space.tangent[1], space.tangent[0])
        u = np.column_stack((np.cos(heading), np.sin(heading)))
        v = np.column_stack((-u[:, 1], u[:, 0]))
        along = np.interp(angles, space.angles, space.along)[:, None] + offsets[:, 0]
        normal = np.interp(angles, space.angles, space.offsets)
        xy = space.pivot + along[..., None] * u[:, None] + normal[:, None, None] * v[:, None]
        z = np.interp(angles, space.angles, space.height)[:, None] + offsets[:, 1] * space.vertical_scale
        points = (np.column_stack((xy.reshape(-1, 2), z.ravel())) - self.origin) @ self.axes.T
        # Pad the sampled X/Y bounds for the curvature between angle samples.
        padding = .025 * np.hypot(np.max(np.abs(along)), np.max(np.abs(normal)))
        margin = [padding, padding, 0.]
        return points.min(axis=0) - margin, points.max(axis=0) + margin

    def metadata(self):
        return dict(key=self.key, low_uv_mm=self.low.tolist(), size=self.size.tolist(),
                    step_mm=self.step, heights_mm=self.heights, axes_camera=self.camera_axes.tolist(),
                    metric_targets=True, yaw_pivot_correction=self.space.model.get('pivot_correction'))

    @cached_property
    def aircraft(self):
        return AircraftTarget(self)


class AircraftTarget:
    def __init__(self, workspace):
        self.workspace = workspace
        self.reference = workspace.space.model['reference']['origin']
        transform = workspace.transform
        scale = transform.correction['scale'] if transform.correction else 1.
        # The yaw fit gives an axis. Use the closest point to the standard
        # aircraft-to-arm line to locate the center along that axis.
        # The local depth polynomial is only used within its calibrated domain.
        aircraft = transform.rotation.apply(STANDARD_AIRCRAFT_TAG_MM) * scale + transform.translation
        direction = transform.rotation.apply(np.subtract(STANDARD_ARM_TAG_MM, STANDARD_AIRCRAFT_TAG_MM))
        horizontal = direction[:2] @ direction[:2]
        if horizontal < 1.:
            raise ValueError('标准 Tag 连线与旋转轴近乎平行，无法定位扇形中心')
        step = (workspace.space.pivot - aircraft[:2]) @ direction[:2] / horizontal
        center = np.array([*workspace.space.pivot, aircraft[2] + step * direction[2]])
        self.center = transform.rotation.inv().apply(center - transform.translation) / scale

        self.base_poses = None
        if workspace.feedback_table is not None:
            poses = list(workspace.feedback_table.samples.values())
            self.offsets = Rotation.from_quat([row['quaternion'] for row in poses]).apply(workspace.tag_offset)
            self.tag_positions = np.asarray([row['position'] for row in poses]) + self.offsets
            home = self.reference['fixed_ticks'][0]
            base_poses = [dict(row, ticks=row['ticks'][1:]) for row in poses if row['ticks'][0] == home]
            self.base_poses = PoseTable(base_poses, [axis_bounds(axis) for axis in self.reference['signature'][1:4]])
            slices = sorted(workspace.space.model['slices'], key=lambda row: row['command_ticks'])
            self.base_yaw = np.interp(home, [row['command_ticks'] for row in slices],
                                      [row['angle_deg'] for row in slices])


def feedback_table(record, capture, candidates):
    reference = record['reference']
    origin = reference['origin']
    rotation = Rotation.from_quat(origin['quaternion'])
    if reference['coordinate_frame'] == 'legacy_rotated_z_180':
        rotation = Rotation.from_matrix(np.diag([-1., -1., 1.])) * rotation
    base = origin['fixed_ticks'][0]
    sources = candidates + [dict(row, ticks=[base, *row['ticks']]) for row in capture['samples']]
    # The lookup is queried with inverse-model command ticks, while automatic
    # samples record readback ticks separately; key poses by the command ticks.
    poses = [dict(ticks=row.get('command_ticks', row['ticks'])[:4], position=row['position'],
                  quaternion=(Rotation.from_quat(row['quaternion']) * rotation).as_quat())
             for row in sources]
    poses.extend(dict(ticks=row['ticks'][:4], position=row['arm_xyz_mm'], quaternion=row['body_to_arm_xyzw'])
                 for i, row in enumerate(record['pairs'])
                 if i not in record.get('rejected_pairs', []) and 'mocap_timestamp_us' in row
                 and len(row.get('ticks', [])) >= 4)
    return PoseTable(poses, [axis_bounds(axis) for axis in origin['signature'][:4]])


def export_pose_table(table):
    if table is None:
        return None
    rows = list(table.samples.values())
    transforms = table.mesh.transform if table.mesh is not None else ()
    simplices = table.mesh.simplices if table.mesh is not None else ()
    return dict(lower=table.lower, scale=table.scale, ticks=list(table.samples),
                positions=[row['position'] for row in rows],
                quaternions=Rotation.from_quat([row['quaternion'] for row in rows]).as_quat() if rows else [],
                simplices=[dict(indices=s, transform=t) for s, t in zip(simplices, transforms)
                           if np.all(np.isfinite(t))])


def compile_workflow(bundle):
    if (bundle.get('format') != 'so-arm101-calibration' or bundle.get('version') != 1
            or bundle.get('mode') != 'real'):
        raise ValueError('请选择 Windows 导出的真机 SO-ARM101 工作流 JSON')
    name = bundle['name']
    if not isinstance(name, str) or not 1 <= len(name) <= 60 or not name.isprintable():
        raise ValueError('工作流名称无效')
    files = bundle['files']
    record, plane, yaw, capture = [files[key] for key in (
        'spatial.vision', 'spatial.inverse', 'spatial.yaw-space', 'spatial.static')]
    model = record['model']
    reference = dict(origin=capture['origin'], coordinate_frame=capture['coordinate_frame'])
    signature = reference['origin']['signature']
    saved = files['calibration']
    if isinstance(saved, dict) and 'joints' in saved:
        saved = saved['joints']
    if isinstance(saved, dict):
        saved = list(saved.values())
    if (model is None or not capture['complete'] or reference != record['reference']
            or reference != model['reference'] or reference != yaw['reference']
            or plane['coordinate_frame'] != reference['coordinate_frame']
            or plane['fixed_ticks'] != reference['origin']['fixed_ticks']
            or len(signature) != 6 or not isinstance(saved, list)):
        raise ValueError('视觉对齐、yaw、平面查表必须属于同一份已完成标定')
    servo_keys = ('id', 'servo')
    by_id = {axis['id']: axis for axis in saved if isinstance(axis, dict) and 'id' in axis}
    if any(any(axis[key] != by_id.get(axis['id'], {}).get(key) for key in servo_keys) for axis in signature):
        raise ValueError('舵机型号或配置与工作流中的查表参考不一致')
    gripper = by_id[6]
    close_tick, open_tick = (gripper[end]['ticks'] for end in ('left', 'right'))
    if close_tick == open_tick or any(
            type(tick) is not int or not 0 <= tick < 4096
            or not gripper['servo']['min_ticks'] <= tick <= gripper['servo']['max_ticks']
            for tick in (close_tick, open_tick)):
        raise ValueError('夹爪端点无效')
    dataset = files.get('spatial.yaw-slices', {})
    if dataset.get('extension') and (not dataset.get('complete') or dataset.get('reference') != reference
            or sorted(dataset['yaw_ticks']) != sorted(row['command_ticks'] for row in yaw['slices'])):
        raise ValueError('请先完成底座新增 Yaw 切片补采与拟合')
    samples = dataset['samples'] if dataset.get('complete') and dataset['reference'] == reference else []
    automatic = files.get('spatial.automatic')
    if automatic and automatic['reference'] != automatic_reference(capture):
        automatic = None
    if (not 2 <= len(yaw['slices']) <= 64 or len(capture['samples']) + len(samples)
            + len((automatic or {}).get('samples', [])) > 3500 or len(record['pairs']) > 256):
        raise ValueError('工作流的切片或样本数量超出支持范围')
    home = tracking_home(capture)
    level = fit_level_model(capture)
    if level is None:
        raise ValueError('无法拟合末端水平模型，请检查静态俯仰采样覆盖、水平参考及关节原点')
    low, high = axis_bounds(signature[3])
    if not low <= level['wrist_zero_ticks'] <= high:
        raise ValueError('水平原点超出腕部标定范围，请检查关节原点')
    planar = PlaneInverse(plane)
    bounds = np.asarray(plane['domain']['bounds_uv_mm'], dtype=float)
    if (bounds.shape != (2, 2) or not np.all(np.isfinite(bounds)) or np.any(np.abs(bounds) > 3000)
            or np.any(bounds[:, 0] >= bounds[:, 1]) or np.prod(np.ceil(np.diff(bounds) / 2) + 1) > 120000
            or not 6 <= len(planar.points) <= 3500):
        raise ValueError('平面网格尺寸或样本数量无效')
    has_offset = any(model.get('tag_offset_body_mm', []))
    needs_samples = has_offset or model.get('pose_source') == 'mocap'
    candidates = dense_reference_samples(samples, capture, planar, automatic) if needs_samples else []
    space = SpaceInverse(visual_yaw_model(yaw, record, candidates), planar)
    workspace = VisionWorkspace(model, space, feedback_table(record, capture, candidates) if has_offset else None)
    lookup = PlaneLookup(planar)
    aircraft = workspace.aircraft
    return dict(version=1, name=name, model_frame=model['frame_id'],
                rotation=workspace.transform.rotation.as_matrix(), origin=workspace.origin,
                correction=workspace.transform.correction, tag_offset=workspace.tag_offset,
                viewer_axes=workspace.axes, workspace=workspace.metadata(), center=aircraft.center,
                aircraft_offset_mm=AIRCRAFT_OFFSET_MM, default_yaw=home[0],
                pivot=space.pivot, tangent=space.tangent, vertical_scale=space.vertical_scale,
                reference_uv=space.reference_uv, base_to_planar=space.base_to_planar,
                yaw=dict(angles=space.angles, offsets=space.offsets, along=space.along, heights=space.height,
                         coefficients=space.yaw_ticks.c.T),
                plane=dict(low=lookup.low, spacing=lookup.spacing, shape=lookup.values.shape[:2],
                           grid=lookup.values.reshape(-1, 3), parts=planar.halfspaces,
                           anchors=[(*uv, *ticks) for uv, ticks in planar.anchors.items()]),
                servo=[dict(axis['servo'], calibrated_limits=axis_bounds(axis)) for axis in signature],
                fixed_ticks=space.fixed_ticks,
                home_ticks=home, level_model=level,
                gripper_close_ticks=close_tick, gripper_open_ticks=open_tick,
                mesh=export_pose_table(workspace.feedback_table),
                base_mesh=export_pose_table(aircraft.base_poses), base_yaw=getattr(aircraft, 'base_yaw', 0.))


def array_json(value):
    if isinstance(value, (np.ndarray, np.generic)):
        return value.tolist()
    raise TypeError(type(value).__name__)


def main():
    if os.name == 'posix':
        import resource
        import signal
        # The web service is bound to web_cpus; let the parser use every core.
        try:
            os.sched_setaffinity(0, set(range(os.cpu_count() or 1)))
        except (AttributeError, OSError):
            pass
        cpu_seconds = 120

        def timeout(signum, frame):
            os.write(2, f'工作流解析超时，已达到 {cpu_seconds} 秒 CPU 时间上限。请检查平面样本数和查表网格大小。\n'.encode())
            raise SystemExit(1)

        signal.signal(signal.SIGXCPU, timeout)
        resource.setrlimit(resource.RLIMIT_CPU, (cpu_seconds, cpu_seconds + 5))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('runtime_table', type=Path)
    args = parser.parse_args()
    try:
        with args.source.open(encoding='utf-8-sig') as source:
            built = compile_workflow(json.load(source))
        with args.runtime_table.open('w', encoding='utf-8') as target:
            json.dump(built, target, default=array_json, separators=(',', ':'), allow_nan=False)
    except (OSError, ValueError, KeyError, TypeError, AttributeError, IndexError,
            OverflowError, np.linalg.LinAlgError) as exc:
        parser.exit(1, f'导入失败：{exc}\n')


if __name__ == '__main__':
    main()
