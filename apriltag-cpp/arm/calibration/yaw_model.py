"""Fit measured yaw slices and reuse the existing planar inverse in XYZ."""

import math
from secrets import randbits

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.optimize import brentq, least_squares
from scipy.spatial.transform import Rotation

from kinematics import RAD_PER_TICK
from plane_inverse import project

MAX_SLICE_STEP = 2047
EPSILON = 1e-7
MIN_POINTS = 3


def yaw_grid(settings, record):
    pair, count = settings.get('range'), settings.get('count')
    if (not isinstance(pair, list) or len(pair) != 2
            or any(type(q) not in (int, float) for q in pair) or not 0 <= pair[0] < pair[1] <= 1):
        raise ValueError('yaw 归一化范围须满足 0 ≤ 下限 < 上限 ≤ 1')
    if type(count) is not int or count < 2:
        raise ValueError('至少需要两个 yaw 采样点')
    left, right = (record[end]['ticks'] for end in ('left', 'right'))
    low, high = sorted(left + q * (right - left) for q in pair)
    low, high = math.ceil(low - 1e-9), math.floor(high + 1e-9)
    if high - low + 1 < count:
        raise ValueError('yaw 范围不足以容纳指定点数')
    start, end = (low, high) if left < right else (high, low)
    ticks = np.rint(np.linspace(start, end, count)).astype(int)
    if np.max(np.abs(np.diff(ticks))) > MAX_SLICE_STEP:
        raise ValueError('相邻 yaw 指令相距过远，请增加采样点数')
    return ticks.tolist()


def point_spread(points):
    return np.linalg.svd(points - points.mean(axis=0), compute_uv=False)[-1] / math.sqrt(len(points))


def reference_points(planar, count):
    """Choose a well-spread random group of known poses and reuse it in every slice."""
    if type(count) is not int or count < MIN_POINTS:
        raise ValueError(f'每个切片至少须采 {MIN_POINTS} 个点')
    unique = {}
    for row in planar.model['sources']:
        ticks, uv = row['commanded_ticks'], row['uv_mm']
        if planar.contains(uv):
            unique[tuple(ticks)] = dict(uv_mm=uv, command_ticks=ticks)
    points = list(unique.values())
    if len(points) < count:
        raise ValueError('现有平面的独立实测点不足，请减少每片点数')
    uv = np.array([row['uv_mm'] for row in points])
    seed = randbits(64)
    rng = np.random.default_rng(seed)
    groups = (rng.choice(len(points), count, replace=False) for _ in range(64))
    selected = max(groups, key=lambda indices: point_spread(uv[indices]))
    if point_spread(uv[selected]) <= 1:
        raise ValueError('随机参考点接近共线，请增加每片点数')
    return seed, [points[index] for index in selected]


def rotate_xy(xy, angle):
    c, s = math.cos(angle), math.sin(angle)
    x, y = xy
    return np.array([c * x - s * y, s * x + c * y])


def slice_axes(tangent, angle):
    u = rotate_xy(tangent, angle)
    return u, np.array([-u[1], u[0]])


def fit_slice(reference_u, tangent, samples):
    xyz = np.array([row['position'] for row in samples])
    center = xyz.mean(axis=0)
    xy = xyz[:, :2] - center[:2]
    _, _, vectors = np.linalg.svd(xy, full_matrices=False)
    direction = vectors[0]
    along = xy @ direction
    if point_spread(np.column_stack((along, xyz[:, 2]))) <= 1:
        raise ValueError('实测点过于集中或接近共线，请增加每片点数')
    # Corresponding points on the base plane resolve the sign of the fitted line.
    if along @ (reference_u - reference_u.mean()) < 0:
        direction = -direction
    angle = math.atan2(tangent[0] * direction[1] - tangent[1] * direction[0], tangent @ direction)
    _, normal = slice_axes(tangent, angle)
    rms = float(np.sqrt(np.mean((xy @ normal) ** 2)))
    return angle, center, rms


def fit_yaw(dataset):
    reference = dataset['reference']
    plane = dataset['plane']
    uv = np.array([row['uv_mm'] for row in dataset['points']])
    tangent = np.array(plane['u_axis'][:2])
    groups = {goal: [] for goal in sorted(dataset['yaw_ticks'])}
    for sample in dataset['samples']:
        groups[sample['yaw_command_ticks']].append(sample)
    centers, measured_angles, rows = [], [], []
    for goal, samples in groups.items():
        if len(samples) != len(uv):
            raise ValueError(f'yaw {goal} ticks 的实测点不完整')
        indices = [row['point_index'] for row in samples]
        angle, center, rms = fit_slice(uv[indices, 0], tangent, samples)
        measured_angles.append(angle)
        centers.append(center)
        rows.append(dict(command_ticks=goal, feedback_ticks=float(np.median([row['ticks'][0] for row in samples])),
                         rms_mm=rms, samples=len(samples)))
    angles = np.unwrap(measured_angles)
    deltas = np.diff(angles)
    if not (np.all(deltas > EPSILON) or np.all(deltas < -EPSILON)):
        raise ValueError('实测 yaw 未随指令单调变化，请检查切片间距和动捕数据')
    anchor_tick = reference['origin']['fixed_ticks'][0]
    nearest = min(range(len(rows)), key=lambda i: abs(rows[i]['command_ticks'] - anchor_tick))
    expected = math.copysign(RAD_PER_TICK, deltas[0]) * (rows[nearest]['command_ticks'] - anchor_tick)
    angles += math.tau * round((expected - angles[nearest]) / math.tau)
    if abs(angles[-1] - angles[0]) >= math.tau:
        raise ValueError('实测 yaw 范围达到一整圈，无法构造单值指令映射')

    # A matching set of points gives the same centroid in the arm frame at each yaw.
    xy = np.array(centers)[:, :2]
    turns = Rotation.from_rotvec(angles[:, None] * [0., 0., 1.]).as_matrix()[:, :2, :2]
    offset = np.linalg.lstsq((turns - turns.mean(axis=0)).reshape(-1, 2),
                             (xy - xy.mean(axis=0)).ravel(), rcond=None)[0]
    pivot = (xy - turns @ offset).mean(axis=0)
    for row, angle, center in zip(rows, angles, centers):
        tangent_at_yaw, normal = slice_axes(tangent, angle)
        step = center[:2] - pivot
        row.update(angle_deg=math.degrees(angle), normal_xy=normal.tolist(),
                   plane_offset_mm=float(center[:2] @ normal), along_mm=float(step @ tangent_at_yaw),
                   offset_mm=float(step @ normal), height_mm=float(center[2]))
    return dict(version=3, reference=reference, plane=plane, reference_uv_mm=uv.mean(axis=0).tolist(),
                pivot_xy_mm=pivot.tolist(), settings=dataset['settings'], slices=rows)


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


def slice_roots(xy, tangent, angles, offsets):
    """Find intersections with planes whose angle and offset interpolate between samples."""
    radius = math.hypot(*xy)
    normal = np.array([-tangent[1], tangent[0]])
    heading = math.atan2(xy @ normal, xy @ tangent)
    for lo, hi, a, b in zip(angles[:-1], angles[1:], offsets[:-1], offsets[1:]):
        slope = (b - a) / (hi - lo)

        def residual(angle):
            return radius * math.sin(heading - angle) - (a + slope * (angle - lo))

        knots = [lo, hi]
        if radius > EPSILON and abs(slope) < radius:
            turning = math.acos(-slope / radius)
            for phase in (heading - turning, heading + turning):
                angle = phase + math.tau * math.ceil((lo - phase) / math.tau)
                if lo < angle < hi:
                    knots.append(angle)
        knots.sort()
        values = [residual(angle) for angle in knots]
        yield from (q for q, value in zip(knots, values) if abs(value) <= EPSILON)
        for left, right, p, q in zip(knots[:-1], knots[1:], values[:-1], values[1:]):
            if p * q < 0:
                yield brentq(residual, left, right)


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

    def planar_coordinates(self, target):
        xy = target[:2] - self.pivot
        for angle in slice_roots(xy, self.tangent, self.angles, self.offsets):
            u = rotate_xy(self.tangent, angle)
            du = xy @ u - np.interp(angle, self.angles, self.along)
            dv = (target[2] - np.interp(angle, self.angles, self.height)) / self.vertical_scale
            uv = self.reference_uv + np.array([du, dv]) @ self.base_to_planar
            if self.planar.contains(uv):
                yield angle, uv

    def query(self, xyz, current_yaw):
        if (not isinstance(xyz, list) or len(xyz) != 3
                or any(type(value) not in (int, float) or not -math.inf < value < math.inf for value in xyz)):
            raise ValueError('请提供相对当前标定原点的三个有限 XYZ 坐标，单位 mm')
        try:
            target = np.asarray(xyz, dtype=float)
        except OverflowError:
            raise ValueError('XYZ 数值超出可表示范围') from None
        candidates = []
        for angle, uv in self.planar_coordinates(target):
            tick = float(self.yaw_ticks(angle))
            candidates.append((abs(tick - current_yaw), tick, angle, uv))
        if not candidates:
            raise ValueError('XYZ 超出已标定的三维可查询范围')
        _, yaw_tick, angle, uv = min(candidates, key=lambda row: row[:2])
        commands = self.lookup.commands(uv) if self.lookup else self.planar.query(uv)['command_ticks']
        ticks = [round(yaw_tick), *commands]
        return dict(relative_xyz_mm=xyz, base_uv_mm=uv.tolist(), yaw_deg=math.degrees(angle),
                    joint_ids=[1, 2, 3, 4], command_ticks=ticks,
                    normalized=[(q - a) / (b - a) for q, (a, b) in zip(ticks, self.ends)],
                    fixed_joint_ids=[5, 6], fixed_ticks=self.fixed_ticks)
