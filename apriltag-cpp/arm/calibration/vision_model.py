"""Rigid registration and visual coordinates to servo commands."""

import math
from functools import cached_property, lru_cache
from itertools import product
from uuid import uuid4

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from mocap_motion import axis_bounds
from plane_inverse import PlaneInverse, PlaneLookup, automatic_reference
from pose_table import PoseTable
from yaw_model import SpaceInverse, corrected_yaw_pivot

MIN_PAIRS = 5
MIN_SPREAD_MM = 5.
MAX_RMS_MM = 5.
MAX_ERROR_MM = 10.
MIN_VALIDATION_PAIRS = 12
MIN_QUADRATIC_PAIRS = 24
STANDARD_ARM_TAG_MM = (-67.723, 42.160, 242.690)
STANDARD_AIRCRAFT_TAG_MM = (52.447, 55.730, 277.496)
AIRCRAFT_OFFSET_MM = math.dist(STANDARD_ARM_TAG_MM, STANDARD_AIRCRAFT_TAG_MM)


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


def rigid_rotation(source, target):
    u, _, vt = np.linalg.svd(source.T @ target)
    sign = np.linalg.det(vt.T @ u.T)
    return Rotation.from_matrix(vt.T @ np.diag([1., 1., sign]) @ u.T)


def fit_vision(pairs, known_offset=None, *, enforce=True):
    if len(pairs) < MIN_PAIRS:
        raise ValueError(f'至少需要 {MIN_PAIRS} 个稳定配对点')
    camera = np.array([row['vision_xyz_mm'] for row in pairs])
    arm = np.array([row['arm_xyz_mm'] for row in pairs])
    orientations = Rotation.from_quat([row['body_to_arm_xyzw'] for row in pairs]).as_matrix()
    source, target = camera - camera.mean(axis=0), arm - arm.mean(axis=0)
    if np.linalg.svd(source, compute_uv=False)[1] / np.sqrt(len(pairs)) < MIN_SPREAD_MM:
        raise ValueError('配对点过于集中或近共线，请尝试更分散的邻近位置')
    axes = orientations - orientations.mean(axis=0)
    if known_offset is not None:
        offset = xyz(known_offset)
        rotation = rigid_rotation(source, target + axes @ offset)
    else:
        initial = rigid_rotation(source, target)

        def residual(parameters):
            rotated = Rotation.from_rotvec(parameters[:3]).apply(source)
            return (rotated - target - axes @ parameters[3:]).ravel()

        solution = least_squares(residual, np.r_[initial.as_rotvec(), [0., 0., 0.]], max_nfev=150)
        if not solution.success:
            raise ValueError(f'视觉安装偏移拟合未收敛（{solution.nfev} 次求值），请检查动捕原点及底座是否平移')
        jacobian = solution.jac
        norms = np.linalg.norm(jacobian, axis=0)
        if (np.any(norms < 1e-6)
                or np.linalg.svd(jacobian / norms, compute_uv=False)[-1] < .02
                or np.linalg.svd(axes.reshape(-1, 3), compute_uv=False)[-1] < .08):
            raise ValueError('姿态变化不足以估计 tag 安装偏移，请使用更多不同姿态或填写已知偏移')
        rotation, offset = Rotation.from_rotvec(solution.x[:3]), solution.x[3:]
    tag_arm = arm + orientations @ offset
    translation = tag_arm.mean(axis=0) - rotation.apply(camera.mean(axis=0))
    errors = np.linalg.norm(rotation.apply(camera) + translation - tag_arm, axis=1)
    rms, worst = float(np.sqrt(np.mean(errors**2))), float(errors.max())
    if enforce and (rms > MAX_RMS_MM or worst > MAX_ERROR_MM):
        raise ValueError(f'视觉配对误差过大，RMS {rms:.1f} mm，最大 {worst:.1f} mm')
    return dict(rotation_xyzw=rotation.as_quat().tolist(), translation_mm=translation.tolist(),
                tag_offset_body_mm=offset.tolist(), rms_mm=rms, max_error_mm=worst,
                residuals_mm=errors.tolist(), pair_count=len(pairs))


def depth_terms(points):
    x, y, z = np.moveaxis(points, -1, 0)
    return np.stack((x*x, y*y, z*z, x*y, x*z, y*z), axis=-1)


def corner_rays(pairs):
    optics = pairs[0]['optics']
    if not isinstance(optics, dict) or not optics.get('calibrated'):
        raise ValueError('姿态联合拟合需要已标定相机内参')
    for key in ('fx','fy','cx','cy','tag_size_m','width','height'):
        value = optics.get(key)
        if type(value) not in (int,float) or not np.isfinite(value) or value <= 0:
            raise ValueError('缺少有效的相机内参或 Tag 尺寸')
    dist = optics.get('distortion')
    if not isinstance(dist, list) or len(dist) != 5 or not all(
            type(x) in (int,float) and np.isfinite(x) for x in dist):
        raise ValueError('畸变参数无效')
    if not all(row.get('optics') == optics and row.get('resolution') == [optics['width'], optics['height']]
               for row in pairs):
        raise ValueError('相机内参或分辨率发生变化')
    pixels = np.asarray([row['corners_px'] for row in pairs], dtype=float)
    if pixels.shape != (len(pairs),4,2) or not np.isfinite(pixels).all():
        raise ValueError('需要四个有效的 Tag 角点')
    focal = np.array([optics['fx'], optics['fy']])
    distorted = (pixels - [optics['cx'], optics['cy']])/focal
    rays = distorted.copy()
    k1, k2, p1, p2, k3 = optics['distortion']
    for _ in range(12):
        x, y = np.moveaxis(rays, -1, 0)
        r2 = x*x + y*y
        radial = 1 + r2*(k1 + r2*(k2 + r2*k3))
        tangent = np.stack([2*p1*x*y + p2*(r2+2*x*x), p1*(r2+2*y*y) + 2*p2*x*y], axis=-1)
        rays = (distorted-tangent)/radial[..., None]
    if not np.all(np.isfinite(rays)):
        raise ValueError('角点去畸变失败')
    return rays


def fit_pose_model(pairs, known_offset):
    """Fit camera extrinsics and a single rigid square in the measured body frame."""
    rays = corner_rays(pairs)
    camera = np.array([r['vision_xyz_mm'] for r in pairs])
    arm = np.array([r['arm_xyz_mm'] for r in pairs])
    body = Rotation.from_quat([r['body_to_arm_xyzw'] for r in pairs])
    axes = body.as_matrix()
    initial = fit_vision(pairs, known_offset, enforce=False)
    rot = Rotation.from_quat(initial['rotation_xyzw'])
    side = pairs[0]['optics']['tag_size_m']*1000.
    square = np.array([[-1,-1,0],[1,-1,0],[1,1,0],[-1,1,0]])*(side/2)
    # Approximate the two in-plane axes from the observed corner order.
    xy = (rays-rays.mean(axis=1, keepdims=True))*camera[:,None,2:]
    approx = np.concatenate([xy, np.zeros_like(xy[...,:1])], axis=2)
    local = approx @ rot.as_matrix().T @ axes
    mount = rigid_rotation(square, local.mean(axis=0))
    center = camera.mean(axis=0)
    if np.linalg.svd(camera-center, compute_uv=False)[-1]/np.sqrt(len(camera)) < MIN_SPREAD_MM:
        raise ValueError('视觉采样覆盖不足以估计二次深度项')
    radius = np.linalg.norm(camera-center, axis=1).max()
    terms = depth_terms((camera-center)/radius)
    start = np.r_[rot.as_rotvec(), initial['translation_mm'], mount.as_rotvec(),
                  initial['tag_offset_body_mm'] if known_offset is None else [], 1., np.zeros(6)]

    def errors(params):
        rotation = Rotation.from_rotvec(params[:3])
        tag = Rotation.from_rotvec(params[6:9])
        offset = params[9:12] if known_offset is None else np.asarray(known_offset)
        target = arm + axes @ offset
        predicted = (target - params[3:6]) @ rotation.as_matrix()
        corners = predicted[:,None,:] + tag.apply(square) @ axes.transpose(0,2,1) @ rotation.as_matrix()
        corrected = camera*params[-7]
        corrected[:,2] += terms @ params[-6:]
        return corrected-predicted, corners[:,:,:2]-rays*corners[:,:,2:], offset

    def objective(params):
        xyz_error, ray_error, _ = errors(params)
        # Four corner rays per center. Divide by sqrt(4) for equal per-pose weight.
        return np.r_[xyz_error.ravel(), .5*ray_error.ravel(), .12*params[-6:]]

    lower, upper = np.full_like(start, -np.inf), np.full_like(start, np.inf)
    lower[-7], upper[-7] = .5, 2.
    optimum = least_squares(objective, start, bounds=(lower, upper), max_nfev=150)
    if not optimum.success:
        raise ValueError('姿态联合拟合未收敛')
    params = optimum.x
    residuals, reprojection, offset = errors(params)
    correction = dict(scale=float(params[-7]), center_mm=center.tolist(), radius_mm=float(radius),
                      depth_mm=params[-6:].tolist(), bounds_mm=np.column_stack((camera.min(axis=0),camera.max(axis=0))).tolist())
    validate_quadratic(correction)
    distances = np.linalg.norm(residuals, axis=1)
    return dict(rotation_xyzw=Rotation.from_rotvec(params[:3]).as_quat().tolist(),
                translation_mm=params[3:6].tolist(), tag_offset_body_mm=offset.tolist(),
                tag_rotation_body_xyzw=Rotation.from_rotvec(params[6:9]).as_quat().tolist(),
                corner_rms_mm=float(np.sqrt(np.mean(np.sum(reprojection**2,axis=2)))),
                rms_mm=float(np.sqrt(np.mean(distances**2))), max_error_mm=float(distances.max()),
                residuals_mm=distances.tolist(), pair_count=len(pairs), correction=correction)


def fit_camera_model(pairs, known_offset, kind):
    if kind == 'mocap_pose':
        return fit_pose_model(pairs, known_offset)
    rigid = fit_vision(pairs, known_offset, enforce=False)
    if kind == 'rigid':
        return rigid
    camera = np.asarray([row['vision_xyz_mm'] for row in pairs])
    arm = np.asarray([row['arm_xyz_mm'] for row in pairs])
    axes = Rotation.from_quat([row['body_to_arm_xyzw'] for row in pairs]).as_matrix()
    center = camera.mean(axis=0)
    radius = max(np.linalg.norm(camera - center, axis=1).max(), 1.)
    quadratic = kind == 'quadratic_depth'
    terms = depth_terms((camera - center) / radius)
    if quadratic and np.linalg.svd(camera - center, compute_uv=False)[-1] / np.sqrt(len(pairs)) < MIN_SPREAD_MM:
        raise ValueError('视觉采样覆盖不足以估计二次深度项')
    auto_offset = known_offset is None
    start = np.r_[Rotation.from_quat(rigid['rotation_xyzw']).as_rotvec(), 1.,
                  rigid['tag_offset_body_mm'] if auto_offset else [], np.zeros(6) if quadratic else []]

    def pose(parameters):
        rotation = Rotation.from_rotvec(parameters[:3])
        corrected = camera * parameters[3]
        if quadratic:
            corrected[:, 2] += terms @ parameters[-6:]
        offset = parameters[4:7] if auto_offset else np.asarray(known_offset)
        target = arm + axes @ offset
        translation = (target - rotation.apply(corrected)).mean(axis=0)
        return rotation, translation, offset, rotation.apply(corrected) + translation - target

    def objective(parameters):
        residual = pose(parameters)[-1].ravel()
        return np.r_[residual, .12 * parameters[-6:]] if quadratic else residual

    limits = np.full(len(start), np.inf)
    lower, upper = -limits, limits.copy()
    lower[3], upper[3] = .5, 2.
    optimum = least_squares(objective, start, bounds=(lower, upper), max_nfev=150)
    if not optimum.success:
        raise ValueError('相机修正拟合未收敛')
    parameters = optimum.x
    rotation, translation, offset, residuals = pose(parameters)
    correction = dict(scale=float(parameters[3]))
    if quadratic:
        correction.update(center_mm=center.tolist(), radius_mm=float(radius), depth_mm=parameters[-6:].tolist(),
                          bounds_mm=np.column_stack((camera.min(axis=0), camera.max(axis=0))).tolist())
        validate_quadratic(correction)
    errors = np.linalg.norm(residuals, axis=1)
    return dict(rotation_xyzw=rotation.as_quat().tolist(), translation_mm=translation.tolist(),
                tag_offset_body_mm=offset.tolist(), rms_mm=float(np.sqrt(np.mean(errors**2))),
                max_error_mm=float(errors.max()), residuals_mm=errors.tolist(), pair_count=len(pairs),
                correction=correction)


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


def corrected_camera(camera, correction):
    if not correction:
        return camera
    result = camera * correction['scale']
    if 'depth_mm' in correction:
        points = (camera - correction['center_mm']) / correction['radius_mm']
        result[..., 2] += depth_terms(points) @ correction['depth_mm']
    return result


def error_trends(pairs, vectors):
    '''Bin out-of-fold prediction minus truth in camera axes, never training residuals.'''
    camera = np.asarray([row['vision_xyz_mm'] for row in pairs])
    axes = {'depth': camera[:, 2]}
    if all(row.get('corners_px') is not None and row.get('resolution') for row in pairs):
        pixels = np.mean([row['corners_px'] for row in pairs], axis=1)
        center = np.array([[row['optics']['cx'], row['optics']['cy']] if row.get('optics')
                           else np.asarray(row['resolution']) / 2 for row in pairs])
        axes.update(u=pixels[:, 0], v=pixels[:, 1], radius=np.linalg.norm(pixels-center, axis=1))
    if all('origin_pitch_deg' in row for row in pairs):
        axes['pitch'] = np.array([row['origin_pitch_deg'] for row in pairs])
    result = {}
    for name, values in axes.items():
        if np.ptp(values) < 1e-6:
            continue
        edges = np.linspace(values.min(), values.max(), min(8, len(pairs)//6)+1)
        groups = np.searchsorted(edges[1:-1], values, side='right')
        bins = []
        for i, (lo, hi) in enumerate(zip(edges, edges[1:])):
            block = vectors[groups == i]
            item = dict(lo=float(lo), hi=float(hi), n=len(block))
            if len(block):
                item.update(bias=block.mean(axis=0).tolist(),
                            rms=float(np.sqrt(np.mean(np.sum(block**2, axis=1)))))
            bins.append(item)
        result[name] = bins
    return result


def validate_vision_models(pairs, known_offset=None):
    """Compare held-out errors on the same four spatial blocks."""
    camera = np.asarray([row['vision_xyz_mm'] for row in pairs])
    arm = np.asarray([row['arm_xyz_mm'] for row in pairs])
    orientations = Rotation.from_quat([row['body_to_arm_xyzw'] for row in pairs]).as_matrix()
    principal = np.linalg.svd(camera - camera.mean(axis=0), full_matrices=False)[2][0]
    folds = np.array_split(np.argsort(camera @ principal), 4)
    report, selected = {}, None
    kinds = ['rigid', 'similarity']
    if len(pairs) >= MIN_QUADRATIC_PAIRS:
        kinds.append('quadratic_depth')
        if all(row.get('optics') and 'corners_px' in row and 'mocap_timestamp_us' in row for row in pairs):
            kinds.append('mocap_pose')
    for kind in kinds:
        try:
            model = fit_camera_model(pairs, known_offset, kind)
            vectors = np.empty((len(pairs), 3))
            for held in folds:
                train = [row for i, row in enumerate(pairs) if i not in held]
                fit = fit_camera_model(train, known_offset, kind)
                corrected = corrected_camera(camera[held], fit.get('correction'))
                predicted = Rotation.from_quat(fit['rotation_xyzw']).apply(corrected) + fit['translation_mm']
                target = arm[held] + orientations[held] @ fit['tag_offset_body_mm']
                vectors[held] = Rotation.from_quat(fit['rotation_xyzw']).inv().apply(predicted - target)
            errors = np.linalg.norm(vectors, axis=1)
        except (ValueError, np.linalg.LinAlgError) as exc:
            report[kind] = {'error': str(exc)}
            continue
        rms, worst = float(np.sqrt(np.mean(errors**2))), float(errors.max())
        report[kind] = dict(rms_mm=rms, max_error_mm=worst, fit_rms_mm=model['rms_mm'],
                            fit_max_error_mm=model['max_error_mm'], trends=error_trends(pairs, vectors),
                            residuals_mm=np.minimum(errors, model['residuals_mm']).tolist())
        if kind == 'mocap_pose':
            report[kind].update(corner_rms_mm=model['corner_rms_mm'],
                                tag_offset_body_mm=model['tag_offset_body_mm'],
                                tag_rotation_body_xyzw=model['tag_rotation_body_xyzw'])
        if (rms <= MAX_RMS_MM and worst <= MAX_ERROR_MM
                and model['rms_mm'] <= MAX_RMS_MM and model['max_error_mm'] <= MAX_ERROR_MM
                and (selected is None or (kind == 'mocap_pose' and rms < selected['validation']['rms_mm']))):
            selected = dict(model, kind=kind, validation=report[kind])
    return selected, report


def isolated_pair(pairs, validation):
    residuals = [score['residuals_mm'] for score in validation.values() if 'residuals_mm' in score]
    if not residuals:
        return None
    # Require an isolated discrepancy in both the full fit and the held-out fits,
    # across all viable models. A spatial cluster of errors can be model bias.
    consensus = np.min(residuals, axis=0)
    typical = np.median(consensus)
    deviation = 1.4826 * np.median(np.abs(consensus - typical))
    cutoff = max(1.25 * MAX_ERROR_MM, 2.5 * typical, typical + 4. * deviation)
    positions = np.array([pair['arm_xyz_mm'] for pair in pairs])
    for i in np.argsort(-consensus):
        if consensus[i] <= cutoff:
            break
        distances = np.linalg.norm(positions - positions[i], axis=1)
        neighbors = (distances > 0.) & (distances <= 55.)
        if np.count_nonzero(neighbors) >= 2 and np.max(consensus[neighbors]) < .6 * consensus[i]:
            return int(i)
    return None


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

    def metric_xyz(self, coordinates, frame_id=None):
        if frame_id is not None and frame_id != self.frame_id:
            raise ValueError(f'视觉参考系与标定不一致，预期 {self.frame_id}')
        camera = xyz(coordinates)
        if self.correction and 'bounds_mm' in self.correction:
            low, high = np.asarray(self.correction['bounds_mm']).T
            if np.any(camera < low) or np.any(camera > high):
                raise ValueError('视觉坐标超出二次深度修正覆盖范围')
        return corrected_camera(camera, self.correction)

    def arm_xyz(self, coordinates, frame_id=None):
        return (self.rotation.apply(self.metric_xyz(coordinates, frame_id)) + self.translation).tolist()


class VisionWorkspace:
    """Render a gravity-aligned slice in a coordinate frame centered on the camera."""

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
        self.slice_at = lru_cache(maxsize=16)(self.slice_at)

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

    def arm_xyz(self, uvh):
        return (xyz(uvh) @ self.axes + self.origin).tolist()

    def project_arm(self, point):
        return ((np.asarray(point) - self.origin) @ self.axes.T).tolist()

    def reference_from_tag(self, tag_arm, ticks):
        if not np.any(self.tag_offset):
            return self.project_arm(tag_arm)
        if self.feedback_table is None or ticks is None:
            return None
        pose = self.feedback_table.lookup(ticks)
        if pose is None:
            return None
        offset = Rotation.from_quat(pose['quaternion']).apply(self.tag_offset)
        return self.project_arm(np.subtract(tag_arm, offset))

    def slice_at(self, height):
        if not self.heights[0] <= height <= self.heights[1]:
            raise ValueError('高度超出已标定的三维范围')
        cols, rows = self.size
        # Each blue cell represents a center accepted by the same inverse as tracking.
        uv = self.low + (np.indices((rows, cols))[::-1].reshape(2, -1).T + .5) * self.step
        points = np.column_stack((uv, np.full(len(uv), height))) @ self.axes + self.origin
        mask = [next(self.space.planar_coordinates(point), None) is not None for point in points]
        return dict(key=self.key, height_mm=height, mask=np.array(mask, dtype=int).reshape(rows, cols).tolist())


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

    def target(self, position, extension=(AIRCRAFT_OFFSET_MM, 0., 0.)):
        length, angle, height = extension
        position = np.asarray(position, dtype=float)
        if (position.shape != (3,) or not np.isfinite(position).all() or np.abs(position).sum() > 1e5
                or not all(math.isfinite(v) for v in extension) or length < 0):
            raise ValueError('飞机 Tag 或追踪偏移无效')
        if not (length or angle or height):
            return position.tolist()
        rotation = self.workspace.transform.rotation
        delta = rotation.apply(position - self.center)
        radius = math.hypot(delta[0], delta[1])
        if length:
            if radius <= 1e-7 or radius + 1e-7 < length:
                raise ValueError('飞机 Tag 到转轴的水平距离小于 XY 外伸量')
            delta[:2] *= max(0., 1. - length / radius)
        delta[2] -= height
        delta = Rotation.from_euler('z', -angle, degrees=True).apply(delta)
        target = self.center + rotation.inv().apply(delta)
        if not np.isfinite(target).all() or np.abs(target).sum() > 1e5:
            raise ValueError('追踪目标坐标无效')
        return target.tolist()

    def mounting_offset(self, result):
        ticks = result['command_ticks']
        pose = self.workspace.feedback_table.lookup(ticks)
        if pose is not None:
            return Rotation.from_quat(pose['quaternion']).apply(self.workspace.tag_offset)
        # The full table is sparse between yaw slices. The three planar joints
        # have a denser home slice, which can be rotated by the calibrated yaw.
        pose = self.base_poses.lookup(ticks[1:])
        if pose is not None:
            yaw = Rotation.from_euler('z', result['yaw_deg'] - self.base_yaw, degrees=True)
            return (yaw * Rotation.from_quat(pose['quaternion'])).apply(self.workspace.tag_offset)
        return None

    def query(self, target, frame_id, current_yaw, previous_offset):
        workspace = self.workspace
        point = workspace.transform.arm_xyz(target, frame_id)
        if not np.any(workspace.tag_offset):
            return workspace.space.query(point, current_yaw), None

        # Estimate the virtual Tag's orientation at the commanded pose, using
        # the previous frame or a nearby calibrated Tag position as a seed.
        for offset in self.mounting_seeds(point, previous_offset):
            for _ in range(12):
                try:
                    result = workspace.space.query(np.subtract(point, offset).tolist(), current_yaw)
                except ValueError:
                    break
                measured = self.mounting_offset(result)
                if measured is None:
                    break
                if np.linalg.norm(measured - offset) <= .5:
                    return result, measured
                offset = offset + .6 * (measured - offset)
        raise ValueError('飞机目标超出可查范围，或该位置无法估计 Tag 安装偏移')

    def mounting_seeds(self, point, previous_offset):
        if previous_offset is not None:
            yield previous_offset
        nearest = np.argsort(np.linalg.norm(self.tag_positions - point, axis=1))[:3]
        yield from self.offsets[nearest]


class VisionLookup:
    """Compose an exported rigid transform with the existing yaw and plane lookup."""

    def __init__(self, model, yaw_model, planar):
        if (model.get('reference') != yaw_model['reference']
                or planar.model['coordinate_frame'] != yaw_model['reference']['coordinate_frame']
                or planar.model['fixed_ticks'] != yaw_model['reference']['origin']['fixed_ticks']):
            raise ValueError('视觉、yaw 与平面模型需要属于同一个机械臂参考系')
        self.transform = VisionTransform(model)
        self.space = SpaceInverse(yaw_model, planar, PlaneLookup(planar))

    @classmethod
    def from_workflow(cls, bundle):
        try:
            files = bundle['files']
            record = files['spatial.vision']
            model = record['model']
            yaw = files['spatial.yaw-space']
            plane = files['spatial.inverse']
        except (KeyError, TypeError) as exc:
            raise ValueError('工作流缺少视觉、yaw 或平面模型') from exc
        if model is None:
            raise ValueError('工作流尚未完成视觉对齐')
        planar = PlaneInverse(plane)
        capture, dataset = files.get('spatial.static'), files.get('spatial.yaw-slices')
        if (capture and capture.get('complete') and dataset and dataset.get('complete')
                and dataset['reference'] == yaw['reference'] == model.get('reference')
                and model.get('pose_source') == 'mocap'):
            automatic = files.get('spatial.automatic')
            if automatic and automatic['reference'] != automatic_reference(capture):
                automatic = None
            candidates = dense_reference_samples(dataset['samples'], capture, planar, automatic)
            yaw = visual_yaw_model(yaw, record, candidates)
        return cls(model, yaw, planar)

    def query(self, coordinates, current_yaw, frame_id=None):
        point = self.transform.arm_xyz(coordinates, frame_id)
        return self.space.query(point, current_yaw)
