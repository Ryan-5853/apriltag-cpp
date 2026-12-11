"""Identify revolute-joint screw axes at the captured home pose."""

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

RAD_PER_TICK = 2 * np.pi / 4096
LOCAL = np.diag([-1., -1., 1.])


def relative_pose(position, quaternion, origin, *, basis=LOCAL):
    position = np.asarray(position) - origin['position']
    rotation = Rotation.from_quat(quaternion) * Rotation.from_quat(origin['quaternion']).inv()
    if basis is None:
        return position, rotation
    return basis @ position, Rotation.from_matrix(basis @ rotation.as_matrix() @ basis.T)


def forward(model, angles):
    correction = model.get('correction') if isinstance(model, dict) else None
    axes = model['axes'] if isinstance(model, dict) else model
    rotation = Rotation.identity()
    position = np.zeros(3)
    for (axis, center), angle in zip(axes, angles):
        turn = Rotation.from_rotvec(np.asarray(axis) * angle)
        position += rotation.apply(center - turn.apply(center))
        rotation = rotation * turn
    if correction:
        rotation = rotation * Rotation.from_rotvec(correction_vector(correction, np.asarray(angles) / RAD_PER_TICK))
    interpolation = model.get('interpolation') if isinstance(model, dict) else None
    if interpolation:
        delta = residual_kernel(np.asarray(angles) / RAD_PER_TICK, interpolation['points'],
                                interpolation['radius']) @ np.asarray(interpolation['weights'])
        position += delta[:3]
        rotation = rotation * Rotation.from_rotvec(delta[3:])
    return position, rotation


def residual_kernel(points, centers, radius):
    distance = np.linalg.norm(np.asarray(points)[..., None, :] - centers, axis=-1) / radius
    return np.maximum(0., 1 - distance) ** 4 * (4 * distance + 1)


def correction_vector(correction, ticks):
    delta = np.asarray(ticks) - correction['center']
    axis = correction['axis']
    along = delta[axis] / correction['radius']
    delta[axis] = 0
    # Compact support suppresses extrapolation off the measured sweep.
    weight = max(0., 1 - (along / 1.5) ** 2) ** 2
    weight *= max(0., 1 - (np.linalg.norm(delta) / 100) ** 2) ** 2
    weight *= min(1., np.linalg.norm(ticks) / 50)
    return weight * np.polynomial.polynomial.polyval(along, correction['coefficients'])


def pose_residual(model, sample, home):
    position, rotation = forward(model, (np.asarray(sample['ticks']) - home) * RAD_PER_TICK)
    return (float(np.linalg.norm(position - sample['position'])),
            (rotation.inv() * Rotation.from_quat(sample['quaternion'])).as_rotvec())


def refinement_model(baseline, profile, center, axis, radius, original, home):
    grouped = {}
    for sample in profile:
        grouped.setdefault(sample['level'], []).append(sample)
    complete = {level: visits for level, visits in grouped.items()
                if len({sample['visit'] for sample in visits}) >= 2}
    # Keep alternating requested positions entirely outside the fit.
    training = [visits for level, visits in complete.items() if level % 2 == 0]
    testing = [s for level, visits in complete.items() if level % 2 for s in visits]
    if len(training) < 5 or len({sample['level'] for sample in testing}) < 3:
        raise ValueError('复测覆盖不足，需要至少 5 个拟合点和 3 个留出点各完成两轮有效采集')
    points = np.array([np.mean([s['ticks'] for s in visits], axis=0) for visits in training])
    x = (points[:, axis] - center[axis]) / radius
    if np.ptp(x) < 1 or len(np.unique(np.round(x, 1))) < 5:
        raise ValueError('五个拟合点的实际关节位置过近，局部多项式无法验证')
    target = np.array([np.mean([pose_residual(baseline, s, home)[1] for s in visits], axis=0)
                       for visits in training])
    design = np.polynomial.polynomial.polyvander(x, 3)
    off_axis = (points - center).copy()
    off_axis[:, axis] = 0
    weight = np.maximum(0, 1 - (x / 1.5) ** 2)**2
    weight *= np.maximum(0, 1 - (np.linalg.norm(off_axis, axis=1) / 100) ** 2)**2
    weight *= np.minimum(1, np.linalg.norm(points - home, axis=1) / 50)
    design *= weight[:, None]
    coefficients = np.linalg.solve(design.T @ design + np.diag([.001, .01, .05, .15]), design.T @ target)
    candidate = dict(axes=baseline['axes'], correction=dict(
        axis=axis, center=(np.asarray(center) - home).tolist(), radius=radius, coefficients=coefficients.tolist()))
    validation = original + testing
    errors = [pose_residual(candidate, sample, home) for sample in validation]
    before = [np.linalg.norm(pose_residual(baseline, s, home)[1]) for s in validation]
    after = [np.linalg.norm(error[1]) for error in errors]
    candidate.update(rms=float(np.sqrt(np.mean([error[0]**2 for error in errors]))),
                     max_error=max(error[0] for error in errors),
                     max_angle_error=float(np.degrees(max(after))), validation=len(validation))
    improved = max(after) < max(before) and np.mean(np.square(after)) < np.mean(np.square(before))
    return candidate, improved


def fit(samples, home):
    model = []
    identified = True
    for index in range(5):
        sweep = [sample for sample in samples if sample['axis'] == index]
        angles = np.array([(s['ticks'][index] - home[index]) * RAD_PER_TICK for s in sweep])
        axis = np.zeros(3)
        if sweep:
            axis = angles @ Rotation.from_quat([s['quaternion'] for s in sweep]).as_rotvec()
        norm = np.linalg.norm(axis)
        if len(sweep) < 2 or np.ptp(angles) < 12 * RAD_PER_TICK or norm < 0.01:
            identified = False
        if norm < 0.01:
            model.append([[0, 0, 0], [0, 0, 0]])
            continue
        axis /= norm
        turns = Rotation.from_rotvec(angles[:, None] * axis).as_matrix()
        equations = np.concatenate([np.eye(3) - turn for turn in turns] + [axis[None, :]])
        values = np.concatenate([s['position'] for s in sweep] + [[0]])
        center = np.linalg.lstsq(equations, values, rcond=None)[0]
        model.append([axis.tolist(), center.tolist()])
    training = [sample for sample in samples if sample['axis'] is not None]
    if any(abs(tick - home[i]) > 12 for sample in training
           for i, tick in enumerate(sample['ticks']) if i != sample['axis']):
        # The stationary reference axes can settle slightly away from home.
        # Refine jointly using their measured angles, keeping mixed poses held out.
        scale = 250.
        initial = np.asarray(model).copy()
        initial[:, 1] /= scale
        angles = (np.array([s['ticks'] for s in training]) - home) * RAD_PER_TICK
        observed = Rotation.from_quat([s['quaternion'] for s in training])

        def axes(parameters):
            params = parameters.reshape(5, 2, 3)
            unit = params[:, 0] / np.maximum(np.linalg.norm(params[:, 0], axis=1, keepdims=True), 1e-8)
            centers = params[:, 1] * scale
            centers -= np.sum(centers * unit, axis=1, keepdims=True) * unit
            return np.stack((unit, centers), axis=1)

        def residual(parameters):
            candidate = axes(parameters)
            errors = []
            for i, joint_angles in enumerate(angles):
                position, rotation = forward(candidate, joint_angles)
                errors.extend(position - training[i]['position'])
                errors.extend(100 * (rotation.inv() * observed[i]).as_rotvec())
            errors.extend(0.1 * (parameters - initial.ravel()))
            return errors

        result = least_squares(residual, initial.ravel(), max_nfev=80)
        model = axes(result.x).tolist()
    if not any(np.any(np.asarray(sample['ticks']) != home) for sample in samples):
        raise ValueError('需要至少一个与原点不同的稳定实测姿态才能拟合')
    return fit_residuals(model, samples, np.asarray(home), identified)


def fit_residuals(axes, samples, home, identified):
    grouped = {}
    for sample in samples:
        delta = np.asarray(sample['ticks']) - home
        key = tuple(round(q / 12) for q in delta)
        if np.any(delta):
            grouped.setdefault(key, []).append(sample)

    points, residuals = [np.zeros(len(home))], [np.zeros(6)]
    sample_rows = {}
    for index, visits in enumerate(grouped.values(), 1):
        point = np.mean([sample['ticks'] for sample in visits], axis=0) - home
        values = []
        for sample in visits:
            predicted, rotation = forward(axes, (np.asarray(sample['ticks']) - home) * RAD_PER_TICK)
            observed = Rotation.from_quat(sample['quaternion'])
            values.append(np.r_[np.asarray(sample['position']) - predicted,
                                (rotation.inv() * observed).as_rotvec()])
            sample_rows[id(sample)] = index
        points.append(point)
        residuals.append(np.median(values, axis=0))
    points, residuals = np.asarray(points), np.asarray(residuals)
    # The compact radial polynomial decays to the rigid model outside the cloud.
    radius = 240.
    regularization = np.full(len(points), .02)
    regularization[0] = 0.
    system = residual_kernel(points, points, radius) + np.diag(regularization)
    weights = np.linalg.solve(system, residuals)
    # Anchor the residual to the captured origin.
    correction = dict(points=points.tolist(), radius=radius, weights=weights.tolist())
    mixed = [sample for sample in samples if sample['axis'] is None]
    verification = mixed or samples
    families = {}
    for sample in verification:
        key = tuple(sample.get('requested_ticks', sample['ticks']))
        families.setdefault(key, set())
        if id(sample) in sample_rows:
            families[key].add(sample_rows[id(sample)])
    held_out = {}
    rigid_errors, interpolated_errors = [], []
    for sample in verification:
        key = tuple(sample.get('requested_ticks', sample['ticks']))
        if key not in held_out:
            keep = np.array([i not in families[key] for i in range(len(points))])
            held_out[key] = (points[keep], np.linalg.solve(system[np.ix_(keep, keep)], residuals[keep]))
        ticks = np.asarray(sample['ticks']) - home
        predicted, rotation = forward(axes, ticks * RAD_PER_TICK)
        observed = Rotation.from_quat(sample['quaternion'])
        difference = np.asarray(sample['position']) - predicted
        rigid_errors.append((np.linalg.norm(difference), np.degrees((rotation.inv() * observed).magnitude())))
        centers, coefficients = held_out[key]
        delta = residual_kernel(ticks, centers, radius) @ coefficients
        corrected = rotation * Rotation.from_rotvec(delta[3:])
        interpolated_errors.append((np.linalg.norm(difference - delta[:3]),
                                    np.degrees((corrected.inv() * observed).magnitude())))

    rigid_errors, interpolated_errors = np.asarray(rigid_errors), np.asarray(interpolated_errors)
    thresholds = [10, 5]
    mixed_targets = {tuple(sample.get('requested_ticks', sample['ticks']))
                     for sample in mixed if 'visit' not in sample}
    enough = identified and len(mixed_targets) >= 4
    rigid_pass = enough and np.all(rigid_errors <= thresholds)
    use_interpolation = (not rigid_pass or
                         np.max(interpolated_errors / thresholds) < np.max(rigid_errors / thresholds))
    errors = interpolated_errors if use_interpolation else rigid_errors
    verified = enough and np.all(errors <= thresholds)
    result = dict(axes=axes, rms=float(np.sqrt(np.mean(errors[:, 0] ** 2))),
                  max_error=float(np.max(errors[:, 0])), max_angle_error=float(np.max(errors[:, 1])),
                  validation=len(verification), verified=bool(verified),
                  rigid_max_error=float(np.max(rigid_errors[:, 0])),
                  rigid_max_angle_error=float(np.max(rigid_errors[:, 1])))
    if use_interpolation:
        result['interpolation'] = correction
    if not verified:
        result['support'] = dict(points=points.tolist(), radius=80.,
                                 low=np.min(points, axis=0).tolist(),
                                 high=np.max(points, axis=0).tolist())
    return result


def inverse(model, position, home, limits, seeds, current, *, max_nfev=65):
    lo, hi = (np.asarray(limits).T - np.asarray(home)) * RAD_PER_TICK
    solutions = []
    for seed in seeds:
        initial = np.clip((np.asarray(seed) - home) * RAD_PER_TICK, lo, hi)
        def residual(angles):
            predicted, _ = forward(model, angles)
            return np.concatenate((predicted - position, 0.5 * (angles - initial)))
        result = least_squares(residual, initial, bounds=(lo, hi), max_nfev=max_nfev)
        ticks = np.rint(result.x / RAD_PER_TICK + home).astype(int)
        predicted, rotation = forward(model, (ticks - home) * RAD_PER_TICK)
        error = float(np.linalg.norm(predicted - position))
        if error <= 5:
            distance = float(np.linalg.norm(ticks - current))
            solutions.append((distance, error, ticks.tolist(), predicted.tolist(), rotation.as_quat().tolist()))
    return sorted(solutions)
