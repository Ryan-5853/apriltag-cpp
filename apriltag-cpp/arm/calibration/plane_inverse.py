"""Fit a plane and a smooth moving least-squares inverse from a static sweep."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation

from arm import atomic_json
from kinematics import LOCAL
from plane_domain import (COVERAGE_VERSION, coverage_mesh, inside_triangles,
                          outline_edges, point_key, saved_probes)
from plane_thresholds import DOMAIN_KEYS, capture_thresholds, plane_thresholds
from static_spatial import AXES, FIXED_AXES, axis_bounds, sampling_plan

SUPPLEMENT_VERSION = 2


def fit_plane(positions):
    center = positions.mean(axis=0)
    _, singular, vectors = np.linalg.svd(positions - center, full_matrices=False)
    if len(singular) < 3 or singular[1] <= 1e-6:
        raise ValueError('至少需要覆盖两个平面方向的动捕位置')
    normal = vectors[-1].copy()
    normal *= np.sign(normal[np.argmax(np.abs(normal))])
    horizontal = np.cross([0, 0, 1], normal)
    if np.linalg.norm(horizontal) < 1e-8:
        horizontal = np.array([1., 0., 0.]) - normal[0] * normal
    horizontal /= np.linalg.norm(horizontal)
    vertical = np.cross(normal, horizontal)
    offset = float(center @ normal)
    residual = positions @ normal - offset
    return dict(normal=normal.tolist(), offset_mm=offset,
                origin_xyz_mm=(offset * normal).tolist(),
                u_axis=horizontal.tolist(), v_axis=vertical.tolist(),
                rms_mm=float(np.sqrt(np.mean(residual**2))),
                max_abs_mm=float(np.max(np.abs(residual))))


def project(positions, plane):
    return (np.asarray(positions) - plane['origin_xyz_mm']) @ np.array(
        [plane['u_axis'], plane['v_axis']]).T


def select_sources(capture):
    origin = capture['origin']
    samples = capture['samples']
    limits, (shoulders, elbows), offsets, _ = sampling_plan(capture['settings'], origin['signature'])
    groups = len(shoulders) * len(elbows)
    if (len(capture['centers']) != groups or len(samples) != groups * len(offsets)):
        raise ValueError('采样记录与保存的肩肘网格及腕部点数不匹配')

    rotations = Rotation.from_quat([row['quaternion'] for row in samples])
    if capture['coordinate_frame'] == 'legacy_rotated_z_180':
        rotations = Rotation.from_matrix(LOCAL @ rotations.as_matrix() @ LOCAL.T)
    reference = Rotation.from_quat(capture['level']['quaternion'])
    absolute = rotations * Rotation.from_quat(origin['quaternion'])
    vertical = (absolute * reference.inv()).apply([0, 0, 1])
    tilt = np.degrees(np.arctan2(np.linalg.norm(vertical[:, :2], axis=1), vertical[:, 2]))

    rows, triangles = [], []
    grid = np.empty((len(shoulders), len(elbows)), dtype=int)
    for index, wrist in enumerate(capture['centers']):
        i, j = divmod(index, len(elbows))
        j = j if i % 2 == 0 else len(elbows) - 1 - j
        start = index * len(offsets)
        nearest = min(range(len(offsets)), key=lambda k: (
            abs(samples[start+k].get('pitch_deg', tilt[start+k])), abs(offsets[k])))
        sample_index = start + nearest
        grid[i, j] = index
        rows.append(dict(sample_index=sample_index, tilt_deg=float(tilt[sample_index]),
                         commanded_ticks=[shoulders[i], elbows[j], wrist + offsets[nearest]],
                         measured_ticks=samples[sample_index]['ticks']))
    for i in range(len(shoulders) - 1):
        for j in range(len(elbows) - 1):
            a, b, c, d = map(int, (grid[i, j], grid[i + 1, j], grid[i + 1, j + 1], grid[i, j + 1]))
            triangles.extend(([a, b, c], [a, c, d]))
    return rows, triangles, limits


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


def choose_mls(points, commands, limits, hull_area):
    # Scale candidates with the measured patch. Leave one whole shoulder/elbow group out at a time.
    spacing = np.sqrt(hull_area)
    best = None
    for fraction in (.16, .24, .32, .42, .52):
        bandwidth = spacing * fraction
        for ridge in (.0001, .001, .004, .016, .05):
            method = dict(degree=2, gaussian_bandwidth_mm=bandwidth, ridge=ridge)
            errors = mls_errors(points, commands, limits, method)
            norms = np.linalg.norm(errors, axis=1)
            score = float(norms.mean())
            if best is None or score < best[0]:
                best = score, method, mls_validation(errors)
    return best[1:]


def mls_errors(points, commands, limits, method):
    keep = np.arange(len(points))
    errors = []
    for i, query in enumerate(points):
        other = keep != i
        fitted = moving_fit(points[other], commands[other], query,
                            method['gaussian_bandwidth_mm'], method['ridge'])
        errors.append(smooth_limit(fitted, *limits.T) - commands[i])
    return np.asarray(errors)


def mls_validation(errors):
    return dict(joint_mae_ticks=np.abs(errors).mean(axis=0).tolist(),
                joint_rmse_ticks=np.sqrt((errors**2).mean(axis=0)).tolist(),
                joint_vector_p90_ticks=float(np.percentile(np.linalg.norm(errors, axis=1), 90)),
                max_joint_error_ticks=float(np.max(np.abs(errors))), samples=len(errors))


def valid_supplement(supplement, capture):
    return (supplement.get('version') == SUPPLEMENT_VERSION
            and supplement.get('capture_last_timestamp_us') == capture['samples'][-1]['timestamp_us']
            and supplement.get('coordinate_frame') == capture['coordinate_frame'])


def automatic_reference(capture):
    return [capture['origin'].get('timestamp_us'), capture['level'].get('timestamp_us'),
            capture['samples'][-1]['timestamp_us'], capture['coordinate_frame']]


def hull_part(points):
    points = np.asarray(points)
    try:
        hull = ConvexHull(points)
    except QhullError:
        return None
    return dict(vertices_uv_mm=points[hull.vertices].tolist(), halfspaces=hull.equations.tolist(),
                area_mm2=float(hull.volume))


def measured_domain(static, grid_triangles, extra, anchors, probes, thresholds=None):
    config = plane_thresholds() if thresholds is None else thresholds
    points = np.vstack((static[:, :2], extra[:, :2]))
    blocked = np.array([uv for uv, row in probes.items()
                        if row['state'] == 'unreachable' or row.get('coverage_blocked')], dtype=float)
    if len(blocked):
        positive = np.array([*points, *anchors])
        blocked = blocked[np.min(np.linalg.norm(blocked[:, None, :] - positive, axis=-1), axis=1)
                          > config['position_mm']]
    parts = coverage_mesh(static[:, :2], grid_triangles, extra[:, :2], blocked, config)
    planes = np.array([part['halfspaces'] for part in parts]).reshape(-1, 3, 3)
    # An isolated measured pose can be queried at its coordinates without filling the gap around it.
    for row in np.vstack((static, extra))[~inside_triangles(points, planes)]:
        anchors.setdefault(point_key(row[:2]), row[2:].astype(int).tolist())
    vertices = np.array([*points, *anchors])
    return dict(coverage_version=COVERAGE_VERSION, coverage_thresholds={key: config[key] for key in DOMAIN_KEYS},
                parts=parts, edges_uv_mm=outline_edges(parts),
                area_mm2=sum(part['area_mm2'] for part in parts),
                bounds_uv_mm=np.column_stack((vertices.min(axis=0), vertices.max(axis=0))).tolist(),
                verified_points=[dict(uv_mm=list(uv), command_ticks=command) for uv, command in anchors.items()])


def sent_ticks(row):
    # Older automatic records sometimes stored feedback under command_ticks.
    if 'axis_command_ticks' in row:
        return [row['axis_command_ticks'][a - 1] for a in AXES]
    return row.get('requested_ticks', row['command_ticks'])


def model_limits(capture, extra=()):
    signature = capture['origin']['signature']
    limits, _, _, _ = sampling_plan(capture['settings'], signature)
    result = np.asarray(limits, dtype=int)
    if extra:
        commands = np.asarray([sent_ticks(row) for row in extra])
        actuator = np.array([axis_bounds(signature[axis - 1]) for axis in AXES])
        if np.any((commands < actuator[:, 0]) | (commands > actuator[:, 1])):
            raise ValueError('补采指令超出已标定的执行器行程')
        result[:, 0] = np.minimum(result[:, 0], commands.min(axis=0))
        result[:, 1] = np.maximum(result[:, 1], commands.max(axis=0))
    return result


def fit_inverse(capture, supplement=None, automatic=None, *, method=None, thresholds=None):
    if not capture.get('complete') or not capture.get('level'):
        raise ValueError('需要一批已完成且有水平参考的静态采样')
    config = capture_thresholds(capture) if thresholds is None else thresholds
    positions = np.array([row['position'] for row in capture['samples']], dtype=float)
    plane = fit_plane(positions)
    uv = project(positions, plane)
    sources, grid_triangles, _ = select_sources(capture)
    static = np.array([np.r_[uv[row['sample_index']], row['commanded_ticks']] for row in sources])
    seed_hull = hull_part(static[:, :2])
    if seed_hull is None:
        raise ValueError('选出的水平侧样本未覆盖二维区域')
    extra = []
    support, anchors = [], {}
    if supplement is not None:
        if not valid_supplement(supplement, capture):
            raise ValueError('只接受当前静态批次的边界外补采数据')
        extra = supplement['samples']
        if extra:
            start = len(uv)
            uv = np.vstack((uv, project([row['position'] for row in extra], plane)))
            low, high = np.asarray(supplement['bounds_uv_mm']).T
            for index, row in enumerate(extra):
                sources.append(dict(sample_index=start + index, commanded_ticks=row['command_ticks'],
                                    measured_ticks=row['ticks'], supplemental=True))
                xy = uv[start + index]
                if np.all((low <= xy) & (xy <= high)):
                    support.append(np.r_[xy, row['command_ticks']])
    legacy_count = len(extra)
    if automatic is not None:
        if automatic['reference'] != automatic_reference(capture):
            raise ValueError('自动标定记录不属于当前静态批次')
        auto_rows = [dict(r, command_ticks=sent_ticks(r)) for r in automatic['samples']]
        for row in sources:
            index = row['sample_index']
            kind = 'static' if index < len(capture['samples']) else 'legacy'
            row['source_key'] = f'{kind}:{index}'
        extra = [*extra, *auto_rows]
        for index, row in enumerate(auto_rows, len(uv)):
            if 'replacement_of' not in row:
                sources.append(dict(sample_index=index, commanded_ticks=row['command_ticks'],
                                    measured_ticks=row['ticks'], supplemental=True,
                                    source_key=f'auto:{index - len(uv)}'))
        if auto_rows:
            auto_uv = project([row['position'] for row in auto_rows], plane)
            low, high = model_limits(capture, extra).T
            for row, xy in zip(auto_rows, auto_uv):
                actual = np.asarray(row['command_ticks'])
                if not np.all((low <= actual) & (actual <= high)):
                    continue
                support.append(np.r_[xy, actual])
            uv = np.vstack((uv, auto_uv))
            for row in sources:
                replacement = automatic['replacements'].get(row['source_key'])
                if replacement is not None:
                    sample = auto_rows[replacement]
                    row.update(sample_index=len(uv) - len(auto_rows) + replacement,
                               commanded_ticks=sample['command_ticks'], measured_ticks=sample['ticks'])
    domain = measured_domain(static, grid_triangles, np.asarray(support).reshape(-1, 5),
                             anchors, saved_probes(automatic), config)
    points = uv[[row['sample_index'] for row in sources]]
    for row, pair in zip(sources, points):
        row['uv_mm'] = pair.tolist()
    commands = np.array([row['commanded_ticks'] for row in sources])
    limits = model_limits(capture, extra)
    if np.any((commands < limits[:, 0]) | (commands > limits[:, 1])):
        raise ValueError('重建的采样指令超出保存的指令范围')
    if method is None:
        method, validation = choose_mls(points, commands, limits, domain['area_mm2'] or seed_hull['area_mm2'])
    else:
        # Incremental fits retain the seed bandwidth and regularization. Report
        # the leave-one-out error for the updated source set at those settings.
        validation = mls_validation(mls_errors(points, commands, limits, method))
    signature = capture['origin']['signature']
    axes_endpoints = [[signature[axis - 1][side]['ticks'] for side in ('left', 'right')] for axis in AXES]
    from plane_sampling import diagnostics
    report = diagnostics(points, commands)
    report.update(validation, plane_rms_mm=plane['rms_mm'], plane_max_mm=plane['max_abs_mm'],
                  area_mm2=domain['area_mm2'])
    return dict(report=report, command_space=True, version=2 if extra else 1, coordinate_frame=capture['coordinate_frame'], plane=plane,
                joint_ids=list(AXES), fixed_joint_ids=list(FIXED_AXES),
                fixed_ticks=capture['origin']['fixed_ticks'], endpoints=axes_endpoints,
                command_limits_ticks=limits.tolist(),
                capture_last_timestamp_us=capture['samples'][-1]['timestamp_us'],
                supplement_count=legacy_count,
                supplement_last_timestamp_us=extra[legacy_count - 1]['timestamp_us'] if legacy_count else None,
                automatic_revision=automatic['revision'] if automatic is not None else None,
                domain=domain,
                mls=method, validation=validation, sources=sources,
                projected_samples_uv_mm=uv.tolist(), grid_triangles=grid_triangles)


class ActuatorRangeError(ValueError):
    pass


class PlaneInverse:
    def __init__(self, model):
        if model.get('version') not in (1, 2):
            raise ValueError('逆映射模型版本不受支持')
        self.model = model
        self.points = np.array([row['uv_mm'] for row in model['sources']])
        self.commands = np.array([row['commanded_ticks'] for row in model['sources']])
        domain = model['domain']
        self.halfspaces = [np.array(part['halfspaces']) for part in domain.get('parts', [domain])]
        self.triangles = (np.asarray(self.halfspaces).reshape(-1, 3, 3)
                          if domain.get('coverage_version') == COVERAGE_VERSION else None)
        self.anchors = {tuple(round(value, 8) for value in row['uv_mm']): row['command_ticks']
                        for row in domain.get('verified_points', [])}
        self.lo, self.hi = np.array(model['command_limits_ticks']).T

    def contains_hull(self, uv):
        points = np.asarray(uv, dtype=float)
        if self.triangles is not None:
            flat = points.reshape(-1, 2)
            mask = np.empty(len(flat), dtype=bool)
            for start in range(0, len(flat), 256):
                mask[start:start + 256] = inside_triangles(flat[start:start + 256], self.triangles)
            return mask.reshape(points.shape[:-1])
        if not self.halfspaces:
            return np.zeros(points.shape[:-1], dtype=bool)
        return np.logical_or.reduce([
            np.all(points @ part[:, :2].T + part[:, 2] <= 1e-8, axis=-1) for part in self.halfspaces])

    def anchor(self, uv):
        if self.anchors:
            return self.anchors.get((round(float(uv[0]), 8), round(float(uv[1]), 8)))

    def contains(self, uv):
        contained = self.contains_hull(uv)
        if not self.anchors:
            return contained
        uv = np.asarray(uv, dtype=float)
        if uv.ndim == 1:
            return contained or self.anchor(uv) is not None
        anchored = np.array([self.anchor(point) is not None for point in uv.reshape(-1, 2)])
        return contained | anchored.reshape(uv.shape[:-1])

    def query(self, uv, *, require_in_range=False):
        return self.predict(uv, require_in_range=require_in_range)

    def extrapolate(self, uv):
        return self.predict(uv, require_in_range=True, extrapolate=True)

    def fit_commands(self, uv):
        params = self.model['mls']
        return moving_fit(self.points, self.commands, uv, params['gaussian_bandwidth_mm'], params['ridge'])

    def predict(self, uv, *, require_in_range, extrapolate=False):
        uv = np.asarray(uv, dtype=float)
        if uv.shape != (2,) or not np.all(np.isfinite(uv)):
            raise ValueError('请输入两个有限的平面坐标 U、V，单位为 mm')
        if not extrapolate and not self.contains(uv):
            raise ValueError('查询点落在可查询范围之外')
        command = self.fit_commands(uv)
        left, right = np.array(self.model['endpoints']).T
        lo, hi = (np.minimum(left, right), np.maximum(left, right)) if extrapolate else (self.lo, self.hi)
        if require_in_range and np.any((command < lo - 1e-8) | (command > hi + 1e-8)):
            raise ActuatorRangeError('MLS 指令超出允许的执行器行程')
        anchor = self.anchor(uv) if not extrapolate else None
        bounded = np.asarray(anchor, dtype=float) if anchor is not None else (
            command if extrapolate else smooth_limit(command, lo, hi))
        ticks = np.rint(bounded).astype(int)
        plane = self.model['plane']
        xyz = np.array(plane['origin_xyz_mm']) + uv @ np.array([plane['u_axis'], plane['v_axis']])
        return dict(uv_mm=uv.tolist(), relative_xyz_mm=xyz.tolist(),
                    joint_ids=self.model['joint_ids'], continuous_ticks=bounded.tolist(),
                    command_ticks=ticks.tolist(), normalized=((ticks - left) / (right - left)).tolist(),
                    fixed_joint_ids=self.model['fixed_joint_ids'], fixed_ticks=self.model['fixed_ticks'])


class PlaneLookup:
    """Precompute the planar MLS on a regular grid for continuous tracking."""

    def __init__(self, inverse, spacing=2.):
        self.inverse = inverse
        low, high = np.asarray(inverse.model['domain']['bounds_uv_mm']).T
        self.low, self.spacing = low, spacing
        nu, nv = np.maximum(1, np.ceil((high - low) / spacing)).astype(int)
        grid = low + spacing * np.indices((nu + 1, nv + 1)).reshape(2, -1).T
        batches = [inverse.fit_commands(grid[i:i + 256]) for i in range(0, len(grid), 256)]
        values = np.concatenate(batches).reshape(nu + 1, nv + 1, 3)
        self.values = smooth_limit(values, inverse.lo, inverse.hi)
        self.last_cell = np.array([nu - 1, nv - 1])

    def commands(self, uv):
        # SpaceInverse has already checked the calibrated domain.
        anchor = self.inverse.anchor(uv)
        if anchor is not None:
            return anchor.copy()
        scaled = (uv - self.low) / self.spacing
        i, j = cell = np.minimum(self.last_cell, np.maximum(0, scaled.astype(int)))
        u, v = np.clip(scaled - cell, 0., 1.)
        values = self.values
        lower = (1. - u) * values[i, j] + u * values[i + 1, j]
        upper = (1. - u) * values[i, j + 1] + u * values[i + 1, j + 1]
        return np.rint((1. - v) * lower + v * upper).astype(int).tolist()


def main():
    parser = argparse.ArgumentParser(description='拟合静态采样平面，或查询 MLS 关节指令')
    sub = parser.add_subparsers(dest='action', required=True)
    fit = sub.add_parser('fit', help='从采样文件构建并保存逆映射')
    fit.add_argument('capture', nargs='?', type=Path, default=Path('spatial.static.json'))
    fit.add_argument('--output', type=Path, default=Path('spatial.inverse.json'))
    fit.add_argument('--supplement', type=Path, help='可选的同批次补采数据文件')
    query = sub.add_parser('query', help='查询实测覆盖域内的 U、V 坐标')
    query.add_argument('u', type=float)
    query.add_argument('v', type=float)
    query.add_argument('--model', type=Path, default=Path('spatial.inverse.json'))
    args = parser.parse_args()
    try:
        if args.action == 'fit':
            extra = json.loads(args.supplement.read_text(encoding='utf-8')) if args.supplement else None
            model = fit_inverse(json.loads(args.capture.read_text(encoding='utf-8')), extra)
            atomic_json(args.output, model)
            print(args.output.resolve())
        else:
            model = PlaneInverse(json.loads(args.model.read_text(encoding='utf-8')))
            print(json.dumps(model.query([args.u, args.v]), ensure_ascii=False))
    except (OSError, ValueError, KeyError, np.linalg.LinAlgError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
