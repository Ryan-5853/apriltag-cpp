"""Grow the measured plane calibration in bands, then optionally refine its fit."""

import json
from types import SimpleNamespace
from uuid import uuid4

import numpy as np

from arm import atomic_json
from plane_domain import point_key, rectangle_grid
from plane_inverse import PlaneInverse, automatic_reference, fit_inverse, project
from plane_thresholds import plane_thresholds
from sample_patch import BOUNDS
from command_motion import CommandMotion
from static_motion import tilt_degrees
from plane_sampling import lattice, predict, supplements, random_targets, inside
from static_spatial import AXES, FIXED_AXES, axis_bounds


def calibration_settings(body, *, sparse=False, validate_grid=True):
    bounds = body.get('bounds_uv_mm', BOUNDS.tolist())
    if (not isinstance(bounds, list) or len(bounds) != 2
            or any(not isinstance(pair, list) or len(pair) != 2
                   or any(type(value) not in (int, float) for value in pair) for pair in bounds)):
        raise ValueError('请填写 U、V 各自的上下限，单位为 mm')
    try:
        bounds = np.array(bounds, dtype=float)
    except OverflowError:
        raise ValueError('需求矩形坐标超出范围') from None
    if not np.all(np.isfinite(bounds)) or np.any(np.abs(bounds) > 10000) or np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError('需求矩形的坐标须在 ±10000 mm 内，且下限须小于上限')
    optimize = body.get('optimize', False)
    if type(optimize) is not bool:
        raise ValueError('优化选项须为布尔值')
    config = plane_thresholds(body.get('thresholds'))
    if validate_grid:
        rectangle_grid(bounds, config['sparse_grid_mm'] if sparse else config['grid_mm'])
    return bounds, optimize


def read_automatic(path, capture):
    if not capture.get('complete') or not capture.get('level'):
        return None
    try:
        saved = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return None
    if saved.get('version') == 1 and saved.get('reference') == automatic_reference(capture):
        return saved
    return None


def distance_to_domain(points, inverse):
    domain = inverse.model['domain']
    distance = np.full(len(points), np.inf)
    edges_uv = domain.get('edges_uv_mm')
    if edges_uv is None:
        edges_uv = []
        for part in domain.get('parts', [domain]):
            points_uv = part['vertices_uv_mm']
            edges_uv.extend(zip(points_uv, points_uv[1:] + points_uv[:1]))
    segments = np.asarray(edges_uv).reshape(-1, 2, 2)
    for first in range(0, len(segments), 64):
        starts, ends = np.moveaxis(segments[first:first + 64], 1, 0)
        edges = ends - starts
        offsets = points[:, None, :] - starts
        fractions = np.clip(np.sum(offsets * edges, axis=-1) / np.sum(edges**2, axis=-1), 0, 1)
        distance = np.minimum(distance, np.linalg.norm(offsets - fractions[..., None] * edges, axis=-1).min(axis=1))
    if inverse.anchors:
        anchors = np.array(list(inverse.anchors))
        distance = np.minimum(distance, np.linalg.norm(points[:, None, :] - anchors, axis=-1).min(axis=1))
    return distance


def region_settings(body, *, require_grid=True):
    raw = body.get('regions', [body.get('bounds_uv_mm', BOUNDS.tolist())])
    if not isinstance(raw, list) or not 1 <= len(raw) <= 64:
        raise ValueError('请绘制 1 至 64 个矩形')
    regions = [calibration_settings(dict(body, bounds_uv_mm=r), validate_grid=False)[0] for r in raw]
    settings = plane_thresholds(body.get('thresholds'))
    if require_grid:
        lattice(regions, settings['grid_mm'])
    bounds = np.column_stack((np.min(regions, axis=0)[:, 0], np.max(regions, axis=0)[:, 1]))
    return dict(bounds_uv_mm=bounds.tolist(), regions=[r.tolist() for r in regions],
                optimize=body.get('optimize', False), thresholds=settings)


def saved_summary(automatic, inverse, thresholds=None):
    if automatic:
        return automatic.get('last_summary')


def key(uv):
    return json.dumps(point_key(uv))


def outside(points, inverse):
    distances = distance_to_domain(points, inverse)
    distances[inverse.contains(points)] = 0.
    return distances


def validation_stats(rows):
    valid = [r for r in rows if r.get('state') == 'measured']
    result = dict(attempted=len(rows), valid=len(valid))
    if valid:
        errors = np.array([r['error_mm'] for r in valid])
        worst = valid[int(errors.argmax())]
        result.update(rms_mm=float(np.sqrt(np.mean(errors**2))), max_mm=float(errors.max()),
                      p95_mm=float(np.percentile(errors, 95)), mean_mm=float(errors.mean()),
                      worst_target=worst['target_uv_mm'], worst_actual=worst['measured_uv_mm'])
    return result


class AutomaticPlaneCalibration:
    def __init__(self, spatial, bounds, optimize, path, model_path, load_inverse, load_legacy, *,
                 regions, sparse=False, thresholds=None, validate=False):
        self.spatial, self.bounds, self.optimize = spatial, bounds, optimize
        self.path, self.model_path = path, model_path
        self.load_inverse, self.load_legacy = load_inverse, load_legacy
        self.thresholds = SimpleNamespace(**plane_thresholds(thresholds))
        self.regions, self.sparse, self.validate = regions, sparse, validate
        self.grid = np.empty((0, 2)) if sparse else lattice(regions, self.thresholds.grid_mm)
        self.motion = None

    def save(self):
        self.spatial.check()
        atomic_json(self.path, self.dataset)

    def refit(self):
        self.save()
        if self.inverse.model.get('automatic_revision') == self.dataset['revision']:
            return
        self.spatial.progress = '正在更新指令模型与拟合报告'
        model = fit_inverse(self.capture, self.legacy, self.dataset, method=self.dataset['method'],
                            thresholds=vars(self.thresholds))
        with self.spatial.lock:
            self.spatial.check()
            atomic_json(self.model_path, model)
        self.inverse = PlaneInverse(model)

    def report(self, phase, targets):
        probes = [r for r in self.probes.values() if inside(np.asarray(r['target_uv_mm']), self.regions)]
        groups = {reason: [r['target_uv_mm'] for r in probes if r.get('reason') == reason]
                  for reason in ('command', 'level', 'boundary', 'interference', 'suspect')}
        blocked = [r['target_uv_mm'] for r in probes if r['state'] == 'unreachable']
        pending = [uv.tolist() for uv in self.grid if self.probes.get(key(uv), {}).get('state')
                   not in ('measured', 'unreachable', 'skipped')]
        summary = dict(mode='automatic', phase=phase, ring=self.run_state['ring'], run_key=self.run_key,
                       regions=self.regions, bounds_uv_mm=self.bounds.tolist(), spacing_mm=self.thresholds.grid_mm,
                       total=len(self.grid), queryable=int(self.inverse.contains(self.grid).sum()) if len(self.grid) else 0,
                       postprocess=self.sparse,
                       added=self.run_state['added'], replaced=0, pending=len(pending), pending_uv_mm=pending,
                       unreachable=len(blocked), unreachable_uv_mm=blocked, categories=groups,
                       failed_uv_mm=groups['interference'], deferred_uv_mm=groups['suspect'],
                       sparse_uv_mm=targets.tolist() if phase == 'fill' else [],
                       validation=self.dataset.get('validation_summary'))
        if self.validate:
            summary['validation_points'] = [r['measured_uv_mm'] for r in self.dataset.get('validation_rows', [])
                                            if r['state'] == 'measured']
        self.dataset['last_summary'] = summary
        self.spatial.report_patch(summary)
        self.save()

    def start_motion(self):
        if self.motion:
            return
        ticks, _ = self.spatial.stable_pose()
        initial = [min(max(ticks[a-1], self.limits[a][0]), self.limits[a][1]) for a in AXES]
        m = self.motion = CommandMotion(self.spatial, self.signature, self.limits,
                                        min(self.thresholds.fine_deg, self.thresholds.level_deg), self.thresholds)
        m.measure(list(zip(FIXED_AXES, self.spatial.fixed_targets())), fixed=True)
        m.measure(list(zip(AXES, initial)))
        m.pair = initial[:2]

    def observe(self, uv, command):
        self.start_motion()
        m = self.motion
        arrived = m.travel(command[:2], command[2])
        level = arrived and m.confirm_landing(self.limits[4])
        ticks, frame = m.pose
        position, rotation = self.spatial.relative_measurement(frame, self.capture)
        actual = project(position, self.inverse.model['plane'])
        sent = [*m.pair, m.wrist_command]
        goals = dict(zip(FIXED_AXES, self.spatial.fixed_targets()))
        goals.update(zip(AXES, sent))
        return dict(state='measured' if level else 'skipped', reason=None if level else 'interference',
                    position=position.tolist(), quaternion=rotation.as_quat().tolist(),
                    timestamp_us=frame['timestamp_us'], ticks=[ticks[a-1] for a in AXES],
                    command_ticks=sent, predicted_ticks=command, pitch_deg=m.pitch(),
                    landing=m.landing if arrived else None,
                    level_failure=m.level_failure, tilt_deg=tilt_degrees(frame, m.level),
                    axis_command_ticks=[goals[a] for a in range(1, 7)], axis_readback_ticks=list(ticks),
                    target_uv_mm=uv.tolist(), measured_uv_mm=actual.tolist(),
                    error_mm=float(np.linalg.norm(uv-actual)),
                    level_exhausted=bool(arrived and not level and m.exhausted))

    def attempt(self, uv, frontier, phase):
        self.spatial.report_probe(uv)
        raw = (np.array(self.inverse.query(uv)['command_ticks']) if phase == 'validate'
               else predict(self.inverse, uv))
        if not np.isfinite(raw).all():
            raise ValueError('局部外推结果无效')
        if np.any((raw < self.low-1e-8) | (raw > self.high+1e-8)):
            row = dict(target_uv_mm=uv.tolist(), predicted_ticks=raw.tolist(),
                       state='unreachable', reason='command')
        else:
            row = self.observe(uv, np.rint(raw).astype(int).tolist())
            if row['level_exhausted']:
                row.update(state='unreachable', reason='level')
        if phase == 'validate':
            rows = self.dataset['validation_rows']
            rows.append(row)
            self.dataset['validation_summary'] = validation_stats(rows)
            return
        if row['state'] == 'measured':
            self.dataset['samples'].append(dict(row, phase=phase, ring=self.run_state['ring']))
            self.run_state['added'] += 1
            if phase == 'expand':
                actual = np.asarray(row['measured_uv_mm'])
                tolerance = self.thresholds.position_mm
                depth = outside(np.array([uv, actual]), frontier)
                if depth[0] > tolerance and depth[1] <= tolerance and row['error_mm'] > tolerance:
                    misses = self.probes.get(key(uv), {}).get('misses', 0)+1
                    final = misses >= self.thresholds.stall_visits
                    row.update(misses=misses, state='unreachable' if final else 'pending',
                               reason='boundary' if final else 'suspect')
        self.probes[key(uv)] = row
        self.dataset.pop('validation_summary', None)
        self.dataset['revision'] = uuid4().hex

    def batch(self, targets, phase):
        frontier = self.inverse
        self.report(phase, targets)
        remaining = list(range(len(targets)))
        current = np.median(frontier.points, axis=0)
        while remaining:
            self.spatial.check()
            pos = int(np.argmin(np.linalg.norm(targets[remaining]-current, axis=1)))
            uv = targets[remaining.pop(pos)]
            label = dict(seed='内区点阵', expand='扩环', fill='空洞与稀疏补采', validate='随机验证')[phase]
            self.spatial.progress = f'{label} · 第 {self.run_state["ring"]} 轮 · 剩余 {len(remaining)+1}'
            if phase == 'fill':
                gap = np.min(np.linalg.norm(self.inverse.points-uv, axis=1))
                if gap < self.thresholds.sparse_gap_mm:
                    continue
            self.attempt(uv, frontier, phase)
            if self.motion:
                current = project(self.spatial.relative_measurement(self.motion.pose[1], self.capture)[0],
                                  self.inverse.model['plane'])
            if not remaining or (len(targets)-len(remaining)) % self.thresholds.refit_batch == 0:
                if phase != 'validate':
                    self.refit()
                self.report(phase, targets[remaining])
            else:
                self.save()
        if phase != 'validate' and self.inverse.model.get('automatic_revision') != self.dataset['revision']:
            self.refit()
        self.spatial.report_probe(None)

    def expand(self):
        while True:
            self.spatial.check()
            todo = np.array([uv for uv in self.grid if self.probes.get(key(uv), {}).get('state')
                             in (None, 'pending')])
            if not len(todo):
                break
            distances = outside(todo, self.inverse)
            seed = distances <= 1e-8
            if seed.any():
                self.batch(todo[seed], 'seed')
                continue
            eligible = distances <= self.thresholds.band_mm
            if not eligible.any():
                break
            self.run_state['ring'] += 1
            self.batch(todo[eligible], 'expand')

    def run(self, signature):
        self.capture, self.signature = self.spatial.data, signature
        self.limits = {axis: axis_bounds(signature[axis-1]) for axis in AXES}
        self.low, self.high = np.asarray(list(self.limits.values())).T
        self.inverse = self.load_inverse(self.capture)
        self.legacy = self.load_legacy(self.capture)
        self.dataset = read_automatic(self.path, self.capture) or dict(
            version=1, reference=automatic_reference(self.capture), revision=uuid4().hex,
            samples=[], replacements={}, rectangles=[], method=self.inverse.model['mls'], runs={})
        if 'command_probes' not in self.dataset and not self.validate:
            self.dataset['command_probes'] = {}
            self.dataset['revision'] = uuid4().hex
            self.refit()
        self.probes = self.dataset.get('command_probes', {})
        self.run_key = json.dumps(['command', self.regions, self.thresholds.grid_mm])
        self.run_state = self.dataset['runs'].setdefault(self.run_key, dict(
            bounds_uv_mm=self.bounds.tolist(), outcomes={}, ring=0, added=0))
        for rect in self.regions:
            if rect not in self.dataset['rectangles']:
                self.dataset['rectangles'].append(rect)
        if self.validate:
            targets = random_targets(self.inverse, self.regions, self.thresholds.random_count,
                                     np.random.default_rng())
            self.dataset['validation_rows'] = []
            self.dataset['validation_summary'] = {}
            self.dataset['validation_revision'] = self.inverse.model.get('automatic_revision')
            self.batch(targets, 'validate')
        else:
            if not self.sparse:
                self.expand()
            if self.sparse or self.optimize:
                blocked = {point_key(r['target_uv_mm']) for r in self.probes.values()}
                targets = supplements(self.inverse, self.regions, self.thresholds, blocked)
                self.batch(targets, 'fill')
        self.report('done', np.empty((0, 2)))
        if self.validate:
            self.spatial.progress = '随机验证完成'
        elif self.sparse:
            self.spatial.progress = '空洞与稀疏区补采完成'
        else:
            self.spatial.progress = '本轮结束，未获实测支撑的区域保持待采'
