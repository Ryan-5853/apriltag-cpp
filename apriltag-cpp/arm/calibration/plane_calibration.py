"""Grow the measured plane calibration in bands, then optionally refine its fit."""

import json
import time
from types import SimpleNamespace
from uuid import uuid4

import numpy as np
from scipy.spatial import cKDTree

from arm import atomic_json
from plane_domain import enclosed_holes, point_key, rectangle_grid, saved_probes
from plane_inverse import PlaneInverse, automatic_reference, fit_inverse, hull_part, project
from plane_thresholds import plane_thresholds, threshold_id
from sample_patch import BOUNDS, SPACING
from static_motion import StaticMotion, tilt_degrees
from static_spatial import AXES, FIXED_AXES, axis_bounds
from sts import ServoError

OBSERVATION_VERSION = 3
LEVEL_SEARCH_MISSES = ('level_restore_unconfirmed', 'level_directions_exhausted', 'level_budget_exhausted')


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


def next_band(grid, candidates, inverse, width=50.):
    distances = distance_to_domain(grid[candidates], inverse)
    outer = max(width, np.ceil((distances.min() - 1e-8) / width) * width)
    return candidates[distances <= outer + 1e-8].tolist(), float(outer)


def nearest_offset(points, current):
    return int(np.argmin(np.sum((points - current) ** 2, axis=1)))


def coverage_counts(grid, covered, probes, distances=None, sparse_gap_mm=7.5, confirmed=None):
    groups = dict(unreachable=[], stalled=[], pending=[], interior=[])
    holes = enclosed_holes(grid, covered)
    failed, deferred = [], []
    if confirmed is None:
        confirmed = np.zeros(len(grid), dtype=bool)
    for i, uv in enumerate(grid):
        if confirmed[i]:
            continue
        row = probes.get(point_key(uv), {})
        if row.get('stall_reason') == 'adjacent_limit':
            deferred.append(uv.tolist())
        elif row.get('state') in ('level', 'unresolved', 'stalled'):
            failed.append(uv.tolist())
    edge_skipped = 0
    for i in np.flatnonzero(~covered):
        row = probes.get(point_key(grid[i]), {})
        state = 'unreachable' if confirmed[i] else row.get('state')
        if state == 'unreachable' and not confirmed[i]:
            state = None
        groups.get(state, groups['pending']).append(grid[i].tolist())
        edge_skipped += not confirmed[i] and row.get('stall_reason') == 'adjacent_limit'
        if holes[i] and state not in ('unreachable', 'stalled'):
            groups['interior'].append(grid[i].tolist())
    counts = dict(queryable=int(covered.sum()), edge_skipped=edge_skipped,
                  failed_uv_mm=failed, deferred_uv_mm=deferred,
                  **{key: len(points) for key, points in groups.items()},
                  **{f'{key}_uv_mm': points for key, points in groups.items()})
    if distances is not None:
        sparse = covered & (distances >= sparse_gap_mm)
        counts.update(sparse=int(sparse.sum()), sparse_uv_mm=grid[sparse].tolist(),
                      unresolved_holes=int(np.count_nonzero(holes)))
    return counts


def confirmed_limits(grid, covered, inverse, probes, thresholds):
    """Extend an observed joint limit only along its measured outward direction."""
    confirmed = np.zeros(len(grid), dtype=bool)
    domains = []
    tolerance = thresholds['position_mm']
    for target, row in probes.items():
        error = row.get('error_mm')
        if row.get('state') != 'unreachable' or (error is not None and error <= tolerance):
            continue
        confirmed |= np.all(np.isclose(grid, target, rtol=0., atol=1e-8), axis=1)
        boundary = row.get('boundary')
        if not boundary:
            continue
        direction = np.asarray(boundary['direction'])
        offset = grid - boundary['edge_uv_mm']
        forward = offset @ direction
        observed = np.subtract(target, boundary['edge_uv_mm']) @ direction
        lateral = np.linalg.norm(offset - forward[:, None] * direction, axis=1)
        selected = np.flatnonzero(
            ~covered & (forward >= observed) & (forward <= observed + thresholds['edge_forward_mm'])
            & (lateral <= thresholds['edge_lateral_mm']))
        if len(selected):
            domains.append((selected, boundary['axis'], boundary['sign']))
    if domains:
        limits = np.sort(np.asarray(inverse.model['endpoints']), axis=1)
        points = np.unique(np.concatenate([selected for selected, _, _ in domains]))
        predictions = inverse.fit_commands(grid[points])
        for selected, axis, sign in domains:
            limit = limits[axis, 1 if sign > 0 else 0]
            command = predictions[np.searchsorted(points, selected), axis]
            confirmed[selected] |= sign * (command - limit) > thresholds['limit_detection_ticks']
    return confirmed & ~covered


def mark_stalled(grid, inverse, outcomes, *, min_visits, reason, position_mm):
    count = 0
    for i in np.flatnonzero(~inverse.contains(grid)):
        row = outcomes.get(str(i))
        if (row and row['state'] == 'unresolved' and row.get('visits', 0) >= min_visits
                and row.get('error_mm') is not None and row['error_mm'] > position_mm):
            row.update(state='stalled', stall_reason=reason)
            count += 1
    return count


def saved_summary(automatic, inverse, thresholds=None):
    if not automatic or not automatic.get('last_summary'):
        return None
    summary = automatic['last_summary']
    bounds = summary['bounds_uv_mm']
    grid = rectangle_grid(np.asarray(bounds), summary.get('spacing_mm', SPACING))
    distances = cKDTree(inverse.points).query(grid)[0] if summary['phase'].startswith('sparse') else None
    covered = inverse.contains(grid)
    probes = saved_probes(automatic)
    confirmed = confirmed_limits(grid, covered, inverse, probes, thresholds or plane_thresholds())
    return {**summary, **coverage_counts(grid, covered, probes, distances,
                                         summary.get('sparse_gap_mm', 7.5), confirmed)}


class AutomaticPlaneCalibration:
    def __init__(self, spatial, bounds, optimize, path, model_path, load_inverse, load_legacy, *,
                 retry_stalled=False, sparse=False, thresholds=None):
        self.spatial, self.bounds, self.optimize = spatial, bounds, optimize
        self.path, self.model_path = path, model_path
        self.load_inverse, self.load_legacy = load_inverse, load_legacy
        self.thresholds = SimpleNamespace(**plane_thresholds(thresholds))
        self.threshold_key = threshold_id(vars(self.thresholds))
        self.compatible_threshold_keys = {self.threshold_key}
        defaults = plane_thresholds()
        level_fields = ('level_probe_ticks', 'level_improvement_deg')
        if all(getattr(self.thresholds, key) == defaults[key] for key in level_fields):
            legacy = {key: value for key, value in vars(self.thresholds).items() if key not in level_fields}
            self.compatible_threshold_keys.add(threshold_id(legacy))
        self.default_threshold_key = threshold_id(plane_thresholds())
        self.spacing = self.thresholds.sparse_grid_mm if sparse else self.thresholds.grid_mm
        self.grid = rectangle_grid(bounds, self.spacing)
        self.retry_stalled = retry_stalled
        self.sparse = sparse
        self.motion = None
        self.edge_misses = {}
        self.level_misses = {}
        self.frontier_origin = None
        self.covered = np.zeros(len(self.grid), dtype=bool)
        self.confirmed = np.zeros(len(self.grid), dtype=bool)

    def save(self):
        self.spatial.check()
        atomic_json(self.path, self.dataset)

    def report(self, phase):
        summary = dict(mode='automatic', phase=phase, ring=self.run_state['ring'],
                       bounds_uv_mm=self.bounds.tolist(), spacing_mm=self.spacing,
                       optimize=self.optimize,
                       run_key=self.run_key, sparse_gap_mm=self.thresholds.sparse_gap_mm,
                       tolerance_mm=self.thresholds.position_mm, total=len(self.grid),
                       added=self.run_state['added'], replaced=self.run_state['replaced'],
                       last_ring=self.run_state.get('last_ring'),
                       stop_reason=None if self.sparse else self.run_state.get('stop_reason'),
                       **coverage_counts(self.grid, self.covered, self.probes,
                                         self.sparse_distances if self.sparse else None,
                                         self.thresholds.sparse_gap_mm, self.confirmed))
        self.run_state['summary'] = summary
        self.dataset['last_summary'] = summary
        self.spatial.report_patch(summary)

    def refit(self):
        self.spatial.check()
        if self.inverse.model.get('automatic_revision') == self.dataset['revision']:
            return
        self.spatial.progress = '正在用本轮实测样本更新 MLS'
        model = fit_inverse(self.capture, self.legacy, self.dataset, method=self.dataset['method'],
                            thresholds=vars(self.thresholds))
        self.spatial.check()
        with self.spatial.lock:
            self.spatial.check()
            atomic_json(self.model_path, model)
        self.inverse = PlaneInverse(model)
        self.covered = self.inverse.contains(self.grid)
        self.update_confirmed()
        self.load_edge_misses()

    def update_confirmed(self):
        self.confirmed = confirmed_limits(self.grid, self.covered, self.inverse, self.probes, vars(self.thresholds))

    def start_motion(self):
        if self.motion is not None:
            return
        fixed = self.capture['origin']['fixed_ticks']
        ticks, _ = self.spatial.stable_pose()
        self.check_fixed(ticks)
        for axis in AXES:
            low, high = self.limits[axis]
            if not low <= ticks[axis - 1] <= high:
                raise ServoError(f'ID {axis} 当前位置超出关节已标定行程')
        tolerance = self.thresholds.level_deg
        self.motion = StaticMotion(self.spatial, self.signature, self.limits, tolerance, level_cap=tolerance)
        self.motion.measure(list(zip(FIXED_AXES, fixed)), fixed=True)
        self.motion.measure([(axis, ticks[axis - 1]) for axis in AXES])
        self.motion.pair = [ticks[axis - 1] for axis in AXES[:2]]

    def check_fixed(self, ticks):
        for axis, goal in zip(FIXED_AXES, self.capture['origin']['fixed_ticks']):
            if abs(ticks[axis - 1] - goal) > self.thresholds.fixed_ticks:
                raise ServoError(f'固定轴 ID {axis} 偏离标定位置，请调至 {goal} ticks')

    def observe(self, uv, command):
        self.start_motion()
        self.check_fixed(self.spatial.read_ticks())
        self.motion.move_pair(command[:2])
        ticks, frame = self.motion.sample_wrist(command[2])
        axis_goals = dict(zip(FIXED_AXES, self.capture['origin']['fixed_ticks']))
        axis_goals.update(zip(AXES, command))
        trace = dict(axis_command_ticks=[int(axis_goals[axis]) for axis in range(1, 7)],
                     axis_readback_ticks=list(map(int, ticks)))
        pose = self.settle(ticks, frame)
        if pose is None:
            return dict(trace, unsettled=True)
        ticks, frame = pose
        trace['axis_readback_ticks'] = list(map(int, ticks))
        self.motion.pose = pose
        if tilt_degrees(frame, self.motion.level) > self.motion.tolerance:
            centered = self.motion.center_checked(
                self.limits[4], max_adjustments=self.thresholds.level_attempts, settle=self.settle,
                probe_ticks=self.thresholds.level_probe_ticks, improvement_deg=self.thresholds.level_improvement_deg)
            if centered is None:
                # Use the settled pose before wrist motion, even if restoration failed.
                self.check_fixed(ticks)
                actual = self.measured_uv(frame)
                return dict(trace, level_failure=self.motion.level_failure,
                            stall_reason=self.motion.level_failure,
                            ticks=[ticks[axis - 1] for axis in AXES],
                            measured_uv_mm=actual.tolist(), error_mm=float(np.linalg.norm(uv - actual)))
            wrist, (ticks, frame) = centered
            command = [*command[:2], wrist]
            trace['axis_command_ticks'][3] = int(self.motion.wrist_command)
            trace['axis_readback_ticks'] = list(map(int, ticks))
        self.check_fixed(ticks)
        measured = [ticks[axis - 1] for axis in AXES]
        position, orientation = self.spatial.relative_measurement(frame, self.capture)
        actual = project(position, self.inverse.model['plane'])
        return dict(trace, position=position.tolist(), quaternion=orientation.as_quat().tolist(),
                    timestamp_us=frame['timestamp_us'], ticks=measured, command_ticks=command,
                    target_uv_mm=uv.tolist(), measured_uv_mm=actual.tolist(),
                    error_mm=float(np.linalg.norm(uv - actual)))

    def settle(self, ticks, frame):
        deadline = time.monotonic() + self.thresholds.settle_seconds
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            try:
                observed, next_frame = self.spatial.stable_pose(after=frame['timestamp_us'],
                                                                  size=self.thresholds.settle_frames, timeout=remaining)
            except TimeoutError:
                return None
            if max(abs(p - q) for p, q in zip(ticks, observed, strict=True)) <= self.thresholds.settle_ticks:
                return observed, next_frame
            ticks, frame = observed, next_frame

    def bounded(self, command):
        return np.rint(np.clip(command, self.low, self.high)).astype(int).tolist()

    def correction(self, uv, sample):
        actual = np.asarray(sample['measured_uv_mm'])
        offsets = np.eye(2)
        derivative = (self.inverse.fit_commands(actual + offsets) -
                      self.inverse.fit_commands(actual - offsets)) / 2
        delta = np.clip((uv - actual) @ derivative, -self.thresholds.correction_ticks, self.thresholds.correction_ticks)
        feedback = np.asarray(sample['ticks'])
        command = feedback + delta
        below = (command < self.low - self.thresholds.limit_detection_ticks) & (
            np.abs(feedback - self.low) <= self.thresholds.limit_feedback_ticks)
        above = (command > self.high + self.thresholds.limit_detection_ticks) & (
            np.abs(feedback - self.high) <= self.thresholds.limit_feedback_ticks)
        return self.bounded(command), np.flatnonzero(below | above)

    def seek(self, uv, first, fallback=(), *, revisit=0, attempts=None, landings=None):
        nearest = np.argsort(np.linalg.norm(self.inverse.points - uv, axis=1))
        if revisit:
            nearest = np.roll(nearest, -(revisit % len(nearest)))
        seeds = [first, *fallback, *(self.inverse.commands[i].tolist() for i in nearest[:self.thresholds.probes])]
        observations, tried = [], []
        best_mismatch = None
        for _ in range(self.thresholds.probes):
            while seeds and any(np.max(np.abs(np.subtract(seeds[0], previous))) <= max(0, self.thresholds.probe_delta_ticks - 1)
                                for previous in tried):
                seeds.pop(0)
            if not seeds:
                break
            command = seeds.pop(0)
            tried.append(command)
            sample = self.observe(uv, command)
            details = sample or {}
            attempt = dict(command_ticks=details.get('axis_command_ticks'),
                           readback_ticks=details.get('axis_readback_ticks'),
                           measured_uv_mm=details.get('measured_uv_mm'), error_mm=details.get('error_mm'))
            if attempts is not None:
                attempts.append(attempt)
            if sample is None or sample.get('unsettled'):
                attempt['result'] = 'unsettled'
                continue
            if sample.get('level_failure'):
                attempt['result'] = sample['level_failure']
                return sample, 'stalled'
            measured = np.asarray(sample['ticks'])
            safe_pose = np.all((self.low <= measured) & (measured <= self.high))
            if not safe_pose:
                attempt['result'] = sample['stall_reason'] = 'joint_readback_out_of_range'
                return sample, 'stalled'
            if landings is not None:
                landings.append(sample)
            if sample['error_mm'] <= self.thresholds.position_mm:
                attempt['result'] = 'verified'
                if sample['command_ticks'] != sample['ticks']:
                    sample['requested_ticks'] = sample['command_ticks']
                    sample['command_ticks'] = sample['ticks'].copy()
                return sample, 'verified'
            corrected, limit_axes = self.correction(uv, sample)
            if np.max(np.abs(measured - sample['command_ticks'])) > self.thresholds.command_ticks:
                attempt['result'] = 'goal_not_reached'
                if best_mismatch is None or sample['error_mm'] < best_mismatch['error_mm']:
                    best_mismatch = sample
                seeds.insert(0, corrected)
                continue
            attempt['result'] = 'position_error'
            observations.append((sample, limit_axes))
            # Compare the MLS prediction and at least one independent measured starting point.
            seeds.insert(1 if len(tried) == 1 else 0, corrected)
            if len(limit_axes):
                axis = limit_axes[0]
                margin = self.thresholds.limit_inward_ticks
                inward = self.high[axis] - margin if sample['ticks'][axis] > (
                    self.low[axis] + self.high[axis]) / 2 else self.low[axis] + margin
                probe = sample['command_ticks'].copy()
                probe[axis] = int(np.clip(inward, self.low[axis], self.high[axis]))
                seeds.insert(0, probe)
        if not observations:
            if best_mismatch is not None:
                best_mismatch['stall_reason'] = 'goal_not_reached'
                return best_mismatch, 'stalled'
            return None, 'level'
        observations.sort(key=lambda result: result[0]['error_mm'])
        best, limit_axes = observations[0]
        credible = [row for row, _ in observations]
        feedback = np.asarray(best['ticks'])
        direction = (uv - best['measured_uv_mm']) / best['error_mm']
        tested = next((int(axis) for axis in limit_axes if any(
            abs(row['ticks'][axis] - feedback[axis]) >= self.thresholds.limit_probe_delta_ticks
            and direction @ np.subtract(row['measured_uv_mm'], best['measured_uv_mm']) < -self.thresholds.limit_probe_progress_mm
            and row['error_mm'] > best['error_mm'] for row in credible)), None)
        if tested is not None:
            best['boundary_evidence'] = [dict(ticks=row['ticks'], measured_uv_mm=row['measured_uv_mm'],
                                              error_mm=row['error_mm']) for row in credible]
            best['boundary'] = dict(axis=tested, sign=1 if feedback[tested] > (self.low[tested] + self.high[tested]) / 2 else -1,
                                    edge_uv_mm=best['measured_uv_mm'], direction=direction.tolist())
            return best, 'unreachable'
        best['coverage_blocked'] = len(credible) >= 2 and all(
            direction @ np.subtract(uv, row['measured_uv_mm']) > self.thresholds.position_mm for row in credible)
        return best, 'unresolved'

    def append(self, sample, *, replacement=None):
        if replacement is not None:
            sample['replacement_of'] = replacement
            self.dataset['replacements'][replacement] = len(self.dataset['samples'])
            self.run_state['replaced'] += 1
        else:
            self.run_state['added'] += 1
        self.dataset['samples'].append(sample)
        self.dataset['revision'] = uuid4().hex

    def eligible(self, uv):
        row = self.probes.get(point_key(uv), {})
        state = row.get('state')
        if state == 'verified':
            return not self.inverse.contains(uv)
        if state == 'unreachable':
            return row.get('error_mm') is not None and row['error_mm'] <= self.thresholds.position_mm
        if row.get('stall_reason') == 'adjacent_limit':
            # A deferred point has no measurement of its own. Reevaluate the
            # local evidence in each sweep instead of treating it as exhausted.
            return True
        if state == 'stalled' and row.get('threshold_key', self.default_threshold_key) not in self.compatible_threshold_keys:
            if not self.retry_stalled and self.same_limit_miss(uv, row):
                return False
            return True
        if state == 'stalled' and not self.retry_stalled:
            if self.retry_supported(uv, row):
                return True
            had_usable_pose = row.get('stall_reason') in ('goal_not_reached', 'measured_search') or any(
                attempt['result'] in ('goal_not_reached', 'position_error') for attempt in row.get('attempts', ()))
            if had_usable_pose and row.get('observation_version', 0) < OBSERVATION_VERSION:
                command = self.inverse.fit_commands(uv)
                return bool(np.all((self.low <= command) & (command <= self.high)))
        return state not in ('unreachable', 'stalled') or (state == 'stalled' and self.retry_stalled)

    def retry_supported(self, uv, row):
        count = row.get('support_samples')
        if count is None or row.get('state') != 'stalled' or row.get('stall_reason') in (
                'adjacent_limit', 'joint_readback_out_of_range'):
            return False
        nearby = any(np.linalg.norm(np.subtract(uv, sample['measured_uv_mm'])) <= self.thresholds.sparse_radius_mm
                     for sample in self.dataset['samples'][count:])
        return nearby and not self.same_limit_miss(uv, row)

    def clipped_limits(self, raw):
        clipped = np.asarray(raw) - np.clip(raw, self.low, self.high)
        return [(int(i), int(np.sign(clipped[i])))
                for i in np.flatnonzero(np.abs(clipped) > self.thresholds.edge_clip_ticks)]

    def same_limit_miss(self, uv, row):
        error = row.get('error_mm') or 0.
        if error <= self.thresholds.position_mm or error < self.thresholds.edge_miss_mm:
            return False
        previous = {tuple(limit) for limit in row.get('clipped_limits', ())}
        return bool(previous and previous.intersection(self.clipped_limits(self.inverse.fit_commands(uv))))

    def load_edge_misses(self):
        self.edge_misses = {}
        self.level_misses = {}
        legacy, level = [], []
        for uv, outcome in self.probes.items():
            error = outcome.get('error_mm')
            if outcome['state'] != 'stalled':
                continue
            if error is None and outcome.get('visits', 0) and outcome.get('stall_reason') in LEVEL_SEARCH_MISSES:
                level.append(uv)
            if not error or error < self.thresholds.edge_miss_mm or error <= self.thresholds.position_mm:
                continue
            if 'clipped_limits' in outcome:
                self.remember_edge_miss(uv, outcome['clipped_limits'], outcome.get('landing_uv_mm'))
            elif outcome.get('observation_version') and outcome.get('stall_reason') == 'goal_not_reached':
                # Old checkpoints retained settled target misses but omitted the
                # prediction. Only a cluster matching the current fit can defer a probe.
                legacy.append(uv)
        if legacy:
            predictions = self.inverse.fit_commands(np.asarray(legacy))
            for uv, raw in zip(legacy, predictions):
                self.remember_edge_miss(uv, self.clipped_limits(raw))
        if level:
            predictions = self.inverse.fit_commands(np.asarray(level))
            for uv, raw in zip(level, predictions):
                planar_clips = tuple(limit for limit in self.clipped_limits(raw) if limit[0] < 2)
                if len(planar_clips) == 2:
                    self.level_misses.setdefault(planar_clips, set()).add(uv)

    def frontier_side(self, uv):
        origin = self.frontier_origin if self.frontier_origin is not None else self.bounds.mean(axis=1)
        offset = uv - origin
        axis = int(np.argmax(np.abs(offset)))
        return ('右侧' if offset[0] >= 0 else '左侧') if axis == 0 else ('上方' if offset[1] >= 0 else '下方')

    def remember_edge_miss(self, uv, limits, landing=None):
        for limit in limits:
            self.edge_misses.setdefault(tuple(limit), {})[point_key(uv)] = landing

    def approach_limited(self, uv, raw, *, protect_hole=False):
        uv = np.asarray(uv)
        key = point_key(uv)
        side = self.frontier_side(uv) if self.frontier_origin is not None else None
        needed = self.thresholds.hole_neighbors if protect_hole else self.thresholds.edge_neighbors
        clipped = self.clipped_limits(raw)
        planar_clips = tuple(limit for limit in clipped if limit[0] < 2)
        corner_misses = self.level_misses.get(planar_clips, ()) if not protect_hole else ()
        for limit in clipped:
            witnesses = 0
            corner_anchors = []
            for point, landing in self.edge_misses.get(limit, {}).items():
                offset = uv - point
                if point == key or np.linalg.norm(offset) > self.thresholds.edge_neighbors_mm:
                    continue
                same_side = side is None or side == self.frontier_side(np.asarray(point))
                # Two matching planar limits identify a corner even across
                # the arbitrary boundary between two scheduling directions.
                corner = limit[0] < 2 and len(planar_clips) == 2 and not protect_hole and all(
                    point in self.edge_misses.get(axis_limit, {}) for axis_limit in planar_clips)
                if not same_side and not corner:
                    continue
                direction = None
                if landing is not None:
                    direction = np.subtract(point, landing)
                    length = np.linalg.norm(direction)
                    if not length:
                        continue
                    direction = direction / length
                    forward = offset @ direction
                    if forward < -self.thresholds.position_mm:
                        continue
                witnesses += 1
                if corner:
                    corner_anchors.append((point, direction))
            if witnesses >= needed:
                return True
            if corner_anchors:
                # Old wrist failures can corroborate a nearby measured miss at
                # the same two limits. They cannot establish a boundary alone.
                for point in corner_misses:
                    if point == key or point in self.edge_misses.get(limit, {}) or (
                            np.linalg.norm(uv - point) > self.thresholds.edge_neighbors_mm):
                        continue
                    if any(np.linalg.norm(np.subtract(point, anchor)) <= self.thresholds.edge_neighbors_mm
                           and (direction is None or (
                               np.subtract(point, anchor) @ direction >= -self.thresholds.position_mm
                               and (uv - anchor) @ direction >= 0))
                           for anchor, direction in corner_anchors):
                        witnesses += 1
                if witnesses >= needed:
                    return True
        return False

    def record_probe(self, index, sample, state, *, reason=None, clipped=(), attempts=None):
        uv = self.grid[index]
        key = point_key(uv)
        previous = self.probes.get(key, {})
        visits = previous.get('visits', 0) + (reason is None)
        if state == 'unresolved':
            state, reason = 'stalled', 'measured_search'
        if reason is None and sample:
            reason = sample.get('stall_reason')
        outcome = dict(state=state, visits=visits, pass_id=self.run_state['pass'],
                       error_mm=sample['error_mm'] if sample else None, observation_version=OBSERVATION_VERSION,
                       threshold_key=self.threshold_key, recorded_at_ns=time.time_ns())
        if reason != 'adjacent_limit':
            outcome['support_samples'] = len(self.dataset['samples'])
        if reason:
            outcome['stall_reason'] = reason
        if attempts:
            outcome['attempts'] = attempts
        if state == 'unreachable':
            outcome.update(evidence=sample['boundary_evidence'], boundary=sample['boundary'])
        elif state == 'stalled' and sample and sample.get('coverage_blocked'):
            outcome['coverage_blocked'] = True
        if (sample and state == 'stalled' and sample['error_mm'] is not None
                and sample['error_mm'] >= self.thresholds.edge_miss_mm
                and sample['error_mm'] > self.thresholds.position_mm):
            if sample.get('level_failure'):
                # Only planar axes already at their limit can explain an edge
                # miss in a pose whose wrist was never verified as level.
                clipped = [(axis, sign) for axis, sign in clipped if axis < 2
                           and abs(sample['ticks'][axis] - (self.high if sign > 0 else self.low)[axis])
                           <= self.thresholds.limit_feedback_ticks]
            outcome['clipped_limits'] = clipped
            outcome['landing_uv_mm'] = sample.get('measured_uv_mm')
            self.remember_edge_miss(uv, clipped, outcome['landing_uv_mm'])
        elif state == 'verified':
            for points in self.edge_misses.values():
                points.pop(key, None)
            for points in self.level_misses.values():
                points.discard(key)
        if state == 'unreachable' or previous.get('coverage_blocked') != outcome.get('coverage_blocked'):
            self.dataset['revision'] = uuid4().hex
        field = 'sparse_outcomes' if self.sparse else 'outcomes'
        self.run_state.setdefault(field, {})[str(index)] = outcome
        self.probes[key] = outcome
        if state == 'unreachable':
            self.update_confirmed()

    def probe(self, index, raw, *, protect_hole=False):
        uv = self.grid[index]
        if self.confirmed[index]:
            return None
        if not self.retry_stalled and not self.covered[index] and self.approach_limited(uv, raw, protect_hole=protect_hole):
            self.spatial.progress = f'已跳过边缘点 · U {uv[0]:g}、V {uv[1]:g} mm'
            previous = self.probes.get(point_key(uv), {})
            if not previous.get('visits') or previous.get('stall_reason') == 'adjacent_limit':
                self.record_probe(index, None, 'stalled', reason='adjacent_limit')
                self.save()
            return None
        previous = self.probes.get(point_key(uv), {})
        attempts, landings = [], []
        self.spatial.report_probe(uv)
        try:
            sample, state = self.seek(uv, self.bounded(raw), revisit=previous.get('visits', 0), attempts=attempts,
                                      landings=landings)
        finally:
            self.spatial.report_probe(None)
        if state == 'verified':
            # Record the reached target first so a nearby incidental pose does
            # not take its place in the measured cloud.
            self.store_landing(sample, verified=True)
        for landing in landings:
            if state != 'verified' or landing is not sample:
                self.store_landing(landing)
        self.record_probe(index, sample, state, clipped=self.clipped_limits(raw), attempts=attempts)
        self.save()
        return sample

    def store_landing(self, sample, *, verified=False):
        actual = np.asarray(sample['measured_uv_mm'])
        low, high = self.bounds.T
        if not verified and not np.all((low <= actual) & (actual <= high)):
            return
        cloud = np.asarray([*self.inverse.points, *(row['measured_uv_mm'] for row in self.dataset['samples'])])
        separated = np.min(np.linalg.norm(cloud - actual, axis=1)) >= self.thresholds.separation_mm
        if not separated and not (verified and not self.inverse.contains(sample['target_uv_mm'])):
            return
        row = dict(sample, verified=verified, command_ticks=list(sample['ticks']))
        if sample['command_ticks'] != row['command_ticks']:
            row['requested_ticks'] = list(sample['command_ticks'])
        self.append(row)

    def measured_uv(self, frame):
        position, _ = self.spatial.relative_measurement(frame, self.capture)
        return project(position, self.inverse.model['plane'])

    def last_probe_uv(self, current, sample=None):
        if self.motion is not None and self.motion.pose is not None:
            return self.measured_uv(self.motion.pose[1])
        if sample and sample.get('measured_uv_mm') is not None:
            return np.asarray(sample['measured_uv_mm'])
        return current

    def expand(self):
        visited = set()
        while True:
            self.spatial.check()
            candidates = np.array([i for i in np.flatnonzero(~self.covered & ~self.confirmed)
                                   if i not in visited and self.eligible(self.grid[i])], dtype=int)
            if not len(candidates):
                return
            holes = enclosed_holes(self.grid, self.covered)
            interior = candidates[holes[candidates]]
            by_side = {}
            for index in interior if len(interior) else candidates:
                side = '内部空洞' if holes[index] else self.frontier_side(self.grid[index])
                by_side.setdefault(side, []).append(index)
            targets = {}
            for side, indices in by_side.items():
                band, outer = next_band(self.grid, np.asarray(indices), self.inverse, self.thresholds.band_mm)
                targets.update((index, (side, outer)) for index in band)
            self.run_state['ring'] += 1
            before = int(self.covered.sum())
            added_before = self.run_state['added']
            clipped = target_count = 0
            current = self.measured_uv(self.spatial.stable_pose()[1])
            while targets:
                self.spatial.check()
                indices = list(targets)
                index = indices[nearest_offset(self.grid[indices], current)]
                side, outer = targets.pop(index)
                if self.covered[index] or self.confirmed[index]:
                    continue
                visited.add(index)
                uv = self.grid[index]
                phase = (f'第 {self.run_state["ring"]} 环 · {side} · '
                         f'距可查边界 {outer - self.thresholds.band_mm:g}–{outer:g} mm')
                self.spatial.progress = f'{phase} · U {uv[0]:g}、V {uv[1]:g} mm · 本环剩余 {len(targets) + 1}'
                raw = self.inverse.fit_commands(uv)
                clipped += int(np.any((raw < self.low) | (raw > self.high)))
                sample = self.probe(index, raw, protect_hole=bool(holes[index]))
                target_count += 1
                current = self.last_probe_uv(current, sample)
                if target_count % self.thresholds.refit_batch == 0:
                    self.refit()
                self.report('expand')
            self.refit()
            self.run_state['last_ring'] = dict(ring=self.run_state['ring'], targets=target_count,
                                               added=self.run_state['added'] - added_before,
                                               gained=int(self.covered.sum()) - before, clipped_predictions=clipped)
            self.report('expand')
            self.save()

    def refine(self):
        low, high = self.bounds.T
        done = self.run_state['refined']
        remaining = []
        for row in self.inverse.model['sources']:
            key, uv = row['source_key'], np.asarray(row['uv_mm'])
            if key not in done and np.all((low <= uv) & (uv <= high)) and self.inverse.contains(uv):
                remaining.append((key, uv, row['commanded_ticks']))
        current = None
        while remaining:
            self.spatial.check()
            if current is None:
                current = self.measured_uv(self.spatial.stable_pose()[1])
            points = np.asarray([uv for _, uv, _ in remaining])
            key, uv, commands = remaining.pop(nearest_offset(points, current))
            self.spatial.progress = f'平面优化 · U {uv[0]:g}、V {uv[1]:g} mm'
            self.report('optimize')
            first = self.inverse.query(uv)['command_ticks']
            sample = None
            self.spatial.report_probe(uv)
            try:
                baseline = self.observe(uv, first)
                if baseline is None or baseline.get('unsettled') or (not baseline.get('level_failure')
                                        and baseline['error_mm'] > self.thresholds.position_mm):
                    sample, state = self.seek(uv, commands, [first])
                    if state == 'verified':
                        sample['verified'] = True
                        self.append(sample, replacement=key)
            finally:
                self.spatial.report_probe(None)
            current = self.last_probe_uv(current, sample or baseline)
            done.append(key)
            self.save()
        self.refit()
        self.run_state['optimized'] = True

    def sparse_regions(self):
        # Explore one coarse grid step from local support outside the envelope.
        # Coverage still requires a verified measurement.
        hull = hull_part(self.inverse.points)
        halfspaces = np.asarray(hull['halfspaces'])
        envelope = np.all(self.grid @ halfspaces[:, :2].T + halfspaces[:, 2] <= 1e-8, axis=1)
        neighbors = cKDTree(np.unique(self.inverse.points, axis=0)).query(self.grid, k=2)[0]
        clearance = neighbors[:, 0].copy()
        radius = self.thresholds.sparse_radius_mm
        holes = enclosed_holes(self.grid, self.covered)
        gaps = ~self.covered & (holes | (envelope & (clearance <= radius)))
        edge = np.flatnonzero(~self.covered & ~envelope & ~holes & ~self.confirmed
                              & (clearance <= min(radius, self.thresholds.grid_mm))
                              & (neighbors[:, 1] <= radius))
        frontier = np.zeros(len(self.grid), dtype=bool)
        if len(edge):
            predicted = self.inverse.fit_commands(self.grid[edge])
            frontier[edge] = np.all((self.low <= predicted) & (predicted <= self.high), axis=-1)
        return clearance, holes, gaps, frontier

    def fill_sparse(self):
        visits = np.zeros(len(self.grid), dtype=int)
        planned_inverse = None
        self.sparse_distances = cKDTree(self.inverse.points).query(self.grid)[0]
        added_before = self.run_state['added']
        visited = 0
        current = None
        self.report('sparse')
        while True:
            self.spatial.check()
            if planned_inverse is not self.inverse:
                planned_inverse = self.inverse
                clearance, holes, gaps, frontier = self.sparse_regions()
                self.sparse_distances = clearance
                eligible = np.array([self.eligible(uv) for uv in self.grid])
                recheck = np.array([self.retry_supported(uv, self.probes.get(point_key(uv), {})) for uv in self.grid])
            # A target gets at most one retry this sweep, and only when a refit
            # brought in nearby measurements that the failed attempt did not use.
            candidates = np.flatnonzero(eligible & ~self.confirmed & ((visits == 0) | ((visits == 1) & recheck)))
            sparse = self.covered & (clearance >= self.thresholds.sparse_gap_mm)
            priority = next((candidates[mask[candidates]] for mask in (holes, gaps | recheck, sparse, frontier)
                             if np.any(mask[candidates])), ())
            if not len(priority):
                self.refit()
                if planned_inverse is self.inverse:
                    break
                continue
            if current is None:
                current = self.measured_uv(self.spatial.stable_pose()[1])
            index = priority[nearest_offset(self.grid[priority], current)]
            visits[index] += 1
            uv = self.grid[index]
            kind = '补充稀疏点'
            if gaps[index] or recheck[index]:
                kind = '复测新增实测点附近的空洞' if recheck[index] else '补采空洞'
            elif frontier[index]:
                kind = '沿可达边缘补采'
            recheck[index] = False
            self.spatial.progress = f'{kind} · U {uv[0]:g}、V {uv[1]:g} mm'
            old_count = self.run_state['added']
            raw = self.inverse.fit_commands(uv)
            sample = self.probe(index, raw, protect_hole=bool(holes[index]))
            current = self.last_probe_uv(current, sample)
            added = self.run_state['added'] - old_count
            if added:
                measured = np.array([row['measured_uv_mm'] for row in self.dataset['samples'][-added:]])
                clearance = np.minimum(clearance, cKDTree(measured).query(self.grid)[0])
                self.sparse_distances = clearance
            visited += 1
            if (added and frontier[index]) or visited % self.thresholds.refit_batch == 0:
                self.refit()
            self.report('sparse')
        self.refit()
        self.report('sparse_done')
        self.save()
        summary = self.run_state['summary']
        self.spatial.progress = (f'本轮新增 {self.run_state["added"] - added_before} 个实测点'
                                 f' · 蓝区仍有 {summary["sparse"]} 个稀疏网格点'
                                 f' · 内部仍有 {summary["unresolved_holes"]} 个空洞点')

    def prepare(self, signature):
        self.spatial.check()
        self.capture, self.signature = self.spatial.data, signature
        self.default_threshold_key = threshold_id(plane_thresholds(
            level_deg=self.capture['settings']['horizontal_tolerance_deg']))
        self.limits = {axis: axis_bounds(signature[axis - 1]) for axis in AXES}
        self.low, self.high = np.asarray(list(self.limits.values())).T
        self.spatial.progress = '正在加载平面模型'
        self.inverse = self.load_inverse(self.capture)
        self.legacy = self.load_legacy(self.capture)
        self.dataset = read_automatic(self.path, self.capture)
        if self.dataset is None:
            self.dataset = dict(version=1, reference=automatic_reference(self.capture), revision=uuid4().hex,
                                samples=[], replacements={}, rectangles=[], method=self.inverse.model['mls'],
                                runs={})
        bounds = self.bounds.tolist()
        spacings = (self.thresholds.grid_mm, self.thresholds.sparse_grid_mm)
        self.run_key = (json.dumps(bounds) if spacings == (SPACING, SPACING / 2)
                        else json.dumps([bounds, *spacings]))
        if not self.sparse and bounds not in self.dataset['rectangles']:
            self.dataset['rectangles'].append(bounds)
            self.dataset['revision'] = uuid4().hex
        self.run_state = self.dataset['runs'].setdefault(
            self.run_key, dict(bounds_uv_mm=bounds, spacing_mm=spacings[0], sparse_spacing_mm=spacings[1],
                               outcomes={}, ring=0, added=0, replaced=0, refined=[], optimized=False, finished=False))
        self.run_state['pass'] = self.run_state.get('pass', 0) + 1
        self.run_state.pop('stop_reason', None)
        self.probes = saved_probes(self.dataset)
        self.covered = self.inverse.contains(self.grid)
        home = project([row['position'] for row in self.capture['samples']], self.inverse.model['plane'])
        self.frontier_origin = np.median(home, axis=0)
        self.save()
        self.refit()
        self.update_confirmed()
        self.load_edge_misses()

    def run(self, signature):
        self.prepare(signature)
        if self.sparse:
            self.fill_sparse()
            return
        outcomes = self.run_state['outcomes']
        newly_stalled = mark_stalled(self.grid, self.inverse, outcomes, min_visits=self.thresholds.stall_visits,
                                     reason='attempts', position_mm=self.thresholds.position_mm)
        self.probes.update((point_key(self.grid[int(index)]), row)
                           for index, row in outcomes.items() if row['state'] == 'stalled'
                           and self.probes.get(point_key(self.grid[int(index)]), {}).get('state') != 'verified')
        self.report('expand')
        self.expand()
        summary = self.run_state['summary']
        stop_reason = None
        if newly_stalled:
            stop_reason = '剩余实测点已达到复测次数，已跳过'
        elif any(row.get('pass_id') == self.run_state['pass'] and row['state'] == 'stalled'
                 for row in outcomes.values()):
            stop_reason = '各方向已停止扩环，已记录未能到达的实测点'
        if self.optimize and not self.run_state['optimized']:
            self.refine()
        if stop_reason:
            self.run_state['stop_reason'] = stop_reason
        self.run_state['finished'] = True
        self.report('stalled' if stop_reason else 'done')
        self.save()
        if stop_reason:
            if self.spatial.sent_axes:
                failures = self.spatial.hold(signature)
                if failures:
                    self.spatial.error = '扩环已停止，保持未确认，' + '，'.join(failures)
            self.spatial.progress = '各方向扫描结束 · ' + stop_reason if newly_stalled else '各方向扫描结束 · 失败点已标注'
        elif summary['pending']:
            self.spatial.progress = '本轮标定结束，仍有待确认点，可以继续实测'
        else:
            self.spatial.progress = '二维标定完成，可以开始 yaw 分片标定'
