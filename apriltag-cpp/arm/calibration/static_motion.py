"""Keep the end effector near level while moving between static samples."""

import math

import numpy as np
from scipy.spatial.transform import Rotation

from spatial import clamp_tick
from sts import TICKS_PER_TURN

MAX_LEVEL_TOLERANCE = 10.
PITCH_PROBE = 12
JOINT_STEP = 16
WRIST_STEP = 36
MOVE_INTERVAL = .06
MIN_PROBE_TICKS = 3
MAX_PITCH_PER_TICK = 3 * 360 / TICKS_PER_TURN


def active_level(data):
    level = data.get('mocap_level', data['level'])
    origin = data.get('mocap_origin') or {}
    if level and 'alignment_xyzw' in origin:
        return dict(level, alignment_xyzw=origin['alignment_xyzw'])
    return level


def relative_vertical(frame, level):
    attitude = Rotation.from_quat(frame['quaternion'])
    if 'alignment_xyzw' in level:
        attitude = Rotation.from_quat(level['alignment_xyzw']) * attitude
    relative = attitude * Rotation.from_quat(level['quaternion']).inv()
    return relative.apply([0, 0, 1])


def tilt_degrees(frame, level):
    vertical = relative_vertical(frame, level)
    return math.degrees(math.atan2(math.hypot(*vertical[:2]), vertical[2]))


class StaticMotion:
    def __init__(self, spatial, signature, limits, tolerance, *, level_cap=MAX_LEVEL_TOLERANCE):
        self.spatial, self.signature, self.limits = spatial, signature, limits
        self.level = active_level(spatial.data)
        self.tolerance = min(tolerance, level_cap)
        self.direction = 1 if signature[3]['right']['ticks'] > signature[3]['left']['ticks'] else -1
        self.axis = self.gain = self.pose = self.pair = self.wrist_goal = None
        self.wrist_command = None
        self.pair_gains = [None, None]
        self.level_failure = None

    def pitch(self):
        vertical = relative_vertical(self.pose[1], self.level)
        along = self.axis[1] * vertical[0] - self.axis[0] * vertical[1]
        return math.degrees(math.atan2(along, vertical[2]))

    def measure(self, goals, *, fixed=False, size=4):
        self.pose = self.spatial.measure(goals, self.signature, None if fixed else self.limits,
                                         size=size)
        wrist = dict(goals).get(4)
        if not fixed and wrist is not None:
            self.wrist_goal = self.wrist_command = wrist
        return self.pose

    def adjust_wrist(self, goal):
        delta = goal - self.wrist_goal
        before = Rotation.from_quat(self.pose[1]['quaternion'])
        self.measure([(4, goal)])
        if self.gain is not None or abs(delta) < MIN_PROBE_TICKS:
            return
        self.learn_wrist_response(before, delta)

    def learn_wrist_response(self, before, delta):
        turn = Rotation.from_quat(self.pose[1]['quaternion']) * before.inv()
        axis = turn.as_rotvec()[:2]
        magnitude = np.linalg.norm(axis)
        gain = math.degrees(magnitude) / abs(delta)
        if magnitude >= math.radians(.15) and gain <= MAX_PITCH_PER_TICK:
            self.axis = axis / magnitude * math.copysign(1, delta * self.direction)
            self.gain = self.direction * gain

    def learn_polarity(self):
        original = self.wrist_goal
        low, high = self.limits[4]
        candidates = {clamp_tick(original - PITCH_PROBE, (low, high)),
                      clamp_tick(original + PITCH_PROBE, (low, high))}
        candidates = sorted(candidates, key=lambda q: (-abs(q - original), q))
        for goal in candidates:
            if goal == self.wrist_goal:
                continue
            self.adjust_wrist(goal)
            if self.gain is not None:
                return

    def learn(self, fixed):
        self.pose = self.spatial.stable_pose()
        origin = self.spatial.data['origin']['ticks']
        self.pair = [clamp_tick(origin[axis - 2], self.limits[axis]) for axis in (2, 3)]
        initial_wrist = clamp_tick(origin[2], self.limits[4])
        self.measure(fixed, fixed=True)
        self.measure([(4, initial_wrist)])
        self.learn_polarity()
        self.measure(list(zip((2, 3), self.pair)))

    def wrist_step(self, target, step=WRIST_STEP):
        return clamp_tick(target, (self.wrist_goal - step, self.wrist_goal + step))

    def level_step(self, bounds, tilt, step=WRIST_STEP, anticipated=0.):
        goal = self.wrist_goal
        if self.gain:
            error = self.pitch() if tilt > self.tolerance else 0.
            goal = round(goal - (error + anticipated) / self.gain)
        return self.wrist_step(clamp_tick(goal, bounds), step)

    def move_step(self, step):
        self.pose = self.spatial.stable_pose(after=self.pose[1]['timestamp_us'], size=1)
        deltas = [goal - current for current, goal in zip(self.pair, step)]
        anticipated = sum((gain or 0.) * delta for gain, delta in zip(self.pair_gains, deltas))
        goals = list(zip((2, 3), step))
        wrist = self.level_step(self.limits[4], tilt_degrees(self.pose[1], self.level),
                                JOINT_STEP, anticipated)
        if wrist != self.wrist_goal:
            goals.append((4, wrist))
        self.measure(goals, size=1)
        self.pair = step
        self.spatial.cancel.wait(MOVE_INTERVAL)

    def learn_pair_gain(self, index, goal):
        # Measure the first scheduled move of this joint with the other goals fixed.
        self.pose = self.spatial.stable_pose(after=self.pose[1]['timestamp_us'])
        before = self.pitch()
        delta = goal - self.pair[index]
        self.measure([(index + 2, goal)])
        gain = math.remainder(self.pitch() - before, 360.) / delta
        self.pair_gains[index] = gain if abs(gain) <= MAX_PITCH_PER_TICK else 0.
        self.pair[index] = goal

    def move_pair(self, target):
        while self.pair != target:
            step = [clamp_tick(q, (old - JOINT_STEP, old + JOINT_STEP)) for old, q in zip(self.pair, target)]
            unknown = next((i for i, goal in enumerate(step)
                            if self.pair_gains[i] is None and abs(goal - self.pair[i]) >= MIN_PROBE_TICKS), None)
            if self.gain is not None and unknown is not None:
                self.learn_pair_gain(unknown, step[unknown])
            else:
                self.move_step(step)

    def center(self, bounds, *, max_adjustments=None):
        self.pose = self.spatial.stable_pose(after=self.pose[1]['timestamp_us'])
        progress = self.spatial.progress
        seen = {}
        low, high = bounds
        probes = set(range(low, high + 1, WRIST_STEP)) | {high}
        adjustments = 0
        while True:
            tilt = tilt_degrees(self.pose[1], self.level)
            current = self.wrist_goal
            if tilt <= self.tolerance and low <= current <= high:
                self.spatial.progress = progress
                return current, self.pose
            if max_adjustments is not None and adjustments >= max_adjustments:
                self.spatial.progress = progress
                return None
            self.spatial.progress = f'{progress} · 正在找平，当前倾斜 {tilt:.1f}°'
            previous = seen.get(current)
            if previous is not None and abs(tilt - previous) > 1.:
                seen.clear()
            if low <= current <= high:
                seen[current] = tilt
            target = self.level_step(bounds, tilt)
            if target != current and target not in seen:
                self.adjust_wrist(target)
                adjustments += 1
                continue
            remaining = probes.difference(seen)
            if remaining:
                nearest = min(remaining, key=lambda q: (abs(q - current), q))
                self.adjust_wrist(self.wrist_step(nearest))
                adjustments += 1
                continue
            best = min(seen, key=seen.get)
            if best != current:
                self.adjust_wrist(self.wrist_step(best))
                adjustments += 1
            elif max_adjustments is not None:
                self.spatial.progress = progress
                return None
            else:
                self.spatial.progress = f'{progress} · 当前最接近水平的倾斜 {tilt:.1f}°，持续检测'
                self.pose = self.spatial.stable_pose(after=self.pose[1]['timestamp_us'])

    def center_checked(self, bounds, *, max_adjustments, settle, probe_ticks, improvement_deg):
        """Use settled tilt to judge each local probe and restore the best pose after a miss."""
        progress = self.spatial.progress
        low, high = bounds
        self.level_failure = None
        best = self.pose[0][3]
        tilt = tilt_degrees(self.pose[1], self.level)
        if not low <= best <= high:
            self.level_failure = 'wrist_out_of_range'
            return None
        self.wrist_goal = best
        suggestion = self.level_step(bounds, tilt, probe_ticks)
        preferred = 1 if suggestion > best else -1
        rejected = set()
        self.level_failure = 'level_budget_exhausted'

        def move(goal):
            pose = settle(*self.measure([(4, goal)]))
            if pose is None or not low <= pose[0][3] <= high:
                return None
            self.pose = pose
            self.wrist_goal = pose[0][3]
            return tilt_degrees(pose[1], self.level)

        try:
            for _ in range(max_adjustments):
                if tilt <= self.tolerance:
                    self.level_failure = None
                    return best, self.pose
                candidate = None
                for direction in (preferred, -preferred):
                    goal = clamp_tick(best + direction * probe_ticks, bounds)
                    if direction not in rejected and goal != best:
                        candidate = direction, goal
                        break
                if candidate is None:
                    self.level_failure = 'level_directions_exhausted'
                    return None
                direction, goal = candidate
                before = Rotation.from_quat(self.pose[1]['quaternion'])
                self.spatial.progress = f'{progress} · 正在找平，当前倾斜 {tilt:.1f}°'
                observed = move(goal)
                if observed is not None:
                    delta = self.wrist_goal - best
                    if delta * direction >= MIN_PROBE_TICKS:
                        self.learn_wrist_response(before, delta)
                    if observed <= self.tolerance or tilt - observed >= improvement_deg:
                        best, tilt, preferred = self.wrist_goal, observed, direction
                        rejected.clear()
                        continue

                # Come back before trying the opposite direction.
                if observed is None:
                    self.spatial.send_goals([(4, best)], self.signature, self.limits)
                    self.level_failure = 'level_probe_unstable'
                    return None
                restored = move(best)
                if restored is None or restored > tilt + improvement_deg:
                    self.level_failure = 'level_restore_unconfirmed'
                    return None
                best, tilt = self.wrist_goal, restored
                rejected.add(direction)
            if tilt <= self.tolerance:
                self.level_failure = None
                return best, self.pose
            return None
        finally:
            self.spatial.progress = progress

    def sample_wrist(self, goal):
        while True:
            step = self.wrist_step(goal)
            at_sample = step == goal
            pose = self.measure([(4, step)], size=4 if at_sample else 1)
            if at_sample:
                return pose
            self.spatial.cancel.wait(MOVE_INTERVAL)
