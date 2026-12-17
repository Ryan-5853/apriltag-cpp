"""Motion for the planar sweep and single-pass position sampling."""

import math

from static_motion import StaticMotion, JOINT_STEP, WRIST_STEP, MOVE_INTERVAL, relative_vertical
from spatial import clamp_tick, poses_are_stable
from sts import ServoError, TICKS_PER_TURN


def pitch_deg(frame, level):
    # Fixed base on 31.147: positive ID4 ticks rotate about mocap world +X.
    _, y, z = relative_vertical(frame, level)
    return math.degrees(math.atan2(-y, z))


class LandingWindow:
    """Final sampling gate. Never compare joint feedback with a command."""
    def __init__(self, settings):
        self.settings = settings
        self.resets = 0
        self.frames = []
        self.elapsed = 0.

    def reset(self):
        if self.frames:
            self.resets += 1
        self.frames.clear()
        self.elapsed = 0.

    def push(self, now, ticks, frame):
        s = self.settings
        stamp = frame['timestamp_us']
        if self.frames:
            gap = (stamp - self.frames[-1]['timestamp_us']) / 1e6
            if not 0 < gap <= s.mocap_gap_seconds or now-self.last > s.mocap_gap_seconds:
                self.reset()
        if self.frames:
            low = list(map(min, self.low, ticks))
            high = list(map(max, self.high, ticks))
            span = max(b-a for a,b in zip(low, high))
            if span > s.settle_ticks or not poses_are_stable(
                    [*self.frames, frame], position_mm=s.mocap_jitter_mm, angle_deg=s.mocap_jitter_deg):
                self.reset()
            else:
                self.low, self.high = low, high
        if not self.frames:
            self.start = now
            self.low = self.high = list(ticks)
        self.last = now
        self.frames.append(frame)
        self.elapsed = min(now-self.start, (stamp-self.frames[0]['timestamp_us'])/1e6)
        return self.elapsed >= s.landing_seconds and len(self.frames) >= s.settle_frames

    def summary(self):
        return dict(seconds=round(self.elapsed, 4), frames=len(self.frames), resets=self.resets,
                    tick_spans=[b-a for a,b in zip(self.low, self.high)])


class CommandMotion(StaticMotion):
    def __init__(self, spatial, signature, limits, tolerance, settings):
        super().__init__(spatial, signature, limits, min(tolerance, settings.fine_deg, settings.moving_deg),
                         level_cap=settings.moving_deg)
        self.settings = settings
        self.gain = 360. / TICKS_PER_TURN

    def pitch(self):
        return pitch_deg(self.pose[1], self.level)

    def learn(self, fixed):
        # The sweep rectangle bounds the samples, not the starting pose.
        self.measure(fixed, fixed=True)
        ticks, frame = self.spatial.stable_pose()
        initial = []
        self.limits = dict(self.limits)
        for axis in (2, 3, 4):
            record = self.signature[axis-1]
            physical = sorted(record[end]['ticks'] for end in ('left', 'right'))
            q = clamp_tick(ticks[axis-1], physical)
            initial.append(q)
            low, high = self.limits[axis]
            self.limits[axis] = [min(low, q), max(high, q)]
        self.pair = initial[:2]
        self.measure(list(zip((2, 3, 4), initial)))

    def center(self, bounds, **kwargs):
        # Keep room for the symmetric wrist samples in the original sweep.
        target = clamp_tick(self.wrist_command, bounds)
        while self.wrist_command != target:
            self.adjust_wrist(self.wrist_step(target, self.settings.level_probe_ticks))
            if abs(self.pitch()) > self.settings.moving_deg:
                raise ServoError('腕部对称采样范围与水平位置不兼容，请检查腕部范围和半幅')
        if not self.precise(bounds):
            raise ServoError(f'腕部中心找平失败，{self.level_failure}，剩余俯仰误差 {abs(self.pitch()):.2f}°')
        return self.wrist_command, self.pose

    def settle(self, ticks, frame):
        # Require a quiet readback interval, then a fresh mocap window.
        s = self.settings
        while True:
            self.spatial.check()
            try:
                quiet, middle = self.spatial.stable_pose(after=frame['timestamp_us'], size=2,
                                                         timeout=s.settle_seconds)
            except TimeoutError:
                ticks, frame = self.spatial.stable_pose(size=1)
                continue
            if max(abs(a-b) for a, b in zip(ticks, quiet)) <= s.settle_ticks:
                last, end = self.spatial.stable_pose(after=middle['timestamp_us'], size=s.settle_frames)
                if max(abs(a-b) for a, b in zip(quiet, last)) <= s.settle_ticks:
                    return last, end
                quiet, middle = last, end
            ticks, frame = quiet, middle

    def measure(self, goals, *, fixed=False, size=4):
        pose = super().measure(goals, fixed=fixed, size=size)
        if size > 1:
            self.pose = self.settle(*pose)
        return self.pose

    def precise(self, bounds):
        """Use the fixed wrist polarity, checking a fresh settled pose after each step."""
        self.exhausted = False
        self.level_failure = ''
        progress = self.spatial.progress
        settings = self.settings
        direction = 0
        reversals = 0
        best = abs(self.pitch())
        stalled_ticks = 0
        try:
            while abs(self.pitch()) > self.tolerance:
                pitch = self.pitch()
                sign = -1 if pitch > 0 else 1
                if direction and direction != sign:
                    if abs(pitch) > settings.moving_deg:
                        self.level_failure = '俯仰大幅反向，检查动捕参考'
                        return False
                    reversals += 1
                    if reversals > max(2, settings.level_attempts):
                        self.level_failure = '水平附近反复越过目标'
                        return False
                    stalled_ticks = 0
                    best = abs(pitch)
                direction = sign
                # Approach monotonically; only fine adjustments shrink after overshoot.
                cap = WRIST_STEP if abs(pitch) > settings.moving_deg else settings.level_probe_ticks
                size = max(1, min(cap, round(.75 * abs(pitch) / self.gain)) // (2**min(reversals, 4)))
                goal = clamp_tick(self.wrist_command + sign*size, bounds)
                delta = goal - self.wrist_command
                if delta * sign <= 0:
                    self.exhausted = True
                    self.level_failure = '腕部已到所需方向的指令边界'
                    return False
                self.spatial.progress = f'{progress} · 俯仰 {pitch:+.2f}° · 腕指令 {goal}'
                self.adjust_wrist(goal)
                error = abs(self.pitch())
                if error <= self.tolerance:
                    return True
                if error < best - settings.level_improvement_deg:
                    best, stalled_ticks = error, 0
                else:
                    stalled_ticks += abs(delta)
                if error > best + max(1., settings.level_improvement_deg) and pitch*self.pitch() > 0:
                    self.level_failure = '腕部修正后俯仰误差增大'
                    return False
                if stalled_ticks >= max(48, 2*cap):
                    self.level_failure = '腕指令已改变，动捕俯仰无明显改善'
                    return False
            return True
        finally:
            self.spatial.progress = progress

    def confirm_landing(self, bounds):
        self.landing = None
        for _ in range(1 + self.settings.level_attempts):
            if not self.precise(bounds):
                return False
            window = LandingWindow(self.settings)
            self.pose = self.spatial.stable_pose(after=self.pose[1]['timestamp_us'], landing=window)
            self.landing = window.summary()
            if abs(self.pitch()) <= self.tolerance:
                return True
        self.level_failure = '停稳后俯仰仍超差'
        return False

    def travel(self, target, wrist=None):
        # Short coordinated commands. Only a fresh frame is required between steps.
        progress = self.spatial.progress
        pauses = 0
        self.exhausted = False
        while True:
            self.pose = self.spatial.stable_pose(after=self.pose[1]['timestamp_us'], size=1)
            tilt = abs(self.pitch())
            if tilt > self.settings.moving_deg:
                pauses += 1
                self.spatial.progress = '俯仰超限，暂停肩肘并找平'
                # Cancel remaining shoulder/elbow travel at current positions.
                stop = [clamp_tick(self.pose[0][i-1], self.limits[i]) for i in (2, 3)]
                self.measure(list(zip((2, 3), stop)))
                self.pair = stop
                if not self.precise(self.limits[4]):
                    return False
                if pauses > max(3, self.settings.level_attempts):
                    self.level_failure = "换点中反复俯仰超限"
                    return False
                self.spatial.progress = progress
                continue
            if self.pair == target:
                self.pose = self.settle(*self.pose)
                return True
            remaining = max(abs(q-p) for p, q in zip(self.pair, target))
            steps = (remaining + JOINT_STEP - 1) // JOINT_STEP
            step = [round(p + (q-p)/steps) for p, q in zip(self.pair, target)]
            anticipated = sum((g or 0.) * (q-p) for g, p, q in zip(self.pair_gains, self.pair, step))
            if wrist is not None:
                anticipated = (self.gain or 0.) * (self.wrist_goal-wrist) / steps
            goal = self.level_step(self.limits[4], tilt, JOINT_STEP, anticipated)
            # Estimate shoulder/elbow response only on isolated, settled moves.
            unknown = next((i for i in (0, 1) if self.pair_gains[i] is None
                            and abs(step[i]-self.pair[i]) >= 6), None)
            if wrist is None and self.gain and unknown is not None and tilt <= self.tolerance:
                self.learn_pair_gain(unknown, step[unknown])
                continue
            self.measure([(2, step[0]), (3, step[1]), (4, goal)], size=1)
            self.pair = step
            self.spatial.cancel.wait(MOVE_INTERVAL)

    def move_pair(self, target):
        if not self.travel(target):
            tilt = abs(self.pitch())
            raise ServoError(f'初采换点找平失败，{self.level_failure}，俯仰误差 {tilt:.2f}°，腕指令 {self.wrist_command} ticks')
