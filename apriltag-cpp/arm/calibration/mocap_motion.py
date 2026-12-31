"""Shared stabilized mocap sampling and calibrated servo motion."""

import time
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from kinematics import LOCAL, relative_pose
from spatial import FIXED_TOLERANCE, clamp_tick, mocap_frame, poses_are_stable, simulated_frame
from sts import ServoError


def axis_bounds(record):
    return sorted(record[end]['ticks'] for end in ('left', 'right'))


def check_manual_end(arm, axis, tick):
    """Manual axes stay at their current position, outside the archived motion plan."""
    record = arm.active_calibration(arm.joints[axis])
    if not record:
        raise ValueError(f'ID {axis} 缺少与当前舵机匹配的行程标定')
    low, high = axis_bounds(record)
    if tick is None or not low <= tick <= high:
        raise ValueError(f'ID {axis} 回读 {tick} ticks 超出当前标定行程 {low}–{high} ticks')


def configured_end(data):
    home = data.get('home_ticks')
    if home is None:
        return None
    if not isinstance(home, list) or len(home) != 6 or any(type(t) is not int for t in home):
        raise ValueError('关节原点无效，请重新保存六轴原点')
    return home[4:]


def verify_end_home(arm, end):
    for axis, expected in zip((5, 6), end):
        check_manual_end(arm, axis, expected)
        tick = arm.sample(arm.joints[axis])
        check_manual_end(arm, axis, tick)
        if abs(tick - expected) > FIXED_TOLERANCE:
            raise ValueError(f'ID {axis} 回读 {tick}，末端原点 {expected} ticks，请先回到关节原点')


def active_origin(data):
    # The original home retains servo limits and the archived workspace identity.
    return data.get('mocap_origin') or data['origin']


def alignment(origin):
    return Rotation.from_quat(origin.get('alignment_xyzw', [0., 0., 0., 1.]))


def remount(data, frame):
    """Register the new world against the fixed home of the archived samples."""
    previous = active_origin(data)
    reference = previous.get('reference_xyzw', previous['quaternion'])
    correction = Rotation.from_quat(reference) * Rotation.from_quat(frame['quaternion']).inv()
    mounted = dict(frame, reference_xyzw=reference, alignment_xyzw=correction.as_quat().tolist(),
                   alignment_deg=float(np.degrees(correction.magnitude())))
    return dict(data, mocap_origin=mounted)


def aligned_displacement(position, origin):
    return alignment(origin).apply(np.asarray(position) - origin['position'])


class MocapMotion:
    mocap_url = None
    mocap_source = None
    pose_stability = None
    pose_gap_seconds = .5

    @staticmethod
    def relative_measurement(frame, data):
        basis = LOCAL if data['coordinate_frame'] == 'legacy_rotated_z_180' else None
        origin = active_origin(data)
        tracked = frame['position']
        if 'tracker_offset_mm' in origin:
            tracked = np.asarray(tracked) + Rotation.from_quat(frame['quaternion']).apply(origin['tracker_offset_mm'])
        position, rotation = relative_pose(tracked, frame['quaternion'], origin, basis=None)
        if 'alignment_xyzw' in origin:
            correction = alignment(origin)
            position = correction.apply(position)
            rotation = correction * rotation * correction.inv()
        if basis is not None:
            return basis @ position, Rotation.from_matrix(basis @ rotation.as_matrix() @ basis.T)
        return position, rotation

    def check(self):
        if self.cancel.is_set():
            raise ServoError('任务已停止')
        if self.arm.session != self.session or self.arm.bus is None:
            raise ServoError('串口会话已断开')

    def read_ticks(self):
        with self.arm.lock:
            self.check()
            ticks = []
            for axis in range(1, 7):
                self.last_ticks[axis] = self.arm.bus.position(axis)
                ticks.append(self.last_ticks[axis])
        return ticks

    def frame(self, ticks):
        if self.arm.simulate:
            return simulated_frame(ticks[:5])
        if self.mocap_source is not None:
            return self.mocap_source.frame()
        return mocap_frame(self.mocap_url)

    def stable_pose(self, *, after=None, size=4, timeout=None, landing=None, average=False):
        window = deque(maxlen=size)
        latest = after if after is not None else -1
        started = time.monotonic()
        changed_at = started
        progress = self.progress
        while True:
            self.check()
            if timeout is not None and time.monotonic() - started >= timeout:
                self.progress = progress
                raise TimeoutError('等待动捕位姿稳定超时')
            try:
                ticks = self.read_ticks()
            except ServoError:
                if landing is not None:
                    landing.reset()
                self.progress = f'{progress} · 等待关节回读'
                if self.arm.simulate:
                    window.clear()
                    self.cancel.wait(.1)
                    continue
                ticks = None
            try:
                frame = self.frame(ticks)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                window.clear()
                if landing is not None:
                    landing.reset()
                self.progress = f'{progress} · 等待动捕恢复（{exc}）'
                self.cancel.wait(.1)
                continue
            timestamp = frame['timestamp_us']
            if timestamp < latest or time.monotonic() - changed_at > self.pose_gap_seconds:
                window.clear()
            if timestamp != latest:
                latest = timestamp
                changed_at = time.monotonic()
                window.append(frame)
                if landing is not None:
                    ready = ticks is not None and landing.push(changed_at, ticks, frame)
                else:
                    ready = ticks is not None and len(window) == size and poses_are_stable(
                        window, **(self.pose_stability or {}))
                if ready:
                    self.progress = progress
                    if average:
                        frame = dict(frame, position=np.mean([f['position'] for f in window], axis=0).tolist(),
                                     quaternion=Rotation.from_quat([f['quaternion'] for f in window]).mean().as_quat().tolist())
                    return ticks, frame
            elif time.monotonic() - changed_at > self.pose_gap_seconds:
                window.clear()
            if landing is not None and ticks is not None:
                self.progress = f'{progress} · 连续停稳 {landing.elapsed:.2f} / {landing.settings.landing_seconds:g} 秒'
            elif ticks is not None and time.monotonic() - started > .5:
                self.progress = f'{progress} · 等待动捕位姿稳定'
            self.cancel.wait(.06)

    def send_goals(self, goals, signature, scan_limits=None):
        with self.arm.lock:
            self.check()
            bus = self.arm.bus
            for axis, target in goals:
                bounds = scan_limits[axis] if scan_limits is not None else axis_bounds(signature[axis - 1])
                if not bounds[0] <= target <= bounds[1]:
                    raise ServoError(f'ID {axis} 指令超出设定范围')
            released = [axis for axis, _ in goals if not bus.torque(axis)]
            self.check()
            self.sent_axes.update(axis for axis, _ in goals)
            bus.set_goals(goals)
            for axis in released:
                self.check()
                bus.set_torque(axis, 1)

    def hold(self, signature):
        failures = []
        with self.arm.lock:
            if self.arm.session != self.session or self.arm.bus is None:
                return ['串口已断开']
            for axis in sorted(self.sent_axes):
                try:
                    try:
                        position = self.arm.bus.position(axis)
                    except ServoError:
                        position = self.last_ticks.get(axis)
                        if position is None:
                            raise ServoError('没有有效回读位置') from None
                    self.arm.bus.set_goal(axis, clamp_tick(position, axis_bounds(signature[axis - 1])))
                except (OSError, ServoError) as exc:
                    failures.append(f'ID {axis} {exc}')
        return failures

    def measure(self, goals, signature, scan_limits=None, *, size=4):
        _, before = self.stable_pose(size=1)
        self.send_goals(goals, signature, scan_limits)
        return self.stable_pose(after=before['timestamp_us'], size=size)
