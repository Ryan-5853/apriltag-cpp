"""Shared stabilized mocap sampling and calibrated servo motion."""

import time
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

from kinematics import LOCAL, relative_pose
from spatial import clamp_tick, mocap_frame, poses_are_stable, simulated_frame
from sts import ServoError


def axis_bounds(record):
    return sorted(record[end]['ticks'] for end in ('left', 'right'))


def aligned_mocap_frame(frame, data):
    mounted = data.get('mocap_origin')
    if mounted is None:
        return frame
    origin = data['origin']
    # Treat both origins as measurements at the same joint pose. Express the
    # old tracker pose in the new tracker's local coordinates before applying it.
    to_local = Rotation.from_quat(mounted['quaternion']).inv()
    offset = to_local.apply(np.subtract(origin['position'], mounted['position']))
    rotation = Rotation.from_quat(frame['quaternion'])
    return dict(frame, position=np.asarray(frame['position']) + rotation.apply(offset),
                quaternion=(rotation * to_local * Rotation.from_quat(origin['quaternion'])).as_quat())


class MocapMotion:
    mocap_url = None
    mocap_source = None
    pose_stability = None
    pose_gap_seconds = .5

    @staticmethod
    def relative_measurement(frame, data):
        frame = aligned_mocap_frame(frame, data)
        basis = LOCAL if data['coordinate_frame'] == 'legacy_rotated_z_180' else None
        return relative_pose(frame['position'], frame['quaternion'], data['origin'], basis=basis)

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

    def stable_pose(self, *, after=None, size=4, timeout=None):
        window = deque(maxlen=size)
        latest = after if after is not None else -1
        started = time.monotonic()
        changed_at = started
        progress = self.progress
        while True:
            self.check()
            if timeout is not None and time.monotonic() - started >= timeout:
                raise TimeoutError('等待动捕位姿稳定超时')
            try:
                ticks = self.read_ticks()
            except ServoError:
                self.progress = f'{progress} · 等待关节回读'
                if self.arm.simulate:
                    window.clear()
                    self.cancel.wait(.1)
                    continue
                ticks = None
            try:
                frame = self.frame(ticks)
            except (OSError, ValueError, KeyError, TypeError):
                window.clear()
                self.progress = f'{progress} · 等待动捕恢复'
                self.cancel.wait(.1)
                continue
            timestamp = frame['timestamp_us']
            if timestamp < latest:
                window.clear()
            if timestamp != latest:
                latest = timestamp
                changed_at = time.monotonic()
                window.append(frame)
                if ticks is not None and len(window) == size and poses_are_stable(window, **(self.pose_stability or {})):
                    self.progress = progress
                    return ticks, frame
            elif time.monotonic() - changed_at > self.pose_gap_seconds:
                window.clear()
            if ticks is not None and time.monotonic() - started > .5:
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
