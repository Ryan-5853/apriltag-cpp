"""Capture a four-axis pose table using encoder feedback and motion capture."""

import json
import math
import threading
import time
from itertools import pairwise, product
from urllib.request import urlopen

import numpy as np
from scipy.spatial.transform import Rotation

from arm import atomic_json
from kinematics import RAD_PER_TICK, forward, relative_pose
from pose_table import PoseTable
from sts import ServoError, ServoStatus, TICKS_PER_TURN

MOCAP_URL = 'http://192.168.31.23:8080/api/v1/poses'
TRACKER = 'soarm'
AXES = (1, 2, 3, 4)
FIXED_AXES = (5, 6)
FIXED_TOLERANCE = 12
POSITION_TOLERANCE = 5
SETTLED_TOLERANCE = 12
MAX_STEP = 55
MIN_Z = -200.
LIVE_STOP_Z = -185.
MOCAP_RECOVERY_TIMEOUT = 6.
POSITION_ERROR_LIMIT = 10.
ANGLE_ERROR_LIMIT = 5.
SIMULATION_AXES = [([0, 0, 1], [-130, 0, 0]), ([0, 1, 0], [-110, 0, -160]),
                   ([0, 1, 0], [-75, 0, -100]), ([0, 1, 0], [-35, 0, -42]),
                   ([1, 0, 0], [0, 0, 0])]


class TrackingUnavailable(ValueError):
    pass


class ZLimit(ServoError):
    def __init__(self, height):
        super().__init__(f'末端 Z = {height:.1f} mm，触发 Z 制动保护')
        self.height = height


class Obstruction(ServoError):
    pass


class StepTimeout(ServoError):
    pass


def mocap_frame(url=None):
    try:
        with urlopen(url or MOCAP_URL, timeout=.45) as response:
            packet = json.load(response)
    except OSError as exc:
        raise TrackingUnavailable('暂时无法读取动捕数据') from exc
    return tracked_frame(packet)


def tracked_frame(packet, tracker=TRACKER):
    tracked = packet['poses'].get(tracker)
    if not tracked or tracked['status'] != 'live' or not tracked['pose']:
        raise TrackingUnavailable(f'动捕 {tracker} 暂时丢失或数据过期')
    frame = tracked['pose']
    position, quaternion = frame['position'], frame['quaternion']
    if (len(position) != 3 or len(quaternion) != 4
            or not all(math.isfinite(value) for value in (*position, *quaternion))
            or not .9 <= np.linalg.norm(quaternion) <= 1.1):
        raise ValueError('动捕位姿格式无效')
    return dict(position=position, quaternion=quaternion, timestamp_us=int(frame['timestamp_us']))


def simulated_frame(ticks):
    position, rotation = forward(SIMULATION_AXES, (np.asarray(ticks) - 2048) * RAD_PER_TICK)
    return dict(position=position.tolist(), quaternion=rotation.as_quat().tolist(),
                timestamp_us=time.time_ns() // 1000)


def poses_are_stable(frames, *, position_mm=2., angle_deg=1.5):
    positions = np.array([frame['position'] for frame in frames])
    rotations = Rotation.from_quat([frame['quaternion'] for frame in frames])
    return (np.max(np.linalg.norm(positions - positions.mean(axis=0), axis=1)) <= position_mm
            and np.max((rotations[0].inv() * rotations).magnitude()) <= np.deg2rad(angle_deg))


def normalized_pair(ticks, record):
    left, right = (record[end]['ticks'] for end in ('left', 'right'))
    return sorted((value - left) / (right - left) for value in ticks)


def resolve_limits(limits, signature):
    if not isinstance(limits, list) or len(limits) != len(AXES):
        raise ValueError('请填写 ID 1–4 的上下限')
    resolved = []
    for axis, pair, record in zip(AXES, limits, signature):
        if (not isinstance(pair, list) or len(pair) != 2
                or any(type(value) not in (int, float) for value in pair)
                or not 0 <= pair[0] < pair[1] <= 1):
            raise ValueError(f'ID {axis} 上下限须在 0–1 之间，且下限小于上限')
        left, right = (record[end]['ticks'] for end in ('left', 'right'))
        lo, hi = sorted(left + value * (right - left) for value in pair)
        low, high = math.ceil(lo - 1e-9), math.floor(hi + 1e-9)
        if high - low < 80:
            span = math.ceil(80 / abs(right - left) * 10000) / 10000
            raise ValueError(f'ID {axis} 范围太窄，请将归一化跨度扩大到至少约 {span:.4f}')
        resolved.append([low, high])
    return resolved


def levels(low, high):
    return sorted({low, round((low + high) / 2), high})


def clamp_tick(tick, bounds):
    low, high = bounds
    return max(low, min(high, tick))


def serpentine(grid):
    if not grid:
        return [()]
    tail = serpentine(grid[1:])
    return [(value, *point) for index, value in enumerate(grid[0])
            for point in (tail if index % 2 == 0 else reversed(tail))]


def new_data():
    return dict(version=2, origin=None, limits=None, normalized_limits=None, samples=[],
                events=[], sparse_done=0, checks=[], dense_done=0, complete=False)


class Spatial:
    def __init__(self, arm, path, legacy_path=None):
        self.arm, self.path = arm, path
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.data = new_data()
        source = path if path.exists() else legacy_path
        if source and source.exists():
            with source.open(encoding='utf-8') as stream:
                saved = json.load(stream)
            if saved.get('version') == 2:
                self.data = saved
            elif saved.get('origin'):
                origin = saved['origin']
                self.data['origin'] = {key: origin[key] for key in
                                       ('position', 'quaternion', 'timestamp_us', 'signature')}
                self.data['origin'].update(ticks=origin['ticks'][:4],
                                           fixed_ticks=[origin['ticks'][4], origin['gripper_ticks']])
                if saved.get('limits'):
                    self.data['limits'] = saved['limits'][:4]
                    self.data['normalized_limits'] = [normalized_pair(pair, record) for pair, record in
                                                      zip(self.data['limits'], origin['signature'])]
        self.job = self.error = self.table = self.session = None
        self.progress = ''
        self.sent_axes = set()
        self.last_checked = {}
        self.tracking = None
        self.retreat_path = []
        self.setup_axis = None

    def state(self):
        with self.lock:
            data = self.data
            checks = [row for row in data['checks'] if row.get('position_error') is not None]
            return dict(origin=data['origin'], limits=data['normalized_limits'], samples=list(data['samples']),
                        events=list(data['events']), complete=data['complete'], job=self.job,
                        progress=self.progress, error=self.error, tracker=TRACKER, minimum_z=MIN_Z,
                        live_stop_z=LIVE_STOP_Z, sparse_done=data['sparse_done'],
                        checked_cells=len(data['checks']), dense_done=data['dense_done'],
                        dense_regions=len([row for row in data['checks'] if row.get('refine')]),
                        max_position_error=max((row['position_error'] for row in checks), default=None),
                        max_angle_error=max((row['angle_error'] for row in checks), default=None))

    def lookup(self, ticks):
        if (not isinstance(ticks, list) or len(ticks) != len(AXES)
                or any(type(q) not in (int, float) or not 0 <= q < TICKS_PER_TURN for q in ticks)):
            raise ValueError('请提供 ID 1–4 的有效回读 ticks')
        with self.lock:
            if not self.data['complete']:
                raise ValueError('请先完成空间采样')
            if self.table is None:
                self.table = PoseTable(self.data['samples'], self.data['limits'])
            pose = self.table.lookup(ticks)
            fixed_ticks = self.data['origin']['fixed_ticks']
        if pose is None:
            raise ValueError('该关节组合超出实测插值范围')
        return dict(ticks=ticks, fixed_ticks=fixed_ticks, **pose)

    def live_pose(self):
        with self.lock:
            origin = self.data['origin']
        if not origin:
            return None
        if self.arm.simulate:
            with self.arm.lock:
                ticks = [self.arm.joints[axis]['ticks'] for axis in (*AXES, 5)]
            if None in ticks:
                return None
            frame = self.simulated_frame(ticks)
        else:
            frame = mocap_frame()
        position, rotation = relative_pose(frame['position'], frame['quaternion'], origin)
        return dict(position=position.tolist(), quaternion=rotation.as_quat().tolist(),
                    timestamp_us=frame['timestamp_us'])

    def command(self, action, body):
        with self.lock:
            if action == 'stop':
                self.cancel.set()
                return
            if self.job:
                raise ValueError('空间任务正在执行')
            if action == 'clear':
                if body.get('confirmed') is not True:
                    raise ValueError('请先确认清除空间标定')
                self.replace_data(new_data())
                self.error, self.progress = None, '已清除空间标定'
                return
            if action not in ('origin', 'limits', 'home', 'collect'):
                raise ValueError('未知的空间标定操作')
            with self.arm.lock:
                if not self.arm.bus or self.arm.draft or body.get('session') != self.arm.session:
                    raise ValueError('请结束手动标定并连接机械臂')
                signature = [self.arm.active_calibration(joint) for joint in self.arm.joints.values()]
                if any(record is None for record in signature):
                    raise ValueError('请先保存六轴的关节端点')
                origin = self.data['origin']
                if action != 'origin' and (not origin or signature != origin['signature']):
                    raise ValueError('请先采集当前机械臂的原点')
                if action == 'limits':
                    normalized = body.get('limits')
                    limits = resolve_limits(normalized, signature)
                    if not self.in_range(origin['ticks'], limits=limits):
                        raise ValueError('指定范围需要包含原点的前四轴位置')
                    if limits != self.data['limits']:
                        self.replace_data(dict(new_data(), origin=origin, limits=limits,
                                               normalized_limits=normalized))
                    elif normalized != self.data['normalized_limits']:
                        self.replace_data(dict(self.data, normalized_limits=normalized))
                    return
                if action in ('home', 'collect') and not self.data['limits']:
                    raise ValueError('请先保存前四轴的运动范围')
                self.arm.spatial_busy = True
                self.session = self.arm.session
            self.job, self.error, self.progress = action, None, ''
            self.cancel.clear()
            self.sent_axes.clear()
            self.last_checked.clear()
            self.retreat_path.clear()
            self.tracking = None
            threading.Thread(target=self.run, args=(action, signature), daemon=True).start()

    def replace_data(self, data):
        atomic_json(self.path, data)
        self.data = data
        self.table = None

    def update(self, message):
        with self.lock:
            self.progress = message

    def check(self):
        if self.cancel.is_set():
            raise ValueError('任务已停止')

    def snapshot(self, monitor=True):
        self.check()
        with self.arm.lock:
            if self.arm.session != self.session or self.arm.bus is None:
                raise ServoError('串口会话已断开')
            feedback = []
            for axis in AXES:
                result = self.arm.bus.feedback(axis)
                self.last_checked[axis] = result[0]
                feedback.append(result)
            fixed = []
            for axis in FIXED_AXES:
                if axis == self.setup_axis:
                    result = self.arm.bus.feedback(axis)
                    feedback.append(result)
                    self.last_checked[axis] = result[0]
                    fixed.append(result[0])
                else:
                    fixed.append(self.arm.bus.position(axis))
        if monitor:
            for axis, measured, expected in zip(FIXED_AXES, fixed, self.data['origin']['fixed_ticks']):
                if self.setup_axis is not None and axis >= self.setup_axis:
                    continue
                if abs(measured - expected) > FIXED_TOLERANCE:
                    raise ServoError(f'ID {axis} 偏离固定位置，已停止空间任务')
        return feedback, fixed

    simulated_frame = staticmethod(simulated_frame)

    def frame(self, feedback, fixed):
        if self.arm.simulate:
            return self.simulated_frame([row[0] for row in feedback[:len(AXES)]] + fixed[:1])
        return mocap_frame()

    def tracked_frame(self, feedback, fixed, *, monitor=True, retreat_floor=None):
        frame = self.frame(feedback, fixed)
        timestamp = frame['timestamp_us']
        now = time.monotonic()
        if self.tracking is None or timestamp > self.tracking[0]:
            self.tracking = timestamp, now
        elif now - self.tracking[1] > .5:
            raise TrackingUnavailable('动捕数据暂时停止更新')
        if monitor:
            height = frame['position'][2] - self.data['origin']['position'][2]
            if retreat_floor is not None:
                if height <= MIN_Z or height < retreat_floor:
                    raise ServoError(f'退回时 Z 降至 {height:.1f} mm，已停止')
            elif height <= LIVE_STOP_Z:
                raise ZLimit(height)
        return frame

    def wait_for_tracking(self, *, monitor=True, retreat_floor=None, deadline=None):
        if self.sent_axes:
            self.confirm_hold()
        progress = self.progress
        self.update('动捕暂不可用，等待新位姿')
        timestamp = self.tracking[0] if self.tracking else -1
        deadline = deadline if deadline is not None else time.monotonic() + MOCAP_RECOVERY_TIMEOUT
        while time.monotonic() < deadline:
            feedback, fixed = self.snapshot(monitor)
            try:
                frame = self.tracked_frame(feedback, fixed, monitor=monitor, retreat_floor=retreat_floor)
                if frame['timestamp_us'] > timestamp:
                    self.update(progress)
                    return feedback, fixed, frame
            except TrackingUnavailable:
                pass
            self.cancel.wait(.10)
        self.check()
        raise TrackingUnavailable('等待动捕恢复超时，请检查遮挡和连接')

    def stable_pose(self, monitor=True):
        window = []
        deadline = time.monotonic() + 2 * MOCAP_RECOVERY_TIMEOUT
        while time.monotonic() < deadline:
            feedback, fixed = self.snapshot(monitor)
            ticks = [row[0] for row in feedback]
            try:
                frame = self.tracked_frame(feedback, fixed, monitor=monitor)
            except TrackingUnavailable:
                self.wait_for_tracking(monitor=monitor, deadline=min(deadline, time.monotonic() + MOCAP_RECOVERY_TIMEOUT))
                window.clear()
                continue
            if not window or frame['timestamp_us'] > window[-1][1]['timestamp_us']:
                window = (window + [(ticks + fixed, frame)])[-4:]
            if len(window) == 4 and all(row[1] < 12 for row in feedback):
                if (np.max(np.ptp([entry for entry, _ in window], axis=0)) <= 4
                        and poses_are_stable([entry for _, entry in window])):
                    # Keep an actual encoder reading and its paired mocap frame.
                    return dict(frame, ticks=ticks, fixed_ticks=fixed)
            self.cancel.wait(.06)
        raise ServoError('未取得稳定的新动捕帧与关节回读')

    @staticmethod
    def in_range(ticks, *, limits):
        return len(ticks) == len(limits) and all(lo <= q <= hi for q, (lo, hi) in zip(ticks, limits))

    def motion_axes(self):
        return AXES if self.setup_axis is None else (self.setup_axis,)

    def axis_limits(self, axis):
        if axis in AXES:
            return self.data['limits'][axis - 1]
        servo = self.data['origin']['signature'][axis - 1]['servo']
        return servo['min_ticks'], servo['max_ticks']

    def motion_limits(self):
        if self.setup_axis is None:
            return self.data['limits']
        low, high = self.axis_limits(self.setup_axis)
        fixed = self.data['origin']['fixed_ticks'][FIXED_AXES.index(self.setup_axis)]
        if not low <= fixed <= high:
            raise ServoError(f'ID {self.setup_axis} 固定位置超出舵机限位')
        return [(low, high)]

    def motion_feedback(self, feedback):
        return feedback if self.setup_axis is None else feedback[-1:]

    def hold(self, fallback=None):
        failures = []
        with self.arm.lock:
            if self.arm.session != self.session or self.arm.bus is None:
                return ['串口已断开']
            for axis in sorted(self.sent_axes):
                try:
                    try:
                        position = self.arm.bus.position(axis)
                    except ServoError:
                        position = (fallback or {}).get(axis, self.last_checked[axis])
                    self.arm.bus.set_goal(axis, clamp_tick(position, self.axis_limits(axis)))
                except (OSError, ServoError, KeyError) as exc:
                    failures.append(f'ID {axis} {exc}')
        return failures

    def confirm_hold(self, fallback=None):
        failures = self.hold(fallback) if self.sent_axes else []
        if failures:
            raise ServoError('保持位置未确认，' + '，'.join(failures))

    def move_step(self, goal, *, retreat_floor=None):
        try:
            return self.send_step(goal, retreat_floor=retreat_floor)
        except TrackingUnavailable:
            feedback, _, _ = self.wait_for_tracking(retreat_floor=retreat_floor)
            return [row[0] for row in self.motion_feedback(feedback)]

    def send_step(self, goal, *, retreat_floor=None):
        feedback, fixed = self.snapshot()
        controlled = self.motion_feedback(feedback)
        measured = [row[0] for row in controlled]
        axes, limits = self.motion_axes(), self.motion_limits()
        if not self.in_range(goal, limits=limits):
            raise ServoError('关节目标超出设定范围')
        initial_frame = self.tracked_frame(feedback, fixed, retreat_floor=retreat_floor)
        height = initial_frame['position'][2] - self.data['origin']['position'][2]
        if height < LIVE_STOP_Z + 25:
            goal = [max(q - 15, min(q + 15, target)) for q, target in zip(measured, goal)]
            goal = [clamp_tick(q, bounds) for q, bounds in zip(goal, limits)]
        active = [(index, axis) for index, axis in enumerate(axes)
                  if (abs(measured[index] - goal[index]) > POSITION_TOLERANCE
                      or self.setup_axis is not None and controlled[index][1] >= 12)]
        if not active:
            return measured
        if retreat_floor is None and (not self.retreat_path or measured != self.retreat_path[-1]):
            self.retreat_path.append(measured)
        with self.arm.lock:
            if self.arm.session != self.session or self.arm.bus is None:
                raise ServoError('串口会话已断开')
            for index, axis in active:
                self.check()
                self.sent_axes.add(axis)
                if not self.arm.bus.torque(axis):
                    self.arm.bus.set_goal(axis, clamp_tick(measured[index], limits[index]))
                    self.arm.bus.set_torque(axis, 1)
                self.arm.bus.set_goal(axis, goal[index])
        deadline = time.monotonic() + 2.5
        loaded = {}
        settled = []
        while time.monotonic() < deadline:
            feedback, fixed = self.snapshot()
            controlled = self.motion_feedback(feedback)
            latest = [row[0] for row in controlled]
            frame = self.tracked_frame(feedback, fixed, retreat_floor=retreat_floor)
            fresh = frame['timestamp_us'] > initial_frame['timestamp_us']
            now = time.monotonic()
            for index, axis in active:
                ticks, speed, load, _ = controlled[index]
                if abs(ticks - goal[index]) > 13 and speed < 12 and abs(load) >= 700:
                    loaded.setdefault(axis, now)
                    if now - loaded[axis] >= .24:
                        raise Obstruction(f'ID {axis} 持续高负载且位置停滞（负载 {load}）')
                else:
                    loaded.pop(axis, None)
            if fresh and all(abs(latest[index] - goal[index]) <= POSITION_TOLERANCE and controlled[index][1] < 12
                             for index, _ in active):
                return latest
            if all(speed < 12 and abs(load) < 700 for _, speed, load, _ in controlled):
                settled = (settled + [latest])[-3:]
                if fresh and len(settled) == 3 and np.max(np.ptp(settled, axis=0)) <= 3:
                    self.confirm_hold()
                    return latest
            else:
                settled.clear()
            self.cancel.wait(.04)
        raise StepTimeout('运动超时，未取得稳定的关节回读')

    def move_to(self, current, target, *, retreat_floor=None, stop_if=None):
        limits = self.motion_limits()
        distance = max(abs(a - b) for a, b in zip(current, target))
        remaining = math.ceil(distance / (POSITION_TOLERANCE + 1)) + 2
        while distance > POSITION_TOLERANCE and remaining:
            self.check()
            ratio = min(1., MAX_STEP / distance)
            goal = [round(a + (b - a) * ratio) for a, b in zip(current, target)]
            goal = [clamp_tick(q, bounds) for q, bounds in zip(goal, limits)]
            updated = self.move_step(goal, retreat_floor=retreat_floor)
            if stop_if is not None and stop_if(updated):
                return updated
            error = max(abs(a - b) for a, b in zip(updated, target))
            if error >= distance:
                # Give the same short step one more chance after a tracking pause
                # or a stationary readback. The measurement can still be useful.
                updated = self.move_step(goal, retreat_floor=retreat_floor)
                if stop_if is not None and stop_if(updated):
                    return updated
                error = max(abs(a - b) for a, b in zip(updated, target))
                if error >= distance:
                    return updated
            current, distance = updated, error
            remaining -= 1
        return current

    def motion_start(self):
        feedback, fixed = self.snapshot()
        current = [row[0] for row in feedback]
        try:
            try:
                self.tracked_frame(feedback, fixed)
            except TrackingUnavailable:
                feedback, _, _ = self.wait_for_tracking()
                current = [row[0] for row in feedback]
        except ZLimit as exc:
            return self.retreat_after_fault(exc)
        return current

    def position_fixed_axes(self):
        self.update('正在将 ID 5、6 回到已保存的固定位置')
        for axis, target in zip(FIXED_AXES, self.data['origin']['fixed_ticks']):
            self.setup_axis = axis
            self.retreat_path.clear()
            try:
                feedback, _ = self.snapshot()
                current, speed, _, _ = self.motion_feedback(feedback)[0]
                self.retreat_path.append([current])
                if abs(current - target) <= POSITION_TOLERANCE and speed >= 12:
                    self.move_step([target])
                else:
                    self.move_to([current], [target])
                feedback, _ = self.snapshot()
                actual, speed, _, _ = self.motion_feedback(feedback)[0]
                if abs(actual - target) > POSITION_TOLERANCE or speed >= 12:
                    raise ServoError(f'ID {axis} 回位未确认（目标 {target}，回读 {actual} ticks）')
                self.sent_axes.discard(axis)
            except (ZLimit, Obstruction, ServoStatus) as exc:
                if axis in self.sent_axes:
                    self.retreat_after_fault(exc)
                raise ServoError(f'ID {axis} 回位触发保护，采样已停止。{exc}') from exc
            finally:
                self.setup_axis = None
                self.retreat_path.clear()

    def retreat_feedback(self, after=None):
        feedback, fixed = self.snapshot()
        try:
            frame = self.tracked_frame(feedback, fixed, retreat_floor=MIN_Z)
        except TrackingUnavailable:
            feedback, _, frame = self.wait_for_tracking(retreat_floor=MIN_Z)
        if after is not None and frame['timestamp_us'] <= after:
            feedback, _, frame = self.wait_for_tracking(retreat_floor=MIN_Z)
        return self.motion_feedback(feedback), frame

    def retreat_targets(self, current):
        if self.setup_axis is None:
            targets = []
            if self.data['samples']:
                sample = self.data['samples'][-1]
                target = sample.get('requested_ticks', sample['ticks'])
                limits = self.motion_limits()
                targets.append(list(target) if self.in_range(target, limits=limits)
                               else [clamp_tick(tick, bounds)
                                     for tick, bounds in zip(target, limits)])
            targets.append(self.data['origin']['ticks'])
            for target in targets:
                yield target
            return
        while self.retreat_path:
            yield self.retreat_path.pop()

    def force_retreat(self, cause):
        destination = '上一个稳定采样点' if self.setup_axis is None else '实测轨迹'
        self.update(f'{cause}，正在返回{destination}')
        # A latched overload can prevent the position register from being read.
        # In that case attempt the last verified position through normal writes.
        fallback = None
        if isinstance(cause, ServoStatus) and self.retreat_path:
            fallback = dict(zip(self.motion_axes(), self.retreat_path[-1]))
        self.confirm_hold(fallback)
        feedback, frame = self.retreat_feedback()
        current = [row[0] for row in feedback]
        start = current
        tried = set()
        last_fault = None

        reached_clearance = False

        def stop_if_clear(ticks):
            nonlocal current, frame, reached_clearance
            current = ticks
            if max(abs(a - b) for a, b in zip(start, current)) <= POSITION_TOLERANCE:
                return False
            feedback, frame = self.retreat_feedback(after=frame['timestamp_us'])
            current = [row[0] for row in feedback]
            height = frame['position'][2] - self.data['origin']['position'][2]
            reached_clearance = (height > LIVE_STOP_Z
                                 and max(abs(a - b) for a, b in zip(start, current)) > POSITION_TOLERANCE
                                 and all(speed < 12 and abs(load) < 700 for _, speed, load, _ in feedback))
            return reached_clearance

        for target in self.retreat_targets(current):
            self.check()
            key = tuple(target)
            if key in tried or max(abs(a - b) for a, b in zip(current, target)) <= POSITION_TOLERANCE:
                continue
            tried.add(key)
            label = '上一个稳定采样点' if self.setup_axis is None and len(tried) == 1 else f'第 {len(tried)} 个回退位置'
            self.update(f'保护回退 · 正在返回{label}')
            try:
                self.move_to(current, target, retreat_floor=MIN_Z, stop_if=stop_if_clear)
            except (Obstruction, ServoStatus, StepTimeout) as exc:
                if isinstance(exc, ServoStatus) and (exc.servo_id not in self.motion_axes() or not exc.status & 0x20):
                    raise
                last_fault = exc
                self.confirm_hold()
                feedback, frame = self.retreat_feedback()
                current = [row[0] for row in feedback]
                continue
            if reached_clearance:
                if max(abs(a - b) for a, b in zip(current, target)) > POSITION_TOLERANCE:
                    self.retreat_path.append(target)
                self.retreat_path.append(current)
                height = frame['position'][2] - self.data['origin']['position'][2]
                self.update(f'已回到安全区间 · Z = {height:.1f} mm')
                return current
        detail = f'。最近一次回退异常：{last_fault}' if last_fault else ''
        raise ServoError(f'已追溯所有可用实测位置，仍无法确认安全区间{detail}')

    def retreat_after_fault(self, exc):
        if isinstance(exc, ServoStatus) and (exc.servo_id not in self.motion_axes() or not exc.status & 0x20):
            raise exc
        event = dict(kind='z' if isinstance(exc, ZLimit) else 'stall', reason=str(exc), retreated=False)
        try:
            recovered = self.force_retreat(exc)
            event['retreated'] = True
            return recovered
        finally:
            with self.lock:
                self.replace_data(dict(self.data, events=[*self.data['events'], event]))

    def visit(self, current, target, *, capture=True):
        if not self.retreat_path:
            self.retreat_path.append(current)
        try:
            current = self.move_to(current, target)
            if not capture:
                return current, None
            measured = self.stable_pose()
        except (ZLimit, Obstruction, ServoStatus) as exc:
            return self.retreat_after_fault(exc), None
        ticks = measured['ticks']
        position, rotation = relative_pose(measured['position'], measured['quaternion'], self.data['origin'])
        return ticks, dict(ticks=ticks, position=position.tolist(), quaternion=rotation.as_quat().tolist(),
                           timestamp_us=measured['timestamp_us'], requested_ticks=list(target))

    def save_visit(self, sample, **progress):
        with self.lock:
            if sample is not None:
                progress['samples'] = [*self.data['samples'], sample]
            self.replace_data(dict(self.data, **progress))

    def collect(self):
        if self.data['complete']:
            self.update('空间采样已完成')
            return
        self.position_fixed_axes()
        current = self.motion_start()
        grid = [levels(lo, hi) for lo, hi in self.data['limits']]
        sparse = serpentine(grid)
        cells = list(product(*(list(pairwise(axis)) for axis in grid)))
        for index in range(self.data['sparse_done'], len(sparse)):
            self.update(f'稀疏采样 {index + 1}/{len(sparse)}')
            current, sample = self.visit(current, sparse[index])
            self.save_visit(sample, sparse_done=index + 1)

        # Keep probes out of the baseline even when resuming a partially saved sweep.
        if 'sparse_count' not in self.data:
            self.save_visit(None, sparse_count=len(self.data['samples']))
        baseline = PoseTable(self.data['samples'][:self.data['sparse_count']], self.data['limits'])
        for index in range(len(self.data['checks']), len(cells)):
            self.update(f'单元中心验证 {index + 1}/{len(cells)}')
            target = [round((lo + hi) / 2) for lo, hi in cells[index]]
            current, sample = self.visit(current, target)
            report = self.check_sample(baseline, sample)
            self.save_visit(sample, checks=[*self.data['checks'], report])

        dense_targets = dict.fromkeys(
            point for cell, report in zip(cells, self.data['checks']) if report['refine']
            for point in serpentine([levels(lo, hi) for lo, hi in cell]))
        known = set(sparse)
        known.update(tuple(round((lo + hi) / 2) for lo, hi in cell) for cell in cells)
        dense = [point for point in dense_targets if point not in known]
        for index in range(self.data['dense_done'], len(dense)):
            self.update(f'高误差区域加密 {index + 1}/{len(dense)}')
            current, sample = self.visit(current, dense[index])
            self.save_visit(sample, dense_done=index + 1)

        self.check()
        table = PoseTable(self.data['samples'], self.data['limits'])
        if not table.samples:
            raise ServoError('遍历结束，未取得有效样本')
        with self.lock:
            self.replace_data(dict(self.data, complete=True))
            self.table = table
        result = self.park(current)
        coverage = '四维分段线性查表可用' if table.mesh is not None else '实测覆盖不足，当前仅支持样本点查询'
        self.update(f'采样完成 · {coverage} · {result}')

    @staticmethod
    def check_sample(table, sample):
        if sample is None:
            return dict(refine=False, status='skipped')
        pose = table.lookup(sample['ticks'])
        if pose is None:
            return dict(refine=True, status='outside')
        position_error = math.dist(pose['position'], sample['position'])
        predicted, observed = Rotation.from_quat([pose['quaternion'], sample['quaternion']])
        angle_error = math.degrees((predicted.inv() * observed).magnitude())
        return dict(position_error=position_error, angle_error=angle_error,
                    refine=position_error > POSITION_ERROR_LIMIT or angle_error > ANGLE_ERROR_LIMIT)

    def park(self, current):
        self.update('正在返回已采集的原点')
        home = self.data['origin']['ticks']
        current, _ = self.visit(current, home, capture=False)
        deviation = max(abs(a - b) for a, b in zip(current, home))
        return '已返回原点' if deviation <= SETTLED_TOLERANCE else f'回原点最大偏差 {deviation} ticks'

    def run(self, action, signature):
        try:
            if action == 'origin':
                origin = self.stable_pose(monitor=False)
                gripper = signature[5]
                if min(abs(origin['fixed_ticks'][1] - gripper[end]['ticks']) for end in ('left', 'right')) > FIXED_TOLERANCE:
                    raise ValueError('请先将 ID 6 保持在当前使用的夹爪端点')
                with self.lock:
                    self.replace_data(dict(new_data(), origin=dict(origin, signature=signature)))
                self.update('已采集原点及 ID 5、6 固定位置')
            elif action == 'collect':
                self.collect()
            elif action == 'home':
                self.update(self.park(self.motion_start()))
        except (OSError, ValueError, KeyError, TypeError, ServoError) as exc:
            failures = self.hold() if self.sent_axes else []
            with self.lock:
                self.error = str(exc) + ('，保持未确认，' + '，'.join(failures) if failures else '')
        finally:
            with self.lock, self.arm.lock:
                self.arm.spatial_busy = False
                self.job = None
