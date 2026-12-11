"""Connection, polling, calibration and motion for one SO-ARM101."""

import json
import os
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

import serial
from serial.tools import list_ports

from serial_transport import PosixSerial
from sts import (FEEDBACK_SIZE, GOAL, GOAL_FEEDBACK_SIZE, POSITION, ResponseTimeout,
                 STSBus, ServoError, SimulatedPort, TICKS_PER_TURN)

JOINTS = (
    ('shoulder_pan', '底座'), ('shoulder_lift', '肩部'),
    ('elbow_flex', '肘部'), ('wrist_flex', '腕俯仰'),
    ('wrist_roll', '腕旋转'), ('gripper', '夹爪'),
)
BAUD_RATES = (1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400)
SIM_PORT = 'SIMULATED'
SYNC_POLL_INTERVAL = .012
SINGLE_POLL_INTERVAL = .008
SYNC_MISS_LIMIT = 3
DRAG_SYNC_POLL_INTERVAL = .2
DRAG_SINGLE_POLL_INTERVAL = .1
GRIPPER_ID = 6


def in_limits(ticks, identity):
    return type(ticks) is int and identity['min_ticks'] <= ticks <= identity['max_ticks']


def ends(record):
    return record['left']['ticks'], record['right']['ticks']


def same_servo(saved, current):
    return bool(current and saved['id'] == current['id'] and saved['servo'] == current['servo'])


def normalized_tick(tick, record):
    left, right = ends(record)
    return (tick - left) / (right - left)


def rebase_range(pair, source, destination):
    if ends(source) == ends(destination):
        return pair
    left, right = ends(source)
    return sorted(normalized_tick(left + value * (right - left), destination) for value in pair)


def load_calibration(path):
    try:
        config = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return {}
    except (ValueError, OSError) as exc:
        raise ValueError(f'无法加载标定文件 {path}：{exc}') from exc
    try:
        if config['schema_version'] != 1 or config['ticks_per_turn'] != TICKS_PER_TURN:
            raise ValueError('版本或编码器分辨率不匹配')
        joints = config['joints']
        if not isinstance(joints, dict):
            raise ValueError('joints 必须是对象')
        for name, record in joints.items():
            servo_id = next(i for i, joint in enumerate(JOINTS, 1) if joint[0] == name)
            if record['id'] != servo_id:
                raise ValueError(f'{name} 的舵机 ID 不匹配')
            identity = record['servo']
            left, right = (record[end]['ticks'] for end in ('left', 'right'))
            if left == right or not all(
                0 <= ticks < TICKS_PER_TURN and in_limits(ticks, identity)
                for ticks in (left, right)
            ):
                raise ValueError(f'{name} 的端点无效')
        return joints
    except (KeyError, TypeError, ValueError, StopIteration) as exc:
        raise ValueError(f'无法加载标定文件 {path}：{exc}') from exc


def atomic_json(path, config):
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', newline='\n',
                                         dir=path.parent, prefix=f'.{path.name}.',
                                         suffix='.tmp', delete=False) as stream:
            temp = path.with_name(os.path.basename(stream.name))
            json.dump(config, stream, ensure_ascii=False, indent=2)
            stream.write('\n')
            stream.flush()
            os.fsync(stream.fileno())
        temp.replace(path)
    finally:
        if temp:
            temp.unlink(missing_ok=True)


def save_calibration(path, joints):
    atomic_json(path, dict(schema_version=1, ticks_per_turn=TICKS_PER_TURN, joints=joints))


class Arm:
    def __init__(self, calibration_path, simulate=False):
        self.path = calibration_path
        self.simulate = simulate
        self.calibration = load_calibration(self.path)
        self.lock = threading.Lock()
        self.bus = None
        self.session = None
        self.port = None
        self.baud = BAUD_RATES[0]
        self.error = None
        self.draft = None
        self.spatial_busy = False
        self.plane_streaming = False
        self.open_loop_tracking = False
        self.joints = self.new_joints()
        self.sync_feedback = None
        self.sync_misses = 0
        self.clear_tracking_goals()

    @staticmethod
    def new_joints():
        return {i: dict(id=i, name=name, label=label, servo=None, ticks=None, error=None)
                for i, (name, label) in enumerate(JOINTS, 1)}

    def ports(self):
        if self.simulate:
            return [dict(device=SIM_PORT, description='虚拟 STS3215 总线')]
        ports = [dict(device=p.device, description=p.description) for p in sorted(list_ports.comports())]
        board_port = os.environ.get('APTAG_ARM_SERIAL')
        if board_port and Path(board_port).is_char_device():
            ports = [dict(device=board_port, description='板载机械臂串口'),
                     *(port for port in ports if port['device'] != board_port)]
        return ports

    def connect(self, device, baud):
        if (not isinstance(device, str) or device not in {p['device'] for p in self.ports()}
                or type(baud) is not int or baud not in BAUD_RATES):
            raise ValueError('请选择可用串口和波特率')
        if self.bus:
            raise ValueError('请先断开当前串口')
        if self.simulate:
            port = SimulatedPort()
        else:
            posix = os.name == 'posix'
            transport = PosixSerial if posix else serial.Serial
            port = transport(baudrate=baud, timeout=0.01, write_timeout=0.1,
                             exclusive=True if posix else None)
            port.dtr = port.rts = False
            port.port = device
            port.open()
        self.bus = STSBus(port)
        self.session = uuid4().hex
        self.port, self.baud, self.error = device, baud, None
        self.joints = self.new_joints()
        for joint in self.joints.values():
            try:
                joint['servo'] = self.bus.identify(joint['id'])
                self.sample(joint)
            except ServoError as exc:
                joint['error'] = str(exc)
            if joint['servo']:
                try:
                    joint['deadband'] = self.bus.deadband(joint['id'])
                except ServoError:
                    joint['deadband'] = None

    def disconnect(self, error=None):
        bus, self.bus = self.bus, None
        self.session = self.port = self.draft = None
        self.joints = self.new_joints()
        self.sync_feedback = None
        self.sync_misses = 0
        self.plane_streaming = False
        self.clear_tracking_goals()
        self.error = error
        if bus:
            bus.port.close()

    def sample(self, joint):
        servo_id = joint['id']
        try:
            feedback = self.bus.feedback(servo_id)
        except ServoError as exc:
            self.store_feedback_error(joint, exc)
            raise
        return self.store_feedback(joint, feedback)

    def store_feedback(self, joint, feedback):
        ticks, speed, load, current = feedback
        joint.update(ticks=ticks, speed=speed, load=load, current=current,
                     error=None, last_valid_ticks=ticks, feedback_timed_out=False,
                     feedback_at=time.monotonic(),
                     sampled_at_ms=time.time_ns() // 1_000_000)
        if self.draft and self.draft['id'] == joint['id']:
            if abs(ticks - self.draft['last_ticks']) >= TICKS_PER_TURN // 2:
                self.draft['wrapped'] = True
            self.draft['last_ticks'] = ticks
        return ticks

    @staticmethod
    def store_feedback_error(joint, exc):
        joint.update(ticks=None, speed=None, load=None, current=None,
                     error=str(exc), feedback_timed_out=isinstance(exc, ResponseTimeout))

    def clear_tracking_goals(self):
        self.tracking_goals = {}
        self.tracking_misses = {}
        self.tracking_fault = None

    def store_poll_reply(self, axis, raw, address=GOAL):
        joint = self.joints[axis]
        try:
            if isinstance(raw, ServoError):
                raise raw
            feedback = self.bus.decode_feedback(axis, raw[POSITION - address:])
            self.store_feedback(joint, feedback)
        except ServoError as exc:
            self.store_feedback_error(joint, exc)
        if address != GOAL:
            return
        expected = self.tracking_goals.get(axis)
        if expected is None:
            return
        actual = None if joint['error'] else int.from_bytes(raw[:2], 'little')
        if actual == expected:
            self.tracking_misses[axis] = 0
            return
        misses = self.tracking_misses[axis] = self.tracking_misses.get(axis, 0) + 1
        if misses >= 2 and not self.tracking_fault:
            self.tracking_fault = joint['error'] or f'ID {axis} 追踪目标回读不符（期望 {expected}，实测 {actual}）'

    def poll_feedback(self, index):
        ids = [axis for axis, joint in self.joints.items() if joint['servo']]
        if not self.bus or not ids:
            return index
        address, size = (POSITION, FEEDBACK_SIZE) if self.plane_streaming else (GOAL, GOAL_FEEDBACK_SIZE)
        if self.sync_feedback is not False:
            replies = self.bus.sync_read(ids, address, size)
            has_reply = any(not isinstance(raw, ResponseTimeout) for raw in replies.values())
            if self.sync_feedback is None:
                self.sync_feedback = has_reply
            elif not has_reply:
                if self.plane_streaming:
                    for axis, raw in replies.items():
                        self.store_poll_reply(axis, raw, address)
                self.sync_misses += 1
                if self.sync_misses >= SYNC_MISS_LIMIT:
                    self.sync_feedback = False
                return index
            if self.sync_feedback:
                self.sync_misses = 0
                for axis, raw in replies.items():
                    self.store_poll_reply(axis, raw, address)
                return index
            # Give the next outgoing command a turn before falling back to unicast.
            return index
        axis = ids[index % len(ids)]
        try:
            timeout = self.bus.feedback_timeout(size)
            raw = self.bus.read(axis, address, size, timeout=timeout)
        except ServoError as exc:
            raw = exc
        self.store_poll_reply(axis, raw, address)
        return (index + 1) % len(ids)

    def feedback_interval(self):
        unicast = self.bus is not None and self.sync_feedback is False
        if self.plane_streaming:
            return DRAG_SINGLE_POLL_INTERVAL if unicast else DRAG_SYNC_POLL_INTERVAL
        return SINGLE_POLL_INTERVAL if unicast else SYNC_POLL_INTERVAL

    def poll(self, stop):
        index, delay = 0, SYNC_POLL_INTERVAL
        while not stop.wait(delay):
            with self.lock:
                if self.open_loop_tracking:
                    continue
                try:
                    index = self.poll_feedback(index)
                except serial.SerialException as exc:
                    if not self.plane_streaming or not isinstance(exc, serial.SerialTimeoutException):
                        self.disconnect(f'串口连接中断：{exc}')
                except ServoError:
                    # An incomplete packet can be retried on the next poll.
                    pass
                delay = self.feedback_interval()

    def active_calibration(self, joint):
        record = self.calibration.get(joint['name'])
        return record if record and joint['servo'] == record['servo'] else None

    def normalization(self, reference):
        current = [self.calibration.get(name) for name, _ in JOINTS]
        return [new if same_servo(saved, new) else saved for saved, new in zip(reference, current)]

    def matches_reference(self, reference):
        return all(same_servo(saved, self.active_calibration(joint))
                   for saved, joint in zip(reference, self.joints.values(), strict=True))

    def normalize_command(self, result, reference, axes):
        records = self.normalization(reference)
        return dict(result, normalized=[normalized_tick(tick, records[axis - 1])
                                        for axis, tick in zip(axes, result['command_ticks'], strict=True)])

    def state(self):
        joints = []
        for joint in self.joints.values():
            ticks = joint['ticks']
            record = self.calibration.get(joint['name'])
            active = self.active_calibration(joint)
            in_range = normalized = None
            if active and ticks is not None:
                left, right = (active[end]['ticks'] for end in ('left', 'right'))
                fraction = (ticks - left) / (right - left)
                in_range = 0 <= fraction <= 1
                normalized = round(min(1, max(0, fraction)), 6)
            joints.append(dict(joint, degrees=round(ticks * 360 / TICKS_PER_TURN, 3)
                               if ticks is not None else None, calibration=record,
                               compatible=bool(active), normalized=normalized, in_range=in_range))
        mode = {True: 'sync', False: 'unicast', None: None}[self.sync_feedback]
        return dict(session=self.session, port=self.port, baud=self.baud, error=self.error, feedback_mode=mode,
                    joints=joints, draft=self.draft, simulator=self.simulate, spatial_busy=self.spatial_busy)

    def command(self, action, body):
        if self.spatial_busy:
            raise ValueError('空间任务执行中，请先在空间控制区停止任务')
        if action == 'connect':
            self.connect(body.get('port'), body.get('baud'))
            return
        if not self.bus or body.get('session') != self.session:
            raise ValueError('串口会话已失效，请刷新连接状态')
        if action == 'disconnect':
            self.disconnect()
            return
        servo_id = GRIPPER_ID if action == 'grasp' else body.get('id')
        if type(servo_id) is not int or servo_id not in self.joints:
            raise ValueError('舵机 ID 无效')
        joint = self.joints[servo_id]
        if not joint['servo']:
            raise ValueError('舵机未通过握手，请检查连接后重新连接')
        if action in ('move', 'hold'):
            self.motion(action, joint, body.get('normalized'))
            return
        if action == 'grasp':
            self.motion('move', joint, 0)
            return
        self.calibrate(action, joint, body)

    def calibrate(self, action, joint, body):
        servo_id = joint['id']
        if action == 'begin':
            if self.draft and self.draft['id'] != servo_id:
                raise ValueError('请先完成或取消当前标定')
            self.verify_identity(joint)
            ticks = self.sample(joint)
            self.bus.set_torque(servo_id, 0)
            self.draft = dict(id=servo_id, left=None, right=None, last_ticks=ticks, wrapped=False)
            return
        if not self.draft or self.draft['id'] != servo_id:
            raise ValueError('请先开始该轴的手动标定')
        if action == 'cancel':
            self.draft = None
            return
        if action == 'simulate-position' and self.simulate:
            ticks = body.get('ticks')
            if not in_limits(ticks, joint['servo']) or self.bus.torque(servo_id):
                raise ValueError('模拟角度或扭矩状态无效')
            self.bus.port.hand_position(servo_id, ticks)
            self.sample(joint)
            return
        if self.bus.torque(servo_id):
            raise ValueError('该轴仍有扭矩，请重新开始标定')
        if action == 'capture':
            end = body.get('end')
            if end not in ('left', 'right'):
                raise ValueError('请选择左端或右端')
            ticks = self.sample(joint)
            if self.draft['wrapped']:
                raise ValueError('检测到跨编码器零点，请重新标定单圈连续区间')
            if not in_limits(ticks, joint['servo']):
                raise ValueError('端点超出 EEPROM 限位')
            self.draft[end] = ticks
            return
        if action != 'save':
            raise ValueError('未知操作')
        self.verify_identity(joint)
        self.sample(joint)
        left, right = self.draft['left'], self.draft['right']
        if self.draft['wrapped'] or left is None or right is None or left == right:
            raise ValueError('请采集同一单圈连续区间内的两个不同端点')
        record = dict(id=servo_id, servo=joint['servo'],
                      left=dict(ticks=left, normalized=0), right=dict(ticks=right, normalized=1),
                      calibrated_at=datetime.now(timezone.utc).isoformat(timespec='seconds'))
        updated = dict(self.calibration, **{joint['name']: record})
        save_calibration(self.path, updated)
        self.calibration, self.draft = updated, None

    def verify_identity(self, joint):
        if self.bus.identify(joint['id']) != joint['servo']:
            raise ServoError('舵机参数发生变化，请重新连接后检查标定')

    def motion(self, action, joint, normalized):
        if self.draft:
            raise ValueError('请先完成或取消手动标定')
        record = self.active_calibration(joint)
        if not record:
            raise ValueError('请先为当前舵机保存有效标定')
        if action == 'move' and (type(normalized) not in (int, float) or not 0 <= normalized <= 1):
            raise ValueError('归一化目标必须在 0–1 之间')
        self.verify_identity(joint)
        left, right = (record[end]['ticks'] for end in ('left', 'right'))
        current = self.sample(joint)
        if not min(left, right) <= current <= max(left, right):
            raise ValueError('当前位置超出标定范围。请托住机械臂，释放该轴并手动移回范围内')
        servo_id = joint['id']
        torque = self.bus.torque(servo_id)
        if action == 'hold':
            if torque:
                self.bus.set_goal(servo_id, current)
            return
        target = round(left + normalized * (right - left))
        if not torque:
            self.bus.set_goal(servo_id, current)
            # Leave the seeded current position in place if enabling torque
            # cannot be confirmed. Another write could unexpectedly release it.
            self.bus.set_torque(servo_id, 1)
        self.bus.set_goal(servo_id, target)
