"""Feetech STS3215 serial packets and position-mode registers."""

import struct
import time

from serial import SerialTimeoutException

PING, READ, WRITE = 1, 2, 3
BROADCAST, SYNC_READ, SYNC_WRITE = 0xfe, 0x82, 0x83
MODEL, LIMITS, OFFSET = 3, 9, 31
PHASE, FINE_SPEED_MODE = 18, 0x04
CW_DEAD = 26
TORQUE, ACCELERATION, GOAL, POSITION = 40, 41, 42, 56
TICKS_PER_TURN = 4096
EXPECTED_MODEL = 777
FEEDBACK_SIZE = 15
GOAL_FEEDBACK_SIZE = POSITION - GOAL + FEEDBACK_SIZE
FEEDBACK_TIMEOUT = .018


class ServoError(RuntimeError):
    pass


class ResponseTimeout(ServoError):
    pass


class ServoStatus(ServoError):
    def __init__(self, servo_id, context, status):
        super().__init__(f'{context}：舵机状态 0x{status:02X}')
        self.servo_id = servo_id
        self.status = status


def packet(servo_id, code, params=b''):
    body = bytes((servo_id, len(params) + 2, code)) + params
    return b'\xff\xff' + body + bytes((~sum(body) & 0xff,))


def frames(buffer, *, allow_broadcast=False):
    """Consume complete checksum-valid frames, retaining a partial suffix."""
    while buffer:
        start = buffer.find(b'\xff\xff')
        if start < 0:
            buffer[:] = b'\xff' if buffer[-1] == 0xff else b''
            return
        del buffer[:start]
        if len(buffer) < 4:
            return
        servo_id, size = buffer[2:4]
        largest_id = BROADCAST if allow_broadcast else BROADCAST - 1
        largest_frame = 64 if allow_broadcast else 32
        if servo_id > largest_id or not 2 <= size <= largest_frame:
            del buffer[0]
            continue
        end = size + 4
        if len(buffer) < end:
            return
        if sum(buffer[2:end]) & 0xff != 0xff:
            del buffer[0]
            continue
        frame = bytes(buffer[:end])
        del buffer[:end]
        yield frame


class STSBus:
    """One request at a time. The controller owns serialization and lifetime."""

    def __init__(self, port):
        self.port = port

    def transmit(self, frame, *, expect_response=True):
        if expect_response:
            self.port.reset_input_buffer()
        try:
            written = self.port.write(frame)
        except SerialTimeoutException as exc:
            axis, instruction = frame[2], frame[4]
            destination = '广播' if axis == BROADCAST else f'ID {axis}'
            raise SerialTimeoutException(f'{destination} 指令 0x{instruction:02X}：{exc}') from exc
        if written != len(frame):
            raise ServoError('串口写入不完整')

    def request(self, servo_id, instruction, params=b'', count=0, *, timeout=.08):
        if instruction == READ:
            operation = f'读寄存器 0x{params[0]:02X}'
        elif instruction == WRITE:
            operation = f'等待写寄存器 0x{params[0]:02X} 的应答'
        else:
            operation = 'Ping'
        context = f'ID {servo_id} {operation}'
        sent = packet(servo_id, instruction, params)
        self.transmit(sent)
        deadline = time.monotonic() + timeout
        buffer = bytearray()
        while time.monotonic() < deadline:
            buffer.extend(self.port.read(min(256, max(1, self.port.in_waiting))))
            for reply in frames(buffer):
                if reply == sent or reply[2] != servo_id or reply[3] != count + 2:
                    continue
                if reply[4]:
                    raise ServoStatus(servo_id, context, reply[4])
                return reply[5:-1]
        raise ResponseTimeout(f'{context} 响应超时')

    def read(self, servo_id, address, size, *, timeout=.08):
        return self.request(servo_id, READ, bytes((address, size)), size, timeout=timeout)

    def feedback_timeout(self, size, count=1):
        baud = getattr(self.port, 'baudrate', 1000000)
        return max(FEEDBACK_TIMEOUT, .012 + (8 + count * (size + 7)) * 10 / baud)

    def sync_read(self, ids, address, size):
        if not ids:
            return {}
        self.transmit(packet(BROADCAST, SYNC_READ, bytes((address, size, *ids))))
        pending = set(ids)
        results = {}
        deadline = time.monotonic() + self.feedback_timeout(size, len(ids))
        buffer = bytearray()
        while pending and time.monotonic() < deadline:
            buffer.extend(self.port.read(min(256, max(1, self.port.in_waiting))))
            for reply in frames(buffer):
                axis, status = reply[2], reply[4]
                if axis not in pending or (reply[3] != size + 2 and not (status and reply[3] == 2)):
                    continue
                pending.remove(axis)
                context = f'ID {axis} 同步读寄存器 0x{address:02X}'
                results[axis] = ServoStatus(axis, context, status) if status else reply[5:-1]
        for axis in pending:
            results[axis] = ResponseTimeout(f'ID {axis} 同步读寄存器 0x{address:02X} 响应超时')
        return results

    def identify(self, servo_id):
        self.request(servo_id, PING)
        model = int.from_bytes(self.read(servo_id, MODEL, 2), 'little')
        if model != EXPECTED_MODEL:
            raise ServoError(f'型号 {model}，预期 STS3215 ({EXPECTED_MODEL})')
        offset, mode = struct.unpack('<HB', self.read(servo_id, OFFSET, 3))
        if mode != 0:
            raise ServoError(f'模式 {mode}，需要位置模式 (0)')
        low, high = struct.unpack('<HH', self.read(servo_id, LIMITS, 4))
        if not 0 <= low < high < TICKS_PER_TURN:
            raise ServoError(f'EEPROM 限位无效（{low}–{high}）')
        return dict(model=model, mode=mode, offset_register=offset,
                    min_ticks=low, max_ticks=high)

    def position(self, servo_id):
        return self.decode_position(self.read(servo_id, POSITION, 2))

    @staticmethod
    def decode_position(raw):
        position = int.from_bytes(raw, 'little')
        if position >= TICKS_PER_TURN:
            raise ServoError(f'位置超出单圈编码器范围（{position}）')
        return position

    def deadband(self, servo_id):
        cw, ccw = self.read(servo_id, CW_DEAD, 2)
        return dict(cw=cw, ccw=ccw)

    def feedback(self, servo_id):
        return self.decode_feedback(servo_id, self.read(servo_id, POSITION, FEEDBACK_SIZE))

    @staticmethod
    def decode_feedback(servo_id, raw):
        position, speed, load = struct.unpack_from('<HHH', raw)
        if position >= TICKS_PER_TURN:
            raise ServoError(f'ID {servo_id} 位置超出单圈编码器范围')
        magnitude = load & 0x3ff
        current = int.from_bytes(raw[13:15], 'little')
        return (position, speed & 0x7fff, -magnitude if load & 0x400 else magnitude,
                -(current & 0x7fff) if current & 0x8000 else current)

    def goal(self, servo_id):
        return int.from_bytes(self.read(servo_id, GOAL, 2), 'little')

    def torque(self, servo_id):
        enabled = self.read(servo_id, TORQUE, 1)[0]
        if enabled not in (0, 1):
            raise ServoError(f'扭矩状态无效（{enabled}）')
        return enabled

    def set_torque(self, servo_id, enabled):
        self.write_verified(servo_id, TORQUE, bytes((enabled,)), TORQUE, '扭矩', enabled, 1)

    def write_torques(self, axes, enabled):
        records = bytes(value for axis in axes for value in (axis, enabled))
        if records:
            self.transmit(packet(BROADCAST, SYNC_WRITE, bytes((TORQUE, 1)) + records), expect_response=False)

    def set_goal(self, servo_id, target):
        # WritePosEx layout: acceleration, position, time, speed.
        payload = struct.pack('<BHHH', 10, target, 0, 300)
        self.write_verified(servo_id, ACCELERATION, payload, GOAL, '目标位置', target, 2)

    def set_goals(self, goals, *, speed=300, acceleration=10):
        self.write_goals(goals, speed=speed, acceleration=acceleration)
        for axis, target in goals:
            self.verify(axis, GOAL, '同步目标位置', target, 2)

    def write_goals(self, goals, *, speed, acceleration):
        self.write_profiled_goals((axis, target, speed, acceleration) for axis, target in goals)

    def write_profiled_goals(self, goals):
        records = b''.join(struct.pack('<BBHHH', axis, acceleration, target, 0, speed)
                           for axis, target, speed, acceleration in goals)
        if records:
            frame = packet(BROADCAST, SYNC_WRITE, bytes((ACCELERATION, 7)) + records)
            self.transmit(frame, expect_response=False)

    def write_verified(self, servo_id, address, data, verify_address, label, expected, size):
        # The servo may still be transmitting a write ACK on the half-duplex
        # bus. Wait for it before issuing a read, even if ACKs are disabled.
        try:
            self.request(servo_id, WRITE, bytes((address,)) + data)
        except ResponseTimeout:
            pass
        self.verify(servo_id, verify_address, label, expected, size)

    def verify(self, servo_id, address, label, expected, size):
        try:
            try:
                result = self.read(servo_id, address, size)
            except ResponseTimeout:
                # Retry only the read. The servo can already be moving.
                result = self.read(servo_id, address, size)
        except ServoStatus:
            raise
        except ServoError as exc:
            raise ServoError(f'{label}写入已发送，状态未确认。{exc}') from exc
        actual = int.from_bytes(result, 'little')
        if actual != expected:
            raise ServoError(f'ID {servo_id} {label}回读不符（期望 {expected}，实测 {actual}）')


class SimulatedPort:
    """Register-backed serial adapter simulation with echo and partial reads."""

    def __init__(self):
        self.servos = {}
        self.received = bytearray()
        for servo_id in range(1, 7):
            registers = bytearray(80)
            struct.pack_into('<H', registers, MODEL, EXPECTED_MODEL)
            struct.pack_into('<HH', registers, LIMITS, 0, TICKS_PER_TURN - 1)
            registers[PHASE] = FINE_SPEED_MODE
            struct.pack_into('<H', registers, POSITION, 2048)
            self.servos[servo_id] = registers

    @property
    def in_waiting(self):
        return len(self.received)

    def reset_input_buffer(self):
        self.received.clear()

    def read(self, size):
        size = min(size, 3)
        chunk = bytes(self.received[:size])
        del self.received[:size]
        if not chunk:
            time.sleep(0.005)
        return chunk

    def write(self, raw):
        self.received.extend(raw)
        for frame in frames(bytearray(raw), allow_broadcast=True):
            servo_id, instruction = frame[2], frame[4]
            if servo_id == BROADCAST and instruction == SYNC_WRITE:
                address, size = frame[5:7]
                for offset in range(7, len(frame) - 1, size + 1):
                    registers = self.servos.get(frame[offset])
                    if registers is not None:
                        self.write_registers(registers, address, frame[offset + 1:offset + 1 + size])
                continue
            if servo_id == BROADCAST and instruction == SYNC_READ:
                address, count = frame[5:7]
                for axis in frame[7:-1]:
                    registers = self.servos.get(axis)
                    if registers is not None:
                        self.received.extend(packet(axis, 0, registers[address:address + count]))
                continue
            registers = self.servos.get(servo_id)
            if registers is None:
                continue
            if instruction == PING:
                self.received.extend(packet(servo_id, 0))
            elif instruction == READ:
                address, count = frame[5:7]
                self.received.extend(packet(servo_id, 0, registers[address:address + count]))
            elif instruction == WRITE:
                address, data = frame[5], frame[6:-1]
                self.write_registers(registers, address, data)
        return len(raw)

    @staticmethod
    def write_registers(registers, address, data):
        registers[address:address + len(data)] = data
        if registers[TORQUE]:
            registers[POSITION:POSITION + 2] = registers[GOAL:GOAL + 2]

    def hand_position(self, servo_id, ticks):
        struct.pack_into('<H', self.servos[servo_id], POSITION, ticks)

    def close(self):
        self.received.clear()
