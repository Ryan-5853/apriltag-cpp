"""Capture the local static pose table at one fixed base yaw."""

import json
import logging
import math
import threading

from command_motion import CommandMotion, pitch_deg
from arm import atomic_json, ends, rebase_range
from mocap_motion import alignment, remount, MocapMotion, axis_bounds, check_manual_end, configured_end, verify_end_home
from pose_table import PoseTable
from spatial import TRACKER, FIXED_TOLERANCE
from static_motion import MAX_LEVEL_TOLERANCE, active_level, tilt_degrees
from sts import ServoError, TICKS_PER_TURN

AXES = (2, 3, 4)
FIXED_AXES = (1, 5, 6)
SETTINGS = ('ranges', 'counts', 'wrist_half_span', 'horizontal_tolerance_deg')


def empty_data(origin=None):
    return dict(version=2, origin=origin, coordinate_frame='mocap_world', level=None,
                settings=None, centers=[], samples=[], complete=False)


def home_goals(origin):
    return sorted([*zip(AXES, origin['ticks']), *zip(FIXED_AXES, origin['fixed_ticks'])])


def home_ticks(data):
    if not data['origin']:
        return None
    return data.get('home_ticks') or [tick for _, tick in home_goals(data['origin'])]


def validate_home(ticks, signature, manual_end=False):
    if not isinstance(ticks, list) or len(ticks) != 6 or any(type(v) is not int for v in ticks):
        raise ValueError('请输入 ID 1–6 的六个整数原点位置')
    for axis, value in enumerate(ticks, 1):
        if manual_end and axis in (5, 6):
            continue
        low, high = axis_bounds(signature[axis - 1])
        if not low <= value <= high:
            raise ValueError(f'ID {axis} 原点 {value} 超出当前行程 {low}–{high} ticks')


def rebase_settings(settings, source, destination):
    ranges = [rebase_range(pair, source[axis - 1], destination[axis - 1])
              for axis, pair in zip(AXES, settings['ranges'], strict=True)]
    left, right = ends(source[3])
    new_left, new_right = ends(destination[3])
    wrist, new_wrist = abs(right - left), abs(new_right - new_left)
    span = settings['wrist_half_span']
    return dict(settings, ranges=ranges, wrist_half_span=span if wrist == new_wrist else span * wrist / new_wrist)


def sampling_plan(settings, signature):
    ranges, counts = settings.get('ranges'), settings.get('counts')
    if not isinstance(ranges, list) or len(ranges) != 3 or not isinstance(counts, list) or len(counts) != 3:
        raise ValueError('请填写 ID 2–4 的归一化范围和采样点数')
    bounds, grid = [], []
    for axis, pair, count in zip(AXES, ranges, counts):
        if (not isinstance(pair, list) or len(pair) != 2 or
                any(type(value) not in (int, float) for value in pair) or not 0 <= pair[0] <= pair[1] <= 1):
            raise ValueError(f'ID {axis} 归一化范围须满足 0 ≤ 下限 ≤ 上限 ≤ 1')
        if type(count) is not int or count < (0 if axis == 4 else 1):
            raise ValueError(f'ID {axis} 的采样点数无效')
        record = signature[axis - 1]
        left, right = (record[end]['ticks'] for end in ('left', 'right'))
        begin, end = (left + value * (right - left) for value in pair)
        lo, hi = sorted((begin, end))
        low, high = math.ceil(lo - 1e-9), math.floor(hi + 1e-9)
        if low > high or (axis != 4 and count > high - low + 1):
            raise ValueError(f'ID {axis} 的范围不足以容纳指定点数，请扩大范围或减少点数')
        bounds.append([low, high])
        if axis != 4:
            start, stop = (low, high) if left < right else (high, low)
            grid.append([round((start + stop) / 2)] if count == 1 else
                        [round(start + (stop - start) * i / (count - 1)) for i in range(count)])

    span = settings.get('wrist_half_span')
    tolerance = settings.get('horizontal_tolerance_deg')
    if type(span) not in (int, float) or not 0 <= span <= 0.5:
        raise ValueError('腕部归一化半幅须在 0–0.5 之间')
    if type(tolerance) not in (int, float) or not 0 < tolerance <= MAX_LEVEL_TOLERANCE:
        raise ValueError(f'水平换点容差须大于 0° 且不超过 {MAX_LEVEL_TOLERANCE:g}°')

    per_side = counts[2]
    half_ticks = math.floor(span * abs(signature[3]['right']['ticks'] - signature[3]['left']['ticks']) + 1e-9)
    wrist_low, wrist_high = bounds[2]
    if per_side > half_ticks or (per_side and 2 * half_ticks > wrist_high - wrist_low):
        raise ValueError('腕部范围或半幅不足以容纳对称采样，请调整范围、半幅或点数')
    half_ticks = half_ticks if per_side else 0
    upper = [round(half_ticks * i / per_side) for i in range(1, per_side + 1)]
    return bounds, grid, [0, *(-offset for offset in upper), *upper], (wrist_low + half_ticks, wrist_high - half_ticks)


class StaticSpatial(MocapMotion):
    end_ticks = None

    def fixed_targets(self):
        fixed = self.data['origin']['fixed_ticks']
        return fixed if self.end_ticks is None else [fixed[0], *self.end_ticks]

    def read_ticks(self):
        ticks = super().read_ticks()
        if self.end_ticks is not None and self.job not in ("collect", "calibrate", "sparse"):
            for axis, expected in zip((5, 6), self.end_ticks):
                if abs(ticks[axis - 1] - expected) > FIXED_TOLERANCE:
                    raise ValueError(f'末端 ID {axis} 偏离本轮位置 {expected} ticks，请检查后继续')
        return ticks

    def send_goals(self, goals, signature, scan_limits=None):
        if self.end_ticks is not None:
            goals = [(axis, tick) for axis, tick in goals if axis not in (5, 6)]
        super().send_goals(goals, signature, scan_limits)

    def __init__(self, arm, path, *, mocap_url=None):
        self.arm, self.path = arm, path
        self.mocap_url = mocap_url
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.data = empty_data()
        if path.exists():
            self.data = json.loads(path.read_text(encoding='utf-8'))
            if self.data.get('version') == 1:
                self.data.update(version=2, coordinate_frame='legacy_rotated_z_180', level=None)
                if self.data['settings']:
                    self.data['settings'] = {key: self.data['settings'][key] for key in SETTINGS}
            elif self.data.get('version') != 2:
                raise ValueError('静态平面标定文件版本不受支持')
            if self.data['settings']:
                tolerance = self.data['settings']['horizontal_tolerance_deg']
                self.data['settings']['horizontal_tolerance_deg'] = min(tolerance, MAX_LEVEL_TOLERANCE)
        self.job = self.error = self.session = self.table = None
        self.progress = ''
        self.patch_status = None
        self.patch_target = None
        self.sent_axes = set()
        self.last_ticks = {}

    def state(self):
        with self.lock:
            settings = self.data['settings']
            counts = settings['counts'] if settings else None
            total = counts[0] * counts[1] * (1 + 2 * counts[2]) if counts else 0
            if settings:
                reference = self.data['origin']['signature']
                settings = rebase_settings(settings, reference, self.arm.normalization(reference))
            return dict(origin=self.data['origin'], mocap_origin=self.data.get('mocap_origin'),
                        home_ticks=home_ticks(self.data), end_home=configured_end(self.data),
                        settings=settings, samples=list(self.data['samples']), end_ticks=self.data.get('end_ticks'),
                        level=active_level(self.data), coordinate_frame=self.data['coordinate_frame'],
                        total=total, complete=self.data['complete'], job=self.job, progress=self.progress,
                        error=self.error, tracker=self.mocap_source.arm_name if self.mocap_source else TRACKER,
                        patch=self.patch_status)

    def lookup(self, ticks):
        if (not isinstance(ticks, list) or len(ticks) != 3 or
                any(type(q) not in (int, float) or not 0 <= q < TICKS_PER_TURN for q in ticks)):
            raise ValueError('请提供 ID 2–4 的有效回读 ticks')
        with self.lock:
            if not self.data['complete']:
                raise ValueError('请先完成静态平面采样')
            origin = self.data['origin']
            if self.table is None:
                limits = [axis_bounds(origin['signature'][axis - 1]) for axis in AXES]
                self.table = PoseTable(self.data['samples'], limits)
            pose = self.table.lookup(ticks)
            if pose is None:
                raise ValueError('该关节组合超出实测插值范围')
            return dict(ticks=ticks, fixed_ticks=origin['fixed_ticks'],
                        coordinate_frame=self.data['coordinate_frame'], **pose)

    def live_pose(self):
        with self.lock:
            data = self.data
        with self.arm.lock:
            ticks = [self.arm.joints[axis]['ticks'] for axis in self.arm.joints]
        if self.arm.simulate and None in ticks:
            return None
        frame = self.frame(ticks)
        result = dict(timestamp_us=frame['timestamp_us'])
        if data['origin']:
            position, rotation = self.relative_measurement(frame, data)
            result.update(position=position.tolist(), quaternion=rotation.as_quat().tolist())
        level = active_level(data)
        if level:
            result['tilt_deg'] = tilt_degrees(frame, level)
            result['pitch_deg'] = pitch_deg(frame, level)
        return result

    def save(self, data):
        with self.lock:
            atomic_json(self.path, data)
            self.data = data
            self.table = None

    def command(self, action, body, *, patch=None, automatic_settings=None):
        with self.lock:
            if action == 'stop':
                self.cancel.set()
                return
            if self.job:
                raise ValueError('静态标定任务正在执行')
            if action == 'clear':
                if body.get('confirmed') is not True:
                    raise ValueError('请先确认清除静态标定')
                with self.arm.lock:
                    if self.arm.spatial_busy:
                        raise ValueError('请先停止平面拖动控制')
                    self.save(empty_data())
                    self.patch_status = None
                    self.error, self.progress = None, '已清除静态标定'
                return
            with self.arm.lock:
                if self.arm.spatial_busy:
                    raise ValueError('请先停止平面拖动控制')
                if not self.arm.bus or self.arm.draft or body.get('session') != self.arm.session:
                    raise ValueError('请结束手动标定并连接机械臂')
                signature = [self.arm.active_calibration(self.arm.joints[axis]) for axis in range(1, 7)]
                if any(record is None for record in signature):
                    raise ValueError('请先保存六轴的关节端点')
                origin = self.data['origin']
                if not origin and action != 'origin':
                    raise ValueError('请先采集当前机械臂的原点')
                if origin:
                    if action == 'origin' and (self.data.get('mocap_origin') or {}).get('multipoint'):
                        raise ValueError('多点对齐已生效，请在二维平面中重新采点或恢复上次对齐')
                    # The archived signature defines the scan grid and the physical motion envelope.
                    if not self.arm.matches_reference(origin['signature']):
                        raise ValueError('当前舵机配置与已保存的原点记录不一致')
                    if action == 'save-home':
                        ticks = body.get('ticks')
                        validate_home(ticks, signature)
                        self.save(dict(self.data, home_ticks=ticks))
                        self.error, self.progress = None, '已保存关节原点，机械臂未移动'
                        return
                    if action == 'home':
                        ticks = home_ticks(self.data)
                        if 'ticks' in body and body['ticks'] != ticks:
                            raise ValueError('关节原点已更改，请刷新后确认目标')
                        validate_home(ticks, signature, body.get('manual_end') is True)
                    else:
                        signature = origin['signature']
                if action == 'limits':
                    settings = {key: body.get(key) for key in SETTINGS}
                    current = self.arm.normalization(signature)
                    saved = self.data['settings']
                    if saved and settings == rebase_settings(saved, signature, current):
                        return
                    sampling_plan(settings, current)
                    settings = rebase_settings(settings, current, signature)
                    sampling_plan(settings, signature)
                    if settings != self.data['settings']:
                        self.save(dict(self.data, settings=settings, samples=[], centers=[], complete=False))
                        self.patch_status = None
                    self.error, self.progress = None, '已保存采样参数'
                    return
                if action == 'collect' and (not self.data['settings'] or self.data['complete']):
                    raise ValueError('请保存采样参数，或更改参数以开始新一轮采样')
                level = active_level(self.data)
                if action == 'collect' and not level:
                    raise ValueError('请先采集末端的水平参考姿态')
                if action == 'supplement' and (patch is None or not self.data['complete'] or not level):
                    raise ValueError('请先完成带水平参考的静态采样')
                if action == 'sparse' and (patch is None or not self.data['complete'] or not level):
                    raise ValueError('请先完成初采并生成可查平面')
                if action == 'calibrate' and (patch is None or not self.data['settings'] or not level):
                    raise ValueError('请先保存初始采样参数并采集水平参考姿态')
                if action not in ('origin', 'level', 'home', 'collect', 'supplement', 'calibrate', 'sparse'):
                    raise ValueError('未知的静态标定操作')
                if type(body.get('manual_end', False)) is not bool:
                    raise ValueError('末端姿态选项无效')
                end = None
                saved_end = configured_end(self.data)
                if saved_end and action in ('origin', 'level', 'collect', 'supplement', 'calibrate', 'sparse'):
                    if action in ('collect', 'calibrate', 'sparse'):
                        for axis, tick in zip((5, 6), saved_end):
                            check_manual_end(self.arm, axis, tick)
                    else:
                        verify_end_home(self.arm, saved_end)
                    end = saved_end
                elif body.get('manual_end') and action in ('home', 'collect', 'supplement', 'calibrate', 'sparse'):
                    end = [self.arm.sample(self.arm.joints[i]) for i in (5, 6)]
                    for i, value in zip((5, 6), end):
                        check_manual_end(self.arm, i, value)
                    if action != 'home':
                        previous = self.data.get('end_ticks')
                        if previous and self.data['samples']:
                            if action not in ("collect", "calibrate", "sparse") and any(abs(a - b) > FIXED_TOLERANCE for a, b in zip(previous, end)):
                                raise ValueError('末端姿态与已存平面采样不符，请恢复原姿态或新建标定实例')
                            end = previous
                        else:
                            self.save(dict(self.data, end_ticks=end))
                elif not saved_end and action in ('collect', 'supplement', 'calibrate', 'sparse') and self.data.get('end_ticks'):
                    if self.data['samples']:
                        raise ValueError('请勾选使用当前末端姿态以继续本轮平面采样')
                    self.save(dict(self.data, end_ticks=None))
                if action in ('calibrate', 'sparse') and automatic_settings != self.data.get('automatic_settings'):
                    self.save(dict(self.data, automatic_settings=automatic_settings))
                self.end_ticks = end
                self.arm.spatial_busy = True
                self.session = self.arm.session
            self.job, self.error, self.progress = action, None, ''
            self.patch_target = None
            if action == 'calibrate':
                self.patch_status = dict(mode='automatic', phase='initial')
            elif action == 'sparse':
                self.patch_status = dict(mode='automatic', phase='sparse')
            elif action == 'supplement':
                self.patch_status = {}
            self.cancel.clear()
            self.sent_axes.clear()
            self.last_ticks.clear()
            threading.Thread(target=self.run, args=(action, signature, patch),
                             kwargs={'marker_changed': body.get('marker_changed') is True}, daemon=True).start()

    def report_patch(self, counts):
        with self.lock:
            self.patch_status = counts.copy()

    def report_probe(self, uv):
        with self.lock:
            self.patch_target = uv.tolist() if uv is not None else None

    def start_motion(self, signature, limits, tolerance):
        if not active_level(self.data):
            raise ServoError('请先采集末端的水平参考姿态')
        self.progress = '固定底座、腕旋转和夹爪，准备腕俯仰补偿'
        from types import SimpleNamespace
        from plane_thresholds import capture_thresholds
        motion = CommandMotion(self, signature, limits, tolerance, SimpleNamespace(**capture_thresholds(self.data)))
        motion.learn(list(zip(FIXED_AXES, self.fixed_targets())))
        return motion

    def save_sample(self, measured, *, center=None):
        self.check()
        ticks, frame = measured
        position, rotation = self.relative_measurement(frame, self.data)
        sample = dict(ticks=[ticks[axis - 1] for axis in AXES], position=position.tolist(),
                      quaternion=rotation.as_quat().tolist(), timestamp_us=frame['timestamp_us'])
        sample['pitch_deg'] = pitch_deg(frame, active_level(self.data))
        centers = self.data['centers'] if center is None else [*self.data['centers'], center]
        self.save(dict(self.data, samples=[*self.data['samples'], sample], centers=centers))

    def collect(self, signature):
        settings = self.data['settings']
        bounds, (shoulders, elbows), offsets, center_bounds = sampling_plan(settings, signature)
        scan_limits = dict(zip(AXES, bounds))
        row_size = len(offsets)
        start_row, start_offset = divmod(len(self.data['samples']), row_size)
        row_count = len(shoulders) * len(elbows)
        motion = self.start_motion(signature, scan_limits, settings['horizontal_tolerance_deg'])

        for row in range(start_row, row_count):
            i, j = divmod(row, len(elbows))
            elbow = elbows[j if i % 2 == 0 else len(elbows) - 1 - j]
            self.progress = f'肩肘组合 {row + 1}/{row_count} · 保持水平换点'
            motion.move_pair([shoulders[i], elbow])
            if start_offset:
                center = self.data['centers'][row]
            else:
                center, pose = motion.center(center_bounds)
                self.save_sample(pose, center=center)
            for index in range(max(1, start_offset), row_size):
                self.progress = f'肩肘组合 {row + 1}/{row_count} · 腕部点 {index + 1}/{row_size}'
                pose = motion.sample_wrist(center + offsets[index])
                self.save_sample(pose)
            start_offset = 0
        self.check()
        self.save(dict(self.data, complete=True))
        self.progress = '静态平面采样完成'

    def run(self, action, signature, patch=None, *, marker_changed=False):
        previous_stability = self.pose_stability
        previous_gap = self.pose_gap_seconds
        if action in ('collect', 'calibrate', 'sparse'):
            from plane_thresholds import capture_thresholds
            settings = capture_thresholds(self.data)
            self.pose_stability = dict(position_mm=settings['mocap_jitter_mm'],
                                       angle_deg=settings['mocap_jitter_deg'])
            self.pose_gap_seconds = settings['mocap_gap_seconds']
        try:
            if action == 'origin':
                origin = self.data['origin']
                if origin is None:
                    self.progress = '正在等待原点动捕位姿稳定'
                    ticks, frame = self.stable_pose()
                    for axis, tick in enumerate(ticks, 1):
                        bounds = axis_bounds(signature[axis - 1])
                        if not bounds[0] <= tick <= bounds[1]:
                            raise ServoError(f'ID {axis} 原点位置超出已标定行程')
                    self.check()
                    origin = dict(frame, ticks=[ticks[a - 1] for a in AXES],
                                  fixed_ticks=[ticks[a - 1] for a in FIXED_AXES], signature=signature)
                    self.save(empty_data(origin))
                    self.progress = '已采集原点及底座 yaw、腕旋转、夹爪位置'
                else:
                    self.progress = '正在等待新动捕原点稳定'
                    ticks, frame = self.stable_pose(size=8, average=True)
                    self.check()
                    if self.data['complete'] and any(abs(a-b) > FIXED_TOLERANCE for a,b in
                                                     zip(ticks[:4], home_ticks(self.data)[:4])):
                        raise ValueError('前四轴未回到保存的关节原点，已取消单点更新。也可使用二维多点对齐')
                    frame = dict(frame, readback_ticks=ticks)
                    if marker_changed:
                        self.save(dict(self.data, mocap_origin=frame, mocap_level=None))
                        self.progress = '已更新刚体安装参考，请重新采集水平参考'
                    else:
                        updated = remount(self.data, frame)
                        self.save(updated)
                        angle = updated['mocap_origin']['alignment_deg']
                        note = '已保留水平参考' if active_level(updated) else '请采集水平参考'
                        self.progress = f'已更新动捕原点，旋转补偿 {angle:.3f}°，{note}'
            elif action == 'level':
                self.progress = '正在等待水平参考姿态稳定'
                _, frame = self.stable_pose()
                self.check()
                from scipy.spatial.transform import Rotation
                attitude = alignment(self.data.get('mocap_origin') or {}) * Rotation.from_quat(frame['quaternion'])
                level = dict(quaternion=attitude.as_quat().tolist(), timestamp_us=frame['timestamp_us'])
                data = self.data.copy()
                # Existing samples and models still use the level recorded during their capture.
                if data.get('mocap_origin') or (data['samples'] and data['level'] is not None):
                    data['mocap_level'] = level
                else:
                    data.pop('mocap_level', None)
                if not data['samples'] or data['level'] is None:
                    data['level'] = level
                self.save(data)
                self.progress = '已采集水平参考姿态'
            elif action == 'collect':
                self.collect(signature)
            elif action in ('supplement', 'sparse'):
                patch.run(signature)
            elif action == 'calibrate':
                if not self.data['complete']:
                    self.collect(signature)
                patch.run(signature)
            elif action == 'home':
                self.send_goals(list(enumerate(home_ticks(self.data), 1)), signature)
                self.progress = '已下发前四轴原点指令' if self.end_ticks else '已下发六轴原点指令'
        except (OSError, ValueError, KeyError, TypeError, ServoError) as exc:
            failures = self.hold(signature) if self.sent_axes and (
                self.cancel.is_set() or action in ('home', 'calibrate', 'sparse')) else []
            self.error = str(exc) + ('，保持未确认，' + '，'.join(failures) if failures else '')
            if isinstance(exc, OSError) and action in ('calibrate', 'sparse', 'supplement'):
                logging.warning('平面补采中止 · %s · %s', self.progress, self.error)
        finally:
            self.pose_stability = previous_stability
            self.pose_gap_seconds = previous_gap
            with self.lock, self.arm.lock:
                self.patch_target = None
                self.end_ticks = None
                self.arm.spatial_busy = False
                self.job = None
