"""Independent yaw sampling job and XYZ command session."""

import json
import threading
import time
from types import SimpleNamespace
from uuid import uuid4

import numpy as np

from arm import atomic_json, rebase_range
from command_motion import LandingWindow
from plane_thresholds import capture_thresholds
from mocap_follow import MocapStream, STALE_SECONDS, TRACKER, Y_OFFSET_MM
from mocap_motion import MocapMotion, active_origin, aligned_displacement, axis_bounds, check_manual_end, configured_end, verify_end_home
from plane_inverse import PlaneLookup
from spatial import FIXED_TOLERANCE
from sts import ServoError
from yaw_model import SpaceInverse, fit_yaw, reference_points, yaw_grid

DRIVEN = (1, 2, 3, 4)
FIXED = (5, 6)
TRACKING_ACCELERATION = 50
MIN_SPEED, DEFAULT_SPEED, MAX_SPEED = 100, 1500, 2400
FOLLOW_HZ = 200
FOLLOW_ACCELERATION = 200


def calibration_reference(capture):
    return {key: capture[key] for key in ('origin', 'coordinate_frame')}


class YawControl(MocapMotion):
    def __init__(self, arm, planar_reference, sample_path, model_path, *, mocap_url=None):
        self.arm, self.planar_reference = arm, planar_reference
        self.mocap_url = mocap_url
        self.sample_path, self.model_path = sample_path, model_path
        self.lock = threading.RLock()
        self.cancel = threading.Event()
        self.sent_axes, self.last_ticks = set(), {}
        self.worker = self.token = self.session = self.sequence = self.inverse = self.applied = None
        self.follow_stream = self.follow_worker = self.follow_status = None
        self.lookup_source = self.lookup_table = None
        self.dataset = self.model = self.data = self.error = None
        self.progress = ''
        try:
            self.dataset = self.load(sample_path, 'samples')
            self.model = self.load(model_path, 'slices')
        except (OSError, ValueError) as exc:
            self.error = str(exc)

    @staticmethod
    def load(path, key):
        try:
            data = json.loads(path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return None
        if not isinstance(data, dict) or data.get('version') != 3 or not isinstance(data.get(key), list):
            raise ValueError(f'yaw 文件格式无效：{path.name}')
        return data

    def release(self):
        if self.follow_stream is not None:
            self.follow_stream.close()
            self.follow_stream = self.follow_worker = self.follow_status = None
        self.arm.clear_tracking_goals()
        self.arm.open_loop_tracking = False
        self.token = self.session = self.inverse = self.sequence = None
        self.arm.spatial_busy = False

    def release_disconnected(self):
        if self.token is not None and (not self.arm.bus or self.session != self.arm.session):
            self.error = '串口已断开，三维追踪已结束'
            self.release()

    def sampling_settings(self, dataset):
        reference = dataset['reference']['origin']['signature']
        settings = dataset['settings']
        return dict(settings, range=rebase_range(settings['range'], reference[0],
                                                self.arm.normalization(reference)[0]))

    def status(self):
        with self.lock:
            capture, planar = self.planar_reference()
            reference = calibration_reference(capture)
            model = self.model if self.model and self.model['reference'] == reference else None
            dataset = self.dataset if self.dataset and self.dataset['reference'] == reference else None
            if self.extension_pending():
                model = None
            with self.arm.lock:
                self.release_disconnected()
                ready = bool(self.arm.bus and not self.arm.draft and not self.arm.spatial_busy and planar
                             and self.arm.matches_reference(reference['origin']['signature']))
                return dict(session=self.arm.session, ready=ready, planar_ready=bool(planar),
                            collecting=self.worker is not None, tracking=self.token is not None,
                            open_loop_tracking=self.arm.open_loop_tracking,
                            follow=self.follow_status,
                            extension=dataset.get('extension') if dataset and not dataset['complete'] else None,
                            complete=bool(dataset and dataset['complete']),
                            settings=self.sampling_settings(dataset) if dataset else None,
                            end_ticks=dataset.get('end_ticks') if dataset else None,
                            visited=len(dataset['samples']) if dataset else 0,
                            total=len(dataset['yaw_ticks']) * len(dataset['points']) if dataset else 0,
                            progress=self.progress, error=self.error, applied=self.applied,
                            default_speed=DEFAULT_SPEED,
                            model=dict(slices=model['slices'], pivot_xy_mm=model['pivot_xy_mm'],
                                       settings=self.sampling_settings(model)) if model else None,
                            model_stale=bool(self.model and model is None))

    def require_reference(self):
        capture, planar = self.planar_reference()
        if not planar or not capture['origin']:
            raise ValueError('请先完成平面标定')
        return capture, planar

    def check_available(self, body, reference):
        if not self.arm.bus or body.get('session') != self.arm.session or self.arm.draft or self.arm.spatial_busy:
            raise ValueError('请连接机械臂并结束当前运动任务')
        signature = reference['origin']['signature']
        if not self.arm.matches_reference(signature):
            raise ValueError('当前舵机配置与已标定的位姿不一致')
        return signature

    def controlled_pose(self, body, reference, *, tracking=False, sampling=False):
        signature = self.check_available(body, reference)
        axes = DRIVEN if tracking else (*DRIVEN, *FIXED)
        ticks = [self.arm.sample(self.arm.joints[axis]) for axis in axes]
        if not tracking and not sampling:
            self.check_fixed(ticks, reference)
        for axis, tick in zip(axes, ticks):
            if axis in FIXED and body.get('manual_end') is True:
                check_manual_end(self.arm, axis, tick)
                continue
            low, high = axis_bounds(signature[axis - 1])
            if not low <= tick <= high:
                raise ValueError(f'ID {axis} 当前位置超出已标定行程')
        return ticks

    def prepare_arm(self, body, reference, *, tracking=False):
        self.release_disconnected()
        ticks = self.controlled_pose(body, reference, tracking=tracking)
        self.reserve_arm()
        return ticks

    def reserve_arm(self):
        self.cancel.clear()
        self.sent_axes.clear()
        self.last_ticks.clear()
        self.session = self.arm.session
        self.arm.spatial_busy = True
        self.error = self.applied = None

    @staticmethod
    def check_fixed(ticks, reference):
        for axis, expected in zip(FIXED, reference['origin']['fixed_ticks'][1:]):
            value = ticks[axis - 1]
            if value is None or abs(value - expected) > FIXED_TOLERANCE:
                raise ServoError(f'请将固定轴 ID {axis} 调到标定位置 {expected} ticks')

    def collect(self, body):
        settings = {key: body.get(key) for key in ('range', 'count')}
        settings['points_per_slice'] = body.get('points_per_slice', 5)
        with self.lock:
            capture, planar = self.require_reference()
            reference = calibration_reference(capture)
            signature = reference['origin']['signature']
            dataset = self.dataset
            origin_stamp = active_origin(capture)['timestamp_us']
            saved_end = configured_end(capture)
            same_plan = (dataset and dataset['reference'] == reference and self.sampling_settings(dataset) == settings
                         and (not saved_end or dataset.get('end_ticks') == saved_end)
                         and dataset.get('mocap_origin_us') == origin_stamp)
            pending = dataset and not dataset['complete'] and dataset.get('extension')
            if pending:
                if not planar or dataset['plane'] != planar.model['plane']:
                    raise ValueError('平面参考已变更，不能混合不同平面的切片')
                if body.get('append') is not True:
                    raise ValueError('当前实例有待补采切片，请使用仅补采按钮')
                if dataset['reference'] != reference or (saved_end and saved_end != dataset.get('end_ticks')):
                    raise ValueError('标定参考或末端已改变，无法复用原有切片')
                if dataset['mocap_origin_us'] != origin_stamp and 'alignment_xyzw' not in active_origin(capture):
                    raise ValueError('动捕坐标系已改变，请先在原点完成重新对齐')
                if dataset['mocap_origin_us'] != origin_stamp or body.get('retry') is True:
                    dataset = dict(dataset, samples=dataset['samples'][:pending['start']], mocap_origin_us=origin_stamp)
                bounds = axis_bounds(signature[0])
                if any(type(t) is not int or not bounds[0] <= t <= bounds[1] for t in dataset['yaw_ticks']):
                    raise ValueError('Yaw 指令超出底座行程')
                body = dict(body, manual_end=bool(dataset.get('end_ticks')), restart=False)
                same_plan = True
            elif body.get('append'):
                raise ValueError('没有待补采的切片')
            if same_plan:
                settings, grid = dataset['settings'], dataset['yaw_ticks']
            else:
                current = self.arm.normalization(signature)[0]
                yaw_grid(settings, current)
                settings = dict(settings, range=rebase_range(settings['range'], current, signature[0]))
                grid = yaw_grid(settings, signature[0])
            if not same_plan or dataset.get('complete') or body.get('restart') is True:
                plane = planar.model['plane']
                if abs(plane['v_axis'][2]) < .95:
                    raise ValueError('现有平面偏离竖直方向，无法用作 yaw 参考')
                seed, points = reference_points(planar, settings['points_per_slice'])
                dataset = dict(version=3, reference=reference, plane=plane, settings=settings, yaw_ticks=grid,
                               seed=seed, points=points, samples=[], complete=False, mocap_origin_us=origin_stamp)
            with self.arm.lock:
                if saved_end:
                    self.check_available(body, reference)
                    for axis, expected in zip(FIXED, saved_end):
                        check_manual_end(self.arm, axis, expected)
                    body = dict(body, manual_end=True)
                manual = body.get('manual_end', False)
                if type(manual) is not bool:
                    raise ValueError('末端姿态选项无效')
                if not dataset['samples']:
                    dataset = dict(dataset, end_ticks=None)
                if dataset['samples'] and manual != bool(dataset.get('end_ticks')):
                    raise ValueError('切换末端模式后请重新采集 yaw 切片')
                if manual:
                    self.check_available(body, reference)
                    if pending:
                        verify_end_home(self.arm, dataset['end_ticks'])
                    end = saved_end or dataset.get('end_ticks') or [self.arm.sample(self.arm.joints[i]) for i in FIXED]
                    dataset = dict(dataset, end_ticks=end)
                # Keep physical limits and manual end mode, without the vision
                # controller's requirement to match a reference readback.
                self.release_disconnected()
                self.controlled_pose(body, reference, sampling=True)
                self.reserve_arm()
            try:
                self.save_dataset(dataset)
                self.data = capture
                self.progress = '等待动捕位姿稳定'
                self.worker = threading.Thread(target=self.run, args=(signature,), daemon=True)
                self.worker.start()
            except (OSError, RuntimeError):
                self.worker = None
                with self.arm.lock:
                    self.release()
                raise

    def save_dataset(self, data):
        with self.lock:
            atomic_json(self.sample_path, data)
            self.dataset = data

    def capture(self, signature):
        dataset = self.dataset
        grid, points = dataset['yaw_ticks'], dataset['points']
        settings = SimpleNamespace(**capture_thresholds(self.data))
        self.pose_gap_seconds = settings.mocap_gap_seconds
        limits = {axis: axis_bounds(record) for axis, record in enumerate(signature, 1)}
        limits[1] = (min(grid), max(grid))
        fixed = list(zip(FIXED, self.data['origin']['fixed_ticks'][1:]))
        start = len(dataset['samples'])
        for index in range(start, len(grid) * len(points)):
            section, visit = divmod(index, len(points))
            # Alternate directions so the first visit of each new slice can move yaw alone.
            point_index = visit if section % 2 == 0 else len(points) - 1 - visit
            goal = grid[section]
            arm_goals = points[point_index]['command_ticks']
            goals = []
            if visit == 0 or index == start:
                goals.append((1, goal))
            if visit != 0 or index == start:
                goals.extend(zip((2, 3, 4), arm_goals))
            if index == start and not dataset.get('end_ticks'):
                goals.extend(fixed)
            self.progress = f'yaw 切片 {section + 1}/{len(grid)} · 实测 {visit + 1}/{len(points)}'
            ticks, frame, landing = self.measure_yaw(goals, signature, limits, settings)
            position, rotation = self.relative_measurement(frame, self.data)
            sample = dict(yaw_command_ticks=goal, point_index=point_index, command_ticks=[goal, *arm_goals],
                          ticks=ticks, landing=landing, position=position.tolist(),
                          quaternion=rotation.as_quat().tolist(), timestamp_us=frame['timestamp_us'])
            self.check()
            self.save_dataset(dict(self.dataset, samples=[*self.dataset['samples'], sample]))

    def measure_yaw(self, goals, signature, limits, settings):
        # Wait for live tracking before moving. set_goals verifies target registers.
        _, before = self.stable_pose(size=1)
        self.send_goals(goals, signature, limits)
        window = LandingWindow(settings)
        ticks, frame = self.stable_pose(after=before['timestamp_us'], landing=window)
        return ticks, frame, window.summary()

    def run(self, signature):
        try:
            self.capture(signature)
            self.check()
            self.progress = '正在拟合各切片平面和 yaw 指令映射'
            model = fit_yaw(self.dataset)
            if self.dataset.get('extension'):
                # Validate the inverse before committing the fitted model.
                _, planar = self.require_reference()
                SpaceInverse(model, planar)
            with self.lock:
                self.check()
                atomic_json(self.model_path, model)
                self.model = model
                self.save_dataset(dict(self.dataset, complete=True))
                self.progress = 'yaw 标定完成，三维追踪模型已更新'
        except (OSError, ValueError, KeyError, TypeError, ServoError, np.linalg.LinAlgError) as exc:
            failures = self.hold(signature) if self.sent_axes else []
            self.error = str(exc) + ('，保持未确认，' + '，'.join(failures) if failures else '')
        finally:
            with self.lock, self.arm.lock:
                self.worker = None
                self.release()

    def extension_pending(self):
        return bool(self.dataset and self.dataset.get('extension') and not self.dataset['complete'])

    def model_for(self, reference, planar):
        if self.extension_pending():
            raise ValueError('请先完成新增 Yaw 切片补采')
        if not self.model or self.model['reference'] != reference:
            raise ValueError('请先用当前标定原点完成 yaw 采样')
        return SpaceInverse(self.model, planar)

    def query(self, body):
        with self.lock:
            capture, planar = self.require_reference()
            reference = calibration_reference(capture)
            inverse = self.model_for(reference, planar)
            with self.arm.lock:
                current = self.arm.joints[1]['ticks']
            if current is None:
                current = reference['origin']['fixed_ticks'][0]
            return self.arm.normalize_command(inverse.query(body.get('xyz'), current),
                                              reference['origin']['signature'], DRIVEN)

    def start(self, body, *, lookup=False, inverse=None, open_loop=False):
        with self.lock:
            capture, planar = self.require_reference()
            reference = calibration_reference(capture)
            if inverse is None:
                inverse = self.model_for(reference, planar)
            elif inverse.model['reference'] != reference or inverse.planar is not planar:
                raise ValueError('追踪参考系已更新，请重新启用')
            if lookup:
                self.enable_lookup(inverse, planar)
            if open_loop:
                with self.arm.lock:
                    self.release_disconnected()
                    self.check_available(body, reference)
                    self.reserve_arm()
                    self.arm.open_loop_tracking = True
                    self.inverse, self.token, self.sequence = inverse, uuid4().hex, -1
            else:
                self.begin_tracking(body, inverse, reference)
            return dict(token=self.token)

    def enable_lookup(self, inverse, planar):
        if planar is not self.lookup_source:
            self.lookup_table = PlaneLookup(planar)
            self.lookup_source = planar
        inverse.lookup = self.lookup_table

    def begin_tracking(self, body, inverse, reference):
        signature = reference['origin']['signature']
        fixed = list(zip(FIXED, reference['origin']['fixed_ticks'][1:]))
        for axis, target in fixed:
            low, high = axis_bounds(signature[axis - 1])
            if not low <= target <= high:
                raise ServoError(f'ID {axis} 固定轴标定位置超出已标定行程')
        with self.arm.lock:
            ticks = self.prepare_arm(body, reference, tracking=True)
        try:
            self.send_goals(list(zip(DRIVEN, ticks)), signature)
            with self.arm.lock:
                self.check()
                self.arm.bus.write_goals(fixed, speed=300, acceleration=10)
                self.arm.bus.write_torques(FIXED, 1)
        except (OSError, ServoError):
            with self.arm.lock:
                self.release()
            raise
        self.inverse, self.token, self.sequence = inverse, uuid4().hex, -1

    def follow(self, body):
        speed = body.get('speed', MAX_SPEED)
        acceleration = body.get('acceleration', FOLLOW_ACCELERATION)
        if type(speed) is not int or not MIN_SPEED <= speed <= MAX_SPEED:
            raise ValueError(f'速度须是 {MIN_SPEED}–{MAX_SPEED} 之间的整数')
        if type(acceleration) is not int or not 1 <= acceleration <= 254:
            raise ValueError('实时追踪加速度须是 1–254 之间的整数')
        with self.lock:
            stream = self.mocap_source.follow_stream() if self.mocap_source else MocapStream(self.mocap_url)
            capture, planar = self.require_reference()
            reference = calibration_reference(capture)
            inverse = self.model_for(reference, planar)
            self.enable_lookup(inverse, planar)
            self.begin_tracking(body, inverse, reference)
            self.follow_stream = stream
            self.follow_status = dict(state='正在连接动捕 SSE', tracker=stream.tracker, speed=speed, acceleration=acceleration,
                                      target_xyz_mm=None, command_ticks=None, lookup_ms=None, sent=0)
            self.follow_worker = threading.Thread(target=self.run_follow, args=(stream, inverse, speed, acceleration,
                                                                               active_origin(capture)),
                                                  daemon=True)
            self.follow_worker.start()
            return self.follow_status

    def run_follow(self, stream, inverse, speed, acceleration, origin):
        reference = inverse.model['reference']
        legacy = reference['coordinate_frame'] == 'legacy_rotated_z_180'
        revision = sent = 0
        next_slot = 0.
        last_ticks = None
        try:
            stream.reader.start()
            while not stream.closed.is_set():
                update, (received, position, state) = stream.latest(revision, next_slot)
                next_slot = time.monotonic() + 1 / FOLLOW_HZ
                with self.lock:
                    if stream is not self.follow_stream:
                        return
                    with self.arm.lock:
                        self.release_disconnected()
                        if stream is not self.follow_stream:
                            return
                        if self.arm.tracking_fault:
                            raise ServoError(self.arm.tracking_fault)
                        current = self.arm.joints[1]['ticks']
                    if position is None or time.monotonic() - received > STALE_SECONDS:
                        self.follow_status = dict(self.follow_status, state=state or '等待新动捕帧')
                    elif update != revision:
                        xyz = aligned_displacement(position, origin).tolist()
                        xyz[1] += Y_OFFSET_MM
                        if legacy:
                            xyz[0], xyz[1] = -xyz[0], -xyz[1]
                        start = time.perf_counter()
                        try:
                            branch = current if current is not None else reference['origin']['fixed_ticks'][0]
                            result = inverse.query(xyz, branch)
                        except ValueError as exc:
                            self.follow_status = dict(self.follow_status, state=str(exc), target_xyz_mm=xyz,
                                                      lookup_ms=None)
                        else:
                            elapsed = (time.perf_counter() - start) * 1000
                            ticks = result['command_ticks']
                            with self.arm.lock:
                                self.check()
                                if time.monotonic() - received > STALE_SECONDS:
                                    continue
                                if ticks != last_ticks:
                                    self.write_follow_goals(ticks, speed, acceleration)
                                    last_ticks = ticks
                                    sent += 1
                            self.applied = dict(self.arm.normalize_command(result, reference['origin']['signature'],
                                                                           DRIVEN), speed=speed)
                            self.follow_status = dict(self.follow_status, state='正在追踪', target_xyz_mm=xyz,
                                                      command_ticks=last_ticks, lookup_ms=elapsed, sent=sent)
                    revision = update
        except (OSError, RuntimeError) as exc:
            with self.lock:
                if stream is self.follow_stream:
                    self.error = f'实时追踪已结束，{exc}'
                    try:
                        self.finish_tracking()
                    except (OSError, ServoError) as hold_error:
                        self.error += f'，{hold_error}'

    def check_owner(self, body):
        if self.token is None or body.get('token') != self.token or body.get('session') != self.session:
            raise ValueError('三维追踪会话已结束，请重新启用')

    def write_follow_goals(self, ticks, speed, acceleration):
        # The caller holds the arm lock, including while publishing the goals for background readback.
        self.check()
        if self.arm.tracking_fault:
            raise ServoError(self.arm.tracking_fault)
        goals = list(zip(DRIVEN, ticks))
        self.arm.bus.write_goals(goals, speed=speed, acceleration=acceleration)
        self.arm.tracking_goals = dict(goals)

    def target(self, body):
        speed, sequence = body.get('speed', DEFAULT_SPEED), body.get('sequence')
        if type(speed) is not int or not MIN_SPEED <= speed <= MAX_SPEED:
            raise ValueError(f'速度须是 {MIN_SPEED}–{MAX_SPEED} 之间的整数')
        if sequence is not None and (type(sequence) is not int or sequence < 0):
            raise ValueError('sequence 须为非负整数')
        with self.lock:
            with self.arm.lock:
                self.release_disconnected()
                self.check_owner(body)
                if self.arm.open_loop_tracking:
                    raise ValueError('飞机实时追踪由 SSE 提供目标')
                if sequence is not None and sequence <= self.sequence:
                    raise ValueError('三维目标序号已过期')
                current = self.arm.joints[1]['ticks']
            reference = self.inverse.model['reference']
            if current is None:
                current = reference['origin']['fixed_ticks'][0]
            result = self.inverse.query(body.get('xyz'), current)
            return self.apply_target(result, speed, sequence)

    def apply_target(self, result, speed, sequence=None):
        # Caller holds the yaw lock and owns the active tracking session.
        signature = self.inverse.model['reference']['origin']['signature']
        try:
            with self.arm.lock:
                self.check()
                self.arm.bus.set_goals(list(zip(DRIVEN, result['command_ticks'])),
                                       speed=speed, acceleration=TRACKING_ACCELERATION)
        except (OSError, ServoError) as exc:
            self.error = f'三维追踪已结束，{exc}'
            try:
                self.hold(signature)
            finally:
                with self.arm.lock:
                    self.release()
            raise
        if sequence is not None:
            self.sequence = sequence
        self.applied = dict(self.arm.normalize_command(result, signature, DRIVEN), speed=speed, sequence=sequence)
        return self.applied

    def finish_tracking(self):
        try:
            if not self.arm.open_loop_tracking:
                failures = self.hold(self.inverse.model['reference']['origin']['signature'])
                if failures:
                    raise ServoError('保持未确认，' + '，'.join(failures))
        finally:
            with self.arm.lock:
                self.release()

    def stop(self, body):
        with self.lock:
            if self.worker is not None:
                if body.get('session') != self.session:
                    raise ValueError('串口会话已失效')
                self.cancel.set()
            elif self.token is not None:
                if 'token' in body:
                    self.check_owner(body)
                elif body.get('session') != self.session:
                    raise ValueError('串口会话已失效')
                self.finish_tracking()

    def close(self):
        with self.lock:
            self.cancel.set()
            worker = self.worker
            follow_worker = self.follow_worker
            if self.token is not None:
                self.finish_tracking()
        if worker:
            worker.join()
        if follow_worker:
            follow_worker.join()
