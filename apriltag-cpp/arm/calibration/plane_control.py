"""Latest-target streaming from the calibrated MLS plane to the servo bus."""

import json
import threading
import time
from uuid import uuid4

import numpy as np
from serial import SerialTimeoutException

from arm import atomic_json
from registration import Registration
from plane_calibration import AutomaticPlaneCalibration, region_settings, read_automatic, saved_summary
from plane_domain import COVERAGE_VERSION
from plane_inverse import PlaneInverse, fit_inverse, model_limits, valid_supplement
from plane_thresholds import DOMAIN_KEYS, THRESHOLD_GROUPS, capture_thresholds, plane_thresholds
from plane_motion import JointMotion, SPEED_STEP, coordinated_limits
from sample_patch import BOUNDS
from spatial import FIXED_TOLERANCE, clamp_tick
from static_motion import active_level
from static_spatial import AXES, FIXED_AXES, axis_bounds
from sts import FINE_SPEED_MODE, PHASE, POSITION, ResponseTimeout, ServoError

UPDATE_HZ = 50
MIN_SPEED = 100
DEFAULT_SPEED = 1500
MAX_SPEED = 2400
TRACKING_ACCELERATION = 50


def file_revision(path):
    try:
        return path.stat().st_mtime_ns
    except FileNotFoundError:
        return None


class PlaneControl:
    def __init__(self, arm, spatial, path):
        self.arm, self.spatial, self.path = arm, spatial, path
        self.patch_path = spatial.path.with_name('spatial.supplemental.sim.json' if arm.simulate else
                                                 'spatial.supplemental.json')
        self.automatic_path = spatial.path.with_name('spatial.automatic.sim.json' if arm.simulate else
                                                      'spatial.automatic.json')
        self.condition = threading.Condition()
        self.inverse = self.capture = self.model_error = None
        self.model_revision = None
        self.automatic_revision = None
        self.saved_patch = None
        self.automatic_job = False
        self.session = self.token = self.pending = self.applied = self.error = None
        self.last_command = None
        self.motion = self.speed_units = ()
        self.write_warning = None
        self.closed = False
        self.registration = Registration(self)
        self.worker = threading.Thread(target=self.stream, daemon=True)
        self.worker.start()

    def load_model(self):
        # Saved captures are replaced atomically by StaticSpatial. The control
        # session excludes changes to that capture until it is released.
        if self.token is not None:
            return self.inverse
        capture = self.spatial.data
        calibrating = self.spatial.job in ('calibrate', 'sparse')
        revision = file_revision(self.path)
        automatic_revision = self.automatic_revision if calibrating else file_revision(self.automatic_path)
        if (capture is not self.capture or revision != self.model_revision
                or self.automatic_job != calibrating or self.automatic_revision != automatic_revision):
            self.capture = capture
            self.model_revision = revision
            self.automatic_revision = automatic_revision
            self.automatic_job = calibrating
            self.saved_patch = None
            self.inverse = self.model_error = None
            if capture['complete']:
                try:
                    if calibrating:
                        # The worker owns fitting while the dataset is being checkpointed.
                        if revision is not None:
                            model = json.loads(self.path.read_text(encoding='utf-8'))
                            if (model.get('command_space') and model.get('capture_last_timestamp_us') == capture['samples'][-1]['timestamp_us']
                                    and model['domain'].get('coverage_version') == COVERAGE_VERSION):
                                self.inverse = PlaneInverse(model)
                    else:
                        saved = read_automatic(self.automatic_path, capture)
                        self.inverse = self.inverse_for(capture, automatic=saved)
                        self.saved_patch = saved_summary(saved, self.inverse, capture_thresholds(capture))
                        self.model_revision = self.path.stat().st_mtime_ns
                except (OSError, ValueError, KeyError, TypeError, np.linalg.LinAlgError) as exc:
                    self.model_error = str(exc)
        return self.inverse

    def load_legacy(self, capture):
        try:
            dataset = json.loads(self.patch_path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return None
        return dataset if valid_supplement(dataset, capture) else None

    def inverse_for(self, capture, *, automatic=None):
        timestamp = capture['samples'][-1]['timestamp_us']
        signature = capture['origin']['signature']
        ends = [[signature[axis - 1][end]['ticks'] for end in ('left', 'right')] for axis in AXES]
        if automatic is None:
            automatic = read_automatic(self.automatic_path, capture)
        auto_revision = automatic['revision'] if automatic else None
        thresholds = capture_thresholds(capture)
        coverage_thresholds = {key: thresholds[key] for key in DOMAIN_KEYS}
        defaults = plane_thresholds()
        old_coverage = {key: defaults[key] for key in DOMAIN_KEYS}
        try:
            model = json.loads(self.path.read_text(encoding='utf-8'))
            added = model.get('supplement_count', 0)
            extra = []
            if added:
                dataset = self.load_legacy(capture)
                if dataset is not None:
                    extra = dataset['samples'][:added]
            limits = model_limits(capture, extra + (automatic['samples'] if automatic else [])).tolist()
            if (model.get('command_space') and model.get('capture_last_timestamp_us') == timestamp
                    and model['domain'].get('coverage_version') == COVERAGE_VERSION
                    and model['domain'].get('coverage_thresholds', old_coverage) == coverage_thresholds
                    and model.get('coordinate_frame') == capture['coordinate_frame']
                    and model.get('joint_ids') == list(AXES)
                    and model.get('fixed_joint_ids') == list(FIXED_AXES)
                    and added == len(extra)
                    and model.get('automatic_revision') == auto_revision
                    and (automatic or added == sum(bool(row.get('supplemental')) for row in model['sources']))
                    and model.get('supplement_last_timestamp_us') == (extra[-1]['timestamp_us'] if extra else None)
                    and model.get('command_limits_ticks') == limits
                    and model.get('endpoints') == ends
                    and model.get('fixed_ticks') == capture['origin']['fixed_ticks']):
                return PlaneInverse(model)
        except (FileNotFoundError, ValueError, KeyError, TypeError):
            pass
        dataset = self.load_legacy(capture)
        model = fit_inverse(capture, dataset, automatic, method=automatic['method'] if automatic else None)
        with self.spatial.lock:
            atomic_json(self.path, model)
        return PlaneInverse(model)

    def status(self):
        with self.condition, self.spatial.lock, self.arm.lock:
            self.release_disconnected()
            inverse = self.load_model()
            if inverse is None:
                model = None
            else:
                data = inverse.model
                model = {key: data[key] for key in ('plane', 'domain', 'coordinate_frame', 'capture_last_timestamp_us')}
                model.update(report=data.get('report'), points_uv_mm=inverse.points.tolist(), samples_uv_mm=data['projected_samples_uv_mm'],
                             supplemental_uv_mm=[row['uv_mm'] for row in data['sources'] if row.get('supplemental')],
                             supplement_last_timestamp_us=data.get('supplement_last_timestamp_us'),
                             automatic_revision=data.get('automatic_revision'))
            ready = bool(inverse and self.arm.bus and not self.arm.draft and not self.arm.spatial_busy
                         and self.arm.matches_reference(self.capture['origin']['signature']))
            calibrate_ready = bool(self.spatial.data['settings'] and active_level(self.spatial.data) and self.arm.bus
                                   and not self.arm.draft and not self.arm.spatial_busy)
            live_patch = self.spatial.patch_status
            if live_patch and live_patch.get('mode') != 'automatic':
                patch = live_patch
            else:
                patch = self.saved_patch or live_patch
            return dict(model=model, model_error=self.model_error, session=self.arm.session, ready=ready,
                        registration=self.registration.status(),
                        calibrate_ready=calibrate_ready, calibrating=self.spatial.job == 'calibrate',
                        sparse_sampling=self.spatial.job == 'sparse',
                        automatic_settings=self.spatial.data.get('automatic_settings'),
                        sampling_thresholds=capture_thresholds(self.spatial.data),
                        threshold_groups=THRESHOLD_GROUPS,
                        active=self.token is not None, applied=self.applied, error=self.error,
                        write_warning=self.write_warning,
                        feedback_timeouts=[axis for axis, joint in self.arm.joints.items()
                                           if self.token is not None and joint.get('feedback_timed_out')],
                        supplementing=self.spatial.job == 'supplement', patch=patch,
                        active_probe_uv_mm=self.spatial.patch_target,
                        patch_bounds_uv_mm=(patch or {}).get('bounds_uv_mm', BOUNDS.tolist()),
                        supplement_progress=self.spatial.progress,
                        supplement_error=self.spatial.error,
                        limits=dict(min=MIN_SPEED, max=MAX_SPEED, default=DEFAULT_SPEED, hz=UPDATE_HZ))

    def register(self, body):
        return self.registration.command(body)

    def calibration_reference(self):
        with self.condition, self.spatial.lock:
            inverse = self.load_model()
            return self.spatial.data, inverse

    def supplement(self, body):
        # Older clients use this route for gap filling.
        self.start_calibration(body, sparse=True)

    def calibrate(self, body):
        self.start_calibration(body)

    def sparse(self, body):
        self.start_calibration(body, sparse=True)

    def sampling_settings(self, body, *, sparse=False):
        saved = self.spatial.data.get('automatic_settings') or {}
        requested = body.get('thresholds', {})
        if not isinstance(requested, dict):
            raise ValueError('采样门限须为对象')
        thresholds = plane_thresholds({**capture_thresholds(self.spatial.data), **requested})
        merged = {**saved, **body, 'thresholds': thresholds}
        if 'bounds_uv_mm' in body and 'regions' not in body:
            merged.pop('regions', None)
        return region_settings(merged, require_grid=not sparse)

    def settings(self, body):
        with self.spatial.lock, self.arm.lock:
            if self.arm.spatial_busy or self.token is not None or self.arm.draft:
                raise ValueError('请先结束当前机械臂任务，再保存采样门限')
            saved = self.sampling_settings(body, sparse=True)
            self.spatial.save(dict(self.spatial.data, automatic_settings=saved))
            return saved

    def start_calibration(self, body, *, sparse=False):
        with self.spatial.lock:
            saved = self.sampling_settings(body, sparse=sparse)
            patch = AutomaticPlaneCalibration(self.spatial, np.asarray(saved['bounds_uv_mm']), saved['optimize'], self.automatic_path,
                                              self.path, self.inverse_for, self.load_legacy,
                                              regions=saved['regions'], sparse=sparse, thresholds=saved['thresholds'],
                                              validate=sparse and body.get('validate') is True)
            if 'thresholds' not in body and 'thresholds' not in (self.spatial.data.get('automatic_settings') or {}):
                saved.pop('thresholds')
            self.spatial.command('sparse' if sparse else 'calibrate', body, patch=patch,
                                 automatic_settings=saved)

    def start(self, body):
        with self.condition, self.spatial.lock, self.arm.lock:
            self.release_disconnected()
            if not self.arm.bus or self.arm.session != body.get('session') or self.arm.draft or self.arm.spatial_busy:
                raise ValueError('请连接机械臂并结束当前任务后启用平面控制')
            inverse = self.load_model()
            if inverse is None:
                raise ValueError(self.model_error or '请先完成静态平面采样')
            signature = self.capture['origin']['signature']
            if not self.arm.matches_reference(signature):
                raise ValueError('当前舵机标定与 MLS 采样时的标定不一致')
            positions = {axis: self.arm.sample(self.arm.joints[axis]) for axis in range(1, 7)}
            for axis, expected in zip(FIXED_AXES, inverse.model['fixed_ticks']):
                if abs(positions[axis] - expected) > FIXED_TOLERANCE:
                    raise ValueError(f'请将固定轴 ID {axis} 调到标定位置 {expected} ticks')
            for axis, position in positions.items():
                low, high = axis_bounds(signature[axis - 1])
                if not low <= position <= high:
                    raise ValueError(f'ID {axis} 当前位置超出关节已标定行程')

            bus = self.arm.bus
            speed_units = self.read_speed_units()
            released = [axis for axis in positions if not bus.torque(axis)]
            bus.set_goals(list(positions.items()))
            for axis in released:
                bus.set_torque(axis, 1)
            self.arm.spatial_busy = True
            self.arm.plane_streaming = True
            self.session, self.token = self.arm.session, uuid4().hex
            self.applied = self.error = self.pending = self.last_command = None
            self.write_warning = None
            self.speed_units = speed_units
            now = time.monotonic()
            self.motion = tuple(JointMotion(now, positions[axis], 0., positions[axis], 300, 10) for axis in AXES)
            return dict(token=self.token)

    def read_speed_units(self):
        bus = self.arm.bus
        if self.arm.sync_feedback is not False:
            try:
                replies = bus.sync_read(AXES, PHASE, 1)
            except (ResponseTimeout, SerialTimeoutException):
                return (1,) * len(AXES)
            if any(isinstance(raw, bytes) for raw in replies.values()) or self.arm.sync_feedback:
                return tuple(SPEED_STEP if isinstance(raw, bytes) and not (raw[0] & FINE_SPEED_MODE) else 1
                             for raw in (replies[axis] for axis in AXES))

        units = []
        for axis in AXES:
            try:
                phase = bus.read(axis, PHASE, 1, timeout=bus.feedback_timeout(1))[0]
            except (ServoError, SerialTimeoutException):
                phase = FINE_SPEED_MODE
            units.append(1 if phase & FINE_SPEED_MODE else SPEED_STEP)
        return tuple(units)

    def check_owner(self, body):
        if (self.token is None or body.get('token') != self.token
                or body.get('session') != self.session or self.arm.session != self.session):
            raise ValueError('平面控制会话已结束，请重新启用')

    def target(self, body):
        speed = body.get('speed')
        if type(speed) is not int or not MIN_SPEED <= speed <= MAX_SPEED:
            raise ValueError(f'速度须是 {MIN_SPEED}–{MAX_SPEED} 之间的整数')
        with self.condition:
            self.check_owner(body)
            target = dict(self.inverse.query(body.get('uv')), speed=speed)
            target = self.arm.normalize_command(target, self.capture['origin']['signature'], AXES)
            self.pending = target
            self.condition.notify()
            return target

    def release(self):
        self.token = self.session = self.pending = self.last_command = self.applied = None
        self.motion = self.speed_units = ()
        self.write_warning = None
        self.arm.plane_streaming = False
        self.arm.spatial_busy = False

    def release_disconnected(self):
        if self.token is not None and (self.arm.session != self.session or self.arm.bus is None):
            self.error = '串口已断开，平面控制已结束'
            self.release()

    def hold(self):
        # Called under the arm lock. Only the axes driven by the plane are reset.
        bus = self.arm.bus
        replies = None
        if self.arm.sync_feedback is not False:
            try:
                replies = bus.sync_read(AXES, POSITION, 2)
            except (OSError, ServoError) as exc:
                return [str(exc)]
            if self.arm.sync_feedback is None and all(isinstance(raw, ResponseTimeout) for raw in replies.values()):
                replies = None
        goals = []
        failures = []
        for axis in AXES:
            try:
                record = self.arm.active_calibration(self.arm.joints[axis])
                raw = (bus.read(axis, POSITION, 2, timeout=bus.feedback_timeout(2))
                       if replies is None else replies[axis])
                if isinstance(raw, ServoError):
                    raise raw
                goals.append((axis, clamp_tick(bus.decode_position(raw), axis_bounds(record))))
            except (OSError, ServoError) as exc:
                failures.append(str(exc))
        if goals:
            try:
                bus.write_goals(goals, speed=300, acceleration=10)
            except (OSError, ServoError) as exc:
                failures.append(str(exc))
        return failures

    def finish(self):
        try:
            if self.arm.bus and self.arm.session == self.session:
                failures = self.hold()
                if failures:
                    raise ServoError('保持未确认，' + '，'.join(failures))
        finally:
            self.release()
            self.condition.notify_all()

    def stop(self, body):
        with self.condition, self.arm.lock:
            if self.token is not None:
                if 'token' in body:
                    self.check_owner(body)
                elif body.get('session') != self.session or self.arm.session != self.session:
                    raise ValueError('串口会话已失效')
                self.finish()

    def stream(self):
        next_update = 0.
        with self.condition:
            while not self.closed:
                if self.pending is None:
                    self.condition.wait()
                    continue
                remaining = next_update - time.monotonic()
                if remaining > 0:
                    self.condition.wait(remaining)
                    continue
                target, self.pending = self.pending, None
                next_update = time.monotonic() + 1 / UPDATE_HZ
                with self.arm.lock:
                    self.release_disconnected()
                    if self.token is None:
                        continue
                    try:
                        self.dispatch(target)
                    except (ResponseTimeout, SerialTimeoutException) as exc:
                        self.write_warning = f'本次下发超时，已跳过目标：{exc}'
                    except (OSError, ServoError) as exc:
                        self.error = f'平面控制已结束，{exc}'
                        self.release()

    def dispatch(self, target):
        for axis, expected in zip(FIXED_AXES, self.inverse.model['fixed_ticks']):
            joint = self.arm.joints[axis]
            position = joint.get('last_valid_ticks') if joint.get('feedback_timed_out') else joint['ticks']
            if position is None or abs(position - expected) > FIXED_TOLERANCE:
                failures = self.hold()
                detail = '，保持未确认，' + '，'.join(failures) if failures else ''
                raise ServoError(f'固定轴 ID {axis} 已离开标定位置或回读丢失{detail}')
        speed = target['speed']
        ticks = tuple(target['command_ticks'])
        command = ticks, speed
        if command != self.last_command:
            now = time.monotonic()
            starts = [motion.estimate(now, self.arm.joints[axis]) for axis, motion in zip(AXES, self.motion)]
            positions, velocities = zip(*starts)
            speeds, acceleration = coordinated_limits(positions, velocities, ticks, speed, TRACKING_ACCELERATION)
            raw_speeds = [value // unit for value, unit in zip(speeds, self.speed_units)]
            self.arm.bus.write_profiled_goals(zip(AXES, ticks, raw_speeds, acceleration))
            self.motion = tuple(JointMotion(now, *start, tick, axis_speed, acc)
                                for start, tick, axis_speed, acc in zip(starts, ticks, speeds, acceleration))
            self.last_command = command
        self.write_warning = None
        self.applied = dict(target, axis_speeds_ticks_s=[motion.speed for motion in self.motion])

    def close(self):
        try:
            with self.condition, self.arm.lock:
                try:
                    if self.token is not None:
                        self.finish()
                finally:
                    self.closed = True
                    self.condition.notify_all()
        finally:
            self.worker.join()
