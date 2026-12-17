"""Find a mounted tag, capture synchronized pose pairs and expose visual targets."""

import json
import math
import threading
import time
from collections import Counter, deque
from contextlib import contextmanager, nullcontext
from http.client import HTTPException
from typing import NamedTuple
from urllib.parse import urljoin, urlsplit
from urllib.request import Request, urlopen

import numpy as np
from scipy.spatial.transform import Rotation

from arm import atomic_json
from kinematics import LOCAL
from mocap_follow import MocapStream, STALE_SECONDS, full_tracker_pose
from mocap_motion import MocapMotion, axis_bounds, configured_end, verify_end_home
from plane_calibration import read_automatic
from pose_table import PoseTable
from spatial import FIXED_TOLERANCE, TRACKER, TrackingUnavailable, poses_are_stable, simulated_frame
from sts import ServoError
from vision_model import (AIRCRAFT_OFFSET_MM, MIN_PAIRS, MIN_SPREAD_MM, MIN_VALIDATION_PAIRS, VisionTransform,
                          VisionWorkspace, dense_reference_samples, fit_vision, isolated_pair,
                          validate_vision_models, visual_yaw_model, xyz)
from yaw_control import DRIVEN, FIXED, MAX_SPEED, MIN_SPEED, TRACKING_ACCELERATION, calibration_reference
from yaw_model import SpaceInverse

VERSION = 1
MAX_SEARCH_POINTS = 48
DEFAULT_PAIRS = 96
MAX_PAIRS = 240
TAG_WAIT = 3.
TAG_STABLE_US = 200_000
EDGE_PX = 10
MOCAP_WAIT = 15.
POSE_TIMEOUT = 8.
SETTLE_TOLERANCE = 3
DEFAULT_REFERENCE_TOLERANCE = 48
MAX_REFERENCE_TOLERANCE = 80
MIN_POINT_DISTANCE = 5.
MIN_YAW_BAND_GAP = 32
MIN_YAW_BANDS = 3
MIN_PAIRS_PER_YAW_BAND = 2
UNUSABLE_VISIBILITY = ('missing', 'unstable', 'edge', 'outlier')
TAG_STREAM_PATH = '/api/detections/stream'
MAX_STREAM_EVENT = 256 * 1024
AIRCRAFT_STATUS_INTERVAL = .5
AIRCRAFT_SPEED = 300
TAG_STREAM_RETRY_SECONDS = .25


class Observation(NamedTuple):
    frame_id: str
    stamp: int
    point: np.ndarray | None
    corners_px: list | None = None
    resolution: list | None = None
    edge: bool = False


def checked_resolution(size):
    if (not isinstance(size, list) or len(size) != 2
            or any(type(v) is not int or v <= 2 * EDGE_PX for v in size)):
        raise ValueError('视觉接口缺少有效的全帧分辨率 resolution')
    return size


def near_edge(corners, size):
    width, height = checked_resolution(size)
    if (not isinstance(corners, list) or len(corners) != 4
            or any(not isinstance(p, list) or len(p) != 2 or
                   any(type(v) not in (int, float) or not math.isfinite(v) for v in p) for p in corners)):
        raise ValueError('视觉接口需要四个有效的 corners_px 角点')
    return any(min(x, y, width - 1 - x, height - 1 - y) <= EDGE_PX for x, y in corners)


class TagReader:
    def __init__(self, url, optical_frame=None):
        self.url = url
        self.optical_frame = optical_frame or f'camera-optical@{urlsplit(url).netloc}'
        self.size_stream = self.size = None

    def optics(self):
        with urlopen(urljoin(self.url, '/api/status'), timeout=2.) as response:
            config = json.loads(response.read(1024 * 1024)).get('config', {})
        if not config.get('calibrated'):
            return None
        keys = ('calibrated', 'fx', 'fy', 'cx', 'cy', 'distortion', 'tag_size_m', 'width', 'height')
        return {key: config.get(key) for key in keys}

    def resolution(self, packet, board):
        if 'resolution' in packet or not board:
            return checked_resolution(packet.get('resolution'))
        # Older board streams publish the full image dimensions only on /api/status.
        stream = packet.get('stream_id')
        if not stream:
            raise ValueError('视觉接口缺少流标识，无法核对分辨率')
        if stream != self.size_stream:
            with urlopen(urljoin(self.url, '/api/status'), timeout=1.) as response:
                status = json.loads(response.read(1024 * 1024))
            if status.get('stream_id') != stream:
                raise ValueError('相机流已切换，无法核对分辨率')
            self.size = checked_resolution(status.get('resolution'))
            self.size_stream = stream
        return self.size

    def snapshot(self):
        request = Request(self.url, headers={'Accept': 'application/json', 'Cache-Control': 'no-cache'})
        with urlopen(request, timeout=.5) as response:
            raw = response.read(65537)
        if len(raw) > 65536:
            raise ValueError('Tag 接口响应过大')
        return self.decode(json.loads(raw))

    def decode(self, packet):
        if not isinstance(packet, dict):
            raise ValueError('Tag 接口须返回 JSON 对象')
        tags = packet.get('tags')
        if not isinstance(tags, list) or any(not isinstance(tag, dict) for tag in tags):
            raise ValueError('Tag 接口须返回 tags 数组')
        board = packet.get('coordinate_schema_version') == 2 and 'timestamp_us' not in packet
        if board:
            if packet.get('running') is False:
                raise ValueError('AprilTag 相机未运行')
            if packet.get('coordinate_unit') != 'mm':
                raise ValueError('AprilTag 坐标接口须使用 mm')
            if type(packet.get('frame_id')) is not int or packet['frame_id'] < 0:
                raise ValueError('AprilTag 坐标接口尚未发布有效帧')
            captured = packet.get('published_monotonic_ns')
            if type(captured) is not int or captured <= 0:
                raise ValueError('AprilTag 坐标帧缺少单调时间戳')
            frame_id, stamp = self.optical_frame, captured // 1000
        else:
            frame_id, stamp = packet.get('frame_id'), packet.get('timestamp_us')
        if (not isinstance(frame_id, str) or not frame_id or len(frame_id) > 120
                or type(stamp) is not int or stamp < 0):
            raise ValueError('Tag 接口需返回 frame_id、timestamp_us 和 tags')
        size = self.resolution(packet, board)
        detections = []
        for tag in tags:
            if type(tag.get('id')) is not int:
                continue
            pose = tag.get('pose') if board else None
            if board:
                if pose is not None and not isinstance(pose, dict):
                    raise ValueError('AprilTag 相机光学坐标格式无效')
                point = [pose.get(f'{axis}_mm') for axis in ('x', 'y', 'z')] if pose is not None else None
                if point is not None and None in point:
                    point = None
            else:
                point = tag.get('position_mm')
            corners = tag.get('corners_px')
            edge = near_edge(corners, size)
            position = xyz(point) if point is not None and not edge else None
            detections.append((tag['id'], Observation(frame_id, stamp, position, corners, size, edge)))
        return frame_id, stamp, detections, size

    def read(self, tag_id):
        return self.select(tag_id, self.snapshot())

    @staticmethod
    def select(tag_id, snapshot):
        frame_id, stamp, detections, size = snapshot
        matches = [obs for detected, obs in detections if detected == tag_id]
        if len(matches) > 1:
            raise ValueError(f'同一帧发现多个 ID 为 {tag_id} 的 tag')
        return matches[0] if matches else Observation(frame_id, stamp, None, resolution=size)


def detection_events(response, stopped):
    event, data, size = b'', [], 0
    while not stopped.is_set():
        line = response.readline(MAX_STREAM_EVENT + 1)
        if not line:
            raise OSError('连接已断开')
        size += len(line)
        if size > MAX_STREAM_EVENT:
            raise ValueError('检测事件过大')
        line = line.rstrip(b'\r\n')
        if not line:
            if event == b'detections' and data:
                yield json.loads(b'\n'.join(data))
            event, data, size = b'', [], 0
        else:
            field, _, value = line.partition(b':')
            value = value.removeprefix(b' ')
            if field == b'event':
                event = value
            elif field == b'data':
                data.append(value)


class TagStream(TagReader):
    def __init__(self, url, optical_frame=None):
        super().__init__(url, optical_frame)
        self.ready = threading.Condition()
        self.stopped = threading.Event()
        self.pending = deque(maxlen=32)
        self.error = None
        self.worker = self.latest = None
        self.started_at = -math.inf
        self.revision = 0
        self.closed = False

    @contextmanager
    def connected(self):
        self.start()
        try:
            yield
        finally:
            self.close()

    def start(self):
        with self.ready:
            self.stopped.clear()
            self.pending.clear()
            self.error = self.latest = None
            self.started_at = time.perf_counter()
            self.worker = threading.Thread(target=self.receive, daemon=True)
            self.worker.start()

    def close(self, *, permanent=False):
        with self.ready:
            self.closed = permanent
            self.stopped.set()
            self.ready.notify_all()
            worker = self.worker
        if worker is not None:
            worker.join()

    def live_snapshot(self):
        with self.ready:
            if self.closed:
                return None
            now = time.perf_counter()
            self.ensure_live(now)
            if self.error is not None:
                raise self.error
            if self.latest and now - self.latest[0] <= 1.:
                return self.latest[1]
            return None

    def ensure_live(self, now):
        if self.worker is None or not self.worker.is_alive():
            retry_in = self.started_at + TAG_STREAM_RETRY_SECONDS - now
            if retry_in <= 0.:
                self.start()
            else:
                return retry_in
        return math.inf

    def wait_live(self, after, deadline, cancelled):
        with self.ready:
            while not self.closed and not cancelled.is_set():
                if self.revision != after:
                    return self.revision, self.latest if self.error is None else None, self.error
                now = time.perf_counter()
                retry_in = self.ensure_live(now)
                remaining = deadline - now
                if remaining <= 0.:
                    break
                self.ready.wait(min(remaining, retry_in))
            return after, None, None

    def wake_live(self):
        with self.ready:
            self.ready.notify_all()

    def receive(self):
        request = Request(self.url, headers={'Accept': 'text/event-stream', 'Cache-Control': 'no-cache'})
        try:
            with urlopen(request, timeout=TAG_WAIT) as response:
                if response.headers.get_content_type() != 'text/event-stream':
                    raise ValueError('接口未返回 text/event-stream')
                previous = None
                for packet in detection_events(response, self.stopped):
                    received = time.perf_counter()
                    snapshot = self.decode(packet)
                    stream_id, frame = packet.get('stream_id'), packet.get('frame_id')
                    stamp = snapshot[1]
                    if (not isinstance(stream_id, str) or not stream_id or type(frame) is not int
                            or snapshot[0] != self.optical_frame):
                        raise ValueError('检测事件缺少板卡流或帧标识')
                    if previous is not None:
                        last_stream, last_frame, last_stamp = previous
                        if stream_id != last_stream or frame < last_frame or stamp < last_stamp:
                            raise ValueError('检测流会话或帧序发生变化，请重新开始视觉标定')
                        if frame == last_frame or stamp == last_stamp:
                            continue
                    previous = stream_id, frame, stamp
                    with self.ready:
                        self.latest = received, snapshot
                        self.pending.append(snapshot)
                        self.revision += 1
                        self.ready.notify_all()
        except (OSError, HTTPException, ValueError, RecursionError) as exc:
            with self.ready:
                self.error = ValueError(f'Tag 检测 SSE：{exc}')
                self.revision += 1
                self.ready.notify_all()

    def frames(self, tag_id, check):
        # The arm has just settled. Drop frames received at earlier poses.
        with self.ready:
            self.pending.clear()
        until = time.monotonic() + TAG_WAIT
        while True:
            check()
            remaining = until - time.monotonic()
            with self.ready:
                if self.error is not None:
                    raise self.error
                if remaining <= 0:
                    return
                if len(self.pending) == self.pending.maxlen:
                    raise ValueError('Tag 检测 SSE 帧积压，请重新开始视觉标定')
                if not self.pending:
                    self.ready.wait(min(.035, remaining))
                    continue
                snapshot = self.pending.popleft()
            yield self.select(tag_id, snapshot)


def settings_for(body):
    tag_id, count, step = body.get('tag_id'), body.get('pairs', DEFAULT_PAIRS), body.get('step_mm', 30.)
    if type(tag_id) is not int or tag_id < 0:
        raise ValueError('请输入要标定的 tag ID')
    if type(count) is not int or not MIN_PAIRS <= count <= MAX_PAIRS:
        raise ValueError(f'配对点数须在 {MIN_PAIRS}–{MAX_PAIRS} 之间')
    if type(step) not in (int, float) or not 10 <= step <= 60:
        raise ValueError('优先采样半径须在 10–60 mm 之间')
    offset = body.get('tag_offset_body_mm')
    tolerance = body.get('reference_tolerance_ticks', DEFAULT_REFERENCE_TOLERANCE)
    if type(tolerance) is not int or not FIXED_TOLERANCE <= tolerance <= MAX_REFERENCE_TOLERANCE:
        raise ValueError(f'历史关节回读容差须为 {FIXED_TOLERANCE}–{MAX_REFERENCE_TOLERANCE} ticks 的整数')
    pose_source = body.get('pose_source', 'saved')
    if pose_source not in ('saved', 'mocap'):
        raise ValueError('请选择已存标定位姿或实时动捕作为真值')
    manual_end = body.get('manual_end', False)
    if type(manual_end) is not bool:
        raise ValueError('末端姿态选项无效')
    return dict(tag_id=tag_id, pairs=count, step_mm=step, pose_source=pose_source,
                manual_end=manual_end,
                reference_tolerance_ticks=tolerance,
                tag_offset_body_mm=xyz(offset).tolist() if offset is not None else None)


def sampling_reference(record):
    reference = record['reference']
    if not record['settings'].get('manual_end'):
        return reference
    end = record.get('end_ticks')
    if not isinstance(end, list) or len(end) != 2 or any(type(t) is not int for t in end):
        raise ValueError('缺少本轮腕旋转和夹爪回读，请重新标定')
    origin = reference['origin']
    return dict(reference, origin=dict(origin, fixed_ticks=[origin['fixed_ticks'][0], *end]))


def stable_tag(frames):
    recent = deque()
    seen = edge = False
    for obs in frames:
        edge |= obs.edge
        if obs.point is None:
            recent.clear()
            continue
        seen = True
        if recent and obs.stamp - recent[-1].stamp > STALE_SECONDS * 1e6:
            recent.clear()
        recent.append(obs)
        while len(recent) > 5 and obs.stamp - recent[1].stamp >= TAG_STABLE_US:
            recent.popleft()
        if len(recent) >= 5 and obs.stamp - recent[0].stamp >= TAG_STABLE_US:
            window = np.array([row.point for row in recent])
            center = np.median(window, axis=0)
            if np.max(np.linalg.norm(window - center, axis=1)) <= 2.:
                return 'visible', obs._replace(point=center)
    return ('edge' if edge else 'unstable' if seen else 'missing'), None


def visibility_risk(candidates, samples, history, pairs):
    known = {str(row['reference_timestamp_us']): 'visible' for row in pairs if 'reference_timestamp_us' in row}
    known.update(history)
    observed = [(row['command_ticks'], known[str(row['timestamp_us'])]) for row in samples
                if str(row['timestamp_us']) in known]
    if not observed:
        return np.full(len(candidates), .3)
    poses, results = zip(*observed)
    commands = np.array([row['command_ticks'] for row in candidates])
    distances = np.linalg.norm(commands[:, None] - poses, axis=2)
    influence = np.exp(-.5 * (distances / 85.) ** 2)
    blocked = np.isin(results, UNUSABLE_VISIBILITY)
    return (.3 + influence @ blocked) / (1. + influence.sum(axis=1))


def view_novelty(pairs, distances):
    if not all(row.get('corners_px') is not None and row.get('resolution') for row in pairs):
        return np.zeros(len(distances))
    uv = np.mean([row['corners_px'] for row in pairs], axis=1) / np.array([row['resolution'] for row in pairs])
    z = np.array([row['vision_xyz_mm'][2] for row in pairs])
    views = np.column_stack((uv * 6., (z-z.min()) / max(25., np.ptp(z)/6.)))
    neighbors = np.argsort(distances, axis=1)[:, :4]
    weights = np.maximum(np.take_along_axis(distances, neighbors, axis=1), 1.) ** -2
    estimated = np.sum(views[neighbors] * weights[:, :, None], axis=1) / weights.sum(axis=1)[:, None]
    gaps = np.linalg.norm(estimated[:, None] - views, axis=2).min(axis=1)
    return np.minimum(gaps, 1.5)


def yaw_bands(samples):
    bands = {}
    anchor = None
    for tick in sorted({sample['command_ticks'][0] for sample in samples}):
        if anchor is None or tick - anchor >= MIN_YAW_BAND_GAP:
            anchor = tick
        bands[tick] = anchor
    return bands


def yaw_coverage(pairs, bands, reference_yaws):
    counts = Counter()
    for row in pairs:
        tick = None if 'mocap_timestamp_us' in row else reference_yaws.get(
            row.get('reference_timestamp_us'), row.get('yaw_command_ticks'))
        if tick is None and row.get('ticks'):
            tick = row['ticks'][0]
        if tick is not None:
            band = bands.get(tick)
            if band is None and bands:
                band = bands[min(bands, key=lambda goal: abs(goal - tick))]
            if band is not None:
                counts[band] += 1
    spread = 0.
    if len(pairs) >= 4:
        points = np.asarray([row['arm_xyz_mm'] for row in pairs])
        spread = float(np.linalg.svd(points - points.mean(axis=0), compute_uv=False)[-1] / np.sqrt(len(points)))
    covered = sum(count >= MIN_PAIRS_PER_YAW_BAND for count in counts.values())
    return counts, dict(slices=len(counts), covered_slices=covered, required_slices=MIN_YAW_BANDS,
                        spread_mm=spread, ready=covered >= MIN_YAW_BANDS and spread >= MIN_SPREAD_MM)


def load_vision(path):
    try:
        record = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        return None
    if not isinstance(record, dict) or record.get('version') != VERSION or not isinstance(record.get('pairs'), list):
        raise ValueError('视觉标定文件格式无效')
    settings = settings_for(record['settings'])
    sampling_reference(record)
    history = record.get('visibility', {})
    if (not isinstance(history, dict) or any(not key.isdecimal() or value not in (*UNUSABLE_VISIBILITY, 'visible')
                                             for key, value in history.items())):
        raise ValueError('视觉采样历史格式无效')
    rejected = record.get('rejected_pairs', [])
    if (not isinstance(rejected, list) or any(type(i) is not int or not 0 <= i < len(record['pairs']) for i in rejected)
            or len(set(rejected)) != len(rejected)):
        raise ValueError('视觉配对剔除记录无效')
    reference = record['reference']
    if (not isinstance(reference, dict) or not isinstance(reference.get('origin'), dict)
            or reference.get('coordinate_frame') not in ('mocap_world', 'legacy_rotated_z_180')):
        raise ValueError('视觉标定缺少匹配的机械臂参考系')
    for row in record['pairs']:
        if 'corners_px' in row and near_edge(row['corners_px'], row.get('resolution')):
            raise ValueError('视觉配对含有贴边角点')
        xyz(row['vision_xyz_mm'])
        xyz(row['arm_xyz_mm'])
        Rotation.from_quat(row['body_to_arm_xyzw'])
        if settings['pose_source'] == 'mocap':
            before, after = row.get('mocap_before_timestamp_us'), row.get('mocap_timestamp_us')
            if type(before) is not int or type(after) is not int or after <= before:
                raise ValueError('实时动捕配对缺少有效的动捕时间戳')
    if record.get('model') is not None:
        VisionTransform(record['model'])
        if record['model'].get('pose_source', 'saved') != settings['pose_source']:
            raise ValueError('视觉模型与配对记录的位姿真值来源不一致')
        if record['model'].get('reference') != reference:
            raise ValueError('视觉模型与配对记录的机械臂参考系不一致')
        if any(type(record['model'].get(key)) not in (int, float) or not 0 <= record['model'][key] < math.inf
               for key in ('rms_mm', 'max_error_mm')):
            raise ValueError('视觉标定误差字段无效')
    return record


class VisionControl(MocapMotion):
    def __init__(self, arm, yaw, path, *, tag_url=None, mocap_url=None, automatic_path=None, optical_frame=None):
        self.arm, self.yaw, self.path = arm, yaw, path
        self.mocap_url = mocap_url
        self.mocap_stream = None
        self.mocap_revision = 0
        self.automatic_path = automatic_path
        self.reader = None
        self.feedback_reader = None
        if tag_url:
            reader = TagStream if urlsplit(tag_url).path.rstrip('/') == TAG_STREAM_PATH else TagReader
            self.reader = reader(tag_url, optical_frame)
            self.feedback_reader = TagStream(tag_url, optical_frame) if reader is TagStream else self.reader
        self.cancel, self.lock = threading.Event(), threading.RLock()
        self.sent_axes, self.last_ticks = set(), {}
        self.worker = self.session = self.lease = self.record = self.error = None
        self.follow_worker = self.follow_state = None
        self.follow_stop = threading.Event()
        self.workspace_key = self.workspace = None
        self.progress = ''
        self.skipped = 0
        self.coverage = None
        try:
            self.record = load_vision(path)
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.error = str(exc)

    def current_record(self, reference, capture):
        record = self.record
        if not record or record['reference'] != reference:
            return None
        if record['settings'].get('pose_source') == 'mocap':
            if record.get('mocap_origin') != capture.get('mocap_origin'):
                return None
            if record.get('mocap_origin') and not record['settings'].get('translated_origin'):
                return None
        return record

    def needs_restart(self, record):
        return bool(record and not record.get('model') and not self.arm.simulate
                    and any('corners_px' not in row for row in record['pairs']))

    def saved_samples(self, reference):
        dataset = self.yaw.dataset
        if dataset and dataset.get('complete') and dataset['reference'] == reference:
            return dataset['samples']
        return []

    def dense_samples(self, samples, capture, planar):
        automatic = read_automatic(self.automatic_path, capture) if self.automatic_path else None
        return dense_reference_samples(samples, capture, planar, automatic)

    def status(self):
        with self.lock, self.yaw.lock:
            capture, planar = self.yaw.planar_reference()
            reference = calibration_reference(capture)
            record = self.current_record(reference, capture)
            configured = bool(self.reader or self.arm.simulate)
            model_ready = bool(planar and self.yaw.model and self.yaw.model['reference'] == reference
                               and not self.yaw.extension_pending())
            workspace = self.workspace_for(record, capture, planar) if model_ready and record and record.get('model') else None
            center = follow_error = None
            if workspace:
                try:
                    center = workspace.aircraft.center.tolist()
                except ValueError as exc:
                    follow_error = str(exc)
                if not isinstance(self.feedback_reader, TagStream) and follow_error is None:
                    follow_error = '飞机实时追踪需要 SSE 检测流 /api/detections/stream'
            samples_ready = len(self.saved_samples(reference)) >= MIN_PAIRS
            last = next((row for i, row in reversed(list(enumerate(record['pairs'])))
                         if i not in record.get('rejected_pairs', [])), {}) if record else {}
            mounted = capture.get('mocap_origin') if capture else None
            shift = float(np.linalg.norm(np.subtract(mounted['position'], capture['origin']['position']))) if mounted else None
            with self.arm.lock:
                self.yaw.release_disconnected()
                tracking = bool(self.lease and self.lease == self.yaw.token)
                motion_ready = bool(model_ready and self.arm.bus and not self.arm.spatial_busy and not self.arm.draft)
                return dict(session=self.arm.session, source_ready=configured, space_ready=model_ready,
                            samples_ready=samples_ready,
                            ready=bool(configured and model_ready and samples_ready and self.arm.bus
                                       and not self.arm.spatial_busy and not self.arm.draft
                                       and self.arm.matches_reference(reference['origin']['signature'])),
                            motion_ready=motion_ready,
                            collecting=self.worker is not None,
                            tracking=tracking, follow=self.follow_state if tracking else None,
                            follow_ready=bool(center is not None and not follow_error and motion_ready
                                              and self.follow_worker is None),
                            aircraft_center_mm=center, aircraft_offset_mm=AIRCRAFT_OFFSET_MM,
                            aircraft_error=follow_error,
                            pose_sources=['saved', 'mocap'],
                            origin_shift_mm=shift, needs_restart=self.needs_restart(record),
                            end_ticks=record.get('end_ticks') if record else None,
                            current_end_ticks=[self.arm.joints[i]['ticks'] for i in FIXED],
                            edge_margin_px=EDGE_PX, corners_px=last.get('corners_px'), resolution=last.get('resolution'),
                            edge_skipped=list(record.get('visibility', {}).values()).count('edge') if record else 0,
                            settings=record['settings'] if record else None,
                            pairs=len(record['pairs']) - len(record.get('rejected_pairs', [])) if record else 0,
                            rejected_pairs=len(record.get('rejected_pairs', [])) if record else 0,
                            history_skipped=self.skipped,
                            coverage=self.coverage if record else None,
                            validation=record.get('validation') if record else None,
                            model=record.get('model') if record else None,
                            workspace=workspace.metadata() if workspace else None,
                            stale=bool(self.record and record is None), progress=self.progress,
                            error=self.ended_tracking_error() or self.error)

    def save(self, record):
        with self.lock:
            self.check()
            atomic_json(self.path, record)
            self.record = record

    def collect(self, body):
        if self.reader is None and not self.arm.simulate:
            raise ValueError('请先配置 tag 识别接口')
        settings = settings_for(body)
        with self.lock, self.yaw.lock:
            capture, planar = self.yaw.require_reference()
            reference = calibration_reference(capture)
            self.yaw.model_for(reference, planar)
            samples = self.saved_samples(reference)
            if len(samples) < MIN_PAIRS:
                raise ValueError('请先完成并保存当前原点的 yaw 切片实测样本')
            settings['translated_origin'] = bool(settings['pose_source'] == 'mocap' and capture.get('mocap_origin'))
            saved_end = configured_end(capture)
            if saved_end:
                settings['manual_end'] = True
                body = dict(body, manual_end=True)
            record = self.current_record(reference, capture)
            if record is None or record['settings']['tag_id'] != settings['tag_id'] or body.get('restart') is True:
                record = dict(version=VERSION, reference=reference, settings=settings, pairs=[], model=None)
                if settings['pose_source'] == 'mocap':
                    record['mocap_origin'] = capture.get('mocap_origin')
            if record['settings'].get('pose_source', 'saved') != settings['pose_source']:
                raise ValueError('切换位姿真值来源后，请选择重新标定')
            if self.needs_restart(record):
                raise ValueError('旧配对缺少角点，无法检查边缘，请选择重新标定')
            if record['settings'].get('manual_end', False) != settings['manual_end']:
                raise ValueError('改变末端姿态模式后，请选择重新标定')
            if record['model'] is not None:
                raise ValueError('该视觉标定已完成，需要重新采样时请选择重新标定')
            record = dict(record, settings=settings, validation=None)
            if settings['pairs'] >= MIN_VALIDATION_PAIRS:
                samples = self.dense_samples(samples, capture, planar)
                bands = yaw_bands(samples)
                possible = Counter(bands[row['command_ticks'][0]] for row in samples)
                if sum(count >= MIN_PAIRS_PER_YAW_BAND for count in possible.values()) < MIN_YAW_BANDS:
                    raise ValueError('三维视觉采样需要至少三个不同的 yaw 切片，每片至少两个实测候选')
            with self.arm.lock:
                self.yaw.release_disconnected()
                if saved_end:
                    self.yaw.check_available(body, reference)
                    if record.get('end_ticks', saved_end) != saved_end:
                        raise ValueError('末端原点已改变，请重新标定视觉')
                    verify_end_home(self.arm, saved_end)
                    record['end_ticks'] = saved_end
                elif settings['manual_end'] and 'end_ticks' not in record:
                    self.yaw.check_available(body, reference)
                    record['end_ticks'] = [self.arm.sample(self.arm.joints[i]) for i in FIXED]
                ticks = self.yaw.controlled_pose(body, sampling_reference(record))
                self.session = self.arm.session
                self.arm.spatial_busy = True
                self.cancel.clear()
                self.sent_axes.clear()
                self.last_ticks.clear()
            live = settings['pose_source'] == 'mocap'
            previous = self.record
            try:
                if live:
                    # Commit a replacement only after both live sources are ready.
                    self.record = record
                else:
                    self.save(record)
                self.error = None
                self.coverage = None
                self.progress = '正在连接动捕推流' if live else '正在检查 tag 识别接口'
                self.worker = threading.Thread(target=self.run, args=(samples, ticks, previous), daemon=True)
                self.worker.start()
            except (OSError, RuntimeError, ValueError, KeyError, TypeError):
                if live:
                    self.record = previous
                self.worker = None
                with self.arm.lock:
                    self.arm.spatial_busy = False
                    self.session = None
                raise

    @staticmethod
    def body_pose(sample, reference):
        # The stored quaternion is relative to the origin in the calibration axes.
        origin_rotation = Rotation.from_quat(reference['origin']['quaternion'])
        if reference['coordinate_frame'] == 'legacy_rotated_z_180':
            origin_rotation = Rotation.from_matrix(LOCAL) * origin_rotation
        return np.asarray(sample['position']), Rotation.from_quat(sample['quaternion']) * origin_rotation

    def uses_mocap(self):
        return self.record['settings'].get('pose_source', 'saved') == 'mocap'

    def frame(self, ticks):
        if self.mocap_stream is None:
            return super().frame(ticks)
        self.mocap_revision, (received, frame, state) = self.mocap_stream.latest(self.mocap_revision)
        if frame is None or time.monotonic() - received > STALE_SECONDS:
            raise TrackingUnavailable(state or '动捕推流暂时没有新帧')
        return frame

    @contextmanager
    def mocap_feed(self):
        if not self.uses_mocap() or self.arm.simulate:
            yield
            return
        if self.mocap_source is not None:
            yield
            return
        stream = MocapStream(self.mocap_url, decode=full_tracker_pose, timeout=2.5, tracker=TRACKER)
        stream.reader.start()
        try:
            deadline = time.monotonic() + 8.
            revision = 0
            while time.monotonic() < deadline:
                self.check()
                revision, (received, frame, _) = stream.latest(revision)
                if frame is not None and time.monotonic() - received <= STALE_SECONDS:
                    self.mocap_stream = stream
                    self.mocap_revision = revision
                    self.progress = '已连接实时动捕推流'
                    break
            if self.mocap_stream is None:
                stream.close()
                self.progress = '动捕推流暂不可用，尝试读取动捕快照'
            yield
        finally:
            self.mocap_stream = None
            stream.close()
            stream.reader.join(timeout=.5)

    def mocap_sample(self, frame, reference):
        data = dict(reference, mocap_origin=self.record.get('mocap_origin'))
        position, orientation = self.relative_measurement(frame, data)
        return dict(position=position.tolist(), quaternion=orientation.as_quat().tolist())

    def read_tag(self, sample, reference):
        if self.reader is not None:
            return self.reader.read(self.record['settings']['tag_id'])
        return self.simulated_tag(*self.body_pose(sample, reference))

    @staticmethod
    def simulated_tag(position, rotation):
        tag = position + rotation.apply([8., -4., 5.])
        camera = Rotation.from_euler('z', -25, degrees=True).apply(tag - [120., -40., 250.])
        return Observation('sim-camera', time.monotonic_ns() // 1000, camera)

    def polled_frames(self, sample, reference):
        yield self.read_tag(sample, reference)
        until = time.monotonic() + TAG_WAIT
        while time.monotonic() < until:
            self.check()
            yield self.read_tag(sample, reference)
            self.cancel.wait(.035)

    def fresh_frames(self, sample, reference):
        frames = (self.reader.frames(self.record['settings']['tag_id'], self.check)
                  if isinstance(self.reader, TagStream) else self.polled_frames(sample, reference))
        first = next(frames, None)
        fresh = False
        if first is not None:
            frame_id, last = first.frame_id, first.stamp
            expected = self.record.get('camera_frame')
            if expected is None and self.record['pairs']:
                expected = self.record['pairs'][0]['frame_id']
            if expected is not None and frame_id != expected:
                raise ValueError('识别接口的视觉参考系已改变，请重新标定')
            for obs in frames:
                if obs.frame_id != frame_id or obs.stamp < last or obs.resolution != first.resolution:
                    raise ValueError('识别接口的参考系或帧序发生变化')
                if obs.stamp > last:
                    fresh, last = True, obs.stamp
                    yield obs
        if not fresh:
            raise ValueError('识别接口未更新视频帧，请检查 tag 识别程序')

    def pair(self, sample, ticks, reference):
        live = self.uses_mocap()
        before = None
        body_sample = sample
        if live:
            before_ticks, before = self.stable_pose(size=8, timeout=MOCAP_WAIT)
            self.yaw.check_fixed(before_ticks, reference)
            if np.max(np.abs(np.subtract(before_ticks, ticks))) > SETTLE_TOLERANCE:
                return None, None
            body_sample = self.mocap_sample(before, reference)
        outcome, observation = stable_tag(self.fresh_frames(body_sample, reference))
        if observation is None:
            return outcome, None
        frame_id, stamp, center = observation.frame_id, observation.stamp, observation.point
        if before is not None:
            final_ticks, after = self.stable_pose(after=before['timestamp_us'], size=5, timeout=MOCAP_WAIT)
            after_sample = self.mocap_sample(after, reference)
            if after['timestamp_us'] <= before['timestamp_us'] or not poses_are_stable([body_sample, after_sample]):
                return None, None
            body_sample = after_sample
        else:
            final_ticks = self.read_ticks()
        self.yaw.check_fixed(final_ticks, reference)
        delta = np.subtract(final_ticks, sample['ticks'])
        if (np.max(np.abs(np.subtract(final_ticks, ticks))) > SETTLE_TOLERANCE
                or (not live and np.any(np.abs(delta) > self.reference_limits()))):
            return None, None
        arm, rotation = self.body_pose(body_sample, reference)
        pair = dict(frame_id=frame_id, vision_xyz_mm=center.tolist(), arm_xyz_mm=arm.tolist(),
                    body_to_arm_xyzw=rotation.as_quat().tolist(), ticks=final_ticks,
                    reference_delta_ticks=delta.tolist(), yaw_command_ticks=sample['command_ticks'][0],
                    vision_timestamp_us=stamp, reference_timestamp_us=sample['timestamp_us'])
        if observation.corners_px is not None:
            pair.update(corners_px=observation.corners_px, resolution=observation.resolution)
        if before is not None:
            pair.update(mocap_before_timestamp_us=before['timestamp_us'], mocap_timestamp_us=after['timestamp_us'])
        return outcome, pair

    def reference_limits(self):
        tolerance = self.record['settings'].get('reference_tolerance_ticks', DEFAULT_REFERENCE_TOLERANCE)
        return [tolerance] * len(DRIVEN) + [FIXED_TOLERANCE] * len(FIXED)

    def move(self, sample, reference):
        self.yaw.check_fixed(self.read_ticks(), reference)
        self.send_goals(list(zip(DRIVEN, sample['command_ticks'])), reference['origin']['signature'])
        deadline = time.monotonic() + POSE_TIMEOUT
        limits = self.reference_limits()
        live = self.uses_mocap()
        window = deque(maxlen=4)
        stable = False
        while time.monotonic() < deadline:
            ticks = self.read_ticks()
            self.yaw.check_fixed(ticks, reference)
            window.append(ticks)
            stable = len(window) == window.maxlen and np.max(np.ptp(window, axis=0)) <= SETTLE_TOLERANCE
            if stable and (live or np.all(np.abs(np.subtract(window, sample['ticks'])) <= limits)):
                return ticks
            self.cancel.wait(.06)
        if stable:
            return None
        raise TimeoutError('等待视觉采样位置的关节回读稳定超时')

    def fit(self, *, diagnostic_only=False, coverage_check=None):
        original = self.record['pairs']
        offset = self.record['settings']['tag_offset_body_mm']
        rejected = list(self.record.get('rejected_pairs', []))
        history = dict(self.record.get('visibility', {}))
        indices = [i for i in range(len(original)) if i not in rejected]
        pairs = [original[i] for i in indices]
        if self.uses_mocap() and self.record.get('optics'):
            pairs = [dict(row, optics=self.record['optics']) for row in pairs]
        if pairs and self.record.get('reference', {}).get('origin', {}).get('quaternion'):
            origin = Rotation.from_quat(self.record['reference']['origin']['quaternion'])
            if self.record['reference']['coordinate_frame'] == 'legacy_rotated_z_180':
                origin = Rotation.from_matrix(LOCAL) * origin
            attitude = Rotation.from_quat([row['body_to_arm_xyzw'] for row in pairs]) * origin.inv()
            vertical = attitude.apply([0., 0., 1.])
            pitch = np.degrees(np.arctan2(-vertical[:, 1], vertical[:, 2]))
            pairs = [dict(row, origin_pitch_deg=float(angle)) for row, angle in zip(pairs, pitch)]
        if len(original) >= MIN_VALIDATION_PAIRS and len(pairs) < MIN_VALIDATION_PAIRS:
            if diagnostic_only:
                return
            if coverage_check is not None and not coverage_check(pairs):
                raise ValueError('筛除离群点后三维覆盖不足，请补采不同 yaw 切片')
            raise ValueError('筛除离群点后需要更多可见配对进行留出验证')
        if len(pairs) >= MIN_VALIDATION_PAIRS:
            result, validation = validate_vision_models(pairs, offset)
            while result is None and len(rejected) < len(original) // 10 and len(pairs) > MIN_VALIDATION_PAIRS:
                outlier = isolated_pair(pairs, validation)
                if outlier is None:
                    break
                rejected.append(indices.pop(outlier))
                stamp = pairs.pop(outlier).get('reference_timestamp_us')
                if stamp is not None:
                    history[str(stamp)] = 'outlier'
                result, validation = validate_vision_models(pairs, offset)
            self.save(dict(self.record, validation=validation, rejected_pairs=rejected, visibility=history))
            if diagnostic_only:
                return
            if len(pairs) < self.record['settings']['pairs']:
                raise ValueError(f'筛除离群点后剩余 {len(pairs)} 个有效配对，正在寻找补采位置')
            if coverage_check is not None and not coverage_check(pairs):
                raise ValueError('筛除离群点后三维覆盖不足，请补采不同 yaw 切片')
            if result is None:
                scores = [score for score in validation.values() if 'rms_mm' in score]
                if scores:
                    best = min(scores, key=lambda score: score['rms_mm'])
                    raise ValueError(f"留出验证误差过大，最低 RMS {best['rms_mm']:.1f} mm，"
                                     f"该模型最大误差 {best['max_error_mm']:.1f} mm")
                errors = dict.fromkeys(score['error'] for score in validation.values() if 'error' in score)
                raise ValueError('留出验证失败，' + '，'.join(errors))
        else:
            result = fit_vision(pairs, offset)
        model = dict(result, frame_id=pairs[0]['frame_id'], reference=self.record['reference'],
                     pose_source=self.record['settings'].get('pose_source', 'saved'))
        self.save(dict(self.record, model=model))
        self.progress = '视觉对齐完成，视觉坐标可查询关节指令'

    def usable_pairs(self):
        rejected = set(self.record.get('rejected_pairs', []))
        return [row for i, row in enumerate(self.record['pairs']) if i not in rejected]

    def sample(self, samples, initial_ticks):
        reference, settings = sampling_reference(self.record), self.record['settings']
        history = self.record.get('visibility', {})
        visited = {row.get('reference_timestamp_us') for row in self.record['pairs']}
        candidates = [row for row in samples if row['timestamp_us'] not in visited
                      and history.get(str(row['timestamp_us'])) not in UNUSABLE_VISIBILITY]
        self.skipped = len(samples) - len(candidates)
        current_ticks = initial_ticks
        dense = settings['pairs'] >= MIN_VALIDATION_PAIRS
        extended = settings['pairs'] > 48
        spacing = 5. if extended else (8. if dense else MIN_POINT_DISTANCE)
        bands = yaw_bands(samples)
        reference_yaws = {row['timestamp_us']: row['command_ticks'][0] for row in samples}

        def coverage_check(pairs):
            self.coverage = yaw_coverage(pairs, bands, reference_yaws)[1]
            return self.coverage['ready']

        attempt_limit = min(len(candidates), max(MAX_SEARCH_POINTS, 3 * settings['pairs']))
        pair_limit = min(MAX_PAIRS, settings['pairs'] + (24 if extended else 12)) if dense else 12
        issue = '可重复到达且能稳定识别 tag 的已存位姿不足'
        if self.skipped:
            issue += f'，已跳过 {self.skipped} 个历史不可用位姿'
        last_fit_count = 0
        for attempt in range(attempt_limit + 1):
            self.check()
            pairs = self.usable_pairs()
            if dense:
                counts, self.coverage = yaw_coverage(pairs, bands, reference_yaws)
            coverage_ready = not dense or self.coverage['ready']
            raw_count = len(self.record['pairs'])
            due = not extended or not last_fit_count or raw_count >= last_fit_count + 8
            final = attempt == attempt_limit or len(pairs) >= pair_limit or not candidates
            if coverage_ready and len(pairs) >= settings['pairs'] and raw_count != last_fit_count and (due or final):
                self.progress = f'正在进行空间留出验证 · {len(pairs)} 个有效配对'
                last_fit_count = raw_count
                try:
                    self.fit(coverage_check=coverage_check if dense else None)
                except ValueError as exc:
                    issue = str(exc)
                    pairs = self.usable_pairs()
                    if dense:
                        counts, self.coverage = yaw_coverage(pairs, bands, reference_yaws)
                        coverage_ready = self.coverage['ready']
                else:
                    return
            if final:
                break
            history = self.record.get('visibility', {})
            risk = visibility_risk(candidates, samples, history, pairs)
            travel = np.max(np.abs(np.asarray([row['command_ticks'] for row in candidates])
                                   - current_ticks[:4]), axis=1)
            cost = 2.5 * risk + .6 * np.minimum(4., travel / 250.)
            if pairs:
                positions = np.asarray([row['position'] for row in candidates])
                paired = np.asarray([row['arm_xyz_mm'] for row in pairs])
                distances = np.linalg.norm(positions[:, None] - paired, axis=2)
                nearest = distances.min(axis=1)
                options = [i for i in range(len(candidates)) if nearest[i] >= spacing
                           and history.get(str(candidates[i]['timestamp_us'])) not in UNUSABLE_VISIBILITY]
                if dense and self.coverage['covered_slices'] < MIN_YAW_BANDS:
                    options = [i for i in options
                               if counts[bands[candidates[i]['command_ticks'][0]]] < MIN_PAIRS_PER_YAW_BAND]
                if dense and options:
                    # Once enough slices are represented, keep a dense plane from crowding them out.
                    alternate = [i for i in options if 2 * counts[bands[candidates[i]['command_ticks'][0]]] < len(pairs)]
                    if len(pairs) >= 4 and alternate:
                        options = alternate
                if not options:
                    if extended and coverage_ready and len(pairs) >= settings['pairs'] and raw_count != last_fit_count:
                        return self.fit(coverage_check=coverage_check)
                    break
                if extended and coverage_ready and len(pairs) >= 12:
                    # Prefer gaps in the visible volume. Approximate image and depth
                    # only for ranking, never as acceptance criteria or motion targets.
                    cost -= view_novelty(pairs, distances)
                    cost += 1.5 * risk
                vicinity = nearest if dense else distances[:, 0]
                radius = max(30., settings['step_mm']) if dense else settings['step_mm']
                spread = nearest
                if dense and len(paired) >= 3:
                    center = paired.mean(axis=0)
                    _, singular, axes = np.linalg.svd(paired - center, full_matrices=False)
                    if singular[-1] / np.sqrt(len(paired)) < 14.:
                        # Add views outside the plane already covered by accepted pairs.
                        off_plane = np.abs((positions - center) @ axes[-1])
                        exploratory_radius = max(radius, 85.)
                        varied = [i for i in options if off_plane[i] >= 12. and nearest[i] <= exploratory_radius]
                        if varied:
                            options = varied
                            radius = exploratory_radius
                        spread = nearest + np.minimum(radius, off_plane)
                index = min(options, key=lambda i: (vicinity[i] > radius, cost[i] + (
                    -spread[i] if vicinity[i] <= radius else vicinity[i]) / radius))
            else:
                index = int(np.argmin(cost))
            sample = candidates.pop(index)
            if settings.get('manual_end'):
                sample = dict(sample, ticks=[*sample['ticks'][:len(DRIVEN)], *self.record['end_ticks']])
            self.progress = f'有效 {len(pairs)}/{settings["pairs"]} · 第 {attempt + 1} 个候选位置'
            ticks = self.move(sample, reference)
            if ticks is not None:
                current_ticks = ticks
                outcome, pair = self.pair(sample, ticks, reference)
                if pair is not None and 'mocap_timestamp_us' in pair and any(
                        np.linalg.norm(np.subtract(pair['arm_xyz_mm'], row['arm_xyz_mm'])) < spacing for row in pairs):
                    pair = None
                if outcome:
                    history = {**history, str(sample['timestamp_us']): outcome}
                if pair is not None:
                    self.save(dict(self.record, pairs=[*self.record['pairs'], pair], visibility=history, validation=None))
                elif outcome:
                    self.save(dict(self.record, visibility=history))
        count = len(self.usable_pairs())
        if dense and not coverage_check(self.usable_pairs()):
            coverage = self.coverage
            issue = (f"三维覆盖不足：{count} 个配对覆盖 {coverage['slices']} 个 yaw 切片，"
                     f"其中 {coverage['covered_slices']}/{MIN_YAW_BANDS} 个至少有两个配对，"
                     f"离平面 RMS {coverage['spread_mm']:.1f} mm")
        elif MIN_VALIDATION_PAIRS <= count < settings['pairs']:
            self.fit(diagnostic_only=True)
            issue = f'已取得 {count} 个可见配对，少于计划的 {settings["pairs"]} 个'
        raise ValueError(issue)

    def run(self, samples, initial_ticks, previous=None):
        pending_save = self.uses_mocap()
        try:
            # A detector failure is checked before sending the first motion command.
            source = self.reader.connected() if isinstance(self.reader, TagStream) else nullcontext()
            with source, self.mocap_feed():
                reference = self.record['reference']
                baseline = samples[0]
                if pending_save:
                    _, observed = self.stable_pose(size=8, timeout=MOCAP_WAIT)
                    baseline = self.mocap_sample(observed, reference)
                if pending_save and isinstance(self.reader, TagStream):
                    optics = self.reader.optics()
                    if self.record['pairs'] and self.record.get('optics') not in (None, optics):
                        raise ValueError('相机内参或 Tag 尺寸已改变，请重新标定')
                    if optics:
                        self.record = dict(self.record, optics=optics)
                frame = next(self.fresh_frames(baseline, reference)).frame_id
                if pending_save or self.record.get('camera_frame') != frame:
                    self.save(dict(self.record, camera_frame=frame))
                    pending_save = False
                self.sample(samples, initial_ticks)
        except (OSError, ValueError, KeyError, TypeError, AttributeError, ServoError) as exc:
            signature = self.record['reference']['origin']['signature']
            failures = self.hold(signature) if self.sent_axes else []
            self.error = str(exc) + ('，保持未确认，' + '，'.join(failures) if failures else '')
        finally:
            with self.lock, self.arm.lock:
                if pending_save:
                    self.record = previous
                self.worker = self.session = None
                self.arm.spatial_busy = False

    def feedback_table(self, record, capture, candidates):
        reference = record['reference']
        origin = reference['origin']
        base = origin['fixed_ticks'][0]
        sources = list(candidates)
        sources.extend(dict(row, ticks=[base, *row['ticks']]) for row in capture['samples'])
        poses = []
        for row in sources:
            position, rotation = self.body_pose(row, reference)
            poses.append(dict(ticks=row['ticks'][:len(DRIVEN)], position=position,
                              quaternion=rotation.as_quat()))
        for i, row in enumerate(record['pairs']):
            if ('mocap_timestamp_us' in row and len(row.get('ticks', [])) >= len(DRIVEN)
                    and i not in record.get('rejected_pairs', [])):
                poses.append(dict(ticks=row['ticks'][:len(DRIVEN)], position=row['arm_xyz_mm'],
                                  quaternion=row['body_to_arm_xyzw']))
        limits = [axis_bounds(axis) for axis in origin['signature'][:len(DRIVEN)]]
        return PoseTable(poses, limits)

    def workspace_for(self, record, capture, planar):
        key = record['model'], self.yaw.model, capture, planar
        if self.workspace_key is None or any(a is not b for a, b in zip(key, self.workspace_key)):
            inverse = self.yaw.model_for(record['reference'], planar)
            has_offset = any(record['model'].get('tag_offset_body_mm', []))
            needs_samples = has_offset or record['model'].get('pose_source') == 'mocap'
            candidates = self.dense_samples(self.saved_samples(record['reference']), capture, planar) if needs_samples else []
            model = visual_yaw_model(inverse.model, record, candidates)
            if model is not inverse.model:
                inverse = SpaceInverse(model, planar)
            table = self.feedback_table(record, capture, candidates) if has_offset else None
            self.workspace = VisionWorkspace(record['model'], inverse, table)
            self.workspace_key = key
        return self.workspace

    def workspace_snapshot(self):
        with self.lock, self.yaw.lock:
            capture, planar = self.yaw.planar_reference()
            reference = calibration_reference(capture)
            record = self.current_record(reference, capture)
            if not planar or not record or not record.get('model'):
                raise ValueError('请先完成视觉对齐标定')
            return record, self.workspace_for(record, capture, planar)

    def slice_at(self, height):
        _, workspace = self.workspace_snapshot()
        return workspace.slice_at(height)

    def live_tag(self):
        with self.lock, self.yaw.lock:
            record = self.record
            workspace = None
            if record and record.get('model'):
                capture, planar = self.yaw.planar_reference()
                record = self.current_record(calibration_reference(capture), capture)
                if record and planar:
                    workspace = self.workspace_for(record, capture, planar)
            tag_id = record['settings']['tag_id'] if record else 0
            tracking = bool(self.lease and self.lease == self.yaw.token)
            following = tracking and self.follow_state is not None
            reader = self.feedback_reader
        if workspace:
            expected = sampling_reference(record)['origin']['fixed_ticks'][1:]
        if isinstance(reader, TagStream):
            snapshot = reader.live_snapshot()
            observation = TagReader.select(tag_id, snapshot) if snapshot else None
        elif reader is not None:
            observation = reader.read(tag_id)
        elif self.arm.simulate and workspace:
            with self.arm.lock:
                ticks = [self.arm.joints[axis]['ticks'] for axis in DRIVEN]
                ticks.append(expected[0] if tracking else self.arm.joints[FIXED[0]]['ticks'])
            if None in ticks:
                observation = None
            else:
                reference = record['reference']
                frame = simulated_frame(ticks)
                position, orientation = self.relative_measurement(frame, reference)
                sample = dict(position=position, quaternion=orientation.as_quat())
                observation = self.simulated_tag(*self.body_pose(sample, reference))
        else:
            observation = None
        result = dict(key=workspace.key if workspace else None, pose=None, tag_id=tag_id,
                      corners_px=None, resolution=None, edge_margin_px=EDGE_PX, edge=False)
        if observation is not None:
            frame_id, stamp, position = observation.frame_id, observation.stamp, observation.point
            result.update(corners_px=observation.corners_px, resolution=observation.resolution,
                          edge=observation.edge, timestamp_us=stamp)
            if observation.edge:
                return dict(result, message=f'Tag 角点距画面边缘不超过 {EDGE_PX} px，已剔除')
            if not workspace or following:
                return result
            if frame_id != record['model']['frame_id']:
                raise ValueError('相机反馈与视觉标定参考系不一致')
            if position is not None:
                try:
                    tag_arm = workspace.transform.arm_xyz(position.tolist(), frame_id)
                except ValueError as exc:
                    return dict(result, message=str(exc))
                with self.arm.lock:
                    ticks = [self.arm.joints[axis]['ticks'] for axis in DRIVEN]
                    # Tracking commands the fixed axes; outside tracking they can be moved separately.
                    fixed = expected if tracking else [self.arm.joints[axis]['ticks'] for axis in FIXED]
                    valid = None not in ticks and all(tick is not None and abs(tick - goal) <= FIXED_TOLERANCE
                                                      for tick, goal in zip(fixed, expected))
                reference_point = workspace.reference_from_tag(tag_arm, ticks if valid else None)
                result['pose'] = dict(timestamp_us=stamp, vision_xyz_mm=position.tolist(),
                                      corners_px=observation.corners_px, resolution=observation.resolution,
                                      uvh_mm=workspace.project_arm(tag_arm), reference_uvh_mm=reference_point)
        return result

    def query(self, body):
        with self.lock, self.yaw.lock:
            record, workspace = self.workspace_snapshot()
            reference = record['reference']
            target = workspace.transform.arm_xyz(body.get('vision_xyz_mm'), body.get('frame_id'))
            inverse = workspace.space
            self.yaw.enable_lookup(inverse, inverse.planar)
            with self.arm.lock:
                current = self.arm.joints[1]['ticks']
            result = inverse.query(target, reference['origin']['fixed_ticks'][0] if current is None else current)
            return self.arm.normalize_command(result, reference['origin']['signature'], DRIVEN)

    def start(self, body):
        with self.lock, self.yaw.lock:
            if self.follow_worker is not None:
                raise ValueError('请先结束飞机实时追踪')
            _, workspace = self.workspace_snapshot()
            result = self.yaw.start(body, lookup=True, inverse=workspace.space)
            self.lease = result['token']
            self.error = None
            return result

    def follow(self, body):
        extension = xyz([body.get('extension_mm', AIRCRAFT_OFFSET_MM), body.get('extension_deg', 0.),
                         body.get('extension_z_mm', 0.)]).tolist()
        if extension[0] < 0 or abs(extension[1]) > 180:
            raise ValueError('外伸距离不能为负，旋转角度须在 ±180° 内')
        tag_id, speed = body.get('tag_id', 0), body.get('speed', AIRCRAFT_SPEED)
        acceleration = body.get('acceleration', TRACKING_ACCELERATION)
        if type(tag_id) is not int or tag_id < 0:
            raise ValueError('飞机 Tag ID 须为非负整数')
        if type(speed) is not int or not MIN_SPEED <= speed <= MAX_SPEED:
            raise ValueError(f'速度须是 {MIN_SPEED}–{MAX_SPEED} 之间的整数')
        if type(acceleration) is not int or not 1 <= acceleration <= 254:
            raise ValueError('实时追踪加速度须是 1–254 之间的整数')
        with self.lock, self.yaw.lock:
            stream = self.feedback_reader
            if not isinstance(stream, TagStream):
                raise ValueError('飞机实时追踪需要 SSE 检测流 /api/detections/stream')
            if self.follow_worker is not None:
                raise ValueError('飞机追踪任务正在运行或结束中')
            record, workspace = self.workspace_snapshot()
            aircraft = workspace.aircraft
            owner = self.yaw.start(body, lookup=True, inverse=workspace.space, open_loop=True)
            self.lease, self.error = owner['token'], None
            self.follow_stop.clear()
            self.follow_state = dict(state='等待新的飞机 Tag SSE 帧', tag_id=tag_id, speed=speed,
                                     acceleration=acceleration, extension=extension, tag_xyz_mm=None, target_xyz_mm=None,
                                     command_ticks=None, lookup_ms=None, receive_to_send_ms=None)
            default_yaw = record['reference']['origin']['fixed_ticks'][0]
            with stream.ready:
                cursor = stream.revision, stream.latest
            self.follow_worker = threading.Thread(target=self.run_follow,
                                                  args=(owner['token'], aircraft, default_yaw, cursor),
                                                  daemon=True)
            self.follow_worker.start()
            return owner

    def run_follow(self, token, aircraft, default_yaw, cursor):
        stream = self.feedback_reader
        tag_id, speed, acceleration = (self.follow_state[key] for key in ('tag_id', 'speed', 'acceleration'))
        revision, cached = cursor
        last_frame = cached[1][:2] if cached else None
        last_ticks = offset = receive_to_send_ms = None
        try:
            while not self.follow_stop.is_set():
                deadline = time.perf_counter() + AIRCRAFT_STATUS_INTERVAL
                revision, frame, error = stream.wait_live(revision, deadline, self.follow_stop)
                tag = target = result = lookup_ms = None
                state = str(error) if error else '等待新的飞机 Tag SSE 帧'
                try:
                    if frame:
                        received, snapshot = frame
                        frame_key = snapshot[:2]
                        if frame_key == last_frame:
                            continue
                        elif last_frame is None:
                            # The initial SSE event can contain the camera's cached frame.
                            last_frame = frame_key
                        elif frame_key[0] == last_frame[0] and frame_key[1] < last_frame[1]:
                            state = '飞机 Tag 帧时间戳回退，请检查相机并重新启用追踪'
                        else:
                            last_frame = frame_key
                            observed = TagReader.select(tag_id, snapshot)
                            frame_id, tag = observed.frame_id, observed.point
                            if tag is None:
                                state = f'未检测到飞机 Tag {tag_id}'
                            else:
                                target = aircraft.target(tag, self.follow_state['extension'])
                except ValueError as exc:
                    state = str(exc)

                with self.lock, self.yaw.lock:
                    with self.arm.lock:
                        self.yaw.release_disconnected()
                        if token != self.yaw.token or self.follow_stop.is_set():
                            return
                    if target is not None:
                        start = time.perf_counter()
                        try:
                            branch = default_yaw if last_ticks is None else last_ticks[0]
                            result, offset = aircraft.query(target, frame_id, branch, offset)
                        except ValueError as exc:
                            state = str(exc)
                        else:
                            lookup_ms = (time.perf_counter() - start) * 1000
                            ticks = result['command_ticks']
                            goals = list(zip(DRIVEN, ticks))
                            if last_ticks is None:
                                goals.extend(zip(FIXED, result['fixed_ticks']))
                            try:
                                with self.arm.lock:
                                    self.yaw.check()
                                    self.arm.bus.write_goals(goals, speed=speed, acceleration=acceleration)
                                    if last_ticks is None:
                                        self.arm.bus.write_torques((*DRIVEN, *FIXED), 1)
                            except (OSError, ServoError) as exc:
                                state = f'串口写入失败，等待下一帧 · {exc}'
                            else:
                                last_ticks = ticks
                                receive_to_send_ms = (time.perf_counter() - received) * 1000
                                self.yaw.applied = dict(
                                    self.arm.normalize_command(result, aircraft.reference['signature'], DRIVEN),
                                    speed=speed)
                                state = '正在开环追踪飞机'
                    self.follow_state = dict(self.follow_state, state=state, target_xyz_mm=target,
                                             tag_xyz_mm=tag.tolist() if tag is not None else None,
                                             command_ticks=last_ticks, lookup_ms=lookup_ms,
                                             receive_to_send_ms=receive_to_send_ms)
        except (OSError, RuntimeError) as exc:
            with self.lock:
                self.error = f'飞机追踪已结束，{exc}'
        finally:
            with self.lock, self.yaw.lock:
                if token == self.yaw.token:
                    try:
                        self.yaw.finish_tracking()
                    except (OSError, ServoError) as exc:
                        self.error = '，'.join(filter(None, [self.error, str(exc)]))
                self.follow_worker = self.follow_state = None

    def ended_tracking_error(self):
        return self.yaw.error if self.lease and self.yaw.token is None else None

    def target(self, body):
        with self.lock, self.yaw.lock:
            if not self.lease or self.lease != self.yaw.token or self.lease != body.get('token'):
                reason = self.ended_tracking_error() if self.lease == body.get('token') else None
                if reason:
                    raise ServoError(reason)
                raise ValueError('视觉控制会话已结束，请重新启用')
            if self.follow_state is not None:
                raise ValueError('请先停止飞机实时追踪')
            _, workspace = self.workspace_snapshot()
            if 'uvh_mm' in body:
                if body.get('workspace_key') != workspace.key:
                    raise ValueError('视觉切片已更新，请重新选择目标')
                target = workspace.arm_xyz(body['uvh_mm'])
            else:
                target = workspace.transform.arm_xyz(body.get('vision_xyz_mm'), body.get('frame_id'))
            applied = self.yaw.target(dict(body, xyz=target))
            return dict(applied, uvh_mm=workspace.project_arm(target))

    def stop(self, body):
        with self.lock, self.yaw.lock:
            if self.worker is not None:
                if body.get('session') != self.session:
                    raise ValueError('串口会话已失效')
                self.cancel.set()
            elif self.lease and self.lease == self.yaw.token:
                self.yaw.stop(body)
                self.lease = None
                self.follow_stop.set()
                if self.follow_worker is not None:
                    self.feedback_reader.wake_live()

    def close(self):
        with self.lock:
            self.cancel.set()
            self.follow_stop.set()
            worker, follow_worker = self.worker, self.follow_worker
            if follow_worker is not None:
                self.feedback_reader.wake_live()
        if worker:
            worker.join()
        if follow_worker:
            follow_worker.join()
        if isinstance(self.feedback_reader, TagStream):
            self.feedback_reader.close(permanent=True)
