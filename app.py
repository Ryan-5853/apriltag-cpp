import atexit
from collections import deque
import copy
import csv
import io
import json
import logging
import math
import os
from pathlib import Path
import threading
import time
import uuid

import cv2
from flask import Flask, Response, jsonify, render_template, request
from waitress import serve
from vision import make_detector, process_frame, draw_overlay
from performance import PerformanceTest
from coordinates import CoordinateBus
from capture_linux import LIBRARY, LinuxCapture, driver_age_ms, capture_clock_ns
from units import COORDINATE_UNIT, COORDINATE_SCHEMA_VERSION, pose_to_mm, tags_to_mm

ROOT = Path(__file__).resolve().parent
DEFAULT = dict(camera_index=0, width=1280, height=720, fps=30,
               tag_size_m=0.05, calibrated=False, fx=1280., fy=1280.,
               cx=640., cy=360., distortion=[0., 0., 0., 0., 0.],
               quad_decimate=2.0, detector_threads=4, jpeg_quality=80,
               capture_format="MJPG", roi_enabled=True, roi_full_scan_interval=10,
               preview_fps=15)

PERFORMANCE_KEYS = {"quad_decimate", "detector_threads", "jpeg_quality", "capture_format",
                    "roi_enabled", "roi_full_scan_interval", "preview_fps"}


def validate(data):
    # Accept existing saved configurations and API clients from before tuning.
    if isinstance(data, dict):
        data = {**{k: DEFAULT[k] for k in PERFORMANCE_KEYS}, **data}
    if not isinstance(data, dict) or set(data) != set(DEFAULT):
        raise ValueError("配置字段不完整或包含未知字段")
    cfg = copy.deepcopy(data)
    for name, low, high in [("camera_index", 0, 20), ("width", 160, 3840),
                            ("height", 120, 2160), ("fps", 1, 60),
                            ("detector_threads", 1, 8), ("jpeg_quality", 40, 95),
                            ("roi_full_scan_interval", 1, 30), ("preview_fps", 1, 30)]:
        if type(cfg[name]) is not int or not low <= cfg[name] <= high:
            raise ValueError(f"{name} 必须是 {low}～{high} 的整数")
    for name in ["tag_size_m", "fx", "fy", "cx", "cy", "quad_decimate"]:
        if isinstance(cfg[name], bool):
            raise ValueError(f"{name} 数值无效")
        cfg[name] = float(cfg[name])
        if not math.isfinite(cfg[name]):
            raise ValueError(f"{name} 必须是有限数值")
    if not 0.001 <= cfg["tag_size_m"] <= 10 or min(cfg["fx"], cfg["fy"]) <= 0:
        raise ValueError("Tag 边长须为 0.001～10 米，焦距必须大于零")
    if cfg["quad_decimate"] not in (1., 1.5, 2., 3.):
        raise ValueError("检测降采样须为 1、1.5、2 或 3")
    if cfg["capture_format"] not in ("MJPG", "YUY2"):
        raise ValueError("摄像头采集格式须为 MJPG 或 YUY2")
    if type(cfg["calibrated"]) is not bool:
        raise ValueError("calibrated 必须为布尔值")
    if type(cfg["roi_enabled"]) is not bool:
        raise ValueError("roi_enabled 必须为布尔值")
    if not isinstance(cfg["distortion"], list) or len(cfg["distortion"]) != 5:
        raise ValueError("畸变系数须为 [k1,k2,p1,p2,k3]")
    cfg["distortion"] = [float(v) for v in cfg["distortion"]]
    if not all(math.isfinite(v) for v in cfg["distortion"]):
        raise ValueError("畸变系数必须是有限数值")
    return cfg


def configure_capture(cap, cfg):
    """Negotiate size and rate first, then codec; verify the driver's response."""
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["width"])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["height"])
    cap.set(cv2.CAP_PROP_FPS, cfg["fps"])
    requested = cfg["capture_format"]
    driver_codec = "YUYV" if os.name != "nt" and requested == "YUY2" else requested
    accepted = cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*driver_codec))
    actual = int(cap.get(cv2.CAP_PROP_FOURCC))
    actual = "".join(chr((actual >> (8 * i)) & 255) for i in range(4))
    if not accepted or actual not in ({"YUY2", "YUYV"} if requested == "YUY2" else {requested}):
        raise RuntimeError(f"摄像头未启用 {requested}，驱动返回 {actual!r}。请调整分辨率、帧率或采集格式后重试。")
    return dict(capture_format=actual, capture_fps=cap.get(cv2.CAP_PROP_FPS),
                capture_backend=cap.getBackendName())


class LatestFrame:
    """A single-slot mailbox: never queue stale frames behind the detector."""
    def __init__(self, record_capture=None):
        self.ready = threading.Condition()
        self.sequence = 0
        self.frame = None
        self.error = None
        self.capture_ms = 0
        self.timestamp = 0
        self.record_capture = record_capture
        self.metadata = {}

    def read_camera(self, cap, stop):
        try:
            while not stop.is_set():
                started = time.perf_counter()
                read_started_ns = capture_clock_ns()
                ok, frame = cap.read()
                elapsed = (time.perf_counter() - started) * 1000
                read_ready_ns = capture_clock_ns()
                wall_ready = time.time()
                if not ok:
                    raise RuntimeError("摄像头读取失败，请检查连接后重新启动")
                metadata = dict(getattr(cap, 'last_metadata', {}))
                metadata.setdefault('decoded_monotonic_ns', read_ready_ns)
                metadata.setdefault('read_started_monotonic_ns', read_started_ns)
                metadata.setdefault('driver_timestamp_clock', 'unavailable')
                metadata.setdefault('driver_timestamp_source', 'unavailable')
                if self.record_capture is not None:
                    self.record_capture('capture', {'capture_ms': elapsed, **metadata}, started)
                with self.ready:
                    self.frame = frame
                    self.sequence += 1
                    self.capture_ms = elapsed
                    self.timestamp = wall_ready
                    self.metadata = metadata
                    self.ready.notify()
        except Exception as exc:
            with self.ready:
                self.error = exc
                self.ready.notify()
        finally:
            cap.release()

    def take(self, last, stop, with_metadata=False):
        with self.ready:
            self.ready.wait_for(lambda: self.sequence != last or self.error or stop.is_set(), timeout=.5)
            if self.error:
                raise self.error
            if stop.is_set() or self.sequence == last:
                return None
            result = self.frame, self.sequence, self.capture_ms, self.timestamp
            return (*result, self.metadata) if with_metadata else result


class PreviewWorker:
    """An independent, rate-limited, single-slot renderer. Jobs are immutable."""
    def __init__(self, cfg, stop, publish, record=None):
        self.cfg, self.stop, self.publish = cfg, stop, publish
        self.ready = threading.Condition()
        self.job = None
        self.record = record

    def submit(self, frame, tags, captured_at):
        with self.ready:
            self.job = frame, tags, captured_at
            self.ready.notify()

    def run(self):
        next_at = 0
        completed = deque(maxlen=30)
        while not self.stop.is_set():
            with self.ready:
                self.ready.wait_for(lambda: self.job is not None or self.stop.is_set(), timeout=.5)
                if self.stop.is_set():
                    break
                if self.job is None:
                    continue
            if self.stop.wait(max(0, next_at-time.perf_counter())):
                break
            with self.ready:
                frame, tags, captured_at = self.job
                self.job = None
            started = time.perf_counter()
            next_at = started + 1 / self.cfg["preview_fps"]
            try:
                frame = draw_overlay(frame.copy(), tags, self.cfg)
                drawn = time.perf_counter()
                ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.cfg["jpeg_quality"]])
                now = time.perf_counter()
                if ok:
                    completed.append(now)
                    fps = (len(completed)-1) / max(completed[-1]-completed[0], 1e-6)
                    metrics = dict(
                        draw_ms=(drawn-started)*1000, encode_ms=(now-drawn)*1000,
                        preview_fps=round(fps, 1), preview_timestamp=captured_at,
                        preview_frame_age_ms=(time.time()-captured_at)*1000)
                    if self.record:
                        self.record('preview', metrics, started)
                    self.publish(encoded.tobytes(), metrics)
            except Exception:
                logging.exception("Preview rendering failed")


class CameraService:
    def __init__(self):
        self.performance = PerformanceTest()
        self.coordinates = CoordinateBus()
        self.config = copy.deepcopy(DEFAULT)
        if (ROOT / "settings.json").exists():
            self.config = validate(json.loads((ROOT / "settings.json").read_text("utf-8")))
        self.lock = threading.Lock()
        self.frame_ready = threading.Condition(self.lock)
        self.control = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.jpeg = None
        self.sequence = 0
        self.viewers = 0
        self.stream_id = None
        self.state = dict(running=False, message="摄像头尚未启动", tags=[], fps=0,
                          resolution=None, timestamp=None, capture_ms=0, detect_ms=0,
                          encode_ms=0, processing_ms=0, frame_age_ms=0)
        self.state.update(capture_format=None, capture_fps=None, capture_backend=None)
        self.state.update(gray_ms=0, detector_ms=0, pose_ms=0, draw_ms=0,
                          scan_mode="full", roi_area_ratio=1., preview_fps=0,
                          preview_timestamp=None, preview_frame_age_ms=0)

    def snapshot(self):
        with self.lock:
            state = copy.deepcopy(self.state)
            state['tags'] = tags_to_mm(state['tags'])
            return {**state, "config": copy.deepcopy(self.config), "family": "tag36h11",
                    "coordinate_unit": COORDINATE_UNIT, "coordinate_schema_version": COORDINATE_SCHEMA_VERSION}

    def stop(self):
        self.performance.finish('camera_stopped')
        self.stop_event.set()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=8)
            if self.thread.is_alive():
                raise RuntimeError("摄像头驱动尚未释放，请稍后重试")
        with self.frame_ready:
            self.state.update(running=False, tags=[], fps=0, message="摄像头已停止")
            self.state.update(preview_fps=0, preview_timestamp=None, preview_frame_age_ms=0,
                              draw_ms=0, encode_ms=0)
            self.jpeg = None
            self.frame_ready.notify_all()
        self.coordinates.publish(dict(running=False, stream_id=self.stream_id, tags=[], message='摄像头已停止'))

    def start(self):
        if self.thread and self.thread.is_alive():
            return
        self.stop_event.clear()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        cap = None
        reader = None
        preview_thread = None
        try:
            cfg = copy.deepcopy(self.config)
            self.stream_id = uuid.uuid4().hex
            detector = make_detector(cfg)
            with self.lock:
                self.state.update(message="正在连接 USB 摄像头…", tags=[], running=False,
                                  capture_format=None, capture_fps=None, capture_backend=None)
                self.state.update(preview_fps=0, preview_timestamp=None, preview_frame_age_ms=0,
                                  draw_ms=0, encode_ms=0)
            if os.name != 'nt' and LIBRARY.exists() and os.environ.get('APRTAG_CAPTURE', 'native') != 'opencv':
                cap = LinuxCapture(cfg)
                negotiated = cap.negotiated
            else:
                backends = [cv2.CAP_DSHOW, cv2.CAP_MSMF] if os.name == "nt" else [cv2.CAP_V4L2]
                for backend in backends:
                    cap = cv2.VideoCapture(cfg["camera_index"], backend)
                    if cap.isOpened():
                        break
                    cap.release()
                if cap and cap.isOpened():
                    negotiated = configure_capture(cap, cfg)
            if not cap or not cap.isOpened():
                raise RuntimeError("无法打开摄像头。请检查 USB 连接、摄像头编号、设备访问权限及其他程序占用。")
            preview = PreviewWorker(cfg, self.stop_event, self.publish_preview, self.performance.record)
            preview_thread = threading.Thread(target=preview.run, daemon=True)
            preview_thread.start()
            mailbox = LatestFrame(self.performance.record)
            reader = threading.Thread(target=mailbox.read_camera, args=(cap, self.stop_event), daemon=True)
            reader.start()
            last = 0
            completed = deque(maxlen=30)
            while not self.stop_event.is_set():
                started = time.perf_counter()
                item = mailbox.take(last, self.stop_event, with_metadata=True)
                if item is None:
                    continue
                frame, last, capture_ms, captured_at, metadata = item
                detect_started = time.perf_counter()
                timings = {}
                frame, tags = process_frame(frame, detector, cfg, draw=False, timings=timings)
                detect_ms = (time.perf_counter() - detect_started) * 1000
                now = time.perf_counter()
                result_mono_ns = capture_clock_ns()
                frame_age_ms = (result_mono_ns-metadata['decoded_monotonic_ns'])/1e6
                driver_latency_ms = driver_age_ms(metadata, result_mono_ns)
                frame_id = metadata.get('camera_frame_id', last)
                result = dict(running=True, message='摄像头在线', stream_id=self.stream_id,
                    coordinate_unit=COORDINATE_UNIT, coordinate_schema_version=COORDINATE_SCHEMA_VERSION,
                    frame_id=frame_id, timestamp=captured_at, published_at=time.time(),
                    published_monotonic_ns=result_mono_ns, capture=metadata,
                    frame_age_ms=frame_age_ms, driver_to_coordinates_ms=driver_latency_ms,
                    scan_mode=timings.get('scan_mode'), roi_skip_reason=timings.get('roi_skip_reason'),
                    tags=[{**{k: t[k] for k in ('id','hamming','decision_margin')},
                           'pose': pose_to_mm({k:t['pose'][k] for k in ('x','y','z','distance_m','reprojection_error_px','approximate')})
                           if t['pose'] else None} for t in tags])
                push_started = time.perf_counter()
                self.coordinates.publish(result)
                output_ms = (time.perf_counter()-push_started)*1000
                self.performance.record('detection', {
                    **timings, 'detect_ms': detect_ms, 'wait_ms': (detect_started-started)*1000,
                    'frame_age_ms': frame_age_ms, 'tag_count': len(tags), 'output_ms': output_ms,
                    'driver_to_coordinates_ms': driver_latency_ms,
                    'camera_frame_id': frame_id}, started)
                completed.append(now)
                fps = (len(completed) - 1) / max(completed[-1] - completed[0], 1e-6)
                with self.frame_ready:
                    self.state.update(running=True, message="摄像头在线", tags=tags,
                                      fps=round(fps, 1), resolution=[frame.shape[1], frame.shape[0]],
                                      timestamp=captured_at, capture_ms=round(capture_ms, 2),
                                      detect_ms=round(detect_ms, 2),
                                      processing_ms=round(detect_ms, 2),
                                      frame_age_ms=round(frame_age_ms, 2))
                    self.state.update(frame_id=frame_id, stream_id=self.stream_id,
                        capture_timing=metadata, driver_to_coordinates_ms=driver_latency_ms,
                        output_ms=round(output_ms, 3))
                    self.state.update({k: round(v, 3) if isinstance(v, float) else v
                                       for k, v in timings.items() if k != "draw_ms"})
                    self.state.update(negotiated)
                    if self.viewers:
                        preview.submit(frame, tags, captured_at)
                # Process the newest image immediately; no software FPS sleep.
        except Exception as exc:
            self.performance.finish('camera_error')
            logging.exception("Camera worker failed")
            self.coordinates.publish(dict(running=False, stream_id=self.stream_id, tags=[], message=str(exc)))
            with self.frame_ready:
                self.state.update(running=False, message=str(exc), tags=[], fps=0)
                self.jpeg = None
                self.frame_ready.notify_all()
        finally:
            self.stop_event.set()
            if reader is not None:
                reader.join()  # Reader owns cap; do not release during cap.read().
            elif cap is not None:
                cap.release()
            if preview_thread is not None:
                preview_thread.join()

    def publish_preview(self, jpeg, metrics):
        with self.frame_ready:
            if self.viewers and not self.stop_event.is_set():
                self.jpeg = jpeg
                self.sequence += 1
                self.state.update({k: round(v, 2) if isinstance(v, float) and k != 'preview_timestamp' else v
                                   for k, v in metrics.items()})
                self.frame_ready.notify_all()

    def frames(self):
        with self.frame_ready:
            self.viewers += 1
        try:
            last = -1
            while True:
                with self.frame_ready:
                    self.frame_ready.wait_for(lambda: self.jpeg is not None and self.sequence != last, timeout=1)
                    jpeg, seq = self.jpeg, self.sequence
                if jpeg and seq != last:
                    last = seq
                    yield b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n"
        finally:
            with self.frame_ready:
                self.viewers -= 1
                if not self.viewers:
                    self.jpeg = None
                    self.state.update(preview_fps=0, draw_ms=0, encode_ms=0,
                                      preview_timestamp=None, preview_frame_age_ms=0)


app = Flask(__name__)
app.config["MAX_CONTENT_LENGTH"] = 64 * 1024
camera = CameraService()
atexit.register(camera.stop)


@app.before_request
def local_requests_only():
    # Reject cross-origin browser writes to this local hardware controller.
    if request.method == "POST":
        origin = request.headers.get("Origin")
        if origin and origin != request.host_url.rstrip("/"):
            return jsonify(error="不允许跨站控制摄像头"), 403


@app.get("/")
def index():
    return render_template("index.html")


@app.get("/api/status")
def status():
    return jsonify(camera.snapshot())


@app.get('/api/coordinates')
def coordinates_latest():
    return jsonify(camera.coordinates.snapshot()), 200, {'Cache-Control':'no-store'}


@app.get('/api/coordinates/stream')
def coordinates_stream():
    return Response(camera.coordinates.events(), mimetype='text/event-stream', headers={
        'Cache-Control':'no-cache, no-transform', 'X-Accel-Buffering':'no'})


@app.post("/api/config")
def config():
    try:
        cfg = validate(request.get_json())
        with camera.control:
            if camera.performance.is_running():
                return jsonify(error='性能测试期间请先结束测试，再修改采集配置'), 409
            camera.stop()
            # Atomic save so a partial write cannot corrupt the next startup.
            temp = ROOT / "settings.json.tmp"
            temp.write_text(json.dumps(cfg, indent=2), "utf-8")
            temp.replace(ROOT / "settings.json")
            with camera.lock:
                camera.config = cfg
            camera.start()
        return jsonify(ok=True)
    except (ValueError, TypeError, RuntimeError, OSError) as exc:
        return jsonify(error=str(exc)), 400


@app.post("/api/camera/<action>")
def control(action):
    if action not in ("start", "stop"):
        return jsonify(error="未知操作"), 404
    try:
        with camera.control:
            getattr(camera, action)()
        return jsonify(ok=True)
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@app.get("/video_feed")
def video():
    return Response(camera.frames(), mimetype="multipart/x-mixed-replace; boundary=frame",
                    headers={"Cache-Control": "no-store"})


@app.post('/api/performance/start')
def performance_start():
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or set(data) != {'duration_s'}:
        return jsonify(error='请提供测试时长 duration_s'), 400
    try:
        with camera.control:
            with camera.lock:
                if not camera.state['running']:
                    return jsonify(error='请先启动摄像头并等待画面正常'), 409
                cfg = copy.deepcopy(camera.config)
            camera.performance.start(data['duration_s'], cfg)
        return jsonify(camera.performance.snapshot())
    except ValueError as exc:
        return jsonify(error=str(exc)), 400
    except RuntimeError as exc:
        return jsonify(error=str(exc)), 409


@app.post('/api/performance/stop')
def performance_stop():
    camera.performance.finish()
    return jsonify(camera.performance.snapshot())


@app.get('/api/performance')
def performance_status():
    return jsonify(camera.performance.snapshot()), 200, {'Cache-Control': 'no-store'}


@app.get('/api/performance/report.<kind>')
def performance_report(kind):
    if kind not in ('json', 'csv'):
        return jsonify(error='报告格式须为 JSON 或 CSV'), 404
    report = camera.performance.snapshot(include_samples=kind == 'json')
    if report['state'] == 'idle':
        return jsonify(error='尚无测试报告'), 404
    if kind == 'json':
        content = json.dumps(report, ensure_ascii=False, indent=2)
        mimetype = 'application/json'
    else:
        output = io.StringIO()
        writer = csv.writer(output)
        writer.writerow(['test_id', 'state', 'reason', 'duration_s', 'elapsed_s'])
        writer.writerow([report['id'], report['state'], report['reason'], report['duration_s'], report['elapsed_s']])
        writer.writerow(['metric', 'label', 'stream', 'unit', 'count', 'min', 'max', 'mean', 'stddev', 'p50', 'p90', 'p95', 'p99'])
        for key, value in report['metrics'].items():
            stats = value['statistics'] or {}
            writer.writerow([key, value['label'], value['stream'], value['unit']] +
                            [stats.get(k, '') for k in ('count', 'min', 'max', 'mean', 'stddev', 'p50', 'p90', 'p95', 'p99')])
        content, mimetype = '\ufeff' + output.getvalue(), 'text/csv'
    return Response(content, mimetype=mimetype, headers={
        'Content-Disposition': f'attachment; filename="performance-{report["id"]}.{kind}"',
        'Cache-Control': 'no-store'})


if __name__ == "__main__":
    host = os.environ.get("APRTAG_HOST", "127.0.0.1")
    port = int(os.environ.get("APRTAG_PORT", "5000"))
    camera.start()
    print(f"AprilTag Web UI: http://{host}:{port}", flush=True)
    serve(app, host=host, port=port, threads=12)
