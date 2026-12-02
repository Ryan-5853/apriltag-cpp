"""Bounded per-frame measurements, independent of browser polling frequency."""
from collections import Counter
import copy
from datetime import datetime, timezone
import math
import statistics
import threading
import time
import uuid


METRICS = {
    'capture_ms': ('采集读取（含等待）', 'capture'),
    'capture_wait_ms': ('等待驱动与出队', 'capture'),
    'decode_ms': ('摄像头图像灰度解码', 'capture'),
    'driver_to_decode_ms': ('驱动时间戳到解码完成', 'capture'),
    'wait_ms': ('检测线程等待新帧', 'detection'),
    'gray_ms': ('灰度与模型准备', 'detection'),
    'detector_ms': ('AprilTag 检测', 'detection'),
    'pose_ms': ('位姿与结果整理', 'detection'),
    'detect_ms': ('检测处理总耗时', 'detection'),
    'frame_age_ms': ('检测结果帧龄', 'detection'),
    'driver_to_coordinates_ms': ('驱动时间戳到坐标就绪', 'detection'),
    'output_ms': ('坐标序列化与通知', 'detection'),
    'draw_ms': ('画面复制与叠加', 'preview'),
    'encode_ms': ('JPEG 编码', 'preview'),
    'preview_frame_age_ms': ('预览发布帧龄', 'preview'),
}


def distribution(values):
    if not values:
        return None
    ordered = sorted(values)
    def percentile(p):
        index = (len(ordered)-1)*p
        lo = int(index)
        return ordered[lo] + (ordered[min(lo+1, len(ordered)-1)]-ordered[lo])*(index-lo)
    mean = statistics.fmean(values)
    return dict(count=len(values), min=ordered[0], max=ordered[-1],
                mean=mean, stddev=math.sqrt(math.fsum((v-mean)**2 for v in values)/len(values)),
                p50=percentile(.5), p90=percentile(.9), p95=percentile(.95), p99=percentile(.99))


class PerformanceTest:
    def __init__(self):
        self.lock = threading.Lock()
        self.session = None
        self.timer = None

    def start(self, duration, config):
        if isinstance(duration, bool) or not isinstance(duration, (int, float)) or not math.isfinite(duration) or not 1 <= duration <= 120:
            raise ValueError('测试时长必须为 1～120 秒')
        with self.lock:
            if self.session and self.session['state'] == 'running':
                raise RuntimeError('已有性能测试正在进行')
            if self.timer:
                self.timer.cancel()
            now = time.perf_counter()
            self.session = dict(id=uuid.uuid4().hex, state='running', reason=None,
                                started_at=datetime.now(timezone.utc).isoformat(),
                                duration_s=float(duration), config=copy.deepcopy(config),
                                start_mono=now, end_mono=now+duration, finished_mono=None,
                                samples={'capture': [], 'detection': [], 'preview': []})
            self.timer = threading.Timer(duration, self.finish, args=('completed', self.session['id']))
            self.timer.daemon = True
            self.timer.start()

    def _finish(self, reason, now):
        s = self.session
        s['state'] = 'completed' if reason == 'completed' else 'stopped'
        s['reason'] = reason
        s['finished_mono'] = min(now, s['end_mono'])
        if self.timer:
            self.timer.cancel()

    def finish(self, reason='manual', session_id=None):
        with self.lock:
            if self.session and self.session['state'] == 'running' and (session_id is None or session_id == self.session['id']):
                now = time.perf_counter()
                self._finish('completed' if now >= self.session['end_mono'] else reason, now)

    def is_running(self):
        with self.lock:
            if self.session and self.session['state'] == 'running' and time.perf_counter() >= self.session['end_mono']:
                self._finish('completed', time.perf_counter())
            return bool(self.session and self.session['state'] == 'running')

    def record(self, stream, values, started=None):
        now = time.perf_counter()
        with self.lock:
            s = self.session
            if not s or s['state'] != 'running':
                return
            if now >= s['end_mono']:
                self._finish('completed', now)
                return
            # Ignore a stage already in flight when the user clicked Start.
            if started is not None and started < s['start_mono']:
                return
            if len(s['samples'][stream]) >= 20000:
                self._finish('sample_limit', now)
                return
            allowed = {k for k, (_, source) in METRICS.items() if source == stream}
            sample = {k: float(v) for k, v in values.items() if k in allowed and
                      isinstance(v, (int, float)) and math.isfinite(v) and v >= 0}
            if stream == 'detection':
                sample.update(scan_mode=values.get('scan_mode', 'full'),
                              tag_count=values.get('tag_count', 0))
                for key in ('roi_skip_reason', 'roi_area_ratio', 'roi_candidate_area_ratio', 'camera_frame_id'):
                    if key in values:
                        sample[key] = values[key]
            if stream == 'capture':
                for key in ('camera_frame_id', 'driver_timestamp_ns', 'driver_timestamp_clock',
                            'driver_timestamp_source', 'driver_timestamp_flags', 'dequeued_monotonic_ns',
                            'decoded_monotonic_ns', 'capture_skipped'):
                    if key in values:
                        sample[key] = values[key]
            sample['elapsed_s'] = now-s['start_mono']
            s['samples'][stream].append(sample)

    def snapshot(self, include_samples=False):
        with self.lock:
            s = self.session
            if s is None:
                return {'state': 'idle'}
            now = time.perf_counter()
            if s['state'] == 'running' and now >= s['end_mono']:
                self._finish('completed', now)
            # Copy under lock; percentile calculation never blocks frame recording.
            metadata = {k: copy.deepcopy(v) for k, v in s.items() if k not in ('samples', 'start_mono', 'end_mono', 'finished_mono')}
            samples = {k: list(v) for k, v in s['samples'].items()}
            elapsed = max(0, min(s['finished_mono'] or now, s['end_mono'])-s['start_mono'])
        metrics = {}
        for key, (label, stream) in METRICS.items():
            stats = distribution([sample[key] for sample in samples[stream] if key in sample])
            metrics[key] = dict(label=label, stream=stream, unit='ms', statistics=stats)
        detection = samples['detection']
        metadata.update(elapsed_s=elapsed, metrics=metrics,
                        sample_counts={k: len(v) for k, v in samples.items()},
                        observed_fps={k: len(v)/elapsed if elapsed else 0 for k, v in samples.items()},
                        scan_counts=dict(Counter(v['scan_mode'] for v in detection)),
                        roi_reason_counts=dict(Counter(v.get('roi_skip_reason', 'unavailable') for v in detection)),
                        timestamp_sources=dict(Counter(v.get('driver_timestamp_source', 'unavailable') for v in samples['capture'])),
                        tagged_frames=sum(v['tag_count'] > 0 for v in detection),
                        percentile_method='linear interpolation at (N-1)*p; p99 is an estimate, especially for small N',
                        notes=['采集、检测和预览按各自实际帧记录，样本数不同；浏览器轮询不参与采样。',
                               '采集读取包含等待下一帧；检测等待与采集读取可能重叠。各异步阶段不能直接相加。',
                               '检测帧龄从解码完成起算；驱动到坐标就绪按驱动单调时钟时间戳计算，不包含网络与客户端处理。',
                               '驱动时间戳来源可能为帧结束或曝光开始，取决于驱动标志；不能一律解释为物理场景变化到坐标的延迟。',
                               '无人观看时没有预览样本，统计显示为空；只保留最近一次测试，服务重启后清除。'])
        if include_samples:
            metadata['samples'] = samples
        return metadata
