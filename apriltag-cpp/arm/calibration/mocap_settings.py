"""Persistent SSE settings and the live arm pose shared by calibration routines."""

import json
import threading
import time
from functools import partial
from urllib.parse import urlsplit

from arm import atomic_json
from mocap_follow import MocapStream, STALE_SECONDS, full_tracker_pose
from spatial import TrackingUnavailable


class MocapSettings:
    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()
        self.stream = None
        self.settings = dict(url='', arm='', target='')
        if path.exists():
            self.settings = self.validate(json.loads(path.read_text(encoding='utf-8')))

    @staticmethod
    def validate(body):
        url, arm, target = (body.get(key) for key in ('url', 'arm', 'target'))
        if not all(isinstance(value, str) for value in (url, arm, target)):
            raise ValueError('请输入动捕 SSE 地址及刚体名称')
        url, arm, target = url.strip(), arm.strip(), target.strip()
        if any(len(name) > 128 or (name and not name.isprintable()) for name in (arm, target)):
            raise ValueError('刚体名称最多为 128 个可显示字符')
        if url:
            parsed = urlsplit(url)
            if (len(url) > 2048 or any(c.isspace() or not c.isprintable() for c in url)
                    or parsed.scheme not in ('http', 'https') or not parsed.hostname
                    or not parsed.path.startswith('/') or parsed.path == '/'
                    or parsed.username is not None or parsed.fragment or parsed.port == 0):
                raise ValueError('请输入完整 HTTP(S) SSE 地址，例如 http://主机:8080/api/v1/stream')
        return dict(url=url, arm=arm, target=target)

    @property
    def arm_name(self):
        return self.settings['arm'] or '机械臂刚体'

    def save(self, body):
        settings = self.validate(body)
        with self.lock:
            if settings != self.settings:
                atomic_json(self.path, settings)
                self.close_stream()
                self.settings = settings
            return self.settings

    def frame(self):
        with self.lock:
            if not self.settings['url'] or not self.settings['arm']:
                raise TrackingUnavailable('请先填写动捕 SSE 地址和机械臂刚体名称')
            if self.stream is None:
                stream = MocapStream(stream_url=self.settings['url'], tracker=self.arm_name,
                                     timeout=3., guard_delay=True,
                                     decode=partial(full_tracker_pose, name=self.arm_name))
                self.stream = stream
                stream.reader.start()
            received, frame, state = self.stream.snapshot()
        if frame is None:
            raise TrackingUnavailable(state or '动捕 SSE 暂时没有新帧')
        age = time.monotonic() - received
        if age > STALE_SECONDS:
            raise TrackingUnavailable(f'动捕 SSE 已 {age:.2f} 秒无新帧，等待恢复')
        return frame

    def follow_stream(self):
        with self.lock:
            if not self.settings['url'] or not self.settings['target']:
                raise ValueError('请先填写动捕 SSE 地址和追踪目标刚体名称')
            return MocapStream(stream_url=self.settings['url'], tracker=self.settings['target'])

    def close_stream(self):
        if self.stream is not None:
            self.stream.close()
            self.stream = None
