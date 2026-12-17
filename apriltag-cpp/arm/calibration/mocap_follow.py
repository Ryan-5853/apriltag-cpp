"""Subscribe to motion-capture SSE and retain only the newest tracker update."""

import json
import math
import threading
import time
from http.client import HTTPException
from urllib.request import Request, urlopen

from spatial import MOCAP_URL, tracked_frame

TRACKER = 'transflight1'
Y_OFFSET_MM = 200.
STREAM_URL = MOCAP_URL.rsplit('/', 1)[0] + '/stream'
STALE_SECONDS = .3


def sse_events(response):
    lines = []
    size = 0
    for line in response:
        size += len(line)
        if size > 1024 * 1024:
            raise ValueError('动捕 SSE 事件过大')
        line = line.rstrip(b'\r\n')
        if not line:
            if lines:
                yield b'\n'.join(lines)
                lines.clear()
            size = 0
        elif line.startswith(b'data:'):
            lines.append(line[5:].removeprefix(b' '))


def tracker_pose(payload, name=TRACKER):
    try:
        tracker = json.loads(payload)['poses'][name]
        pose = tracker['pose']
        if tracker['status'] != 'live' or pose is None:
            return None
        position, timestamp = pose['position'], pose['timestamp_us']
        if len(position) == 3 and type(timestamp) is int and all(
                type(q) in (float, int) and -math.inf < q < math.inf for q in position):
            return position, timestamp
    except (ValueError, KeyError, TypeError):
        pass
    return None


def full_tracker_pose(payload, name=None):
    try:
        packet = json.loads(payload)
        frame = tracked_frame(packet) if name is None else tracked_frame(packet, name)
        return frame, frame['timestamp_us']
    except (ValueError, KeyError, TypeError):
        return None


class FrameDelay:
    """Estimate excess transit time without assuming synchronized clocks."""
    def __init__(self):
        self.floor = self.previous = None

    def sample(self, timestamp, now):
        offset = now - timestamp / 1e6
        if self.previous is None or timestamp < self.previous:
            self.floor = offset
        self.previous = timestamp
        self.floor = min(self.floor, offset)
        return offset - self.floor


class MocapStream:
    def __init__(self, mocap_url=None, *, decode=None, timeout=1., tracker=TRACKER, stream_url=None, guard_delay=False):
        self.url = stream_url or (mocap_url.rsplit('/', 1)[0] + '/stream' if mocap_url else STREAM_URL)
        if decode is None:
            decode = lambda payload: tracker_pose(payload, tracker)
        self.decode, self.timeout, self.tracker = decode, timeout, tracker
        self.guard_delay = guard_delay
        self.condition = threading.Condition()
        self.closed = threading.Event()
        self.revision = 0
        self.update = (0., None, '正在连接动捕 SSE')
        self.reader = threading.Thread(target=self.read, daemon=True)

    def publish(self, position, state):
        with self.condition:
            if position is None and self.update[1] is None and self.update[2] == state:
                return
            self.update = time.monotonic(), position, state
            self.revision += 1
            self.condition.notify()

    def latest(self, after, not_before=0.):
        with self.condition:
            self.condition.wait_for(lambda: self.closed.is_set() or self.revision != after, STALE_SECONDS)
            # Incoming SSE frames wake this wait, even if the OS timer is coarser than the send interval.
            while not self.closed.is_set():
                remaining = not_before - time.monotonic()
                if remaining <= 0:
                    break
                self.condition.wait(remaining)
            return self.revision, self.update

    def close(self):
        with self.condition:
            self.closed.set()
            self.condition.notify_all()

    def snapshot(self):
        with self.condition:
            return self.update

    def read(self):
        request = Request(self.url, headers={'Accept': 'text/event-stream', 'Cache-Control': 'no-cache'})
        while not self.closed.is_set():
            previous = None
            delay = FrameDelay()
            try:
                with urlopen(request, timeout=self.timeout) as response:
                    if response.headers.get_content_type() != 'text/event-stream':
                        raise ValueError('响应不是 SSE')
                    lines = iter(lambda: response.readline(1024 * 1024 + 1), b'')
                    for event in sse_events(lines):
                        if self.closed.is_set():
                            return
                        sample = self.decode(event)
                        if sample is None:
                            self.publish(None, f'等待 {self.tracker} 有效动捕')
                        else:
                            position, timestamp = sample
                            if timestamp != previous:
                                if self.guard_delay:
                                    age = delay.sample(timestamp, time.monotonic())
                                    if age > STALE_SECONDS:
                                        self.publish(None, '正在丢弃动捕积压帧')
                                        previous = timestamp
                                        continue
                                self.publish(position, '')
                                previous = timestamp
                    self.publish(None, '动捕 SSE 已断开，正在重连')
            except (OSError, ValueError, HTTPException):
                self.publish(None, '动捕 SSE 暂不可用，正在重连')
            self.closed.wait(.2)
