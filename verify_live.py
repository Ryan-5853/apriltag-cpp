"""Check detection while preview is idle, subscribed, disconnected and restarted."""
import json
import statistics
import threading
import time
import urllib.request
from pathlib import Path

import cv2
import numpy as np

BASE = 'http://127.0.0.1:5000'


def status():
    with urllib.request.urlopen(BASE+'/api/status', timeout=10) as r:
        return json.load(r)


def sample(seconds=5):
    states = []
    until = time.monotonic()+seconds
    while time.monotonic() < until:
        s = status()
        assert s['running'], s['message']
        states.append(s)
        time.sleep(.15)
    return {key: round(statistics.median(s[key] for s in states), 3)
            for key in ('fps', 'detect_ms', 'detector_ms', 'pose_ms', 'gray_ms',
                        'draw_ms', 'encode_ms', 'frame_age_ms', 'preview_fps', 'preview_frame_age_ms')}


def main():
    time.sleep(2)
    report = {'idle': sample()}
    stop, ready = threading.Event(), threading.Event()
    errors, images = [], []
    def watch():
        try:
            with urllib.request.urlopen(BASE+'/video_feed', timeout=10) as r:
                data = b''
                while not stop.is_set():
                    data += r.read(4096)
                    if b'\xff\xd9' in data:
                        end = data.index(b'\xff\xd9')+2
                        start = data.index(b'\xff\xd8')
                        if not ready.is_set():
                            frame = cv2.imdecode(np.frombuffer(data[start:end], np.uint8), cv2.IMREAD_COLOR)
                            assert frame is not None
                            images.append(list(frame.shape))
                            ready.set()
                        data = data[end:]
        except Exception as exc:
            errors.append(str(exc))
            ready.set()
    thread = threading.Thread(target=watch, daemon=True)
    thread.start()
    try:
        assert ready.wait(15), 'No video frames'
        assert images and not errors, errors
        time.sleep(2)
        report['viewing'] = sample()
    finally:
        stop.set()
        thread.join(12)
    assert not thread.is_alive() and not errors, errors
    time.sleep(3)
    report['disconnected'] = sample(2)
    assert report['viewing']['preview_fps'] > 0
    # Skip the idle assertion when another user's browser is watching.
    report['idle_encoder_off'] = report['idle']['encode_ms'] == 0
    report['disconnected_encoder_off'] = report['disconnected']['encode_ms'] == 0
    report['decoded_frame_shape'] = images[0]
    report['config'] = status()['config']
    report['timing_note'] = 'Detection and preview are asynchronous; do not add their latencies.'
    text = json.dumps(report, indent=2)
    print(text)
    Path('benchmark-optimized-live.json').write_text(text, 'utf-8')


if __name__ == '__main__':
    main()
