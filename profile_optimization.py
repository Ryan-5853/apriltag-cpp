"""Compare full-frame and ROI using the same in-memory textured tag scenes."""
import argparse
import json
from pathlib import Path
import statistics
import time
import urllib.request

import cv2
import numpy as np

from vision import make_detector, process_frame


def get_frame(base):
    with urllib.request.urlopen(base + '/video_feed', timeout=15) as response:
        data = b''
        while b'\xff\xd9' not in data:
            data += response.read(4096)
            if len(data) > 12_000_000:
                raise RuntimeError('JPEG frame missing')
    data = data[data.index(b'\xff\xd8'):data.index(b'\xff\xd9')+2]
    frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        raise RuntimeError('JPEG decode failed')
    return frame


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--url', default='http://127.0.0.1:5000')
    parser.add_argument('--output')
    args = parser.parse_args()
    with urllib.request.urlopen(args.url+'/api/status', timeout=10) as r:
        cfg = json.load(r)['config']
    background = get_frame(args.url)
    h, w = background.shape[:2]
    size = max(40, int(min(w, h)*.18))
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    marker = cv2.cvtColor(cv2.aruco.generateImageMarker(dictionary, 7, size), cv2.COLOR_GRAY2BGR)
    frames = []
    for index in range(10):
        frame = background.copy()
        x, y = w//3 + index%5, h//3 + index%3
        frame[y-10:y+size+10, x-10:x+size+10] = 255
        frame[y:y+size, x:x+size] = marker
        frames.append(frame)
    result = {'resolution': [w,h], 'tag_size_px': size, 'config': cfg,
              'scene': 'camera JPEG background with synthetic tag 7; not a physical tag accuracy test'}
    poses = {}
    for enabled in (False, True):
        name = 'roi' if enabled else 'full'
        detector = make_detector({**cfg, 'roi_enabled': enabled, 'roi_full_scan_interval': 10})
        samples, detector_samples, areas, positions = [], [], [], []
        modes = {}
        for index in range(100):
            metrics = {}
            started = time.perf_counter()
            _, tags = process_frame(frames[index%len(frames)], detector, cfg, draw=False, timings=metrics)
            elapsed = (time.perf_counter()-started)*1000
            target = next((t for t in tags if t['id'] == 7), None)
            if target is None or target['pose'] is None:
                raise RuntimeError(f'{name}: tag 7 missed at frame {index}')
            if index >= 10:
                samples.append(elapsed)
                detector_samples.append(metrics['detector_ms'])
                areas.append(metrics['roi_area_ratio'])
                modes[metrics['scan_mode']] = modes.get(metrics['scan_mode'], 0)+1
                positions.append([target['pose'][k] for k in ('x','y','z')])
        poses[name] = np.array(positions)
        result[name] = dict(median_process_ms=round(statistics.median(samples),3),
                            p95_process_ms=round(float(np.percentile(samples,95)),3),
                            median_detector_ms=round(statistics.median(detector_samples),3),
                            mean_detector_ms=round(statistics.mean(detector_samples),3),
                            mean_area_ratio=round(statistics.mean(areas),3), scan_counts=modes,
                            detections=len(samples), total=len(samples))
    result['max_pose_difference_m'] = round(float(np.abs(poses['full']-poses['roi']).max()),6)
    result['detector_mean_speedup'] = round(result['full']['mean_detector_ms']/result['roi']['mean_detector_ms'],2)
    text = json.dumps(result, indent=2)
    print(text)
    if args.output:
        Path(args.output).write_text(text, 'utf-8')


if __name__ == '__main__':
    main()
