"""Paired old/new ROI test on identical in-memory camera-background scenes."""
import importlib.util
import json
from pathlib import Path

import cv2
import numpy as np

from performance import distribution
from profile_optimization import get_frame
import vision


def main():
    import urllib.request
    with urllib.request.urlopen('http://127.0.0.1:5000/api/status') as r:
        cfg = json.load(r)['config']
    spec = importlib.util.spec_from_file_location('old_vision', '/opt/apriltag-web/vision.py')
    old = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(old)
    background = get_frame('http://127.0.0.1:5000')
    h,w = background.shape[:2]
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    report = {'config':cfg, 'scene':'Same camera JPEG background with synthetic tag 7; accuracy is not ground-truth distance'}
    for size in (64, 200):
        frames = []
        for i in range(10):
            frame = background.copy()
            x,y = min(w-size-12,w//3+i%5), min(h-size-12,h//3+i%3)
            frame[y-10:y+size+10,x-10:x+size+10] = 255
            frame[y:y+size,x:x+size] = cv2.cvtColor(cv2.aruco.generateImageMarker(dictionary,7,size),cv2.COLOR_GRAY2BGR)
            frames.append(frame)
        item, positions = {}, {}
        for name,module in [('old_roi',old),('dynamic_roi',vision)]:
            detector = module.make_detector(cfg)
            samples, modes, xyz = [], {}, []
            for i in range(100):
                metrics = {}
                _,tags = module.process_frame(frames[i%10],detector,cfg,draw=False,timings=metrics)
                tag = next((t for t in tags if t['id']==7),None)
                assert tag is not None and tag['pose'] is not None,(name,size,i)
                if i>=10:
                    samples.append(metrics['detector_ms'])
                    modes[metrics['scan_mode']] = modes.get(metrics['scan_mode'],0)+1
                    xyz.append([tag['pose'][k] for k in ('x','y','z')])
            positions[name] = np.array(xyz)
            item[name] = {'detector_ms':distribution(samples), 'scan_counts':modes, 'detected':len(samples)}
        item['max_xyz_component_difference_m'] = float(np.abs(positions['old_roi']-positions['dynamic_roi']).max())
        report[f'{size}px'] = item
    text = json.dumps(report,indent=2)
    print(text)
    Path('/opt/apriltag-web/benchmark-dynamic-roi-comparison.json').write_text(text)


if __name__ == '__main__':
    main()
