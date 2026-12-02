"""Profile the running camera stream without saving camera images."""
import argparse
import json
import statistics
import time
import urllib.request
import cv2
import numpy as np
from vision import ManagedDetector as Detector


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=5)
    parser.add_argument("--output")
    args = parser.parse_args()
    base = "http://127.0.0.1:5000"
    # Ignore device startup and the first frame (which has no FPS interval).
    deadline = time.monotonic() + 20
    while True:
        with urllib.request.urlopen(base + "/api/status", timeout=10) as response:
            state = json.load(response)
        if state["running"] and state["fps"] > 0:
            break
        if time.monotonic() >= deadline:
            raise RuntimeError("Camera did not begin producing frames: " + state["message"])
        time.sleep(.2)
    states = []
    until = time.monotonic() + args.seconds
    while time.monotonic() < until:
        with urllib.request.urlopen(base + "/api/status", timeout=10) as response:
            states.append(json.load(response))
        time.sleep(.2)
    result = {"median_reported_fps": statistics.median(s["fps"] for s in states),
              "running": states[-1]["running"], "config": states[-1]["config"],
              "resolution": states[-1]["resolution"]}
    for key in ("capture_format", "capture_fps", "capture_backend"):
        if key in states[-1]:
            result[key] = states[-1][key]
    for key in ("capture_ms", "detect_ms", "encode_ms", "processing_ms", "gray_ms",
                "detector_ms", "pose_ms", "draw_ms", "frame_age_ms", "preview_fps",
                "preview_frame_age_ms", "roi_area_ratio"):
        values = [s[key] for s in states if key in s]
        if values:
            result[key] = round(statistics.median(values), 3)
    if result["running"]:
        with urllib.request.urlopen(base + "/video_feed", timeout=10) as response:
            data = b""
            while b"\xff\xd9" not in data:
                data += response.read(4096)
                if len(data) > 12_000_000:
                    raise RuntimeError("No JPEG found in stream")
        data = data[data.index(b"\xff\xd8"):data.index(b"\xff\xd9") + 2]
        frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        comparisons = []
        for decimate, threads in [(1., 2), (1., 4), (1.5, 4), (2., 2), (2., 4)]:
            detector = Detector(families="tag36h11", quad_decimate=decimate,
                                nthreads=threads, refine_edges=1)
            samples = []
            ids = []
            for i in range(35):
                started = time.perf_counter()
                detections = detector.detect(gray)
                if i >= 5:
                    samples.append((time.perf_counter() - started) * 1000)
                ids = [int(t.tag_id) for t in detections]
            comparisons.append(dict(quad_decimate=decimate, threads=threads,
                                    median_ms=round(statistics.median(samples), 3), ids=ids))
        result["detector_comparison_same_frame"] = comparisons
    print(json.dumps(result, indent=2))
    if args.output:
        from pathlib import Path
        Path(args.output).write_text(json.dumps(result, indent=2), "utf-8")


if __name__ == "__main__":
    main()
