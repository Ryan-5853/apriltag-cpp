"""Compare USB capture formats, restoring the running service in all cases."""
import json
import statistics
import time
import urllib.request
import cv2


def api(path, method="GET"):
    req = urllib.request.Request("http://127.0.0.1:5000" + path, method=method)
    with urllib.request.urlopen(req, timeout=15) as response:
        return json.load(response)


def main():
    state = api("/api/status")
    cfg = state["config"]
    api("/api/camera/stop", "POST")
    try:
        result = []
        for format_name in ("default", "MJPG"):
            cap = cv2.VideoCapture(cfg["camera_index"], cv2.CAP_DSHOW)
            try:
                if not cap.isOpened():
                    raise RuntimeError("Cannot open selected USB camera")
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg["width"])
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg["height"])
                cap.set(cv2.CAP_PROP_FPS, min(cfg["fps"], 30))
                # DirectShow renegotiates the media type on size/FPS changes.
                # Apply the requested codec last so it is not reset to YUY2.
                if format_name == "MJPG":
                    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
                samples = []
                shape = None
                for i in range(40):
                    start = time.perf_counter()
                    ok, frame = cap.read()
                    elapsed = time.perf_counter() - start
                    if not ok:
                        raise RuntimeError("Frame read failed for " + format_name)
                    shape = list(frame.shape)
                    if i >= 10:
                        samples.append(elapsed)
                fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
                result.append(dict(requested=format_name,
                                   actual="".join(chr((fourcc >> (8 * i)) & 255) for i in range(4)),
                                   fps=round(1 / statistics.mean(samples), 2),
                                   median_read_ms=round(statistics.median(samples) * 1000, 2),
                                   shape=shape))
            finally:
                cap.release()
        print(json.dumps(result, indent=2))
    finally:
        if state["running"]:
            api("/api/camera/start", "POST")


if __name__ == "__main__":
    main()
