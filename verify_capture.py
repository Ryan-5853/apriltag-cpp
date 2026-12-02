"""Run with camera service stopped. Validate ownership, metadata and restart."""
import json
from pathlib import Path
import time

from capture_linux import LinuxCapture, driver_age_ms


def main():
    root = Path('/opt/apriltag-web')
    cfg = json.loads((root/'settings.json').read_text())
    reports = []
    for cycle in range(2):
        cap = LinuxCapture(cfg)
        try:
            sequences = []
            for i in range(12):
                ok, frame = cap.read()
                assert ok and frame.ndim == 2
                assert frame.shape == (cap.height, cap.width)
                meta = cap.last_metadata
                sequences.append(meta['camera_frame_id'])
                age = driver_age_ms(meta, time.monotonic_ns())
                assert age is not None and 0 <= age < 1000, meta
                assert meta['decoded_monotonic_ns'] >= meta['dequeued_monotonic_ns']
            assert all(b>a for a,b in zip(sequences,sequences[1:]))
            reports.append({'cycle':cycle+1, 'format':cap.negotiated, 'last_metadata':meta, 'driver_to_decode_ms':age})
        finally:
            cap.release()
    print(json.dumps(reports, indent=2))


if __name__ == '__main__':
    main()
