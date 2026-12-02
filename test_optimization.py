"""Check real ROI recovery/coordinates and preview backpressure."""
import copy
import threading
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from app import DEFAULT, PreviewWorker, CameraService, validate
from vision import make_detector, process_frame


def scene(*tags, width=1280, height=720):
    frame = np.full((height, width, 3), 255, np.uint8)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    for tag_id, x, y, size in tags:
        marker = cv2.aruco.generateImageMarker(dictionary, tag_id, size)
        frame[y:y+size, x:x+size] = cv2.cvtColor(marker, cv2.COLOR_GRAY2BGR)
    return frame


class OptimizationTests(unittest.TestCase):
    def test_native_detector_repeated_close_is_safe(self):
        gray = cv2.cvtColor(scene((0, 200, 200, 100)), cv2.COLOR_BGR2GRAY)
        for _ in range(12):
            detector = make_detector(DEFAULT)
            self.assertEqual(detector.detect(gray)[0].tag_id, 0)
            detector.native.close()
            detector.native.close()

    def test_roi_coordinates_and_pose_match_full_frame(self):
        cfg = {**DEFAULT, 'quad_decimate': 3., 'roi_full_scan_interval': 10}
        tracker = make_detector(cfg)
        full = make_detector({**cfg, 'roi_enabled': False})
        for index in range(5):
            frame = scene((7, 200+index*5, 150+index*3, 100))
            metrics = {}
            untouched = frame.copy()
            _, a = process_frame(frame, tracker, cfg, draw=False, timings=metrics)
            _, b = process_frame(frame, full, cfg, draw=False)
            np.testing.assert_array_equal(frame, untouched)
            self.assertEqual([t['id'] for t in a], [7])
            np.testing.assert_allclose(a[0]['corners_px'], b[0]['corners_px'], atol=1.)
            self.assertIsNotNone(a[0]['pose'])
            np.testing.assert_allclose([a[0]['pose'][k] for k in ('x','y','z')],
                                       [b[0]['pose'][k] for k in ('x','y','z')], atol=.003)
            if index:
                self.assertEqual(metrics['scan_mode'], 'roi')
                self.assertLess(metrics['roi_area_ratio'], .1)

    def test_roi_recovers_jump_loss_and_resolution_change(self):
        cfg = {**DEFAULT, 'quad_decimate': 2.}
        tracker = make_detector(cfg)
        for x, mode in [(200, 'full'), (900, 'fallback')]:
            _, tags = process_frame(scene((0, x, 200, 100)), tracker, cfg, draw=False)
            self.assertEqual([t['id'] for t in tags], [0])
            self.assertEqual(tracker.scan_mode, mode)
        _, tags = process_frame(scene(), tracker, cfg, draw=False)
        self.assertEqual(tags, [])
        self.assertEqual(tracker.scan_mode, 'fallback')
        process_frame(scene((0, 300, 200, 100)), tracker, cfg, draw=False)
        _, tags = process_frame(scene((0, 20, 80, 100), width=640, height=360), tracker, cfg, draw=False)
        self.assertEqual([t['id'] for t in tags], [0])
        self.assertEqual(tracker.scan_mode, 'full')

    def test_periodic_scan_discovers_new_tag_and_disabled_mode(self):
        cfg = {**DEFAULT, 'roi_full_scan_interval': 3}
        tracker = make_detector(cfg)
        process_frame(scene((0, 200, 200, 100)), tracker, cfg, draw=False)
        two = scene((0, 200, 200, 100), (1, 900, 200, 100))
        for _ in range(2):
            _, tags = process_frame(two, tracker, cfg, draw=False)
            self.assertEqual([t['id'] for t in tags], [0])
        _, tags = process_frame(two, tracker, cfg, draw=False)
        self.assertEqual(sorted(t['id'] for t in tags), [0, 1])
        self.assertEqual(tracker.scan_mode, 'full')
        tracker = make_detector({**cfg, 'roi_enabled': False})
        for _ in range(2):
            process_frame(two, tracker, cfg, draw=False)
            self.assertEqual(tracker.scan_mode, 'full')

    def test_preview_slow_encoder_drops_pending_frames(self):
        stop, entered, release = threading.Event(), threading.Event(), threading.Event()
        published = []
        def encode(*_):
            entered.set()
            self.assertTrue(release.wait(3))
            return True, np.array([1, 2], np.uint8)
        def publish(jpeg, metrics):
            published.append(metrics['preview_timestamp'])
            if len(published) == 2:
                stop.set()
        worker = PreviewWorker(DEFAULT, stop, publish)
        frame = np.zeros((120, 160, 3), np.uint8)
        with patch('app.cv2.imencode', side_effect=encode), patch('app.draw_overlay', side_effect=lambda f,*_: f):
            thread = threading.Thread(target=worker.run, daemon=True)
            thread.start()
            try:
                worker.submit(frame, [], 1)
                self.assertTrue(entered.wait(3))
                worker.submit(frame, [], 2)
                worker.submit(frame, [], 3)
                release.set()
                thread.join(3)
                self.assertFalse(thread.is_alive())
                self.assertEqual(published, [1, 3])
            finally:
                stop.set()
                release.set()
                thread.join(3)

    def test_preview_stream_unsubscribe_releases_work(self):
        service = CameraService()
        service.publish_preview(b'ignored', {})
        self.assertIsNone(service.jpeg)
        service.jpeg = b'jpeg'
        service.sequence = 1
        stream = service.frames()
        self.assertIn(b'jpeg', next(stream))
        self.assertEqual(service.viewers, 1)
        stream.close()
        self.assertEqual(service.viewers, 0)
        self.assertIsNone(service.jpeg)

    def test_optimization_config_validation(self):
        for key, value in [('roi_enabled', 1), ('preview_fps', 0), ('roi_full_scan_interval', 0)]:
            with self.assertRaises(ValueError):
                validate({**copy.deepcopy(DEFAULT), key: value})


if __name__ == '__main__':
    unittest.main()
