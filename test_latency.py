import json
import threading
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from app import app, camera, DEFAULT, LatestFrame, CameraService
from capture_linux import driver_age_ms, capture_clock_ns
from coordinates import CoordinateBus
from test_optimization import scene
from vision import make_detector, process_frame


class LatencyTests(unittest.TestCase):
    def test_camera_pipeline_pushes_real_detected_xyz_and_timestamp(self):
        service = CameraService()
        service.config = dict(DEFAULT)
        image = scene((7, 200, 200, 100))
        published = []
        original = service.coordinates.publish
        class Capture:
            released = False
            last_metadata = {}
            def isOpened(self):
                return True
            def read(self):
                time.sleep(.003)
                stamp = capture_clock_ns()
                self.last_metadata = dict(driver_timestamp_ns=stamp-20_000_000,
                    driver_timestamp_clock='monotonic', driver_timestamp_source='start_of_exposure',
                    decoded_monotonic_ns=stamp, camera_frame_id=1)
                return True, image
            def release(self):
                self.released = True
        cap = Capture()
        def publish(result):
            original(result)
            if result['running']:
                published.append(result)
                service.stop_event.set()
        with patch('app.cv2.VideoCapture', return_value=cap), patch('app.configure_capture', return_value={}), \
             patch.dict('app.os.environ', {'APRTAG_CAPTURE':'opencv'}), \
             patch.object(service.coordinates, 'publish', side_effect=publish):
            service.run()
        self.assertTrue(cap.released)
        self.assertEqual(published[0]['tags'][0]['id'], 7)
        self.assertGreater(published[0]['tags'][0]['pose']['z'], 0)
        self.assertEqual(published[0]['tags'][0]['pose']['unit'], 'mm')
        self.assertEqual(published[0]['tags'][0]['pose']['z'], published[0]['tags'][0]['pose']['z_m']*1000)
        self.assertEqual(published[0]['coordinate_unit'], 'mm')
        self.assertGreaterEqual(published[0]['driver_to_coordinates_ms'], 20)
        self.assertEqual(published[0]['capture']['driver_timestamp_source'], 'start_of_exposure')

    def test_native_borrowed_image_handles_strided_roi_and_owns_results(self):
        gray = cv2.cvtColor(scene((7, 200, 200, 100)), cv2.COLOR_BGR2GRAY)
        original = gray.copy()
        detector = make_detector(DEFAULT)
        roi = gray[120:400, 120:400]
        first = detector.native.detect(roi)
        self.assertEqual(first[0].tag_id, 7)
        corners = first[0].corners.copy()
        detector.native.detect(np.zeros((120,160), np.uint8))
        detector.native.close()
        np.testing.assert_array_equal(first[0].corners, corners)
        np.testing.assert_array_equal(gray, original)

    def test_large_tag_uses_dynamic_roi_and_shrinks_when_stable(self):
        detector = make_detector(DEFAULT)
        ratios = []
        for _ in range(7):
            metrics = {}
            _, tags = process_frame(scene((0, 200, 80, 200), width=640, height=360), detector, DEFAULT, draw=False, timings=metrics)
            self.assertEqual([t['id'] for t in tags], [0])
            ratios.append(metrics['roi_candidate_area_ratio'])
        self.assertEqual(detector.scan_mode, 'roi')
        self.assertLess(ratios[-1], ratios[1])
        self.assertLess(ratios[-1], .5)

    def test_motion_prediction_and_loss_reacquisition(self):
        detector = make_detector(DEFAULT)
        for i in range(6):
            _, tags = process_frame(scene((0, 100+20*i, 120, 100)), detector, DEFAULT, draw=False)
            self.assertEqual([t['id'] for t in tags], [0])
        self.assertGreater(detector.velocity[0, 0], 10)
        _, tags = process_frame(scene((0, 1000, 400, 100)), detector, DEFAULT, draw=False)
        self.assertEqual([t['id'] for t in tags], [0])
        self.assertEqual(detector.scan_mode, 'fallback')
        self.assertEqual(detector.roi_skip_reason, 'missing_tag')
        self.assertTrue(np.all(detector.velocity == 0))

    def test_gray_input_and_overlay(self):
        frame = cv2.cvtColor(scene((0, 200, 200, 100)), cv2.COLOR_BGR2GRAY)
        output, tags = process_frame(frame, make_detector(DEFAULT), DEFAULT)
        self.assertEqual(output.ndim, 3)
        self.assertEqual([t['id'] for t in tags], [0])
        self.assertIsNotNone(tags[0]['pose'])

    def test_timestamp_clock_validation(self):
        self.assertEqual(driver_age_ms({'driver_timestamp_ns':1000000, 'driver_timestamp_clock':'monotonic'}, 3000000), 2.)
        self.assertIsNone(driver_age_ms({'driver_timestamp_ns':4000000, 'driver_timestamp_clock':'monotonic'}, 3000000))
        self.assertIsNone(driver_age_ms({'driver_timestamp_ns':1000000, 'driver_timestamp_clock':'unknown'}, 3000000))
        self.assertIsNone(driver_age_ms({}, 3000000))

    def test_latest_frame_metadata_has_monotonic_decode_boundary(self):
        stop = threading.Event()
        class Capture:
            def read(self):
                stop.set()
                return True, np.zeros((120,160), np.uint8)
            def release(self):
                pass
        mailbox = LatestFrame()
        mailbox.read_camera(Capture(), stop)
        frame, seq, elapsed, wall, meta = mailbox.take(0, threading.Event(), with_metadata=True)
        self.assertGreaterEqual(meta['decoded_monotonic_ns'], meta['read_started_monotonic_ns'])
        self.assertEqual(meta['driver_timestamp_clock'], 'unavailable')
        self.assertEqual(frame.ndim, 2)

    def test_coordinate_bus_latest_only_and_loss_invalidation(self):
        bus = CoordinateBus()
        stream = bus.events()
        bus.publish({'running':True, 'frame_id':1, 'tags':[{'id':7}]})
        self.assertIn(b'"frame_id":1', next(stream))
        bus.publish({'running':True, 'frame_id':2, 'tags':[]})
        bus.publish({'running':True, 'frame_id':3, 'tags':[]})
        event = next(stream)
        self.assertIn(b'"frame_id":3', event)
        self.assertNotIn(b'"frame_id":2', event)
        bus.publish({'running':False, 'tags':[]})
        self.assertIn(b'"running":false', next(stream))
        stream.close()

    def test_coordinate_routes_stream_and_snapshot(self):
        bus = CoordinateBus()
        bus.publish({'running':True, 'frame_id':5, 'tags':[]})
        with patch.object(camera, 'coordinates', bus):
            client = app.test_client()
            self.assertEqual(client.get('/api/coordinates').json['frame_id'], 5)
            response = client.get('/api/coordinates/stream', buffered=False)
            self.assertEqual(response.mimetype, 'text/event-stream')
            self.assertIn(b'event: coordinates', next(response.response))
            response.close()


if __name__ == '__main__':
    unittest.main()
