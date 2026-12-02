"""Exercise real tag detection, synthetic pose and HTTP configuration validation."""
import copy
import unittest
import threading
from unittest.mock import patch
import cv2
import numpy as np
from app import app, camera, DEFAULT, LatestFrame, validate, PERFORMANCE_KEYS, configure_capture
from vision import make_detector, process_frame, camera_model


class VisionTests(unittest.TestCase):
    def test_real_detector(self):
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        tag = cv2.aruco.generateImageMarker(dictionary, 0, 240)
        image = np.full((480, 640, 3), 255, np.uint8)
        image[120:360, 200:440] = cv2.cvtColor(tag, cv2.COLOR_GRAY2BGR)
        poses = []
        for decimate in (1., 1.5, 2., 3.):
            cfg = {**DEFAULT, "quad_decimate": decimate}
            _, detections = process_frame(image.copy(), make_detector(cfg), cfg)
            self.assertEqual([d["id"] for d in detections], [0])
            self.assertIsNotNone(detections[0]["pose"])
            self.assertGreater(detections[0]["pose"]["z"], 0)
            self.assertTrue(detections[0]["pose"]["approximate"])
            poses.append(detections[0]["pose"]["z"])
        self.assertLess(max(poses) - min(poses), .001)

    def test_latest_frame_drops_backlog_and_releases_camera(self):
        mailbox = LatestFrame()
        producer_stop = threading.Event()
        class Capture:
            count = 0
            released = False
            def read(self):
                self.count += 1
                if self.count == 2:
                    producer_stop.set()
                return True, np.full((2, 2, 3), self.count, np.uint8)
            def release(self):
                self.released = True
        cap = Capture()
        reader = threading.Thread(target=mailbox.read_camera, args=(cap, producer_stop))
        reader.start()
        reader.join(timeout=2)
        self.assertFalse(reader.is_alive())
        frame, sequence, _, _ = mailbox.take(0, threading.Event())
        self.assertEqual(sequence, 2)
        self.assertTrue(np.all(frame == 2))
        self.assertTrue(cap.released)
        self.assertIsNone(mailbox.take(sequence, producer_stop))

    def test_performance_config_migration(self):
        legacy = {k: v for k, v in DEFAULT.items() if k not in PERFORMANCE_KEYS}
        self.assertEqual(validate(legacy)["quad_decimate"], 2.)
        for key, value in [("quad_decimate", 0), ("quad_decimate", "NaN"),
                           ("detector_threads", 0), ("jpeg_quality", 100),
                           ("capture_format", "ABCD")]:
            with self.assertRaises(ValueError):
                validate({**DEFAULT, key: value})

    def test_codec_negotiated_after_size_and_fps(self):
        class Capture:
            codec = cv2.VideoWriter_fourcc(*"YUY2")
            def set(self, prop, value):
                # Model drivers which reset subtype when dimensions/rate change.
                self.codec = int(value) if prop == cv2.CAP_PROP_FOURCC else cv2.VideoWriter_fourcc(*"YUY2")
                return True
            def get(self, prop):
                return self.codec if prop == cv2.CAP_PROP_FOURCC else 30.
            def getBackendName(self):
                return "DSHOW"
        self.assertEqual(configure_capture(Capture(), DEFAULT)["capture_format"], "MJPG")

    def test_linux_yuyv_codec_alias(self):
        class Capture:
            codec = 0
            def set(self, prop, value):
                if prop == cv2.CAP_PROP_FOURCC:
                    self.codec = int(value)
                return True
            def get(self, prop):
                return self.codec if prop == cv2.CAP_PROP_FOURCC else 25.
            def getBackendName(self):
                return "V4L2"
        with patch("app.os.name", "posix"):
            result = configure_capture(Capture(), {**DEFAULT, "capture_format": "YUY2"})
        self.assertEqual(result["capture_format"], "YUYV")

    def test_reject_silent_codec_fallback(self):
        class Capture:
            def set(self, *_):
                return True
            def get(self, _):
                return cv2.VideoWriter_fourcc(*"YUY2")
        with self.assertRaisesRegex(RuntimeError, "未启用 MJPG"):
            configure_capture(Capture(), DEFAULT)

    def test_metric_pose_with_distortion(self):
        cfg = {**copy.deepcopy(DEFAULT), "calibrated": True,
               "distortion": [.1, -.03, .001, -.002, .01]}
        matrix, dist = camera_model(cfg, 1280, 720)
        s = cfg["tag_size_m"] / 2
        obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float64)
        rvec = np.array([.15, -.25, .1])
        expected = np.array([.04, -.02, .5])
        corners, _ = cv2.projectPoints(obj, rvec, expected, matrix, dist)
        class Tag:
            tag_id, hamming, decision_margin = 7, 0, 90.
        t = Tag()
        t.corners = corners.reshape(4, 2)
        t.center = t.corners.mean(axis=0)
        class Detector:
            def detect(self, _):
                return [t]
        _, results = process_frame(np.zeros((720, 1280, 3), np.uint8), Detector(), cfg)
        pose = results[0]["pose"]
        np.testing.assert_allclose([pose["x"], pose["y"], pose["z"]], expected, atol=1e-5)
        self.assertLess(pose["reprojection_error_px"], .001)

    def test_http_and_validation(self):
        client = app.test_client()
        self.assertEqual(client.get("/").status_code, 200)
        self.assertEqual(client.get("/api/status").json["family"], "tag36h11")
        self.assertEqual(client.post("/api/config", json={**DEFAULT, "tag_size_m": -1}).status_code, 400)
        self.assertEqual(client.post("/api/config", json={**DEFAULT, "fx": "NaN"}).status_code, 400)
        self.assertEqual(client.post("/api/camera/start", headers={"Origin": "https://example.com"}).status_code, 403)
        with patch.object(camera, "start") as start:
            self.assertEqual(client.post("/api/camera/start").status_code, 200)
            start.assert_called_once()


if __name__ == "__main__":
    unittest.main()
