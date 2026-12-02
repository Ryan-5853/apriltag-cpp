"""AprilTag detection and pose in the camera optical frame (metres)."""
import cv2
import numpy as np
import time
import ctypes
from collections import Counter
from types import SimpleNamespace
from pupil_apriltags import Detector
from pupil_apriltags.bindings import _ImageU8, _ZArray, _ApriltagDetection, zarray_get


class ManagedDetector(Detector):
    """Release the detector before its families (pupil 1.0.4 frees them first).

    The native detector destructor clears each family's decode table. Freeing
    the family first is a use-after-free and can crash on ARM64 during restart.
    """
    def detect(self, img, estimate_tag_pose=False, camera_params=None, tag_size=None):
        if estimate_tag_pose:
            return super().detect(img, estimate_tag_pose, camera_params, tag_size)
        if img.ndim != 2 or img.dtype != np.uint8 or min(img.shape) < 1:
            raise ValueError('AprilTag input must be a nonempty uint8 grayscale image')
        if img.strides[1] != 1 or img.strides[0] < img.shape[1]:
            img = np.ascontiguousarray(img)
        # Borrow NumPy storage for this synchronous call. Only detections are
        # native-owned and freed below; never image_u8_destroy this stack header.
        image = _ImageU8(img.shape[1], img.shape[0], img.strides[0],
                         img.ctypes.data_as(ctypes.POINTER(ctypes.c_uint8)))
        self.libc.apriltag_detector_detect.restype = ctypes.POINTER(_ZArray)
        detections = self.libc.apriltag_detector_detect(self.tag_detector_ptr, ctypes.byref(image))
        if not detections:
            raise RuntimeError('Native AprilTag detection returned no result container')
        try:
            result = []
            ptr = ctypes.POINTER(_ApriltagDetection)()
            for index in range(detections.contents.size):
                zarray_get(detections, index, ctypes.byref(ptr))
                t = ptr.contents
                result.append(SimpleNamespace(tag_id=t.id, hamming=t.hamming,
                    decision_margin=float(t.decision_margin),
                    corners=np.ctypeslib.as_array(t.p).copy(), center=np.ctypeslib.as_array(t.c).copy()))
            return result
        finally:
            self.libc.apriltag_detections_destroy.restype = None
            self.libc.apriltag_detections_destroy(detections)

    def close(self):
        ptr = getattr(self, "tag_detector_ptr", None)
        if ptr is None:
            return
        self.tag_detector_ptr = None
        self.libc.apriltag_detector_destroy.restype = None
        self.libc.apriltag_detector_destroy(ptr)
        for family, tf in self.tag_families.items():
            destroy = getattr(self.libc, family + "_destroy")
            destroy.restype = None
            destroy(tf)
        self.tag_families.clear()

    def __del__(self):
        self.close()


def make_detector(config=None):
    config = config or {}
    native = ManagedDetector(families="tag36h11", nthreads=config.get("detector_threads", 4),
                    quad_decimate=config.get("quad_decimate", 2.0),
                    refine_edges=1, decode_sharpening=0.25)
    return RegionDetector(native, config.get("roi_enabled", True),
                          config.get("roi_full_scan_interval", 10))


class RegionDetector:
    """Search a padded union of tracked tags; periodically discover new tags."""
    def __init__(self, native, enabled=True, full_interval=10):
        self.native, self.enabled, self.full_interval = native, enabled, full_interval
        self.previous = []
        self.shape = None
        self.since_full = 0
        self.scan_mode = "full"
        self.roi_area_ratio = 1.
        self.roi_candidate_area_ratio = 1.
        self.roi_skip_reason = "no_tracks"
        self.velocity = np.zeros((2, 2))
        self.box = None
        self.stable = 0

    def remember(self, tags, shape):
        if tags:
            corners = np.concatenate([t.corners for t in tags])
            box = np.array([corners.min(axis=0), corners.max(axis=0)])
            if self.box is not None and self.shape == shape and Counter(t.tag_id for t in tags) == Counter(t.tag_id for t in self.previous):
                delta = box-self.box
                self.velocity = .5*self.velocity + .5*delta
                self.stable += 1
            else:
                self.velocity = np.zeros((2, 2))
                self.stable = 0
            self.box = box
        else:
            self.box = None
            self.stable = 0
            self.velocity = np.zeros((2, 2))
        self.previous, self.shape = tags, shape

    def detect(self, gray):
        h, w = gray.shape
        bounds = None
        self.roi_candidate_area_ratio = 1.
        self.roi_skip_reason = ("disabled" if not self.enabled else "no_tracks" if not self.previous
                                else "resolution_changed" if self.shape != gray.shape else "periodic")
        if self.enabled and self.previous and self.shape == gray.shape and self.since_full < self.full_interval - 1:
            corners = np.concatenate([t.corners for t in self.previous])
            low, high = corners.min(axis=0), corners.max(axis=0)
            predicted = np.array([low, high]) + self.velocity
            motion = np.max(np.abs(self.velocity), axis=0)
            pad = np.maximum((high-low) * (.18 if self.stable >= 3 else .30), 16) + motion*1.5
            x0, y0 = np.maximum(np.floor(np.minimum(low, predicted[0]) - pad), 0).astype(int)
            x1, y1 = np.minimum(np.ceil(np.maximum(high, predicted[1]) + pad), [w, h]).astype(int)
            # Keep the sampling phase for decimation 1, 1.5, 2 and 3.
            x0, y0 = x0 // 6 * 6, y0 // 6 * 6
            self.roi_candidate_area_ratio = (x1-x0)*(y1-y0)/(w*h)
            self.roi_skip_reason = "area_limit"
            if self.roi_candidate_area_ratio < .85:
                bounds = x0, y0, x1, y1
        if bounds is not None:
            x0, y0, x1, y1 = bounds
            # ManagedDetector accepts row strides, borrowing the crop directly.
            local = self.native.detect(gray[y0:y1, x0:x1])
            tags = [SimpleNamespace(tag_id=t.tag_id, hamming=t.hamming,
                                    decision_margin=t.decision_margin,
                                    corners=t.corners + [x0, y0], center=t.center + [x0, y0]) for t in local]
            expected = Counter(t.tag_id for t in self.previous)
            touching = any(np.any((t.corners.min(axis=0) < 8) & [x0 > 0, y0 > 0]) or
                           np.any((t.corners.max(axis=0) > [x1-x0-8, y1-y0-8]) & [x1 < w, y1 < h]) for t in local)
            if expected <= Counter(t.tag_id for t in tags) and not touching:
                self.since_full += 1
                self.scan_mode = "roi"
                self.roi_skip_reason = "predicted"
                self.roi_area_ratio = (x1-x0) * (y1-y0) / (w*h)
                self.remember(tags, gray.shape)
                return tags
            self.scan_mode = "fallback"
            self.roi_skip_reason = "edge" if touching else "missing_tag"
            self.velocity *= 0
            self.box = None
        else:
            self.scan_mode = "full"
        tags = self.native.detect(gray)
        self.since_full = 0
        self.roi_area_ratio = 1.
        self.remember(tags, gray.shape)
        return tags


def camera_model(config, width, height):
    calibrated = config["calibrated"]
    sx, sy = width / config["width"], height / config["height"]
    if calibrated:
        fx, fy = config["fx"] * sx, config["fy"] * sy
        cx, cy = config["cx"] * sx, config["cy"] * sy
    else:
        fx = fy = float(width)  # Explicitly approximate until calibration.
        cx, cy = width / 2, height / 2
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.]], np.float64), np.array(config["distortion"], np.float64)


def process_frame(frame, detector, config, *, draw=True, timings=None):
    started = time.perf_counter()
    h, w = frame.shape[:2]
    matrix, distortion = camera_model(config, w, h)
    gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray_done = time.perf_counter()
    tags = detector.detect(gray)
    detection_done = time.perf_counter()
    half = config["tag_size_m"] / 2
    # pupil-apriltags corner order; also the order required by IPPE_SQUARE.
    obj = np.array([[-half, half, 0], [half, half, 0],
                    [half, -half, 0], [-half, -half, 0]], np.float64)
    results = []
    for tag in tags:
        corners = np.array(tag.corners, np.float64)
        result = {"id": int(tag.tag_id), "hamming": int(tag.hamming),
                  "decision_margin": float(tag.decision_margin),
                  "center_px": tag.center.tolist(), "corners_px": corners.tolist(),
                  "pose": None}
        ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, corners, matrix, distortion,
                                                flags=cv2.SOLVEPNP_IPPE_SQUARE)
        candidates = []
        if ok:
            for rvec, tvec in zip(rvecs, tvecs):
                rotation, _ = cv2.Rodrigues(rvec)
                if not np.isfinite(tvec).all() or not np.isfinite(rotation).all():
                    continue
                if np.any((rotation @ obj.T + tvec)[2] <= 0):
                    continue
                projected, _ = cv2.projectPoints(obj, rvec, tvec, matrix, distortion)
                error = float(np.sqrt(np.mean(np.sum((projected.reshape(-1, 2) - corners) ** 2, axis=1))))
                candidates.append((error, rvec, tvec, rotation))
        if candidates:
            error, rvec, tvec, rotation = min(candidates, key=lambda x: x[0])
            xyz = tvec.reshape(3)
            transform = np.eye(4)
            transform[:3, :3], transform[:3, 3] = rotation, xyz
            result["pose"] = {"x": float(xyz[0]), "y": float(xyz[1]), "z": float(xyz[2]),
                              "distance_m": float(np.linalg.norm(xyz)),
                              "rotation_matrix": rotation.tolist(),
                              "rvec": rvec.reshape(3).tolist(),
                              "T_camera_tag": transform.tolist(),
                              "reprojection_error_px": error,
                              "approximate": not config["calibrated"]}
        results.append(result)
    pose_done = time.perf_counter()
    if draw:
        frame = draw_overlay(frame, results, config)
    if timings is not None:
        timings.update(gray_ms=(gray_done-started)*1000,
                       detector_ms=(detection_done-gray_done)*1000,
                       pose_ms=(pose_done-detection_done)*1000,
                       draw_ms=(time.perf_counter()-pose_done)*1000 if draw else 0,
                       scan_mode=getattr(detector, "scan_mode", "full"),
                       roi_area_ratio=getattr(detector, "roi_area_ratio", 1.),
                       roi_candidate_area_ratio=getattr(detector, "roi_candidate_area_ratio", 1.),
                       roi_skip_reason=getattr(detector, "roi_skip_reason", "disabled"))
    return frame, results


def draw_overlay(frame, tags, config):
    if frame.ndim == 2:
        frame = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    matrix, distortion = camera_model(config, frame.shape[1], frame.shape[0])
    for tag in tags:
        center = tuple(np.int32(tag["center_px"]))
        cv2.polylines(frame, [np.array(tag["corners_px"], np.int32)], True, (104, 230, 103), 2)
        cv2.putText(frame, f"ID {tag['id']}", center, cv2.FONT_HERSHEY_SIMPLEX, .6, (104, 230, 103), 2)
        p = tag["pose"]
        if p is not None:
            cv2.drawFrameAxes(frame, matrix, distortion, np.array(p["rvec"]),
                              np.array([p["x"], p["y"], p["z"]]), config["tag_size_m"] / 2, 2)
            cv2.putText(frame, f"{p['x']*1000:+.3f} {p['y']*1000:+.3f} {p['z']*1000:.3f} mm",
                        (center[0], center[1]+24), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 220, 120), 1)
    return frame
