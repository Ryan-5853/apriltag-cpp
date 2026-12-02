"""Single-plane V4L2 mmap capture with driver timestamps and grayscale decode."""
import ctypes as C
import os
from pathlib import Path
import time

import cv2
import numpy as np


LIBRARY = Path(__file__).parent / 'native' / 'libcapture.so'
capture_clock_ns = time.perf_counter_ns if os.name == 'nt' else time.monotonic_ns


def driver_age_ms(metadata, now_ns):
    stamp = metadata.get('driver_timestamp_ns')
    if metadata.get('driver_timestamp_clock') != 'monotonic' or not stamp or stamp > now_ns:
        return None
    return (now_ns-stamp)/1e6


class LinuxCapture:
    def __init__(self, cfg):
        self.lib = C.CDLL(str(LIBRARY))
        self.lib.capture_open.argtypes = [C.c_char_p, C.c_uint, C.c_uint, C.c_uint, C.c_uint, C.c_char_p, C.c_size_t]
        self.lib.capture_open.restype = C.c_void_p
        self.lib.capture_close.argtypes = [C.c_void_p]
        self.lib.capture_close.restype = None
        self.lib.capture_read.argtypes = [C.c_void_p, C.POINTER(C.POINTER(C.c_uint8)), C.POINTER(C.c_size_t), C.POINTER(C.c_uint64)]
        self.lib.capture_read.restype = C.c_int
        self.lib.capture_requeue.argtypes = [C.c_void_p]
        self.lib.capture_requeue.restype = C.c_int
        self.lib.capture_format.argtypes = [C.c_void_p, C.POINTER(C.c_uint64)]
        self.lib.capture_format.restype = None
        self.lib.capture_error.argtypes = [C.c_void_p]
        self.lib.capture_error.restype = C.c_char_p
        codec = 'YUYV' if cfg['capture_format'] == 'YUY2' else cfg['capture_format']
        error = C.create_string_buffer(256)
        self.handle = self.lib.capture_open(f"/dev/video{cfg['camera_index']}".encode(), cfg['width'],
            cfg['height'], cv2.VideoWriter_fourcc(*codec), cfg['fps'], error, len(error))
        if not self.handle:
            raise RuntimeError(error.value.decode(errors='replace'))
        values = (C.c_uint64*7)()
        self.lib.capture_format(self.handle, values)
        self.width, self.height = int(values[0]), int(values[1])
        self.negotiated = dict(capture_format=codec, capture_fps=values[6]/values[5] if values[5] else 0,
                              capture_backend='V4L2-MMAP-GRAY', capture_buffers=int(values[4]))
        self.last_metadata = {}

    def isOpened(self):
        return bool(self.handle)

    def read(self):
        read_started_ns = time.monotonic_ns()
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            data, size, info = C.POINTER(C.c_uint8)(), C.c_size_t(), (C.c_uint64*12)()
            rc = self.lib.capture_read(self.handle, C.byref(data), C.byref(size), info)
            if rc < 0:
                raise RuntimeError(self.lib.capture_error(self.handle).decode(errors='replace'))
            if rc == 0:
                continue
            try:
                if info[10] or not size.value:
                    continue
                raw = np.ctypeslib.as_array(data, shape=(size.value,))
                decode_started_ns = time.monotonic_ns()
                if self.negotiated['capture_format'] == 'MJPG':
                    frame = cv2.imdecode(raw, cv2.IMREAD_GRAYSCALE)
                else:
                    stride = max(int(info[11]), self.width*2)
                    if size.value < stride*self.height:
                        raise RuntimeError('Incomplete YUYV frame')
                    frame = raw[:stride*self.height].reshape(self.height, stride)[:, :self.width*2:2].copy()
                ready_ns = time.monotonic_ns()
                if frame is None or frame.shape != (self.height, self.width):
                    raise RuntimeError('Camera frame decode failed or dimensions changed')
                meta = dict(camera_frame_id=int(info[0]), driver_timestamp_flags=int(info[1]),
                            driver_timestamp_ns=int(info[2]) or None,
                            driver_timestamp_clock='monotonic' if info[8] else 'unknown',
                            driver_timestamp_source={0:'end_of_frame', 1:'start_of_exposure'}.get(int(info[9]), 'unknown'),
                            dequeued_monotonic_ns=int(info[3]), decoded_monotonic_ns=ready_ns,
                            read_started_monotonic_ns=read_started_ns,
                            capture_wait_ms=(decode_started_ns-read_started_ns)/1e6,
                            decode_ms=(ready_ns-decode_started_ns)/1e6,
                            capture_skipped=int(info[7]))
                meta['driver_to_decode_ms'] = driver_age_ms(meta, ready_ns)
                self.last_metadata = meta
                return True, frame
            finally:
                if self.lib.capture_requeue(self.handle) < 0:
                    raise RuntimeError(self.lib.capture_error(self.handle).decode(errors='replace'))
        raise RuntimeError('Camera did not deliver a valid frame within 3 seconds')

    def release(self):
        if self.handle:
            self.lib.capture_close(self.handle)
            self.handle = None
