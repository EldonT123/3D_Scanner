"""Cameras. Interface: K (3x3), dist, size (w, h), depth_units (mm per depth count), name, grab(n) -> Frame, close().
Depth is aligned to the colour image, so one set of intrinsics serves both."""
from dataclasses import dataclass

import numpy as np


@dataclass
class Frame:
    depth: np.ndarray    # (h, w) uint16, multiply by depth_units for mm, 0 = no data
    color: np.ndarray    # (h, w, 3) uint8 BGR
    age: float = 0.0     # seconds between the exposure and grab() returning (for continuous capture)


def median_depth(stack):
    """Per-pixel median of several depth frames, ignoring zeros (holes)."""
    d = np.stack(stack).astype(np.float32)
    d[d == 0] = np.nan
    with np.errstate(all="ignore"):
        m = np.nanmedian(d, axis=0)
    return np.nan_to_num(m, nan=0).astype(np.uint16)


class RealSenseCamera:
    def __init__(self, depth_size=(848, 480), color_size=(1280, 720), fps=30, warmup=30, disparity_shift=0):
        import pyrealsense2 as rs   # install with `uv sync --extra hw`
        self.rs = rs
        self.pipe = rs.pipeline()
        c = rs.config()
        c.enable_stream(rs.stream.depth, *depth_size, rs.format.z16, fps)
        c.enable_stream(rs.stream.color, *color_size, rs.format.bgr8, fps)
        prof = self.pipe.start(c)
        dev = prof.get_device()
        # Disparity shift trades maximum range for a closer minimum. At 848x480: 0 -> 171 mm .. far,
        # 40 -> 138 mm .. 532 mm (measured 2026-12-03). It stays on the camera until power-off, so always set it.
        am = rs.rs400_advanced_mode(dev)
        if am.is_enabled():
            dt = am.get_depth_table()
            if dt.disparityShift != disparity_shift:
                dt.disparityShift = int(disparity_shift)
                am.set_depth_table(dt)
        elif disparity_shift:
            print("warning: the camera is not in advanced mode, so disparity_shift is ignored")
        self.name = dev.get_info(rs.camera_info.name)
        sensor = dev.first_depth_sensor()
        if sensor.supports(rs.option.depth_units):
            sensor.set_option(rs.option.depth_units, 0.0001)   # 0.1 mm steps instead of 1 mm
        self.depth_units = sensor.get_depth_scale() * 1000.0
        self.align = rs.align(rs.stream.color)
        intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1.0]])
        self.dist = np.array(intr.coeffs, dtype=float)
        self.size = (intr.width, intr.height)
        for _ in range(warmup):     # let auto-exposure settle
            self.pipe.wait_for_frames()

    def grab(self, n=1):
        import time
        depths, color, age = [], None, 0.0
        for _ in range(n):
            raw = self.pipe.wait_for_frames()
            now = time.time()
            # the frame's own timestamp is on the host clock (ms since the epoch) in these domains
            # (this D436 on Windows reports system_time: when the frame reached the host)
            if raw.get_frame_timestamp_domain() in (self.rs.timestamp_domain.global_time,
                                                     self.rs.timestamp_domain.system_time):
                age = now - raw.get_timestamp() / 1000.0
                if not 0.0 <= age < 1.0:   # implausible: fall back to "just arrived"
                    age = 0.0
            fs = self.align.process(raw)
            depths.append(np.asanyarray(fs.get_depth_frame().get_data()).copy())
            color = np.asanyarray(fs.get_color_frame().get_data()).copy()
        return Frame(median_depth(depths) if n > 1 else depths[0], color, age)

    def skip(self):
        """Wait for the next frame without processing it (keeps the stream fresh between saved frames)."""
        self.pipe.wait_for_frames()

    def close(self):
        self.pipe.stop()


class UsbCamera:
    """The colour camera under the plate (not used by the first version of the pipeline)."""

    def __init__(self, index=0, size=(1280, 720)):
        import cv2
        self.cap = cv2.VideoCapture(index, cv2.CAP_DSHOW)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])

    def grab(self):
        ok, img = self.cap.read()
        if not ok:
            raise IOError("bottom camera returned no frame")
        return img

    def close(self):
        self.cap.release()
