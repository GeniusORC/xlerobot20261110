#!/usr/bin/env python3
"""Camera/frame sources for the fixed health station.

Wraps the head D455 either through camera_web's HTTP snapshot (colour plus an
npz endpoint carrying aligned depth + intrinsics) or opened directly with
librealsense for standalone use.  No Flask or robot coupling lives here.
"""
import io

import cv2
import numpy as np
import requests


class Source:
    """Colour (and optionally metric depth) source.

    Depth-capable modes:
      * ``realsense:SERIAL``  - opens the D455 directly (single owner).
      * HTTP snapshot with ``depth=True`` - fetches ``.../snapshot/head_npz``
        from camera_web, which returns colour + aligned depth + intrinsics.
    """

    def __init__(self, source, depth=False):
        self.source = source
        self.cap = None
        self.rs_pipe = None
        self.depth_url = None
        self._depth = None
        self._K = None
        self._depth_scale = 0.001
        if source.startswith("realsense:"):
            import pyrealsense2 as rs
            serial = source.split(":", 1)[1].strip()
            cfg = rs.config()
            if serial:
                cfg.enable_device(serial)
            cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            self._rs = rs
            self._align = rs.align(rs.stream.color)
            self.rs_pipe = rs.pipeline()
            profile = self.rs_pipe.start(cfg)
            intr = profile.get_stream(
                rs.stream.color).as_video_stream_profile().get_intrinsics()
            self._K = (float(intr.fx), float(intr.fy), float(intr.ppx), float(intr.ppy))
            try:
                self._depth_scale = float(
                    profile.get_device().first_depth_sensor().get_depth_scale())
            except Exception:
                self._depth_scale = 0.001
        elif depth:
            self.depth_url = derive_depth_url(source)

    # -- colour ---------------------------------------------------------
    def read(self):
        if self.rs_pipe is not None:
            try:
                frames = self._align.process(self.rs_pipe.wait_for_frames())
                color = frames.get_color_frame()
                depth = frames.get_depth_frame()
                if depth:
                    self._depth = np.asanyarray(depth.get_data()).copy()
                if color:
                    return np.asanyarray(color.get_data())
            except Exception:
                return None
            return None
        if self.depth_url:
            return self._read_npz()
        if self.source.startswith("http://") or self.source.startswith("https://"):
            return self._read_http_color()
        if self.source.lower().endswith((".jpg", ".jpeg", ".png", ".bmp", ".webp")):
            return cv2.imread(self.source)
        if self.cap is None:
            self.cap = cv2.VideoCapture(self.source)
        ok, frame = self.cap.read()
        if not ok or frame is None:
            # loop a video/file for repeatable tests
            if self.cap is not None:
                self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                ok, frame = self.cap.read()
        return frame if ok else None

    def _read_http_color(self):
        try:
            r = requests.get(self.source, timeout=2)
            r.raise_for_status()
            buf = np.frombuffer(r.content, np.uint8)
            return cv2.imdecode(buf, cv2.IMREAD_COLOR)
        except Exception:
            return None

    def _read_npz(self):
        try:
            r = requests.get(self.depth_url, timeout=3)
            r.raise_for_status()
            z = np.load(io.BytesIO(r.content))
            self._depth = np.asarray(z["depth"], dtype=np.uint16)
            self._K = (float(z["fx"]), float(z["fy"]),
                       float(z["cx"]), float(z["cy"]))
            self._depth_scale = float(z["depth_scale"])
            return cv2.imdecode(z["color_jpeg"], cv2.IMREAD_COLOR)
        except Exception:
            # Depth endpoint unavailable: keep the colour stream working.
            self._depth = None
            self.depth_url = None
            return self._read_http_color()

    # -- depth ----------------------------------------------------------
    def read_depth(self):
        """Return (depth_uint16_aligned_to_colour, K) or (None, None)."""
        if self._depth is None or self._K is None:
            return None, None
        return self._depth, self._K

    @property
    def depth_scale(self):
        return self._depth_scale



def derive_depth_url(source):
    """Map camera_web's colour snapshot URL to the depth-packed endpoint."""
    s = source.rstrip("/")
    if s.endswith("/snapshot/head"):
        return s + "_npz"
    return None



def get_track_source():
    """Lazy singleton for the idle/aim tracking camera (colour + depth)."""
    from . import state
    if state.TRACK_SRC is None:
        state.TRACK_SRC = Source(state.DEFAULT_SOURCE, depth=True)
    return state.TRACK_SRC
