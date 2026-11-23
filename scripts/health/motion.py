#!/usr/bin/env python3
"""Robot motion clients for the fixed health station.

HeadClient closes a pixel-error loop on robot_api's /head (claiming the
single-owner head lease as ``"health"``), and BaseFollower holds a standoff via
the short-lease /velocity endpoint. Both are network-only classes: they never
open the camera or touch the database, and every robot call is best-effort so a
missing robot_api degrades to capture-only instead of crashing.
"""
import time

import numpy as np
import requests

from . import state
from .state import ROBOT_API


class HeadClient:
    """Small client for robot_api's /head and /drive endpoints.

    The head is commanded in *relative* normalized units, so no motor-angle
    calibration is needed: we close the loop on pixels.  If the pan direction
    is wrong for a given build, the tracker notices the error growing and flips
    the sign by itself (only while the target is roughly still).
    """

    def __init__(self, api=ROBOT_API):
        self.api = api.rstrip("/")
        # Measured on the XLeRobot 0.4.0 head: a positive dpan turns the camera
        # right and a negative dtilt tilts it up, so these are the signs that
        # reduce a pixel error on the first try.  ``adapt`` still flips them if
        # a differently assembled head disagrees.
        self.pan_sign = -1.0
        self.tilt_sign = -1.0
        self._prev = None
        self._worse_pan = 0
        self._worse_tilt = 0
        self.fails = 0
        self.search_dir = 1.0
        self.pan = 0.0
        self.tilt = 0.0
        self._last_cmd = 0.0

    def available(self):
        return self.fails < 5

    def _post(self, path, payload, timeout=1.2):
        try:
            # Head motion claims the single-owner lease as "health"; robot_api
            # returns 409 while the face tracker or teleop currently owns it.
            data = dict(payload)
            if path == "/head" and "release" not in data:
                data["owner"] = "health"
            r = requests.post(f"{self.api}{path}", json=data, timeout=timeout)
            if r.status_code == 503 or r.status_code == 409:
                self.fails += 1
                return False
            r.raise_for_status()
            self.fails = 0
            return True
        except Exception:
            self.fails += 1
            return False

    def release_head(self):
        """Give up the head lease so another controller can take over."""
        try:
            requests.post(f"{self.api}/head",
                          json={"owner": "health", "release": True},
                          timeout=1.0)
        except Exception:
            pass

    def head(self, dpan=0.0, dtilt=0.0, pan=None, tilt=None, center=False):
        payload = {}
        if center:
            payload["center"] = True
        else:
            if pan is None and abs(dpan) > 1e-3:
                payload["dpan"] = float(dpan)
            if tilt is None and abs(dtilt) > 1e-3:
                payload["dtilt"] = float(dtilt)
        if not payload:
            return True
        return self._post("/head", payload)

    def drive(self, x=0.0, theta=0.0, duration=0.5):
        return self._post("/drive", {"x": x, "theta": theta,
                                     "duration": duration}, timeout=2.0)

    def step(self, u, v, w, h, v_frac=0.5, kp=(34.0, 45.0), dead=0.02,
             adapt=False):
        """Move the head so the target pixel moves toward (w/2, v_frac*h)."""
        ex = (u - w / 2.0) / float(w)
        ey = (v - v_frac * h) / float(h)
        if adapt and self._prev is not None:
            # Each axis is corrected independently: a pan command can only be
            # judged by the horizontal error, a tilt command only by the
            # vertical one.
            if abs(ex) > abs(self._prev[0]) + 0.01:
                self._worse_pan += 1
                if self._worse_pan >= 3:
                    self.pan_sign *= -1.0
                    self._worse_pan = 0
                    self._prev = None
                    return False
            else:
                self._worse_pan = 0
            if abs(ey) > abs(self._prev[1]) + 0.01:
                self._worse_tilt += 1
                if self._worse_tilt >= 3:
                    self.tilt_sign *= -1.0
                    self._worse_tilt = 0
                    self._prev = None
                    return False
            else:
                self._worse_tilt = 0
        self._prev = (ex, ey)
        dpan = 0.0 if abs(ex) < dead else -self.pan_sign * kp[0] * ex
        dtilt = 0.0 if abs(ey) < dead else -self.tilt_sign * kp[1] * ey
        dpan = float(np.clip(dpan, -12.0, 12.0))
        dtilt = float(np.clip(dtilt, -8.0, 8.0))
        if dpan == 0.0 and dtilt == 0.0:
            return True
        # Do not stack commands: the servo needs time to physically move, so a
        # second command based on an already-stale frame would overshoot.
        if time.monotonic() - self._last_cmd < 0.20:
            return True
        ok = self.head(dpan=dpan, dtilt=dtilt)
        if ok:
            self._last_cmd = time.monotonic()
            self.pan = float(np.clip(self.pan + dpan, -98, 98))
            self.tilt = float(np.clip(self.tilt + dtilt, -98, 98))
        return ok



def get_tracker():
    if state.TRACKER is None:
        state.TRACKER = HeadClient(ROBOT_API)
    return state.TRACKER



class BaseFollower:
    """Hold the person at a fixed distance while capturing.

    Uses robot_api's short-lease ``/velocity`` endpoint, so the base stops by
    itself within 0.6 s if this loop stalls or the process dies.  Speed is kept
    well below walking speed and forward motion is refused below
    ``MIN_FORWARD_M`` so the robot cannot walk into the person.
    """

    MIN_FORWARD_M = 0.85     # never drive forward closer than this
    HARD_STOP_M = 0.60       # below this, back away
    MAX_FORWARD = 0.30       # m/s, approaching a person (normal walking)
    MAX_BACK = 0.22          # m/s, retreating (still slower than walking)
    DEADBAND = 0.15          # m

    def __init__(self, api=ROBOT_API):
        self.api = api.rstrip("/")
        self.target = None       # set once the person's height is measured
        self.last_send = 0.0
        self.last_stop = 0.0
        self.fails = 0
        self.active = False
        self.last_speed = 0.0

    def reset(self):
        self.target = None
        self.active = False
        self.last_speed = 0.0

    def _post(self, payload):
        try:
            r = requests.post(f"{self.api}/velocity", json=payload, timeout=0.8)
            r.raise_for_status()
            self.fails = 0
            self.active = bool(payload.get("x") or payload.get("theta"))
            return True
        except Exception:
            self.fails += 1
            self.active = False
            return False

    def update(self, dist):
        """One control step at ~10 Hz. ``dist`` is metres or None."""
        now = time.time()
        if self.target is None:
            # No standoff is safe until the body height has been measured.
            if self.active:
                self._post({"stop": True})
                self.active = False
            return
        if dist is None or not np.isfinite(dist):
            # Person lost: stop at once, then keep the lease released.
            if self.active or now - self.last_stop > 0.5:
                self._post({"stop": True})
                self.last_stop = now
            return
        target = self.target
        if dist < self.HARD_STOP_M:
            self._post({"x": -self.MAX_BACK})
            self.last_speed = -self.MAX_BACK
            self.last_send = now
            return
        err = dist - target
        if abs(err) < self.DEADBAND:
            if self.active:
                self._post({"x": 0.0})
            self.last_speed = 0.0
            self.last_send = now
            return
        speed = float(np.clip(err * 0.30, -self.MAX_BACK, self.MAX_FORWARD))
        if speed > 0 and dist < self.MIN_FORWARD_M:
            speed = 0.0
        self._post({"x": speed})
        self.last_speed = speed
        self.last_send = now

    def stop(self):
        self._post({"stop": True})
        self.active = False
        self.last_speed = 0.0



def get_follower():
    if state.FOLLOWER is None:
        state.FOLLOWER = BaseFollower(ROBOT_API)
    return state.FOLLOWER



def min_full_body_distance(row, dist, fy, frame_h, fill=0.78):
    """Smallest distance at which this person still fits in the frame.

    Uses the nose-to-ankle pixel span and the measured depth to recover the
    metric body height, then solves for the distance where it fills ``fill``
    of the image height.  At 1 m a standing adult does not fit in a 640x480
    D455 frame, so a requested 1 m target is raised automatically.
    """
    nose = row.get("px_nose")
    if nose is None or dist is None or not np.isfinite(dist):
        return None
    ankle_v = (row["px_ankle_l"][1] + row["px_ankle_r"][1]) / 2.0
    body_px = float(ankle_v - nose[1])
    if body_px <= 20:
        return None
    body_h_m = body_px * dist / fy * 1.08      # nose is below the head top
    if not (1.15 < body_h_m < 2.3):
        return None
    return float(body_h_m * fy / (fill * frame_h))

