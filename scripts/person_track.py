#!/usr/bin/env python3
"""Whole-body person tracker for head control and base following.

Why this exists
---------------
The original follow path used a **Haar frontal-face cascade**
(``vision_context.state_fast``).  A frontal-face cascade only fires when the
person looks straight at the camera, so the moment they walk, turn their head,
present a profile/back, or come close enough that the face leaves the frame,
the tracker reports "no face".  ``head_track`` then waits ``--search-after``
seconds and starts sweeping the head, which makes the robot lose a *moving*
person almost immediately.

This module instead drives the follow loop from the bundled MediaPipe
**PoseLandmarker** (``models/pose_landmarker_lite.task``), the same model the
health station already uses:

* it detects a person from body landmarks in any orientation (front, side,
  back) and keeps tracking through motion, not just a frontal face;
* VIDEO running mode carries an internal track across frames, so a briefly
  occluded or turned person is re-acquired without a search sweep;
* the aim point is the upper-body centre (shoulders/hips, nose fallback),
  which stays in view at the 0.5 m follow distance where the whole face often
  does not;
* distance comes from the median depth at the torso, matching
  ``health.pose.torso_distance``.

If MediaPipe or the model is unavailable it transparently falls back to the
Haar ``vision_context`` result, so head-only tracking still works on a minimal
install.  The returned dict keeps the exact keys ``head_track`` consumes:
``present``, ``face.{x,y,w,h,distance_m}``, ``width``, ``height``.
"""
import io
import os
import threading
import time

import cv2
import numpy as np
import requests

from config_loader import service_url

CAMERA = os.environ.get("CAMERA_API") or service_url("camera_web")
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.path.join(ROOT, "models", "pose_landmarker_lite.task")

# Aim the head at the upper body rather than the feet. These are MediaPipe
# pose landmark indices: shoulders 11/12, hips 23/24, nose 0.
_TORSO_IDS = (11, 12, 23, 24)
_SHOULDER_IDS = (11, 12)
_NOSE_ID = 0
_MIN_VIS = 0.4
_CACHE_S = 0.12          # ~8 Hz head loop; one pose inference per cache window

_LOCK = threading.Lock()
_LANDMARKER = None
_MP = None
_FAILED = False          # latched when MediaPipe cannot run -> Haar fallback
_CACHE = {"at": 0.0, "value": None}


def _load_landmarker():
    """Lazily build a VIDEO-mode landmarker once, with a hard failure latch."""
    global _LANDMARKER, _MP, _FAILED
    if _LANDMARKER is not None:
        return _LANDMARKER
    if _FAILED or not os.path.exists(MODEL):
        return None
    try:
        import mediapipe as mp
        from mediapipe.tasks import python
        from mediapipe.tasks.python import vision

        opts = vision.PoseLandmarkerOptions(
            base_options=python.BaseOptions(model_asset_path=MODEL),
            running_mode=vision.RunningMode.VIDEO,
            num_poses=1,
            min_pose_detection_confidence=0.45,
            min_pose_presence_confidence=0.45,
            min_tracking_confidence=0.45,
        )
        _LANDMARKER = vision.PoseLandmarker.create_from_options(opts)
        _MP = mp
        return _LANDMARKER
    except Exception:
        # Any import/model/runtime problem: fall back rather than crash the
        # whole tracker. The Haar path still provides head-only behaviour.
        _FAILED = True
        return None


def grab(timeout=1.5):
    """Return (bgr, depth_m, fx, cx) or None from the head camera npz."""
    try:
        r = requests.get(f"{CAMERA}/snapshot/head_npz", timeout=timeout)
        r.raise_for_status()
        d = np.load(io.BytesIO(r.content))
        img = cv2.imdecode(d["color_jpeg"], cv2.IMREAD_COLOR)
        depth = d["depth"].astype(np.float32) * float(d["depth_scale"])
        return img, depth, float(d["fx"]), float(d["cx"])
    except Exception:
        return None


def _depth_at(depth, u, v, radius=8):
    if depth is None:
        return None
    h, w = depth.shape[:2]
    x0, x1 = max(0, int(u) - radius), min(w, int(u) + radius + 1)
    y0, y1 = max(0, int(v) - radius), min(h, int(v) + radius + 1)
    if x1 <= x0 or y1 <= y0:
        return None
    patch = depth[y0:y1, x0:x1]
    patch = patch[np.isfinite(patch) & (patch > 0.15) & (patch < 9.0)]
    if patch.size < 5:
        return None
    return float(np.median(patch))


def map_landmarks(lms, depth, w, h):
    """Pure mapping from pose landmarks to the head_track contract.

    Kept free of I/O so the offline harness can feed synthetic landmarks and
    lock the aim-point, box and distance behaviour without a camera.
    """
    def px(i):
        p = lms[i]
        if getattr(p, "visibility", 0.0) < _MIN_VIS:
            return None
        return np.array([p.x * w, p.y * h], dtype=float)

    torso = [p for p in (px(i) for i in _TORSO_IDS) if p is not None]
    shoulders = [p for p in (px(i) for i in _SHOULDER_IDS) if p is not None]

    if len(torso) >= 2:
        center = np.mean(torso, axis=0)
    else:
        nose = px(_NOSE_ID)
        if nose is None:
            return {"present": False, "person_no_face": False,
                    "width": w, "height": h}
        center = nose

    if len(shoulders) == 2:
        span = float(np.linalg.norm(shoulders[0] - shoulders[1]))
        box_w = float(np.clip(span * 1.1, 40, 0.6 * w))
    else:
        box_w = 0.18 * w
    box_h = box_w
    x = float(center[0] - box_w / 2.0)
    y = float(center[1] - box_h / 2.0)

    dist = _depth_at(depth, center[0], center[1])
    return {
        "present": True,
        "face": {"x": int(x), "y": int(y), "w": int(box_w), "h": int(box_h),
                 "distance_m": (round(dist, 2) if dist is not None else None)},
        "width": w, "height": h,
        "detector": "pose",
    }


def _pose_result(img, depth, w, h):
    """Run pose and map the tracked person onto head_track's contract."""
    lm = _load_landmarker()
    if lm is None or _MP is None:
        return None
    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    mp_img = _MP.Image(image_format=_MP.ImageFormat.SRGB, data=rgb)
    # VIDEO mode needs monotonic timestamps; ms resolution is enough at 8 Hz.
    ts = int(_now_ms())
    res = lm.detect_for_video(mp_img, ts)
    if not getattr(res, "pose_landmarks", None):
        return {"present": False, "person_no_face": False,
                "width": w, "height": h}
    return map_landmarks(res.pose_landmarks[0], depth, w, h)


def _now_ms():
    return time.monotonic() * 1000.0


def analyse_once():
    got = grab()
    if got is None:
        return None
    img, depth, fx, cx = got
    h, w = img.shape[:2]
    result = _pose_result(img, depth, w, h)
    if result is not None:
        return result
    # Fallback: Haar frontal-face path (head-only, loses turned/moving people).
    try:
        import vision_context
        fallback = vision_context.analyse_once(hog=False)
        if fallback is not None:
            fallback["detector"] = "haar"
        return fallback
    except Exception:
        return {"present": False, "person_no_face": False,
                "width": w, "height": h, "detector": "none"}


def state_fast():
    """Cached person state for the ~8 Hz head/follow loop."""
    now = time.time()
    with _LOCK:
        if _CACHE["value"] is not None and now - _CACHE["at"] < _CACHE_S:
            return _CACHE["value"]
        value = analyse_once()
        _CACHE.update(at=now, value=value)
    return value
