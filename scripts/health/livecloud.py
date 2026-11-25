#!/usr/bin/env python3
"""On-demand point cloud for the browser's live 3D preview.

The station already back-projects depth for every captured frame, but the UI
only exposed a 2D MJPEG stream plus post-session 3D artifacts. This module
serves one downsampled body cloud per HTTP request so ``views.HTML`` can draw a
live WebGL viewport without any external JavaScript library.

Design constraints:

* **Display only.** The preview is throttled, downsampled and never persisted;
  it must not be read as the validated capture metrics. The UI labels it as a
  preview and keeps the "not a diagnosis" wording.
* **Bounded cost.** ~5 fps, at most ``MAX_POINTS`` points, and one shared cache
  so several browser tabs cannot multiply the load on camera_web.
* **Offline.** Reuses :mod:`health.pointcloud` / :mod:`health.threed`; no new
  dependency and no CDN.
* **Graceful.** Missing depth, missing ground or an empty body all return
  ``ok: False`` (or a camera-frame cloud) with a readable Chinese message
  instead of raising.

The payload is ``float32`` little-endian XYZ in *display* coordinates:

* ground frame when a floor plane was fitted: ``x`` right, ``y`` height above
  the floor (grid at ``y = 0``), ``z`` forward, centred on the body;
* camera frame otherwise: ``y`` up and the lowest point at ``y = 0``, so the
  page can still draw the cloud but hides the floor grid.
"""
from __future__ import annotations

import base64
import threading
import time

import numpy as np

from . import pointcloud, source, state, threed

MAX_POINTS = 6000
MIN_INTERVAL = 0.18  # seconds between two real camera reads (~5.5 fps)

_LOCK = threading.Lock()
_CACHE = {"ts": 0.0, "payload": None}


def _error(message):
    return {"ok": False, "ts": round(time.time(), 3), "error": message}


def reset_cache():
    """Drop the cached payload (tests and source changes)."""
    _CACHE["ts"] = 0.0
    _CACHE["payload"] = None


def display_cloud(body, ground, max_points=MAX_POINTS):
    """Convert a camera-frame body cloud to display coordinates.

    Returns ``(points, mode)`` where ``mode`` is ``"ground"`` when the fitted
    floor was used and ``"camera"`` otherwise. The cloud is voxel-downsampled,
    capped to ``max_points`` and centred horizontally on the body so the
    browser can orbit around it.
    """
    xyz = np.asarray(body, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[0] == 0 or xyz.shape[1] != 3:
        return np.zeros((0, 3), np.float32), "camera"

    frame = threed.build_ground_frame(ground) if ground is not None else None
    if frame is not None:
        disp = np.column_stack([
            xyz @ frame["right"],
            xyz @ frame["up"] + float(frame["d"]),
            xyz @ frame["fwd"],
        ])
        mode = "ground"
    else:
        # OpenCV camera axes (+X right, +Y down, +Z forward) -> viewer axes
        # (+X right, +Y up, +Z toward the viewer).
        disp = np.column_stack([xyz[:, 0], -xyz[:, 1], -xyz[:, 2]])
        mode = "camera"

    disp = pointcloud.downsample(disp, voxel=0.03).astype(np.float64)
    if disp.shape[0] == 0:
        return np.zeros((0, 3), np.float32), mode
    if disp.shape[0] > int(max_points):
        idx = np.linspace(0, disp.shape[0] - 1, int(max_points)).astype(int)
        disp = disp[idx]

    # Centre on the body; ground mode keeps absolute height so y = 0 is floor.
    disp[:, 0] -= float(np.median(disp[:, 0]))
    disp[:, 2] -= float(np.median(disp[:, 2]))
    if mode == "camera":
        disp[:, 1] -= float(disp[:, 1].min())
    return np.ascontiguousarray(disp, dtype="<f4"), mode


def encode_payload(points, mode, meta=None):
    """Pack ``points`` as base64 float32le plus JSON metadata."""
    pts = np.ascontiguousarray(points, dtype="<f4")
    payload = {
        "ok": True,
        "ts": round(time.time(), 3),
        "count": int(pts.shape[0]),
        "frame": mode,
        "dtype": "float32le",
        "points": base64.b64encode(pts.tobytes()).decode("ascii"),
    }
    if meta:
        payload.update(meta)
    return payload


def _isolate_main_cluster(body, ground, radius=1.1, min_points=20):
    """Keep the main person-sized cluster around the body centroid.

    The preview has no MediaPipe centroid seed (unlike the capture loop), so a
    plain height/depth-band segmentation also catches desks or other people at
    body height. Restricting to a lateral/forward radius around the median body
    position mirrors the capture loop's ``centroid_radius`` constraint. Falls
    back to the original cloud when the filter would leave too few points.
    """
    xyz = np.asarray(body, dtype=np.float64)
    if xyz.shape[0] < min_points:
        return xyz.astype(np.float32)
    frame = threed.build_ground_frame(ground)
    if frame is None:
        return xyz.astype(np.float32)
    g = np.column_stack([
        xyz @ frame["right"],
        xyz @ frame["up"] + float(frame["d"]),
        xyz @ frame["fwd"],
    ])
    centre = np.median(g[:, [0, 2]], axis=0)
    dist = np.linalg.norm(g[:, [0, 2]] - centre, axis=1)
    keep = dist <= float(radius)
    if keep.sum() < min_points:
        return xyz.astype(np.float32)
    return xyz[keep].astype(np.float32)


def build(max_points=MAX_POINTS, stride=5):
    """Read one depth snapshot and return a display-ready payload."""
    src = source.Source(state.STATE.get("source") or state.DEFAULT_SOURCE,
                        depth=True)
    src.read()
    depth, K = src.read_depth()
    if depth is None or K is None:
        return _error("深度不可用：请检查头部相机与采集源")
    cloud = pointcloud.depth_to_xyz(depth, K, scale=src.depth_scale,
                                    stride=max(1, int(stride)))
    xyz = cloud["xyz"]
    if xyz.shape[0] < 30:
        return _error("深度帧有效点太少，请让老人站到 2–3 米处")

    fit = pointcloud.fit_ground(xyz)
    usable = (fit.get("normal") is not None
              and float(fit.get("inlier_ratio") or 0.0) >= 0.20)
    ground = fit if usable else None

    body = np.zeros((0, 3), np.float32)
    coverage = 0.0
    if ground is not None:
        seg = pointcloud.segment_body(
            xyz, ground, depth_band=(0.5, 4.5), height_band=(0.05, 2.0),
            min_points=20)
        body = _isolate_main_cluster(seg["body"], ground)
        coverage = float(seg.get("coverage") or 0.0)
    if body.shape[0] < 20:
        # No person (or no usable ground): show the nearby scene instead of an
        # empty viewport, still capped and labelled by its coordinate frame.
        near = xyz[(xyz[:, 2] > 0.4) & (xyz[:, 2] < 5.0)]
        if near.shape[0] < 20:
            return _error("没有检测到人体点云，请站到相机前")
        body = near

    points, mode = display_cloud(body, ground, max_points=max_points)
    if points.shape[0] == 0:
        return _error("点云为空")
    return encode_payload(points, mode, {
        "backend": pointcloud.BACKEND,
        "body_coverage": round(coverage, 3),
        "ground_inlier_ratio": (round(float(fit.get("inlier_ratio") or 0.0), 3)
                                if ground is not None else 0.0),
        "moving": bool(state.STATE.get("track") or state.STATE.get("follow")),
        "source": state.STATE.get("source") or state.DEFAULT_SOURCE,
    })


def snapshot(max_points=MAX_POINTS, stride=5, min_interval=MIN_INTERVAL):
    """Throttled, lock-guarded payload for ``/api/cloud/live``.

    Fresh enough requests share the cached payload; a request that arrives
    while another one is reading the camera gets the previous frame (or a
    ``busy`` message) instead of piling up threads.
    """
    cached = _CACHE["payload"]
    now = time.time()
    if cached is not None and now - _CACHE["ts"] < float(min_interval):
        return cached
    if not _LOCK.acquire(blocking=False):
        return cached if cached is not None else {
            "ok": False, "ts": round(now, 3), "error": "正在生成点云，请稍后"}
    try:
        payload = build(max_points=max_points, stride=stride)
    except Exception as e:  # never let a preview bug break the capture UI
        payload = _error(f"点云生成失败：{type(e).__name__}: {e}")
    finally:
        _LOCK.release()
    _CACHE["ts"] = time.time()
    _CACHE["payload"] = payload
    return payload
