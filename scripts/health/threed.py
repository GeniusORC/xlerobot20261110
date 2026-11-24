#!/usr/bin/env python3
"""Ground-relative 3D skeleton, reference frame and centre of mass.

P2 of the dense-3D gait upgrade. :mod:`health.pointcloud` turns the aligned
depth frame into a metric cloud and fits the ground; this module lifts the
MediaPipe 2D landmarks into that cloud, builds a **ground-relative** body
frame, and estimates the centre of mass (CoM) so later phases can compute
3D gait events, joint angles and the non-clinical fall-risk index.

Coordinate conventions (kept identical to :mod:`health.gait`):

* camera frame: OpenCV axes, +X right, +Y down, +Z forward, metres;
* the ground normal from :func:`pointcloud.orient_ground_normal` points
  **upward** and is the vertical axis of the ground frame;
* the ground frame is right-handed with ``fwd = up x right`` (same sign
  convention as ``gait.add_depth``), so measurements are invariant to head
  pan/tilt and base motion.

Everything here is pure numpy/scipy and degrades gracefully: missing joints
or an unusable cloud yield ``None``/NaN plus coverage flags instead of
raising, which lets the capture loop fall back to the 2D pipeline.
"""
from __future__ import annotations

import numpy as np

from .gait import CONNECTIONS, _unproject, depth_patch

# MediaPipe pose indices used by the 3D skeleton, keyed with the same short
# names as gait.extract plus a nose reference.
JOINT_IDX = {
    "nose": 0,
    "ls": 11, "rs": 12, "le": 13, "re": 14, "lw": 15, "rw": 16,
    "lh": 23, "rh": 24, "lk": 25, "rk": 26, "la": 27, "ra": 28,
}

# Relative segment mass fractions (Dempster-style, simplified) used to combine
# joint positions into a whole-body centre of mass. Values are renormalised
# over the joints that are actually observed, so partial skeletons still work.
COM_WEIGHTS = {
    "nose": 0.08,
    "ls": 0.06, "rs": 0.06,
    "le": 0.03, "re": 0.03, "lw": 0.02, "rw": 0.02,
    "lh": 0.12, "rh": 0.12,
    "lk": 0.08, "rk": 0.08, "la": 0.10, "ra": 0.10,
}

# Joints that must be present for a usable lower-body / trunk skeleton.
REQUIRED_JOINTS = ("ls", "rs", "lh", "rh", "lk", "rk", "la", "ra")


def _as_pixel(value, width, height):
    """Accept either a normalised landmark or a pixel (u, v) array."""
    if value is None:
        return None
    arr = np.asarray(value, dtype=float)
    if arr.shape[0] < 2:
        return None
    # Normalised MediaPipe landmarks live in [0, 1].
    if np.all(np.abs(arr[:2]) <= 1.5):
        return float(arr[0] * width), float(arr[1] * height)
    return float(arr[0]), float(arr[1])


def joints_3d(landmarks, depth, K, cloud_xyz=None, scale=0.001,
              width=None, height=None, radius_px=6, match_radius_m=0.06):
    """Lift 2D landmarks to camera-frame 3D points using metric depth.

    Each joint is first unprojected from the median depth in a small window
    (the same robust estimate as :func:`gait.depth_patch`). When a dense cloud
    is supplied, the nearest cloud point within ``match_radius_m`` refines the
    position, which suppresses single-pixel depth noise at the silhouette.

    Parameters
    ----------
    landmarks: dict ``name -> (u, v) pixels`` or normalised ``(x, y)``; a
               missing/``None`` entry simply produces no joint.
    depth/K/scale: aligned uint16 depth, intrinsics and metres-per-unit.
    cloud_xyz: optional dense cloud ``(N, 3)`` for nearest-point refinement.
    width/height: required only when landmarks are normalised.
    radius_px: window for the median depth estimate.
    match_radius_m: 3D radius for accepting a cloud refinement.

    Returns
    -------
    dict ``name -> [x, y, z]`` (camera frame, metres); joints without valid
    depth are omitted.
    """
    if depth is None or K is None:
        return {}
    fx, fy, cx, cy = K
    h_img, w_img = depth.shape[:2]
    width = width or w_img
    height = height or h_img
    tree = None
    cloud = None
    if cloud_xyz is not None and len(cloud_xyz) >= 1:
        from scipy.spatial import cKDTree
        cloud = np.asarray(cloud_xyz, dtype=np.float64)
        tree = cKDTree(cloud)

    out = {}
    for name, value in landmarks.items():
        px = _as_pixel(value, width, height)
        if px is None:
            continue
        u, v = px
        if not (0 <= int(u) < w_img and 0 <= int(v) < h_img):
            continue
        z = depth_patch(depth, u, v, radius=radius_px, scale=scale)
        if not np.isfinite(z):
            continue
        est = _unproject(u, v, z, K)
        if tree is not None:
            dist, idx = tree.query(est, k=1)
            if np.isfinite(dist) and dist <= match_radius_m:
                est = cloud[idx]
        out[name] = np.asarray(est, dtype=np.float64)
    return out


def angle3d(a, b, c):
    """Interior angle (degrees) at joint ``b`` between ``a-b-c`` in 3D."""
    if a is None or b is None or c is None:
        return float("nan")
    a, b, c = np.asarray(a, float), np.asarray(b, float), np.asarray(c, float)
    v1, v2 = a - b, c - b
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-6 or n2 < 1e-6:
        return float("nan")
    cosv = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
    return float(np.degrees(np.arccos(cosv)))


def build_ground_frame(ground, fwd_hint=None, right_hint=None):
    """Right-handed ground-relative frame from a fitted ground plane.

    Returns a dict with unit axes ``up`` (the ground normal), ``right`` and
    ``fwd`` (``fwd = up x right``), all in the camera frame, plus the plane
    offset ``d``. ``up`` is guaranteed upward; the horizontal axes are chosen
    from an optional body-facing hint, else the camera's horizontal plane.
    """
    if not ground or ground.get("normal") is None:
        return None
    up = np.asarray(ground["normal"], dtype=np.float64)
    up = up / np.linalg.norm(up)
    if up[1] > 0:  # defensive: keep the normal pointing away from the floor
        up = -up

    # Horizontal reference: prefer a body-derived facing/right hint, else the
    # camera X axis projected onto the ground plane.
    ref = right_hint
    if ref is None and fwd_hint is not None:
        ref = np.cross(up, np.asarray(fwd_hint, dtype=np.float64))
    if ref is None:
        ref = np.array([1.0, 0.0, 0.0])
    ref = np.asarray(ref, dtype=np.float64)
    right = ref - np.dot(ref, up) * up
    n_right = np.linalg.norm(right)
    if n_right < 1e-6:  # hint was vertical; fall back to camera X
        ref = np.array([1.0, 0.0, 0.0])
        right = ref - np.dot(ref, up) * up
        n_right = np.linalg.norm(right)
        if n_right < 1e-6:
            return None
    right = right / n_right
    fwd = np.cross(up, right)
    fwd = fwd / np.linalg.norm(fwd)
    return {"up": up, "right": right, "fwd": fwd,
            "d": float(ground.get("d", 0.0))}


def to_ground_frame(point, frame):
    """Express a camera-frame point as (right, vertical-up, fwd) metres."""
    if point is None or frame is None:
        return None
    p = np.asarray(point, dtype=np.float64)
    return np.array([np.dot(p, frame["right"]),
                     np.dot(p, frame["up"]) + frame["d"],
                     np.dot(p, frame["fwd"])], dtype=np.float64)


def estimate_com(joints):
    """Weighted whole-body centre of mass from observed 3D joints.

    Weights are renormalised over the joints present. Returns ``None`` when no
    weighted joint is available, so callers can flag low coverage rather than
    invent a CoM.
    """
    pts, wts = [], []
    for name, w in COM_WEIGHTS.items():
        p = joints.get(name)
        if p is not None and np.all(np.isfinite(p)):
            pts.append(np.asarray(p, dtype=np.float64))
            wts.append(float(w))
    if not pts:
        return None
    pts = np.asarray(pts, dtype=np.float64)
    wts = np.asarray(wts, dtype=np.float64)
    wts = wts / wts.sum()
    return (pts * wts[:, None]).sum(axis=0)


def frame_pose(joints, ground, fwd_hint=None, right_hint=None):
    """Build one frame's ground-relative pose bundle.

    Combines the ground frame, each joint expressed in that frame, the CoM
    (camera and ground frame), joint coverage and key 3D joint angles. Returns
    ``None`` when the ground or required joints are missing — the signal the
    capture loop uses to fall back to 2D.
    """
    frame = build_ground_frame(ground, fwd_hint=fwd_hint,
                               right_hint=right_hint)
    if frame is None:
        return None
    have = [k for k in REQUIRED_JOINTS
            if k in joints and np.all(np.isfinite(joints[k]))]
    coverage = len(have) / float(len(REQUIRED_JOINTS))
    if coverage < 0.75:  # need at least 6 of the 8 core joints
        return None

    ground_joints = {name: to_ground_frame(p, frame)
                     for name, p in joints.items()
                     if p is not None and np.all(np.isfinite(p))}
    com = estimate_com(joints)
    com_ground = to_ground_frame(com, frame) if com is not None else None

    def J(name):
        return joints.get(name)

    angles = {
        "knee_3d_l": angle3d(J("lh"), J("lk"), J("la")),
        "knee_3d_r": angle3d(J("rh"), J("rk"), J("ra")),
        "hip_3d_l": angle3d(J("ls"), J("lh"), J("lk")),
        "hip_3d_r": angle3d(J("rs"), J("rh"), J("rk")),
    }
    # Trunk lean: angle between the shoulder->hip reversed axis and ground up.
    lean = float("nan")
    sh = [j for j in (J("ls"), J("rs")) if j is not None]
    hp = [j for j in (J("lh"), J("rh")) if j is not None]
    if sh and hp:
        trunk = np.mean(sh, axis=0) - np.mean(hp, axis=0)
        n_trunk = np.linalg.norm(trunk)
        if n_trunk > 1e-6:
            cosv = float(np.clip(
                np.dot(trunk / n_trunk, frame["up"]), -1, 1))
            lean = float(np.degrees(np.arccos(cosv)))
    return {
        "frame": frame,
        "joints_cam": dict(joints),
        "joints_ground": ground_joints,
        "com_cam": com,
        "com_ground": com_ground,
        "coverage": float(coverage),
        "angles": angles,
        "trunk_lean_3d_deg": lean,
        "connections": CONNECTIONS,
        "joint_idx": JOINT_IDX,
    }
