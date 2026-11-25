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

from .gait import CONNECTIONS, _fill_nan, _unproject, depth_patch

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


# ---------------------------------------------------------------------------
# Temporal gait events and metrics (P3)
# ---------------------------------------------------------------------------
def _episodes(mask):
    """Return ``[(start, end_inclusive), ...]`` for contiguous True runs."""
    idx = np.flatnonzero(np.asarray(mask, dtype=bool))
    if idx.size == 0:
        return []
    breaks = np.flatnonzero(np.diff(idx) > 1)
    starts = np.r_[idx[0], idx[breaks + 1]]
    ends = np.r_[idx[breaks], idx[-1]]
    return list(zip(starts.tolist(), ends.tolist()))


def _debounce(mask, min_len):
    """Flip runs shorter than ``min_len`` frames (removes contact chatter)."""
    mask = np.asarray(mask, dtype=bool)
    if min_len <= 1 or mask.size == 0:
        return mask.copy()
    out = mask.copy()
    for start, end in _episodes(out):
        if (end - start + 1) < min_len:
            out[start:end + 1] = not out[start]
    # Also collapse short gaps between two True runs.
    for start, end in _episodes(~out):
        if 0 < start and end < out.size - 1 and \
                out[start - 1] and out[end + 1] and (end - start + 1) < min_len:
            out[start:end + 1] = True
    return out


def _stance_mask(height, contact_height, release_height, min_len):
    """Hysteresis stance detector from foot height above the ground.

    A foot is in stance below ``contact_height`` and stays there until it
    rises past ``release_height``, which suppresses threshold flicker from
    millimetre depth noise. Missing samples carry the previous state.
    """
    h = _fill_nan(height)
    mask = np.zeros(h.size, bool)
    state = False
    started = False
    for i in range(h.size):
        hv = h[i]
        if not np.isfinite(hv):
            mask[i] = state
            continue
        if not started:
            state = bool(hv < contact_height)
            started = True
        elif state and hv > release_height:
            state = False
        elif (not state) and hv < contact_height:
            state = True
        mask[i] = state
    return _debounce(mask, min_len)


def _detrended_std(x, t):
    """Std of a signal after removing its linear trend (isolates sway)."""
    x = np.asarray(x, dtype=float)
    t = np.asarray(t, dtype=float)
    ok = np.isfinite(x) & np.isfinite(t)
    x, t = x[ok], t[ok]
    if x.size < 3 or float(np.ptp(t)) < 1e-6:
        return float(np.std(x)) if x.size else None
    coef = np.polyfit(t, x, 1)
    return float(np.std(x - np.polyval(coef, t)))


def _mean_or_none(values, ndigits=3):
    if not values:
        return None
    return round(float(np.mean(values)), ndigits)


def analyze_3d(series, duration=None, fps=None, contact_height=0.04,
               release_height=0.065, min_dwell_s=0.1):
    """Ground-relative 3D gait events and metrics for one capture.

    ``series`` is a list of per-frame dicts shaped like
    :func:`frame_pose` outputs (or a slim equivalent): each needs
    ``joints_ground`` with ``la``/``ra`` (ground-frame ``(right, up, fwd)``
    metres, ``up`` = height above the floor), optionally ``com_ground``,
    ``trunk_lean_3d_deg`` and ``t``.

    The walking direction is estimated from the observed CoM travel (falling
    back to a contact PCA, then the camera forward axis), so step/stride
    lengths and speed are measured along the real path rather than assuming
    the camera axis. Feet are classified stance/swing by height hysteresis;
    contacts become step/stride events. Everything degrades to ``None`` plus
    ``sufficient=False`` / ``fallback_2d=True`` when the walk is too short or
    too occluded, so the caller can keep the 2D result.
    """
    if not series:
        return None
    n = len(series)
    ts = np.array([s.get("t", np.nan) for s in series], dtype=float)
    uniform = bool(np.isfinite(ts).all() and n > 2 and ts[-1] > ts[0])
    if uniform:
        t = ts
        span = float(ts[-1] - ts[0])
        fps_eff = (n - 1) / max(span, 1e-6)
    else:
        fps_eff = float(fps) if fps else 10.0
        t = np.arange(n) / max(fps_eff, 1e-6)
        span = float(duration) if duration else float(t[-1] - t[0] if n > 1 else 0.0)

    def _vec(value):
        if value is None:
            return None
        a = np.asarray(value, dtype=float)
        if a.shape[0] < 3 or not np.isfinite(a).all():
            return None
        return a

    feet = {}
    for name in ("la", "ra"):
        arr = np.full((n, 3), np.nan)
        for i, s in enumerate(series):
            jg = s.get("joints_ground") or {}
            p = _vec(jg.get(name))
            if p is not None:
                arr[i] = p
        feet[name] = arr

    com = np.full((n, 3), np.nan)
    for i, s in enumerate(series):
        c = _vec(s.get("com_ground"))
        if c is None:
            jg = s.get("joints_ground") or {}
            hips = [_vec(jg.get(k)) for k in ("lh", "rh")]
            hips = [h for h in hips if h is not None]
            if hips:
                c = np.mean(hips, axis=0)
        if c is not None:
            com[i] = c

    valid_foot = {k: np.isfinite(v[:, 1]) & np.isfinite(v[:, 2])
                  for k, v in feet.items()}
    valid_com = np.isfinite(com[:, 0]) & np.isfinite(com[:, 2])

    # -- walking direction ------------------------------------------------
    direction = np.array([0.0, 1.0])
    dir_basis = "camera_fwd"
    c2 = com[valid_com][:, [0, 2]]
    if c2.shape[0] >= 2:
        net = c2[-1] - c2[0]
        nn = float(np.linalg.norm(net))
        if nn > 0.30:
            direction = net / nn
            dir_basis = "com_displacement"
        elif c2.shape[0] >= 4:
            centred = c2 - c2.mean(axis=0)
            _, vecs = np.linalg.eigh(centred.T @ centred)
            axis = vecs[:, -1]
            direction = axis / max(np.linalg.norm(axis), 1e-9)
            dir_basis = "com_pca"

    def along(r, f):
        return r * direction[0] + f * direction[1]

    def lateral(r, f):
        return -r * direction[1] + f * direction[0]

    # -- stance masks and contacts ----------------------------------------
    min_len = max(1, int(round(min_dwell_s * fps_eff)))
    stance = {name: _stance_mask(feet[name][:, 1], contact_height,
                                 release_height, min_len)
              for name in ("la", "ra")}

    contacts = []  # (time, foot, along-position)
    for name in ("la", "ra"):
        s_along = along(feet[name][:, 0], feet[name][:, 2])
        for start, _end in _episodes(stance[name] & valid_foot[name]):
            if np.isfinite(s_along[start]) and np.isfinite(t[start]):
                contacts.append((float(t[start]), name, float(s_along[start])))
    contacts.sort(key=lambda c: c[0])

    step_lengths = []
    for i in range(1, len(contacts)):
        if contacts[i][1] != contacts[i - 1][1]:
            d = abs(contacts[i][2] - contacts[i - 1][2])
            if d > 1e-6:
                step_lengths.append(d)
    per_foot = {}
    for _tt, name, pos in contacts:
        per_foot.setdefault(name, []).append(pos)
    stride_lengths = []
    for positions in per_foot.values():
        for i in range(1, len(positions)):
            d = abs(positions[i] - positions[i - 1])
            if d > 1e-6:
                stride_lengths.append(d)

    # -- base of support (stride width) -----------------------------------
    both = stance["la"] & stance["ra"] & valid_foot["la"] & valid_foot["ra"]
    widths = []
    for i in np.flatnonzero(both):
        dr = feet["la"][i, 0] - feet["ra"][i, 0]
        df = feet["la"][i, 2] - feet["ra"][i, 2]
        w = abs(lateral(dr, df))
        if np.isfinite(w):
            widths.append(w)

    # -- swing clearance and phase durations ------------------------------
    clearances = []
    stance_durs, swing_durs = [], []
    for name in ("la", "ra"):
        for start, end in _episodes((~stance[name]) & valid_foot[name]):
            hs = feet[name][start:end + 1, 1]
            hs = hs[np.isfinite(hs)]
            if hs.size:
                clearances.append(float(hs.max()))
            swing_durs.append(float(t[end] - t[start]))
        for start, end in _episodes(stance[name] & valid_foot[name]):
            stance_durs.append(float(t[end] - t[start]))

    valid_both = valid_foot["la"] & valid_foot["ra"]
    n_both = int(valid_both.sum())
    double_support_pct = (100.0 * float((stance["la"] & stance["ra"]
                                         & valid_both).sum()) / n_both
                          if n_both else None)

    # -- centre-of-mass travel and sway -----------------------------------
    com_metrics = {}
    if int(valid_com.sum()) >= 3:
        cv = com[valid_com]
        tv = t[valid_com]
        up = cv[:, 1]
        ml = lateral(cv[:, 0], cv[:, 2])
        ap = along(cv[:, 0], cv[:, 2])
        horizontal = cv[:, [0, 2]]
        displacement = float(np.linalg.norm(horizontal[-1] - horizontal[0]))
        path_len = float(np.sum(np.linalg.norm(np.diff(horizontal, axis=0),
                                               axis=1)))
        com_metrics = {
            "com_excursion_vertical_m": round(
                float(np.percentile(up, 95) - np.percentile(up, 5)), 3),
            "com_sway_ml_m": round(_detrended_std(ml, tv) or 0.0, 3),
            "com_sway_ap_m": round(_detrended_std(ap, tv) or 0.0, 3),
            "displacement_m": round(displacement, 3),
            "path_length_m": round(path_len, 3),
            "gait_speed_mps": (round(displacement / span, 3)
                               if span > 0 else None),
        }

    leans = np.array([s.get("trunk_lean_3d_deg", np.nan) for s in series],
                     dtype=float)
    leans = leans[np.isfinite(leans)]

    sufficient = bool(len(contacts) >= 4 and int(valid_com.sum()) >= 10
                      and span > 0.5)
    out = {
        "frames": n,
        "valid_frames": int(valid_com.sum()),
        "coverage": round(float(valid_com.sum()) / n, 2),
        "duration_s": round(span, 2),
        "sufficient": sufficient,
        "fallback_2d": not sufficient,
        "basis": "ground_frame",
        "walk_dir": [round(float(direction[0]), 3),
                     round(float(direction[1]), 3)],
        "walk_dir_basis": dir_basis,
        "contact_height_m": float(contact_height),
        "step_count": len(contacts),
        "cadence_spm": (round(len(contacts) / span * 60.0, 1)
                        if span > 0 else None),
        "step_length_3d_m": _mean_or_none(step_lengths),
        "stride_length_3d_m": _mean_or_none(stride_lengths),
        "stride_width_m": _mean_or_none(widths),
        "foot_clearance_m": _mean_or_none(clearances),
        "foot_clearance_max_m": (round(max(clearances), 3)
                                 if clearances else None),
        "stance_s": _mean_or_none(stance_durs),
        "swing_s": _mean_or_none(swing_durs),
        "double_support_pct": (round(double_support_pct, 1)
                               if double_support_pct is not None else None),
        "trunk_lean_3d_deg": (round(float(np.mean(leans)), 1)
                              if leans.size else None),
        "trunk_lean_3d_std_deg": (round(float(np.std(leans)), 1)
                                  if leans.size else None),
    }
    out.update(com_metrics)
    return out
