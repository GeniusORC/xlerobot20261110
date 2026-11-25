#!/usr/bin/env python3
"""Pure gait/posture geometry and analysis for the fixed health station.

This module deliberately has no Flask, camera, database or robot imports: every
function takes arrays/landmarks and returns numbers or plain dicts, so the full
measurement pipeline is unit-testable offline (see experiments/test_harness.py).
The web service, desktop-free app and hardware tests all import from here.

Not a medical diagnosis: thresholds in ``make_report`` live in store.py and are
framed as screening/trend observations only.
"""
import numpy as np
from scipy.signal import find_peaks

import cv2
import matplotlib

matplotlib.use("Agg")  # headless server: render to PNG without a display
import matplotlib.pyplot as plt


CONNECTIONS = [
    (11, 12), (11, 13), (13, 15), (12, 14), (14, 16),
    (11, 23), (12, 24), (23, 24), (23, 25), (25, 27),
    (24, 26), (26, 28), (27, 29), (29, 31), (28, 30), (30, 32),
    (27, 31), (28, 32),
]



def point(lms, idx, w, h, min_vis=0.3):
    p = lms[idx]
    if p.visibility < min_vis:
        return None
    return np.array([p.x * w, p.y * h], dtype=float)


def angle(a, b, c):
    if a is None or b is None or c is None:
        return np.nan
    v1, v2 = a - b, c - b
    n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
    if n1 < 1e-6 or n2 < 1e-6:
        return np.nan
    cosv = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
    return float(np.degrees(np.arccos(cosv)))


def extract(lms, w, h):
    idx = {
        "LS": 11, "RS": 12, "LH": 23, "RH": 24,
        "LK": 25, "RK": 26, "LA": 27, "RA": 28,
        "LE": 13, "RE": 14, "LW": 15, "RW": 16,
    }
    p = {k: point(lms, i, w, h) for k, i in idx.items()}
    need = ("LS", "RS", "LH", "RH", "LK", "RK", "LA", "RA")
    if any(p[k] is None for k in need):
        return None
    # Reject partial bodies: head/torso close-ups often produce hallucinated
    # leg landmarks outside the frame, which would create fake gait numbers.
    for k in need:
        lm = lms[idx[k]]
        if not (0.01 < lm.x < 0.99 and 0.01 < lm.y < 0.99):
            return None
    shoulder_w = float(np.linalg.norm(p["LS"] - p["RS"]))
    if shoulder_w < 15:
        return None
    hip_mid = (p["LH"] + p["RH"]) / 2.0
    sh_mid = (p["LS"] + p["RS"]) / 2.0
    trunk = float(np.degrees(np.arctan2(sh_mid[0] - hip_mid[0], hip_mid[1] - sh_mid[1])))
    return {
        "knee_l": angle(p["LH"], p["LK"], p["LA"]),
        "knee_r": angle(p["RH"], p["RK"], p["RA"]),
        "hip_l": angle(p["LS"], p["LH"], p["LK"]),
        "hip_r": angle(p["RS"], p["RH"], p["RK"]),
        "trunk": trunk,
        "ankle_lx": float(p["LA"][0] / shoulder_w),
        "ankle_rx": float(p["RA"][0] / shoulder_w),
        "ankle_ly": float(p["LA"][1] / h),
        "ankle_ry": float(p["RA"][1] / h),
        "hip_x": float(hip_mid[0] / shoulder_w),
        "shoulder_w": shoulder_w,
        # Pixel positions kept for metric depth sampling (not stored in DB).
        "px_hip": hip_mid,
        "px_ankle_l": p["LA"],
        "px_ankle_r": p["RA"],
        "px_ls": p["LS"],
        "px_rs": p["RS"],
        "px_lh": p["LH"],
        "px_rh": p["RH"],
        # Extra joints keep the dense-3D skeleton complete (knees/arms) without
        # changing the 2D metrics, which only read the keys above.
        "px_lk": p["LK"],
        "px_rk": p["RK"],
        "px_le": p["LE"],
        "px_re": p["RE"],
        "px_lw": p["LW"],
        "px_rw": p["RW"],
        "px_nose": point(lms, 0, w, h, min_vis=0.3),
    }


def depth_patch(depth, u, v, radius=6, scale=0.001, lo=0.15, hi=9.0):
    """Median metric depth (metres) in a small window; NaN if unusable."""
    if depth is None:
        return float("nan")
    h, w = depth.shape[:2]
    x0, x1 = max(0, int(u) - radius), min(w, int(u) + radius + 1)
    y0, y1 = max(0, int(v) - radius), min(h, int(v) + radius + 1)
    if x1 <= x0 or y1 <= y0:
        return float("nan")
    patch = depth[y0:y1, x0:x1].astype(np.float32) * float(scale)
    patch = patch[(patch > lo) & (patch < hi)]
    if patch.size < 5:
        return float("nan")
    return float(np.median(patch))


def _unproject(u, v, z, K):
    """Pixel + metric depth -> 3D point in the camera frame (metres)."""
    fx, fy, cx, cy = K
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z], dtype=float)


def add_depth(row, depth, K, scale=0.001):
    """Attach metric depth features to one pose row.

    Two coordinate sets are produced:

    1. **Body frame** (preferred, robust to camera motion).  Shoulders, hips and
       ankles are unprojected to 3D with their own depth; the body's up and
       lateral axes give the facing direction ``fwd``; the foot excursion is
       ``(ankle - hip_mid) . fwd``.  Because both the foot vector and the axis
       live in the same camera frame, panning/tilting/driving the robot does
       not change this number.

    2. **Camera axis** (fallback).  Foot depth relative to the hip along the
       dominant camera axis.  Only valid when the camera is static.
    """
    fx, fy, cx, cy = K
    hip = row.get("px_hip")
    la = row.get("px_ankle_l")
    ra = row.get("px_ankle_r")
    if hip is None or la is None or ra is None:
        return row

    def dz(px, radius):
        return depth_patch(depth, px[0], px[1], radius=radius, scale=scale)

    z_hip = dz(hip, 10)
    z_l = dz(la, 5)
    z_r = dz(ra, 5)
    row["dist_m"] = z_hip
    row["hip_x_m"] = (float(hip[0]) - cx) * z_hip / fx
    row["foot_l_z"] = z_l
    row["foot_r_z"] = z_r
    row["foot_l_x"] = (float(la[0]) - cx) * z_l / fx
    row["foot_r_x"] = (float(ra[0]) - cx) * z_r / fx
    row["hip_z_m"] = z_hip

    # ---- body frame (camera-motion invariant) ---------------------------
    px = {k: row.get(f"px_{k}") for k in ("ls", "rs", "lh", "rh")}
    if any(v is None for v in px.values()) or not np.isfinite(z_hip):
        return row
    z_ls, z_rs = dz(px["ls"], 8), dz(px["rs"], 8)
    z_lh, z_rh = dz(px["lh"], 8), dz(px["rh"], 8)
    zs = {"ls": z_ls, "rs": z_rs, "lh": z_lh, "rh": z_rh}
    used_fallback = False
    for name, val in list(zs.items()):
        if not np.isfinite(val):
            zs[name] = z_hip
            used_fallback = True
    P = lambda pxk, z: _unproject(float(px[pxk][0]), float(px[pxk][1]), z, K)
    p_ls, p_rs = P("ls", zs["ls"]), P("rs", zs["rs"])
    p_lh, p_rh = P("lh", zs["lh"]), P("rh", zs["rh"])
    sh_mid = (p_ls + p_rs) / 2.0
    hip_mid = (p_lh + p_rh) / 2.0
    up = sh_mid - hip_mid
    n_up = np.linalg.norm(up)
    if n_up < 1e-3:
        return row
    up = up / n_up
    right = p_rs - p_ls
    right = right - np.dot(right, up) * up
    n_right = np.linalg.norm(right)
    if n_right < 1e-3:
        return row
    right = right / n_right
    fwd = np.cross(up, right)
    fwd = fwd - np.dot(fwd, up) * up
    n_fwd = np.linalg.norm(fwd)
    if n_fwd < 1e-3:
        return row
    fwd = fwd / n_fwd
    p_la = _unproject(float(la[0]), float(la[1]),
                      z_l if np.isfinite(z_l) else z_hip, K)
    p_ra = _unproject(float(ra[0]), float(ra[1]),
                      z_r if np.isfinite(z_r) else z_hip, K)
    row["bf_l"] = float(np.dot(p_la - hip_mid, fwd))
    row["bf_r"] = float(np.dot(p_ra - hip_mid, fwd))
    row["bf_valid"] = not used_fallback
    return row


def draw_overlay(frame, lms):
    h, w = frame.shape[:2]
    out = frame.copy()
    pts = []
    for p in lms:
        pts.append((int(p.x * w), int(p.y * h)) if p.visibility > 0.3 else None)
    for a, b in CONNECTIONS:
        if pts[a] is not None and pts[b] is not None:
            cv2.line(out, pts[a], pts[b], (0, 220, 0), 2)
    for pt in pts:
        if pt is not None:
            cv2.circle(out, pt, 3, (0, 255, 0), -1)
    return out


def _fill_nan(x):
    """Linear-interpolate NaNs so peak detection can run on sparse depth."""
    v = np.asarray(x, dtype=float)
    ok = np.isfinite(v)
    if ok.sum() < 3:
        return v
    idx = np.arange(v.size)
    return np.interp(idx, idx[ok], v[ok])


def analyze(series, duration, fps):
    if not series:
        return None
    def arr(key):
        return np.array([s.get(key, np.nan) for s in series], dtype=float)
    ts = np.array([s.get("t", np.nan) for s in series], dtype=float)
    uniform = (np.isfinite(ts).all() and len(series) > 2
               and ts[-1] - ts[0] > 0.5)
    t = ts if uniform else np.arange(len(series)) / max(fps, 1e-6)
    kL, kR = arr("knee_l"), arr("knee_r")
    hL, hR = arr("hip_l"), arr("hip_r")
    trunk = arr("trunk")
    aL, aR = arr("ankle_ly"), arr("ankle_ry")
    bf_l = arr("bf_l")
    bf_r = arr("bf_r")
    step_count = 0
    step_detector = "image_ankle_y"
    min_gap = max(3, int(0.35 * fps))
    # Preferred: feet swing forward/backwards in the body frame. Because the
    # body frame travels with the person, this keeps working when the head or
    # the base moves during the capture.
    if np.isfinite(bf_l).sum() >= 8 and np.isfinite(bf_r).sum() >= 8:
        step_detector = "depth_body_frame"
        # Frames can be dropped while the person is partly out of view, so the
        # samples are not evenly spaced.  Resample onto the nominal fps grid
        # first, otherwise a "minimum 0.35 s between peaks" rule in *samples*
        # miscounts steps whenever the accept rate changes.
        sig_l, sig_r = bf_l, bf_r
        if uniform:
            grid = np.arange(ts[0], ts[-1] + 1e-9, 1.0 / max(fps, 1e-6))
            def on_grid(v):
                ok = np.isfinite(v)
                if ok.sum() < 3:
                    return v
                return np.interp(grid, ts[ok], v[ok])
            sig_l, sig_r = on_grid(bf_l), on_grid(bf_r)
        try:
            step_count = int(len(find_peaks(_fill_nan(sig_l), distance=min_gap,
                                            prominence=0.04)[0]) +
                             len(find_peaks(_fill_nan(sig_r), distance=min_gap,
                                            prominence=0.04)[0]))
        except Exception:
            step_count = 0
    if step_detector == "image_ankle_y" and len(series) > 5:
        try:
            pl, _ = find_peaks(-aL, distance=min_gap, prominence=0.005)
            pr, _ = find_peaks(-aR, distance=min_gap, prominence=0.005)
            step_count = int(len(pl) + len(pr))
        except Exception:
            step_count = 0
    sym = float(np.nanmean(np.abs(kL - kR)) /
                max(1e-6, np.nanmean((kL + kR) / 2)) * 100)
    span = float(ts[-1] - ts[0]) if uniform else duration
    metrics = {
        "frames": len(series),
        "frame_ratio": round(len(series) / max(1.0, duration * fps), 2),
        "duration_s": round(duration, 2),
        "step_count": step_count,
        "cadence_spm": round(step_count / max(span, 1e-6) * 60, 1),
        "knee_left_mean_deg": round(float(np.nanmean(kL)), 1),
        "knee_right_mean_deg": round(float(np.nanmean(kR)), 1),
        "knee_left_range_deg": round(float(np.nanmax(kL) - np.nanmin(kL)), 1),
        "knee_right_range_deg": round(float(np.nanmax(kR) - np.nanmin(kR)), 1),
        "hip_left_mean_deg": round(float(np.nanmean(hL)), 1),
        "hip_right_mean_deg": round(float(np.nanmean(hR)), 1),
        "trunk_mean_deg": round(float(np.nanmean(trunk)), 1),
        "trunk_std_deg": round(float(np.nanstd(trunk)), 1),
        "knee_symmetry_pct": round(sym, 1),
        "step_length_norm": round(float(np.nanmax(np.abs(arr("ankle_lx") - arr("ankle_rx")))), 3),
        "sway_norm": round(float(np.nanstd(arr("hip_x"))), 3),
        "step_detector": step_detector,
    }
    metrics.update(metric_depth_metrics(series))
    return metrics


def _excursion(values, lo=0.02, hi=1.2):
    v = values[np.isfinite(values)]
    if v.size < 8:
        return None
    span = float(np.percentile(v, 95) - np.percentile(v, 5))
    if lo < span < hi:
        return span
    return None


def metric_depth_metrics(series):
    """Metre-scale distance and step length from the aligned D455 depth.

    Preferred estimate: **body frame**.  Each foot's forward offset from the
    hip midpoint is measured along the person's own facing direction, so the
    value is invariant to the robot panning, tilting or driving during the
    walk.  That is what makes an actively moving head camera usable for
    metric gait measurement.

    Fallback: camera axis.  Foot depth (or lateral metres) relative to the
    body along the dominant camera axis; only valid for a static camera.
    """
    out = {}
    z = np.array([s.get("dist_m", np.nan) for s in series], dtype=float)
    hx = np.array([s.get("hip_x_m", np.nan) for s in series], dtype=float)
    z_ok = z[np.isfinite(z)]
    out["depth_frames"] = int(z_ok.size)
    if z_ok.size < 5:
        out["depth_used"] = False
        out["distance_m"] = None
        out["step_length_m"] = None
        out["walk_axis"] = None
        return out
    out["depth_used"] = True
    out["distance_m"] = round(float(np.median(z_ok)), 2)

    # --- preferred: body frame -----------------------------------------
    bf_l = np.array([s.get("bf_l", np.nan) for s in series], dtype=float)
    bf_r = np.array([s.get("bf_r", np.nan) for s in series], dtype=float)
    body_frames = int(np.isfinite(bf_l).sum())
    out["body_frames"] = body_frames
    spans = [s for s in (_excursion(bf_l), _excursion(bf_r)) if s is not None]
    if spans:
        out["step_length_m"] = round(float(np.mean(spans)), 2)
        out["step_length_basis"] = "body_frame"
        out["walk_axis"] = "body"
        out["foot_excursion_m"] = [round(v, 2) for v in spans]

    # --- fallback: camera axis -----------------------------------------
    z_span = float(np.nanmax(z_ok) - np.nanmin(z_ok))
    hx_ok = hx[np.isfinite(hx)]
    x_span = float(np.nanmax(hx_ok) - np.nanmin(hx_ok)) if hx_ok.size >= 5 else 0.0
    axis = "z" if z_span >= x_span else "x"
    body = z if axis == "z" else hx
    ex_l = np.array([s.get(f"foot_l_{axis}", np.nan) for s in series], dtype=float)
    ex_r = np.array([s.get(f"foot_r_{axis}", np.nan) for s in series], dtype=float)
    cam_spans = [s for s in (_excursion(body - ex_l), _excursion(body - ex_r))
                 if s is not None]
    out["walk_axis_cam"] = axis
    out["step_length_cam_axis_m"] = (round(float(np.mean(cam_spans)), 2)
                                     if cam_spans else None)
    if "step_length_m" not in out:
        out["step_length_m"] = out["step_length_cam_axis_m"]
        out["step_length_basis"] = "camera_axis" if out["step_length_m"] else None
        out["walk_axis"] = axis if out["step_length_m"] else None
    return out


def plot_gait(series, fps, path):
    ts = np.array([s.get("t", np.nan) for s in series], dtype=float)
    if np.isfinite(ts).all() and len(series) > 2:
        t = ts
    else:
        t = np.arange(len(series)) / max(fps, 1e-6)
    def a(k):
        return np.array([s.get(k, np.nan) for s in series], dtype=float)
    fwd_l = a("dist_m") - a("foot_l_z")
    fwd_r = a("dist_m") - a("foot_r_z")
    has_depth = bool(np.isfinite(fwd_l).sum() > 5)
    rows = 4 if has_depth else 3
    fig, axs = plt.subplots(rows, 1, figsize=(9, 2.6 * rows + 0.6), sharex=True)
    axs[0].plot(t, a("knee_l"), label="left knee")
    axs[0].plot(t, a("knee_r"), label="right knee")
    axs[0].set_ylabel("knee angle (deg)")
    axs[0].legend(loc="best")
    axs[1].plot(t, a("hip_l"), label="left hip")
    axs[1].plot(t, a("hip_r"), label="right hip")
    axs[1].set_ylabel("hip angle (deg)")
    axs[1].legend(loc="best")
    axs[2].plot(t, a("ankle_ly"), label="left ankle y")
    axs[2].plot(t, a("ankle_ry"), label="right ankle y")
    axs[2].set_ylabel("ankle y (norm)")
    axs[2].legend(loc="best")
    if has_depth:
        axs[3].plot(t, fwd_l, label="left foot fwd (m)")
        axs[3].plot(t, fwd_r, label="right foot fwd (m)")
        axs[3].plot(t, a("dist_m"), "--", color="#888", label="body distance (m)")
        axs[3].set_ylabel("metres")
        axs[3].legend(loc="best")
    axs[-1].set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)

