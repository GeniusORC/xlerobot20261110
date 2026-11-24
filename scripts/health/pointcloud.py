#!/usr/bin/env python3
"""Depth image -> 3D point cloud (XYZ) and ground/body segmentation.

This is the dense-3D counterpart of the sparse landmark depth sampling in
:mod:`health.gait`. Where ``gait.add_depth`` unprojects a handful of joint
pixels, this module back-projects the whole aligned D455 depth frame into a
metric point cloud, fits the ground plane, and isolates the person's body
cloud so :mod:`health.threed` can compute ground-relative gait and fall-risk
features.

Two backends sit behind one API:

* **open3d** (preferred when installed): RANSAC plane fit, voxel downsampling
  and a KD-tree from the Open3D geometry API.
* **numpy**: pure numpy/scipy/scikit-learn equivalents, so the module and the
  offline test harness work with no heavy dependency installed.

Both paths return identical keys/dtypes and never raise on bad input: a
missing or empty frame yields an empty result plus a coverage flag, which lets
the capture loop fall back to the 2D pipeline.
"""
from __future__ import annotations

import numpy as np

# Valid metric depth window for an indoor health station (metres). Mirrors the
# bounds used by gait.depth_patch.
DEPTH_LO_M = 0.15
DEPTH_HI_M = 9.0


def _select_backend():
    """Pick ``"open3d"`` when importable, otherwise ``"numpy"``."""
    try:
        import open3d  # noqa: F401
        return "open3d"
    except Exception:
        return "numpy"


BACKEND = _select_backend()


# ---------------------------------------------------------------------------
# Back-projection
# ---------------------------------------------------------------------------
def depth_to_xyz(depth, K, scale=0.001, roi=None, stride=1,
                 lo=DEPTH_LO_M, hi=DEPTH_HI_M):
    """Back-project an aligned uint16 depth image to camera-frame XYZ points.

    Parameters
    ----------
    depth:  uint16 array ``(H, W)``, aligned to the colour frame; ``None``/empty
            is handled by returning an empty cloud.
    K:      intrinsics ``(fx, fy, cx, cy)``.
    scale:  metres per depth unit (D455 default 0.001).
    roi:    optional ``(x0, y0, x1, y1)`` pixel region to restrict to.
    stride: integer decimation applied to the pixel grid before unprojection,
            bounding the point count (e.g. 4 -> ~1/16 of the pixels).
    lo/hi:  valid metric-depth range; out-of-range pixels become invalid.

    Returns
    -------
    dict with ``xyz`` float32 ``(N, 3)`` (camera frame, metres, OpenCV axes:
    +X right, +Y down, +Z forward), ``valid_mask`` bool ``(H, W)`` and ``K``.
    """
    empty = {"xyz": np.zeros((0, 3), np.float32),
             "valid_mask": np.zeros((0, 0), bool), "K": tuple(K) if K else None}
    if depth is None or K is None:
        return empty
    depth = np.asarray(depth)
    if depth.ndim != 2 or depth.size == 0:
        return empty
    fx, fy, cx, cy = (float(v) for v in K)
    H, W = depth.shape
    x0, y0, x1, y1 = roi if roi else (0, 0, W, H)
    x0, y0 = max(0, x0), max(0, y0)
    x1, y1 = min(W, x1), min(H, y1)
    if x1 <= x0 or y1 <= y0:
        return empty

    us = np.arange(x0, x1, max(1, int(stride)))
    vs = np.arange(y0, y1, max(1, int(stride)))
    U, V = np.meshgrid(us, vs)
    z = depth[y0:y1:max(1, int(stride)), x0:x1:max(1, int(stride))] \
        .astype(np.float32) * float(scale)
    valid = np.isfinite(z) & (z > lo) & (z < hi)
    X = (U - cx) * z / fx
    Y = (V - cy) * z / fy
    xyz = np.stack([X[valid], Y[valid], z[valid]], axis=1).astype(np.float32)

    full_mask = np.zeros((H, W), bool)
    sub = np.zeros_like(z, bool)
    sub[valid] = True
    full_mask[y0:y1:max(1, int(stride)), x0:x1:max(1, int(stride))] = sub
    return {"xyz": np.ascontiguousarray(xyz), "valid_mask": full_mask, "K": (fx, fy, cx, cy)}


# ---------------------------------------------------------------------------
# Downsampling
# ---------------------------------------------------------------------------
def downsample(xyz, voxel=0.02):
    """Voxel-grid downsampling; one centroid per occupied voxel."""
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.shape[0] == 0:
        return np.zeros((0, 3), np.float32)
    if BACKEND == "open3d":
        import open3d as o3d
        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(xyz)
        out = pc.voxel_down_sample(float(voxel))
        return np.asarray(out.points, dtype=np.float32)
    # numpy fallback: quantise to integer voxel keys, average each bin.
    keys = np.floor(xyz / float(voxel)).astype(np.int64)
    _, inv = np.unique(keys, axis=0, return_inverse=True)
    sums = np.zeros((inv.max() + 1, 3), np.float64)
    counts = np.zeros(inv.max() + 1, np.int64)
    np.add.at(sums, inv, xyz)
    np.add.at(counts, inv, 1)
    return (sums / counts[:, None]).astype(np.float32)


# ---------------------------------------------------------------------------
# Ground plane
# ---------------------------------------------------------------------------
def _plane_from_ransac_coeffs(a, b, c, d):
    """Normalise a plane ``a*x + b*y + c*z + d = 0`` into (unit normal, d)."""
    n = np.array([a, b, c], dtype=np.float64)
    norm = np.linalg.norm(n)
    if norm < 1e-9:
        return None
    return n / norm, float(d) / norm


def fit_ground(xyz, lower_fraction=0.34, distance_threshold=0.02,
               max_iterations=100, min_points=30):
    """Fit the floor plane from the lower (image-bottom) part of the cloud.

    The lower image region is overwhelmingly floor in the fixed-station view,
    which keeps RANSAC from latching onto a wall. Returns the plane as a unit
    normal ``normal`` and offset ``d`` (``normal . p + d = 0``), plus fit
    quality. ``None`` fields signal that no trustworthy ground was found.
    """
    res = {"normal": None, "d": None, "inlier_ratio": 0.0, "rmse": None,
           "inliers": np.zeros(0, bool)}
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.shape[0] < min_points:
        return res
    # "lower" in the image means larger camera-frame Y (OpenCV +Y is down).
    y_thresh = np.quantile(xyz[:, 1], 1.0 - float(lower_fraction))
    lower = xyz[xyz[:, 1] >= y_thresh]
    if lower.shape[0] < min_points:
        lower = xyz
    if lower.shape[0] < 3:
        return res

    if BACKEND == "open3d":
        import open3d as o3d
        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(lower)
        try:
            coeffs, idx = pc.segment_plane(
                distance_threshold=float(distance_threshold),
                ransac_n=3, num_iterations=int(max_iterations))
        except Exception:
            return res
        a, b, c, d = coeffs
        plane = _plane_from_ransac_coeffs(a, b, c, d)
        if plane is None:
            return res
        normal, d = plane
        inlier_mask = np.zeros(lower.shape[0], bool)
        inlier_mask[np.asarray(idx)] = True
    else:
        from sklearn import linear_model
        # Fit z = c1*x + c2*y + c0  ->  c1*x + c2*y - z + c0 = 0.
        design = np.column_stack([lower[:, :2], np.ones(lower.shape[0])])
        try:
            rs = linear_model.RANSACRegressor(
                residual_threshold=float(distance_threshold),
                max_trials=int(max_iterations), min_samples=3, random_state=0)
            rs.fit(design, lower[:, 2])
        except Exception:
            return res
        cf = rs.estimator_.coef_
        c1, c2 = float(cf[0]), float(cf[1])
        c0 = float(rs.estimator_.intercept_)
        plane = _plane_from_ransac_coeffs(c1, c2, -1.0, c0)
        if plane is None:
            return res
        normal, d = plane
        inlier_mask = np.asarray(rs.inlier_mask_, bool)

    resid = np.abs(lower @ normal + d)
    inliers = resid <= float(distance_threshold)
    rmse = float(np.sqrt(np.mean(resid[inliers] ** 2))) if inliers.any() else None
    # Canonical orientation: the ground normal always points upward (toward
    # OpenCV camera -Y), independent of RANSAC's arbitrary sign, so height and
    # body-segmentation results are identical across backends.
    up = orient_ground_normal(normal)
    if np.dot(up, normal) < 0:
        normal, d = -normal, -d
    res.update(normal=normal.astype(np.float32), d=float(d),
               inlier_ratio=float(inliers.mean()), rmse=rmse,
               inliers=inliers)
    return res


def orient_ground_normal(normal, up_hint=None):
    """Flip the ground normal so it points upward (away from the floor).

    With no hint, OpenCV camera +Y (down) is used, so the upward normal points
    toward -Y. Passing ``up_hint`` overrides the convention.
    """
    if normal is None:
        return None
    n = np.asarray(normal, dtype=np.float64)
    hint = np.asarray(up_hint if up_hint is not None else (0.0, -1.0, 0.0))
    if np.dot(n, hint) < 0:
        n = -n
    return n / np.linalg.norm(n)


# ---------------------------------------------------------------------------
# Body segmentation
# ---------------------------------------------------------------------------
def segment_body(xyz, ground, depth_band=(0.5, 4.5), height_band=(0.0, 2.0),
                 centroid=None, centroid_radius=1.2, min_points=20):
    """Isolate the standing person's cloud above the fitted ground.

    A point belongs to the body when it is: within the metric depth band,
    between floor and ``height_band[1]`` above the plane, and (when a centroid
    is known) within a lateral radius of it. Returns a dict with the body XYZ,
    its centroid and a coverage flag.
    """
    out = {"body": np.zeros((0, 3), np.float32), "centroid": None,
           "coverage": 0.0}
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.shape[0] == 0 or ground.get("normal") is None:
        return out
    n = np.asarray(ground["normal"], dtype=np.float64)
    d = float(ground["d"])
    # Signed height above the plane. orient_ground_normal makes +height upward;
    # here we take the absolute offset and keep points above the surface.
    height = xyz @ n + d
    z = xyz[:, 2]
    mask = ((z >= depth_band[0]) & (z <= depth_band[1]) &
            (height >= height_band[0]) & (height <= height_band[1]))
    if centroid is not None:
        c = np.asarray(centroid, dtype=np.float64)
        lateral = xyz - c
        # Ignore vertical separation when testing the lateral radius.
        lateral_dist = np.sqrt(lateral[:, 0] ** 2 + lateral[:, 2] ** 2)
        mask &= lateral_dist <= float(centroid_radius)
    body = xyz[mask]
    if body.shape[0] < min_points:
        return out
    centroid = body.mean(axis=0)
    out.update(body=body.astype(np.float32),
               centroid=centroid.astype(np.float32),
               coverage=float(body.shape[0]) / float(xyz.shape[0]))
    return out


# ---------------------------------------------------------------------------
# Persistence (one reference cloud per session)
# ---------------------------------------------------------------------------
def save_reference_cloud(path, xyz, colors=None):
    """Write a single downsampled reference cloud.

    Open3D writes ``.ply`` when available; otherwise a compressed ``.npz`` is
    written so the feature always succeeds offline.
    """
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.shape[0] == 0:
        return None
    if BACKEND == "open3d":
        try:
            import open3d as o3d
            pc = o3d.geometry.PointCloud()
            pc.points = o3d.utility.Vector3dVector(xyz)
            if colors is not None and len(colors) == len(xyz):
                pc.colors = o3d.utility.Vector3dVector(
                    np.asarray(colors, dtype=np.float64))
            o3d.io.write_point_cloud(path, pc, compressed=True)
            return path
        except Exception:
            pass
    npz_path = str(path)
    if not npz_path.endswith(".npz"):
        npz_path = npz_path.rsplit(".", 1)[0] + ".npz"
    np.savez_compressed(npz_path, xyz=xyz.astype(np.float32))
    return npz_path
