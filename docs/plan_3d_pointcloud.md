# 3D point-cloud gait & fall-risk analysis — design plan

Status: **in progress** — P1 (`health/pointcloud.py`), P2 (`health/threed.py`:
skeleton/frame/CoM), P3 (`threed.analyze_3d`: 3D gait events/metrics), P4
(`threed.fall_risk_index` + non-clinical report, with 2D fallback) and P5
(capture integration, one reference cloud + 3D overlay per session, 3D
metrics/fall-risk rows in the UI, CSV/API fields) are implemented and covered by
the offline harness (292 checks). P6 live hardware validation with a person
present remains. Drives the grant requirement "Depth → point cloud (XYZ)" for
the fixed health station.

> Scope honesty: this is a Route A system/feasibility upgrade. There is **no
> clinical ground truth** (no IMU/markers, no validated cohort), so every
> fall-risk output is a transparent, non-clinical screening/trend index — never
> a validated prediction. UI/report wording keeps "不是医学诊断".

## 1. Locked decisions

| Decision | Choice |
|---|---|
| Point-cloud engine | **Open3D** (feasibility probe for numpy 2.x ABI in progress), with a numpy/scipy fallback path so the offline harness never hard-requires it |
| Fall-risk output | Transparent **non-clinical 0–100 screening index** with confidence/coverage and explicit limitation text |
| Raw 3D retention | Derived **features + one reference cloud** per session (compressed `.npz`), not the full frame sequence |

## 2. Dependency strategy

- Target venv: `.venv` (Python 3.11, the voice/health environment).
- Already present: numpy 2.4.6, scipy 1.17.1, scikit-learn 1.9.1, opencv 5,
  pyrealsense2 2.59, matplotlib 3.11.
- **Open3D ABI probe result (2026-11-24, isolated cp311 venv): PASS.**
  `open3d==0.20.0` imports and runs `voxel_down_sample`, `segment_plane`
  (RANSAC), `KDTreeFlann`, numpy-2.x buffer interop and `write_point_cloud`
  correctly alongside `numpy==2.4.6`. No ABI incompatibility.
- **Production-venv dry-run: safe, but heavy.** Installing adds **40 packages,
  all pure additions** — no upgrade/downgrade/removal of Flask 3.1.3, Werkzeug
  3.1.9 or numpy 2.4.6. The extras (dash, plotly, ipython, jupyter widgets,
  pydantic, …) are Open3D's optional visualization/notebook dependencies that
  the PyPI wheel declares as hard requirements. We use only
  `geometry.PointCloud`, `KDTreeFlann`, `segment_plane`, `voxel_down_sample`,
  `io.write_point_cloud` — never the notebook/dash UI pieces.
- Decision needed: accept the ~40 additive packages for a first-class Open3D
  backend, **or** avoid the bloat and ship the proven numpy/scipy/sklearn
  fallback as the only backend (the offline harness works either way). Open3D
  is imported lazily regardless, so the harness never hard-requires it.
- Add the pin to `requirements-voice.txt` only after the chosen install is
  verified in `.venv` and the full offline harness stays green.
- Lazy import + the backend-neutral API in §8a mean a future uninstall or an
  unsupported platform silently selects the numpy backend.

## 3. Module layout (extends the existing `health/` package)

| Module | Responsibility | Offline-testable |
|---|---|---|
| `health/pointcloud.py` | depth→XYZ back-projection, ROI mask, voxel/stride downsample, RANSAC ground plane, body-cloud segmentation | yes (synthetic depth) |
| `health/threed.py` | 3D skeleton from landmarks×cloud, ground-relative frame, CoM, gait events, 3D metrics, fall-risk score | yes (synthetic cloud/walk) |
| `health/gait.py` | unchanged 2D pipeline kept as the automatic fallback; thin adapter to merge 3D metrics | existing tests |
| `health/capture.py` | per-frame cloud→segment→3D skeleton; keep downsampled ROI + features, one reference cloud | integration |
| `health/store.py` | `metrics_3d` JSON block + migration columns; reference-cloud path; CSV columns | hermetic temp-DB |
| `health/views.py` | 3D overlay (skeleton + ground + CoM), 3D metric rows, fall-risk card | structure checks |

## 4. Data contracts

### 4.1 Per-frame cloud (in-memory only, downsampled)
```
depth_to_xyz(depth_u16, K=(fx,fy,cx,cy), scale=0.001,
             roi=None, stride=4) -> dict(
    xyz:        float32 [N,3]   # camera frame, metres
    valid_mask: bool    [H,W]
    K:          tuple          # intrinsics carried through
)
```
Back-projection reuses the proven `gait._unproject` formula, vectorized:
`X=(u-cx)z/fx`, `Y=(v-cy)z/fy`, `Z=z`.

### 4.2 Ground + body segmentation
```
fit_ground(xyz) -> dict(normal:[3], d:float, inlier_ratio:float, rmse:float)
segment_body(xyz, ground, depth_band=(0.5,4.5), height_band=(0.0,2.0),
             centroid=None) -> body_xyz:[M,3]
```
- RANSAC plane on the lower third of the cloud; normal defines true vertical.
- Body = depth band + height-above-ground band + nearest connected cluster to
  the tracked centroid.

### 4.3 Per-session 3D metrics (`metrics["metrics_3d"]`, stored as JSON)
| Key | Meaning |
|---|---|
| `ground_rmse_m`, `ground_inlier_ratio` | plane-fit quality / confidence |
| `cloud_coverage` | fraction of nominal frames with a usable body cloud |
| `step_length_3d_m`, `stride_length_3d_m` | ground-relative, left/right |
| `step_length_left_m`, `step_length_right_m`, `step_symmetry_pct` | left/right step and asymmetry |
| `stride_length_sd_m`, `stride_length_cv_pct` | stride variability |
| `stride_width_m` | base-of-support width |
| `foot_clearance_m` | max foot height above ground in swing |
| `gait_speed_mps` | travelled distance / walk duration |
| `knee_3d_*`, `hip_3d_*` | true 3D joint angles (averaged in `analyze_3d`) |
| `swing_s`, `stance_s`, `double_support_s`, `double_support_pct` | temporal phases |
| `com_excursion_vertical_m` | vertical CoM travel |
| `com_sway_ml_m`, `com_sway_ap_m` | medio-lateral / anteroposterior CoM std |
| `trunk_lean_3d_deg` | lean vs ground normal |
| `backend` | `"open3d"` / `"numpy"` |
| `cloud_frames`, `cloud_ok`, `cloud_coverage` | capture-level dense-cloud availability |
| `ground_rmse_m`, `ground_inlier_ratio`, `ground_normal` | floor-fit quality/debug |
| `fallback_2d` | bool, true when 3D coverage was insufficient |

The capture layer also stores `metrics["fall_risk"]` (the complete P4 result),
and adds `cloud_path` / `pose3d_path` for the one reference cloud and one
overlay PNG per session. Those files are served by the existing `/files/<name>`
route; no new endpoint or DB column is required.

### 4.4 Fall-risk index (rule-based, non-clinical)
- Inputs: gait speed, cadence, stride-length variability, double-support %,
  trunk lean, ML CoM sway, left/right asymmetry.
- Each feature mapped to a 0–1 sub-score via explicit, documented thresholds
  (internal baselines, not clinical cut-offs), combined as a weighted mean →
  `fall_risk_index` 0–100 and `fall_risk_level` ∈ good/fair/poor with reasons.
- Emits `confidence` from cloud coverage; low coverage suppresses the score and
  forces the 2D path. Wording: "跌倒风险筛查（趋势参考，非医学诊断）".

## 5. Coordinate frames & robustness

- Reuse the existing body-frame convention (`up/right/fwd` in `gait.add_depth`)
  for the 2D fallback so those measurements stay invariant to head pan/tilt and
  base motion.
- The dense-3D path fits the floor **once at capture start** and reuses that
  camera-frame plane. This is valid for the default static-head/static-base
  capture. If head tracking or base following is enabled, the camera-frame floor
  rotates/translates, so P6 must either (a) validate with those motions off, or
  (b) add periodic refitting / ground-plane tracking before making any moving-
  camera 3D claim. The walking direction itself is estimated from CoM travel, so
  step/stride lengths do not assume the camera axis.
- The ground normal supplies the vertical reference; a future cross-check
  against the skeleton `up` axis should flag disagreement (P6 hardening).
- Every 3D estimate carries a coverage/confidence flag; self-occlusion or feet
  leaving frame automatically falls back to the current 2D metrics.

## 6. Performance & storage

- Full 640×480 ≈ 307 k points/frame is never retained. Back-project with a
  stride + ROI to ~2–5 k body points; RANSAC runs on the first frames then
  tracks, not every frame.
- Vectorized back-projection targets sub-10 ms; the 10 fps capture budget is
  preserved. Frame overrun → 3D degrades gracefully, 2D still completes.
- Persist only the `metrics_3d` block (JSON in the existing DB) plus one
  compressed reference cloud + 3D overlay PNG per session.

## 7. Storage / API changes

- `store.init_db()` migration: add nullable columns or store the whole block in
  the existing `metrics` JSON (preferred — no schema churn; add explicit columns
  only for fields used by SQL sorting/filtering).
- `recent_sessions`/`sessions_csv`: append selected 3D columns
  (`gait_speed_mps`, `com_sway_ml_m`, `fall_risk_index`, `fall_risk_level`,
  `has_3d`, `backend`); the trend endpoint exposes the same additive fields.
- New endpoint only if needed for the reference cloud; otherwise reuse
  `/files/<name>` for the saved `.npz`/PNG. No change to existing route
  contracts; new keys are additive.

## 8. Phased delivery (one commit + green harness per phase)

1. **P1** `pointcloud.py`: back-projection, downsample, RANSAC ground,
   segmentation. Synthetic-depth unit tests (known plane → exact normal/height).
2. **P2** `threed.py`: 3D skeleton + ground frame + CoM. Synthetic-cloud tests.
3. **P3** 3D gait metrics + event detection; cross-check step length against the
   current body-frame estimate on a synthetic walk.
4. **P4** fall-risk index + non-clinical report; edge/insufficient-data and 2D
   fallback tests.
5. **P5** capture integration, storage/CSV, 3D overlay, live page; hermetic
   temp-DB tests; supervised service restart.
6. **P6** live hardware validation with a person present: compare 3D vs 2D on
   the same walk, inspect ground-plane fit and CoM stability. No physical/
   clinical claims before this gate.
7. **P7** live browser 3D preview (`livecloud.py` + self-contained WebGL
   viewport); display-only, no persistence and no change to capture metrics.

## 8b. Live 3D preview (P7)

The capture pipeline was real-time from P1 onward (depth→XYZ per frame), but
the page only exposed the 2D MJPEG stream plus post-session artifacts. P7 adds
a browser viewport without any external JavaScript/CDN dependency.

- `health/livecloud.py`: on-demand `snapshot()` → depth fetch, ground fit, body
  segmentation, main-cluster isolation (1.1 m lateral/forward radius around the
  median body position, so desks/other people at body height are excluded),
  voxel downsample to ≤ 6000 points and ground-frame conversion. A lock +
  0.18 s throttle + one-frame cache bounds the cost to ~5 fps even with several
  tabs open; failures return `{"ok": false, "error": ...}` in Chinese.
- `GET /api/cloud/live?max=6000`: JSON payload of base64 float32-LE XYZ in
  display coordinates (`x` right, `y` height above the floor, `z` forward,
  body-centred; camera-frame fallback hides the floor grid). Nothing is
  written to disk or the database.
- `views.HTML`: dependency-free WebGL canvas (orbit-drag, wheel zoom,
  double-click reset), height-based point colours, floor grid/axes, live fps
  and point count, "刷新一帧" single-shot button, and a yellow warning when
  head/base following is on (`moving: true`) or the ground fit failed.
- The viewport is explicitly labelled "下采样预览，非诊断"; validated gait
  metrics still come only from a completed capture session.
- Hidden tabs pause both the MJPEG stream and the cloud polling loop.

## 8a. Backend adapter (Open3D vs. numpy — same public API)

`pointcloud.py` exposes backend-neutral functions; a module-level `BACKEND`
string (`"open3d"` / `"numpy"`) is chosen once at import by a guarded try/except.
Open3D is imported lazily so the offline harness runs without it.

| Public function | Open3D path | numpy/scipy/sklearn fallback |
|---|---|---|
| `depth_to_xyz` | vectorized numpy (same either way; Open3D not needed) | identical numpy back-projection |
| `downsample(xyz, voxel)` | `o3d...voxel_down_sample` | integer voxel binning via `np.unique(..., axis=0)` |
| `fit_ground(xyz)` | `segment_plane` (RANSAC) | `sklearn.RANSACRegressor` on lower-third points (proven in feasibility check: 96.5% inliers, 3.3 mm residual) |
| `segment_body` | `o3d` KD-tree + index masks | boolean height/depth-band masks + `scipy.spatial.cKDTree` |
| `save_reference_cloud` | `o3d.io.write_point_cloud` (.ply) | `np.savez_compressed` (.npz) |

Contract guarantees independent of backend:
- identical output keys, dtypes (`float32` metres, camera frame), and NaN handling;
- every function degrades to `None`/empty + a coverage flag instead of raising;
- the synthetic-depth unit tests assert geometry (normal, height, segmentation),
  not the backend, so they pass under either implementation.

The feasibility check already validated the fallback end-to-end: lower-third
RANSAC recovered the floor normal at 96.5% inlier ratio / 3.3 mm residual, and a
point offset 1.6 m along the normal measured 1.610 m — i.e. the project ships
even if the Open3D/numpy-2 ABI probe fails.

## 9. Limitations to document

## 9a. Offline test fixtures (deterministic, no camera/robot/network)

Added to `experiments/test_harness.py`; must pass under **both** backends and
without Open3D installed.

1. `depth_to_xyz`: synthetic depth where a chosen pixel has known metric `z`
   → assert its XYZ matches the analytic `_unproject` formula to 1e-6 m.
2. `downsample`: a regular lattice with known spacing → assert output count and
   voxel occupancy; Open3D and numpy paths agree within rounding.
3. `fit_ground`: planar floor (lower frame) + a vertical wall region + Gaussian
   depth noise → recovered normal within 2° of the analytic normal, RMSE
   < 10 mm, inlier ratio > 0.9 on the floor region.
4. `segment_body`: inject a synthetic "person" cluster (points 0.2–1.9 m above
   the fitted plane, within the depth band) among floor/wall points → assert the
   cluster is retained and floor points are excluded.
5. Degenerate inputs: `None`/all-zero depth, empty cloud, missing intrinsics →
   return empty/`None` + coverage flag, never raise (locks the graceful fallback).
6. Backend label: `pointcloud.BACKEND in {"open3d","numpy"}` and every public
   function returns the documented key set regardless of backend.

These reuse the proven lower-third-RANSAC synthetic-scene approach from the
feasibility check, so the expected values are analytic rather than empirical.


- Single front-view D455: self-occlusion and out-of-frame feet constrain ankle
  and ground-contact accuracy → 2D fallback + coverage flags remain.
- No IMU/marker ground truth and no clinical cohort → the index validates
  pipeline behaviour, not predictive validity.
- RANSAC ground assumes an approximately planar floor within view.
- The ground plane is fitted once per capture while the head/base are static;
  head tracking or base following invalidates the camera-frame plane until
  periodic refitting is added. The live preview surfaces a yellow warning
  whenever either follow mode is on; no moving-camera metric is claimed.
- The live preview is a display-only, throttled/downsampled view; it is not a
  measurement source and never feeds the stored 3D metrics.
- Open3D/numpy-2 ABI must be proven in an isolated venv before installation.
