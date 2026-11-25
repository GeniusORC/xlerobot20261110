#!/usr/bin/env python3
"""The timed gait-capture loop.

run_capture reads frames at a fixed rate, runs pose + depth analysis, optionally
drives the head/base to keep the person framed and at standoff, then analyses the
series and persists a session. All shared flags live in ``health.state`` so the
Flask routes can observe progress and request a stop.
"""
import json
import os
import time
import traceback
from datetime import datetime

import cv2
import mediapipe as mp
import numpy as np

from . import gait, motion, pointcloud, pose, state, store, threed
from .source import Source
from .state import HEALTH_DIR

# Pixel-key names used by gait.extract -> the canonical skeleton joint names
# shared with threed.JOINT_IDX.
_ROW_JOINT_KEYS = {
    "nose": "px_nose",
    "ls": "px_ls", "rs": "px_rs",
    "le": "px_le", "re": "px_re", "lw": "px_lw", "rw": "px_rw",
    "lh": "px_lh", "rh": "px_rh",
    "lk": "px_lk", "rk": "px_rk",
    "la": "px_ankle_l", "ra": "px_ankle_r",
}


def row_landmarks(row):
    """Pull the pixel landmarks gait.extract stored on one 2D pose row."""
    out = {}
    for name, key in _ROW_JOINT_KEYS.items():
        value = row.get(key)
        if value is None:
            continue
        p = np.asarray(value, dtype=float)
        if p.shape[0] >= 2 and np.all(np.isfinite(p[:2])):
            out[name] = (float(p[0]), float(p[1]))
    return out


def pose3d_from_row(row, depth, K, scale=0.001, ground=None,
                    cloud_xyz=None, width=None, height=None):
    """Build one slim, ground-relative 3D bundle from a 2D pose row.

    Kept separate from the capture loop so the per-frame 2D -> 3D bridge is
    testable without a camera. ``cloud_xyz`` optionally refines the lifted
    joints against the segmented body cloud. Returns ``None`` when the ground
    or too many core joints are missing; the caller then keeps the 2D result.
    """
    if row is None or depth is None or K is None or not ground:
        return None
    landmarks = row_landmarks(row)
    if not landmarks:
        return None
    joints = threed.joints_3d(landmarks, depth, K, cloud_xyz=cloud_xyz,
                              scale=scale, width=width, height=height)
    bundle = threed.frame_pose(joints, ground)
    if bundle is None:
        return None
    return {
        "t": round(float(row.get("t", 0.0) or 0.0), 4),
        # The frame is kept in memory only for the 3D overlay, which has to
        # transform the saved camera-frame reference cloud into this frame.
        "frame": bundle["frame"],
        "joints_ground": bundle["joints_ground"],
        "com_ground": bundle["com_ground"],
        "coverage": float(bundle["coverage"]),
        "angles": dict(bundle["angles"]),
        "trunk_lean_3d_deg": float(bundle["trunk_lean_3d_deg"]),
    }


def _ground_usable(ground):
    """Accept a floor fit only when the plane has enough support."""
    return bool(ground and ground.get("normal") is not None
                and float(ground.get("inlier_ratio") or 0.0) >= 0.20)


def run_capture(source, duration, fps):
    with state.LOCK:
        state.STATE.update(running=True, progress=0.0, error=None,
                     follow_target=None)
    state.STOP.clear()
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    src = Source(source, depth=True)
    depth_ok = 0
    series = []
    last_overlay = None
    # Dense-3D session state: the ground is fitted once from the first stable
    # frames, then reused; only one reference body cloud and one overlay are
    # persisted (never the full frame sequence).
    series3d = []
    ground = None
    ground_buffer = []
    body_centroid = None
    ref_cloud = None
    best_pose3d = None
    best_coverage = -1.0
    cloud_frames = 0
    cloud_ok = 0
    cloud_error = None
    start = time.time()
    period = 1.0 / max(fps, 1.0)
    frame_i = 0
    lm = state.LANDMARKER
    follow = bool(state.STATE.get("follow"))
    requested = float(state.STATE.get("follow_distance") or 1.0)
    follower = motion.get_follower() if follow else None
    if follower is not None:
        follower.reset()
        pose.set_track(follow_message=f"跟随准备中（目标 {requested:.1f} m）")
    try:
        if lm is None:
            lm = pose.make_landmarker()
            state.LANDMARKER = lm
        while not state.STOP.is_set():
            elapsed = time.time() - start
            if elapsed >= duration:
                break
            dist_now = None
            frame = src.read()
            if frame is not None:
                h, w = frame.shape[:2]
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                mp_img = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)
                res = lm.detect_for_video(
                    mp_img, int(time.monotonic() * 1000))
                if res.pose_landmarks:
                    lms = res.pose_landmarks[0]
                    row = gait.extract(lms, w, h)
                    if row is not None:
                        row["t"] = round(elapsed, 4)
                        depth, K = src.read_depth()
                        if depth is not None and K is not None:
                            gait.add_depth(row, depth, K, src.depth_scale)
                            if np.isfinite(row.get("dist_m", np.nan)):
                                depth_ok += 1
                                dist_now = float(row["dist_m"])
                                with state.LOCK:
                                    state.STATE["distance_m"] = round(dist_now, 2)
                                # First valid frame: work out how close the
                                # robot may come before the full body leaves
                                # the frame, then clamp the requested target.
                                if follower is not None and follower.target is None:
                                    dmin = motion.min_full_body_distance(
                                        row, dist_now, K[1], h)
                                    if dmin is None:
                                        pose.set_track(follow_message=(
                                            "还没量到身高，暂不跟随"))
                                    else:
                                        eff = max(requested, dmin)
                                        follower.target = float(eff)
                                        with state.LOCK:
                                            state.STATE["follow_target"] = round(
                                                float(eff), 2)
                                        if eff > requested + 0.03:
                                            pose.set_track(follow_message=(
                                                f"跟随 {eff:.1f} m："
                                                f"{requested:.1f} m 时全身会出框，"
                                                f"已自动拉远以保证准度"))
                                        else:
                                            pose.set_track(follow_message=(
                                                f"跟随 {eff:.1f} m"))
                            # ---- dense 3D (best-effort, separate from 2D) --
                            try:
                                cloud = pointcloud.depth_to_xyz(
                                    depth, K, scale=src.depth_scale, stride=4)
                                if cloud["xyz"].shape[0]:
                                    cloud_frames += 1
                                    if ground is None:
                                        ground_buffer.append(cloud["xyz"])
                                        if (len(ground_buffer) >= 2
                                                or sum(len(c) for c in ground_buffer)
                                                >= 2500):
                                            fit = pointcloud.fit_ground(
                                                np.vstack(ground_buffer))
                                            ground_buffer = []
                                            if _ground_usable(fit):
                                                ground = fit
                                    if ground is not None:
                                        landmarks = row_landmarks(row)
                                        coarse = threed.joints_3d(
                                            landmarks, depth, K,
                                            scale=src.depth_scale,
                                            width=w, height=h)
                                        seed = body_centroid
                                        if seed is None:
                                            hips = [coarse.get(k) for k in
                                                    ("lh", "rh")]
                                            hips = [p for p in hips
                                                    if p is not None]
                                            if hips:
                                                seed = np.mean(hips, axis=0)
                                        seg = pointcloud.segment_body(
                                            cloud["xyz"], ground,
                                            depth_band=(0.5, 4.5),
                                            height_band=(0.05, 2.0),
                                            centroid=seed,
                                            centroid_radius=1.0,
                                            min_points=20)
                                        if (seg["body"].shape[0] < 20
                                                and seed is not None):
                                            # The person moved: retry without
                                            # the stale centroid constraint.
                                            seg = pointcloud.segment_body(
                                                cloud["xyz"], ground,
                                                depth_band=(0.5, 4.5),
                                                height_band=(0.05, 2.0),
                                                min_points=20)
                                        body = seg["body"]
                                        if body.shape[0]:
                                            body_centroid = seg["centroid"]
                                            if (ref_cloud is None
                                                    or body.shape[0]
                                                    > ref_cloud.shape[0]):
                                                ref_cloud = body.copy()
                                        refine = (body if body.shape[0] >= 20
                                                  else cloud["xyz"])
                                        slim = pose3d_from_row(
                                            row, depth, K,
                                            scale=src.depth_scale,
                                            ground=ground, cloud_xyz=refine,
                                            width=w, height=h)
                                        if slim is not None:
                                            series3d.append(slim)
                                            cloud_ok += 1
                                            cov = float(slim["coverage"])
                                            if cov >= best_coverage:
                                                best_coverage = cov
                                                best_pose3d = slim
                            except Exception as e:
                                if cloud_error is None:
                                    cloud_error = f"{type(e).__name__}: {e}"
                                    print("3D frame failed:", cloud_error,
                                          flush=True)
                        if state.STATE.get("track"):
                            u = (row["px_hip"][0] + row["px_ls"][0]
                                 + row["px_rs"][0]) / 3.0
                            v = (row["px_ls"][1] + row["px_rs"][1]
                                 + row["px_lh"][1] + row["px_rh"][1]) / 4.0
                            motion.get_tracker().step(u, v, w, h, v_frac=0.42,
                                               adapt=False)
                        series.append(row)
                        last_overlay = gait.draw_overlay(frame, lms)
                    else:
                        # Legs/feet partly out of view: the gait frame is
                        # rejected for accuracy, but the base must still hold
                        # its standoff, so fall back to torso depth.
                        depth, K = src.read_depth()
                        dist_now = pose.torso_distance(lms, depth, K,
                                                  src.depth_scale, w, h)
                with state.LOCK:
                    state.STATE["progress"] = min(1.0, elapsed / duration)
            # Keep the 1 m (or clamped) standoff. A missing person stops the
            # base immediately; the API lease also expires on its own.
            if follower is not None:
                follower.update(dist_now)
            frame_i += 1
            next_t = start + frame_i * period
            time.sleep(max(0.0, next_t - time.time()))
        elapsed = time.time() - start
        if not series:
            with state.LOCK:
                state.STATE.update(running=False, progress=1.0,
                             error="没有检测到完整人体，请让老人站在画面中并露出全身")
            return
        metrics = gait.analyze(series, min(elapsed, duration), fps)

        # ---- finalise dense-3D metrics (always emit a block, even for the
        # automatic 2D fallback, so the UI can explain what happened) --------
        metrics_3d = None
        if series3d:
            try:
                metrics_3d = threed.analyze_3d(
                    series3d, duration=min(elapsed, duration), fps=fps)
            except Exception as e:
                print("3D session analysis failed:", e, flush=True)
        if not metrics_3d:
            metrics_3d = {
                "frames": len(series3d),
                "valid_frames": 0,
                "coverage": 0.0,
                "sufficient": False,
                "fallback_2d": True,
                "basis": "ground_frame",
                "reason": ("ground_not_fit" if ground is None
                           else "no_usable_3d_poses"),
            }
        metrics_3d["backend"] = pointcloud.BACKEND
        metrics_3d["cloud_frames"] = int(cloud_frames)
        metrics_3d["cloud_ok"] = int(cloud_ok)
        metrics_3d["cloud_coverage"] = round(
            cloud_ok / max(len(series), 1), 2)
        if ground is not None:
            metrics_3d["ground_inlier_ratio"] = round(
                float(ground.get("inlier_ratio") or 0.0), 3)
            if ground.get("rmse") is not None:
                metrics_3d["ground_rmse_m"] = round(
                    float(ground["rmse"]), 4)
            metrics_3d["ground_normal"] = [
                round(float(v), 4) for v in ground["normal"]]
        metrics["metrics_3d"] = metrics_3d
        metrics["fall_risk"] = threed.fall_risk_index(metrics_3d)
        metrics["fallback_2d"] = bool(metrics_3d.get("fallback_2d", True))

        pose_path = os.path.join(HEALTH_DIR, f"pose_{ts}.png")
        gait_path = os.path.join(HEALTH_DIR, f"gait_{ts}.png")
        json_path = os.path.join(HEALTH_DIR, f"metrics_{ts}.json")
        if last_overlay is not None:
            cv2.imwrite(pose_path, last_overlay)
        gait.plot_gait(series, fps, gait_path)

        # One downsampled reference cloud + one 3D skeleton overlay per session.
        cloud_name = None
        pose3d_name = None
        ref_small = None
        if ref_cloud is not None and len(ref_cloud):
            try:
                ref_small = pointcloud.downsample(ref_cloud, voxel=0.02)
            except Exception:
                ref_small = ref_cloud
            try:
                saved = pointcloud.save_reference_cloud(
                    os.path.join(HEALTH_DIR, f"cloud_{ts}.ply"), ref_small)
                if saved:
                    cloud_name = os.path.basename(saved)
            except Exception as e:
                print("reference cloud save failed:", e, flush=True)
        if best_pose3d is not None:
            pose3d_path = os.path.join(HEALTH_DIR, f"pose3d_{ts}.png")
            try:
                if threed.plot_pose_3d(best_pose3d, pose3d_path,
                                       cloud=ref_small):
                    pose3d_name = os.path.basename(pose3d_path)
            except Exception as e:
                print("3D overlay failed:", e, flush=True)
        if cloud_name:
            metrics["cloud_path"] = cloud_name
        if pose3d_name:
            metrics["pose3d_path"] = pose3d_name

        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(metrics, f, ensure_ascii=False, indent=2)
        report, tips, risk = store.make_report(metrics)
        pose_name = os.path.basename(pose_path) if os.path.exists(pose_path) else None
        gait_name = os.path.basename(gait_path)
        json_name = os.path.basename(json_path)
        session_id = store.save_session(ts, metrics, report, tips, risk,
                                  pose_name, gait_name, json_name)
        latest = {
            "session_id": session_id,
            "ts": ts,
            "metrics": metrics,
            "metrics_3d": metrics.get("metrics_3d"),
            "fall_risk": metrics.get("fall_risk"),
            "fallback_2d": metrics.get("fallback_2d"),
            "quality": store.session_quality(metrics),
            "report": report,
            "tips": tips,
            "risk": risk,
            "pose": pose_name,
            "gait": gait_name,
            "json": json_name,
            "cloud": cloud_name,
            "pose3d": pose3d_name,
        }
        with state.LOCK:
            state.STATE.update(running=False, progress=1.0, latest=latest, error=None)
    except Exception as e:
        traceback.print_exc()
        with state.LOCK:
            state.STATE.update(running=False, progress=1.0, error=f"{type(e).__name__}: {e}")
    finally:
        if follower is not None:
            follower.stop()
            pose.set_track(follow_message="采集结束，底盘已停")

