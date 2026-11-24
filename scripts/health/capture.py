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

from . import gait, motion, pose, state, store
from .source import Source
from .state import HEALTH_DIR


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
        pose_path = os.path.join(HEALTH_DIR, f"pose_{ts}.png")
        gait_path = os.path.join(HEALTH_DIR, f"gait_{ts}.png")
        json_path = os.path.join(HEALTH_DIR, f"metrics_{ts}.json")
        if last_overlay is not None:
            cv2.imwrite(pose_path, last_overlay)
        gait.plot_gait(series, fps, gait_path)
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
            "quality": store.session_quality(metrics),
            "report": report,
            "tips": tips,
            "risk": risk,
            "pose": pose_name,
            "gait": gait_name,
            "json": json_name,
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

