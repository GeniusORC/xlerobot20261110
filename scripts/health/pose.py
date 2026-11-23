#!/usr/bin/env python3
"""MediaPipe pose detection, auto-framing and the idle head-tracking loop.

This is the active-vision layer: it turns RGB(+depth) frames into a tracked
person and drives the motion clients. The idle loop only sends head commands
while tracking is on and no capture/aim is running, and every /head call is
leased (owner "health") so it cannot fight the face tracker or teleop.
"""
import time
import traceback

import cv2
import mediapipe as mp
import numpy as np
import requests
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

from . import gait, motion, source, state
from .state import MODEL, ROBOT_API, TARGET_DISTANCE
from .source import Source


def make_landmarker():
    base = python.BaseOptions(model_asset_path=MODEL)
    opts = vision.PoseLandmarkerOptions(
        base_options=base,
        running_mode=vision.RunningMode.VIDEO,
        num_poses=1,
        min_pose_detection_confidence=0.45,
        min_pose_presence_confidence=0.45,
        min_tracking_confidence=0.45,
    )
    return vision.PoseLandmarker.create_from_options(opts)



def make_image_landmarker():
    base = python.BaseOptions(model_asset_path=MODEL)
    opts = vision.PoseLandmarkerOptions(
        base_options=base,
        running_mode=vision.RunningMode.IMAGE,
        num_poses=1,
        min_pose_detection_confidence=0.4,
        min_pose_presence_confidence=0.4,
    )
    return vision.PoseLandmarker.create_from_options(opts)



def detect_person(frame, depth, K, scale):
    """Detect the largest full body; return (row, distance, (u, v)) or None."""
    if frame is None:
        return None
    if state.AIM_LANDMARKER is None:
        state.AIM_LANDMARKER = make_image_landmarker()
    h, w = frame.shape[:2]
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    res = state.AIM_LANDMARKER.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))
    if not res.pose_landmarks:
        return None
    lms = res.pose_landmarks[0]
    row = gait.extract(lms, w, h)
    dist = None
    if row is not None:
        if depth is not None and K is not None:
            gait.add_depth(row, depth, K, scale)
            if np.isfinite(row.get("dist_m", np.nan)):
                dist = row["dist_m"]
    else:
        # Only part of the body is visible.  Still report the torso so the
        # head can tilt until the full body enters the frame instead of
        # sweeping sideways forever.
        c = body_center(lms, w, h)
        if c is None:
            return None
        (u, v), _, _ = c
        if depth is not None and K is not None:
            dist = torso_distance(lms, depth, K, scale, w, h)
        return None, dist, (u, v)
    sh = row.get("px_hip")
    if sh is None:
        return None
    u = (row["px_hip"][0] + row["px_ls"][0] + row["px_rs"][0]) / 3.0
    v = (row["px_ls"][1] + row["px_rs"][1] + row["px_lh"][1] + row["px_rh"][1]) / 4.0
    return row, dist, (u, v)



def set_track(**kw):
    with state.TRACK_LOCK:
        state.STATE.update(kw)



def aim_robot(target=None, tol=0.45, timeout=40.0):
    """Drive to the working distance and aim the head at the person.

    Runs before a capture so the walk happens at 2-3 m with the full body in
    frame.  The base does *not* move during the capture itself: only the head
    pans, which the body-frame measurement is invariant to.
    """
    target = float(target or TARGET_DISTANCE)
    tracker = motion.get_tracker()
    set_track(aiming=True, track_message="正在寻找站立位置")
    t0 = time.time()
    last = None
    try:
        while time.time() - t0 < timeout:
            if tracker.fails >= 6:
                set_track(aiming=False,
                          track_message="机器人未连接：请先启动 robot_api.py（8090）")
                return
            src = source.get_track_source()
            frame = src.read()
            depth, K = src.read_depth()
            person = detect_person(frame, depth, K, src.depth_scale)
            if person is None:
                # Search in a sensible order.  The centred pose points at the
                # floor, so first tilt up to roughly eye level, then sweep a
                # modest horizontal arc.  A real person is normally in front;
                # this finds them in a few seconds instead of oscillating.
                try:
                    pos = requests.get(f"{ROBOT_API}/head", timeout=1.5).json()
                    tilt_now = float(pos.get("tilt", 0.0))
                    pan_now = float(pos.get("pan", 0.0))
                except Exception:
                    tilt_now, pan_now = 0.0, 0.0
                if tilt_now > -60.0:
                    tracker.head(dtilt=-8.0)
                elif pan_now > 28.0:
                    tracker.head(dpan=-12.0)
                elif pan_now < -28.0:
                    tracker.head(dpan=12.0)
                else:
                    tracker.head(dpan=12.0 * tracker.search_dir)
                    tracker.search_dir *= -1.0
                set_track(track_message="没看到全身，正在调整视角寻找")
                time.sleep(0.6)
                continue
            row, dist, (u, v) = person
            h, w = frame.shape[:2]
            ex = (u - w / 2.0) / w
            ey = (v - 0.45 * h) / h
            set_track(distance_m=None if dist is None else round(dist, 2))
            last = (row, dist, ex)
            if dist is not None:
                if dist > target + tol:
                    dur = float(np.clip((dist - target) / 0.05, 0.3, 2.5))
                    set_track(track_message=f"距离 {dist:.1f} m，向前靠近")
                    tracker.drive(0.05, 0.0, dur)
                    time.sleep(dur + 0.35)
                    continue
                if dist < target - tol:
                    dur = float(np.clip((target - dist) / 0.05, 0.3, 2.5))
                    set_track(track_message=f"距离 {dist:.1f} m，向后退一点")
                    tracker.drive(-0.05, 0.0, dur)
                    time.sleep(dur + 0.35)
                    continue
            if abs(ex) > 0.05 or abs(ey) > 0.08:
                tracker.step(u, v, w, h, v_frac=0.45, adapt=True)
                set_track(track_message=(
                    f"正在对准您（水平 {ex * 100:+.0f}% / "
                    f"垂直 {ey * 100:+.0f}%）"))
                time.sleep(0.25)
                continue
            if (row is not None and dist is not None
                    and abs(dist - target) <= tol
                    and abs(ex) <= 0.05 and abs(ey) <= 0.08):
                set_track(aiming=False,
                          track_message=f"已就位：距离 {dist:.1f} m，可以开始采集")
                return
            time.sleep(0.2)
        msg = "自动取景超时"
        if last is not None and last[1] is not None:
            msg += f"（最后距离 {last[1]:.1f} m）"
        set_track(aiming=False, track_message=msg + "，可手动调整后采集")
    except Exception as e:
        traceback.print_exc()
        set_track(aiming=False, track_message=f"取景失败: {type(e).__name__}: {e}")



def body_center(lms, w, h):
    """Torso centre from raw pose landmarks (works for upper-body views).

    Returns ((u, v), v_frac, visibility) or None.  Unlike ``extract`` this does
    not require the full body, so it can track someone sitting or standing
    close to the camera.
    """
    def pt(i, min_vis=0.4):
        p = lms[i]
        if getattr(p, "visibility", 0.0) < min_vis:
            return None
        return np.array([p.x * w, p.y * h], dtype=float)

    pts = [pt(i) for i in (11, 12, 23, 24)]
    pts = [p for p in pts if p is not None]
    if len(pts) >= 2:
        c = np.mean(pts, axis=0)
        return c, 0.45, 1.0
    nose = pt(0, 0.3)
    if nose is not None:
        return nose, 0.33, 0.5
    return None



def torso_distance(lms, depth, K, scale, w, h):
    """Median depth at the torso, usable even when the full body is out of view.

    Full-body ``extract`` rejects frames with a knee or ankle outside the image,
    which happens while walking.  The base follower must not stop for that
    reason, so it falls back to the four torso joints.
    """
    if depth is None or K is None:
        return None
    zs = []
    for i in (11, 12, 23, 24):
        p = lms[i]
        if getattr(p, "visibility", 0.0) >= 0.4:
            z = gait.depth_patch(depth, p.x * w, p.y * h, radius=8, scale=scale)
            if np.isfinite(z):
                zs.append(z)
    return float(np.median(zs)) if zs else None



def idle_track_loop():
    """Keep the head on the person while idle (visible camera motion)."""
    while True:
        try:
            if (state.STATE.get("track") and not state.STATE.get("running")
                    and not state.STATE.get("aiming")):
                tracker = motion.get_tracker()
                if tracker.fails >= 5:
                    set_track(track_message="机器人未连接：请先启动 "
                                            "robot_api.py（8090）")
                    time.sleep(1.5)
                    continue
                src = source.get_track_source()
                frame = src.read()
                depth, K = src.read_depth()
                if frame is not None:
                    h, w = frame.shape[:2]
                    if state.AIM_LANDMARKER is None:
                        state.AIM_LANDMARKER = make_image_landmarker()
                    res = state.AIM_LANDMARKER.detect(mp.Image(
                        image_format=mp.ImageFormat.SRGB,
                        data=cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
                    target = None
                    if res.pose_landmarks:
                        target = body_center(res.pose_landmarks[0], w, h)
                    if target is not None:
                        (u, v), v_frac, _ = target
                        tracker.step(u, v, w, h, v_frac=v_frac,
                                     kp=(30.0, 40.0), adapt=True)
                        if depth is not None and K is not None:
                            z = gait.depth_patch(depth, u, v, radius=8,
                                            scale=src.depth_scale)
                            if np.isfinite(z):
                                set_track(distance_m=round(z, 2))
                        set_track(track_message="头部跟随中")
                    else:
                        set_track(track_message="没有看到人，头部保持不动")
        except Exception:
            traceback.print_exc()
        time.sleep(0.15)

