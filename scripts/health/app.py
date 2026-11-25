#!/usr/bin/env python3
"""Flask application and process wiring for the fixed health station (:8084).

This is the thin composition layer: HTTP routes, the capture/aim worker threads
and the idle head-tracking loop. All real work lives in the sibling modules
(source/pose/gait/motion/store/views) and shared flags in ``state``. Keeping the
route handlers short makes the behaviour easy to audit and offline-test.
"""
import argparse
import sqlite3
import threading
import time
from datetime import datetime

import numpy as np
import requests
from flask import Flask, Response, jsonify, request, send_from_directory

from . import capture, livecloud, motion, pose, state, store, views
from .state import (DB_PATH, DEFAULT_SOURCE, HEALTH_DIR, ROBOT_API,
                    TARGET_DISTANCE)

app = Flask(__name__)


def stop_robot():
    try:
        requests.post(f"{ROBOT_API}/command", json={"intent": "stop"}, timeout=5)
    except Exception as e:
        print("robot stop failed:", e, flush=True)


@app.get("/")
def index():
    return views.HTML


@app.post("/api/prepare")
def prepare():
    stop_robot()
    return jsonify({"ok": True, "source": state.STATE["source"],
                    "message": "机器人已停稳"})


@app.post("/api/start")
def start():
    if state.STATE["running"]:
        return jsonify({"error": "already running"}), 409
    data = request.get_json(force=True, silent=True) or {}
    duration = float(data.get("duration", 10.0))
    source = str(data.get("source", state.STATE["source"]))
    state.STATE["source"] = source
    state.STATE["duration"] = duration
    stop_robot()
    threading.Thread(target=capture.run_capture,
                     args=(source, duration, 10), daemon=True).start()
    return jsonify({"ok": True, "duration": duration, "source": source})


@app.post("/api/stop")
def stop():
    state.STOP.set()
    try:
        motion.get_follower().stop()
    except Exception:
        pass
    stop_robot()
    return jsonify({"ok": True})


@app.post("/api/track")
def api_track():
    data = request.get_json(force=True, silent=True) or {}
    on = bool(data.get("on", True))
    pose.set_track(track=on,
                   track_message="头部跟随已开启" if on else "头部跟随已关闭")
    # Turning tracking off only stops this loop and frees the head lease. It no
    # longer calls /head {"center": true}, which on this build points at the
    # table and fought head_track.py for the next few seconds.
    if not on:
        try:
            motion.get_tracker().release_head()
        except Exception:
            pass
    return jsonify({"ok": True, "track": on})


@app.post("/api/follow")
def api_follow():
    """Turn base-following during capture on/off and set the standoff."""
    data = request.get_json(force=True, silent=True) or {}
    on = bool(data.get("on", True))
    dist = float(data.get("distance", state.STATE.get("follow_distance") or 1.0))
    dist = float(np.clip(dist, 0.5, 4.0))
    pose.set_track(follow=on, follow_distance=dist, follow_target=None,
                   follow_message=(f"采集时底盘跟随：开（目标 {dist:.1f} m，"
                                   "全身出框时自动拉远）") if on
                   else "采集时底盘跟随：关")
    if not on:
        try:
            motion.get_follower().reset()
            motion.get_follower().stop()
        except Exception:
            pass
    return jsonify({"ok": True, "follow": on, "distance": dist})


@app.post("/api/aim")
def api_aim():
    if state.STATE.get("aiming"):
        return jsonify({"ok": False, "error": "already aiming"}), 409
    data = request.get_json(force=True, silent=True) or {}
    target = float(data.get("target", TARGET_DISTANCE))
    threading.Thread(target=pose.aim_robot, args=(target,), daemon=True).start()
    return jsonify({"ok": True, "target": target})


@app.get("/api/history")
def api_history():
    with sqlite3.connect(DB_PATH) as db:
        db.row_factory = sqlite3.Row
        rows = db.execute(
            "SELECT * FROM sessions ORDER BY id DESC LIMIT 12").fetchall()
    return jsonify({"sessions": [store.row_to_latest(r) for r in rows]})


@app.get("/history")
def history_page():
    return views.HISTORY_HTML


@app.get("/api/history/trend")
def api_history_trend():
    """Trend series with cadence/step/symmetry/quality for the chart and UI.

    Backward compatible: each item keeps the original ``ts``,
    ``step_length_m`` and ``risk`` keys and adds the extra fields the new
    trend card reads.
    """
    days = min(max(request.args.get("days", default=30, type=int), 1), 365)
    rows = store.recent_sessions(limit=400)
    values = []
    for r in reversed(rows):
        try:
            cutoff = time.time() - days * 86400
            if datetime.fromisoformat(r["ts"]).timestamp() < cutoff:
                continue
        except (ValueError, TypeError):
            pass
        values.append({
            "ts": r["ts"],
            "risk": r["risk"],
            "step_length_m": r["step_length_m"],
            "cadence_spm": r["cadence_spm"],
            "symmetry_pct": r["symmetry_pct"],
            "distance_m": r["distance_m"],
            "quality": r["quality"],
            # Additive dense-3D trend fields (None for legacy sessions).
            "gait_speed_mps": r.get("gait_speed_mps"),
            "com_sway_ml_m": r.get("com_sway_ml_m"),
            "fall_risk_index": r.get("fall_risk_index"),
            "fall_risk_level": r.get("fall_risk_level"),
            "has_3d": r.get("has_3d"),
            "backend": r.get("backend"),
        })
    return jsonify({"sessions": values})


@app.get("/api/export.csv")
def api_export_csv():
    """Download the recent sessions as CSV (spreadsheet / record keeping)."""
    limit = min(max(request.args.get("limit", default=200, type=int), 1), 1000)
    csv_text = store.sessions_csv(limit=limit)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return Response(
        csv_text,
        mimetype="text/csv",  # Flask appends charset=utf-8 itself
        headers={"Content-Disposition":
                 f'attachment; filename="xlerobot_health_{stamp}.csv"'},
    )


@app.get("/api/session/<int:sid>")
def api_session(sid):
    with sqlite3.connect(DB_PATH) as db:
        db.row_factory = sqlite3.Row
        row = db.execute("SELECT * FROM sessions WHERE id=?", (sid,)).fetchone()
    if row is None:
        return jsonify({"error": "not found"}), 404
    return jsonify({"latest": store.row_to_latest(row)})


@app.get("/api/status")
def status():
    with state.LOCK:
        return jsonify(dict(state.STATE))


@app.get("/api/cloud/live")
def api_cloud_live():
    """Downsampled current-frame cloud for the browser 3D preview.

    Display only: throttled to ~5 fps, capped at ``max`` points and never
    persisted. The capture pipeline's validated 3D metrics stay separate.
    """
    max_points = min(max(request.args.get("max", default=6000, type=int),
                         500), 20000)
    return jsonify(livecloud.snapshot(max_points=max_points))


@app.get("/files/<name>")
def files(name):
    return send_from_directory(HEALTH_DIR, name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8084)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--source", default=DEFAULT_SOURCE)
    ap.add_argument("--duration", type=float, default=10.0)
    ap.add_argument("--track", action="store_true",
                    help="start with head tracking enabled")
    ap.add_argument("--target-distance", type=float, default=2.6,
                    help="auto-framing distance in metres")
    ap.add_argument("--follow", action="store_true",
                    help="start with base following enabled during capture")
    ap.add_argument("--follow-distance", type=float, default=1.0,
                    help="requested standoff while capturing (clamped so the "
                         "full body stays in frame)")
    args = ap.parse_args()
    state.STATE["source"] = args.source
    state.STATE["duration"] = args.duration
    state.STATE["track"] = bool(args.track)
    state.STATE["follow"] = bool(args.follow)
    state.STATE["follow_distance"] = float(args.follow_distance)
    target_distance = args.target_distance
    pose.TARGET_DISTANCE = target_distance
    store.init_db()
    store.load_latest_result()
    state.LANDMARKER = pose.make_landmarker()
    threading.Thread(target=pose.idle_track_loop, daemon=True).start()
    print(f"health station on http://{args.host}:{args.port}", flush=True)
    print(f"source: {args.source}; track={state.STATE['track']}; "
          f"follow={state.STATE['follow']}({state.STATE['follow_distance']:.1f} m); "
          f"target={target_distance} m", flush=True)
    app.run(host=args.host, port=args.port, threaded=True)


if __name__ == "__main__":
    main()
