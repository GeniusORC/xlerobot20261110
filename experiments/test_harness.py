#!/usr/bin/env python3
"""Offline regression tests for the Route A safety guards and pipelines.

Run with:  ./scripts/check.sh          (compile + this suite)
or:        .venv/bin/python experiments/test_harness.py

These are offline unit tests: no robot, no network, no LLM endpoint. They lock
the behaviors a reviewer would most want to see verified:

  1. deterministic narration/metaphor text never reaches a robot tool, while
     short imperative commands still do;
  2. every harness in one invocation writes into the same run directory;
  3. head-authority leases and follow/stop precedence;
  4. the 2D gait, point-cloud, 3D gait and fall-risk pipelines on synthetic data;
  5. capture/storage/CSV integration and the display-only live cloud;
  6. the PEAR planner whitelist, limits, negation refusal and CLI;
  7. the preflight secret/bind scanners.
"""
import os
import sys
import tempfile
from contextlib import contextmanager
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "experiments"))
os.environ.setdefault("XLEROBOT_AGENT_SETTINGS",
                      str(ROOT / "data" / "experiments" / "_test_settings.json"))

import agent_brain  # noqa: E402
import voice_web  # noqa: E402


def check(label, got, want):
    ok = got == want
    print(f"{'ok ' if ok else 'FAIL'} {label}: got={got!r} want={want!r}")
    return ok


def test_stop_and_intent():
    good = []
    # Short imperative stops still halt.
    for t in ("停下", "别动", "停止", "不要动", "停住"):
        good.append(check(f"stop {t}", voice_web.map_intent(t), "stop"))
    # Metaphorical / narrative stop must not.
    for t in ("你能停下来听我说吗", "他想停下来歇会儿再走"):
        good.append(check(f"no-stop {t}", voice_web.map_intent(t), "unknown"))
    return all(good)


def test_narration_guard():
    good = []
    # Narration containing motion words is not a direct command.
    for t in ("我孙子跟着我去公园了", "我昨天后退了一步，吓了一跳",
              "左转的时候要小心车", "看到你过来我就开心",
              "你能停下来听我说吗"):
        good.append(check(f"narration {t}", agent_brain.is_direct_command(t), False))
    # Real short commands are direct commands.
    for t in ("前进", "后退", "左转", "过来", "看我", "跟着我", "停下"):
        good.append(check(f"command {t}", agent_brain.is_direct_command(t), True))
    return all(good)


def test_run_dir_sharing():
    import run_common
    with tempfile.TemporaryDirectory() as tmp:
        os.environ["XLEROBOT_EXPERIMENT_ROOT"] = tmp
        os.environ["XLEROBOT_RUN_ID"] = "20990101_000000"
        a = run_common.run_dir("llm_eval")
        b = run_common.run_dir("latency")
        ok = check("shared run id", a.parent == b.parent, True)
        ok &= check("run id value", a.parent.name, "20990101_000000")
        # --out still wins.
        custom = run_common.run_dir("gait_check", out=Path(tmp) / "custom")
        ok &= check("explicit --out", custom.name, "custom")
        ok &= check("latest_run", run_common.latest_run().name, "20990101_000000")
        return ok


def _stub_tracker():
    """Replace tracker side effects with an in-memory call log (no subprocess).

    Returns ``(calls, restore)``; the caller must invoke ``restore`` so the
    monkeypatched track_manager functions do not leak into later tests.
    """
    calls = []

    def fake_start(mode, standoff=None):
        if mode not in voice_web.track_manager.MODES:
            return False, {"error": "bad mode"}
        calls.append(("start", mode))
        return True, {"running": True, "mode": mode, "pid": 4242}

    def fake_stop():
        calls.append(("stop", None))
        return True, {"running": False, "stopped_pid": 4242}

    saved = {
        "start": voice_web.track_manager.start,
        "stop": voice_web.track_manager.stop,
        "robot_follow": voice_web.robot_follow,
        "handle_intent": voice_web.handle_intent,
        "speech_file": voice_web.speech_file,
        "_push_history": voice_web._push_history,
    }
    voice_web.track_manager.start = fake_start
    voice_web.track_manager.stop = fake_stop
    voice_web.robot_follow = lambda on: {"ok": True, "follow": on}
    voice_web.handle_intent = lambda intent, text="": {"intent": intent, "reply": "ok"}
    voice_web.speech_file = lambda t: None
    voice_web._push_history = lambda *a, **k: None

    def restore():
        voice_web.track_manager.start = saved["start"]
        voice_web.track_manager.stop = saved["stop"]
        voice_web.robot_follow = saved["robot_follow"]
        voice_web.handle_intent = saved["handle_intent"]
        voice_web.speech_file = saved["speech_file"]
        voice_web._push_history = saved["_push_history"]

    return calls, restore


def test_head_track_routing():
    calls, restore = _stub_tracker()
    good = []
    try:
        # Head-only phrases start the tracker in head mode and never touch base.
        for t in ("看着我", "盯着我", "看着我的脸"):
            calls.clear()
            out = voice_web.route_text(t)
            good.append(check(f"head intent {t}", out.get("intent"), "head_track"))
            good.append(check(f"head engine {t}", out.get("engine"), "keyword"))
            good.append(check(f"head mode {t}", calls, [("start", "head")]))

        # Base follow phrases start the follower in follow mode.
        for t in ("跟着我", "跟我走"):
            calls.clear()
            out = voice_web.route_text(t)
            good.append(check(f"follow intent {t}", out.get("intent"), "follow_me"))
            good.append(check(f"follow mode {t}", ("start", "follow") in calls, True))

        # Off / stop phrases stop the tracker process, not just the base latch.
        for t in ("别跟了", "别看着我", "停下"):
            calls.clear()
            voice_web.route_text(t)
            good.append(check(f"stop tracker {t}", ("stop", None) in calls, True))

        # Narrative sentences containing the phrases must not start anything.
        for t in ("我孙子看着我去公园", "昨天我跟着我儿子买菜"):
            calls.clear()
            voice_web.route_text(t)
            good.append(check(f"no motion {t}", any(c[0] == "start" for c in calls), False))
    finally:
        restore()
    return all(good)


@contextmanager
def _isolated_track_manager():
    """Redirect every track_manager path into a temp dir.

    Without this, the start() success path appends a "# tracker start" marker
    to the real data/logs/head_track.log and writes PID files under data/run,
    polluting the production log the watcher reads. The lock must move too or
    two test runs would contend on the real advisory lock.
    """
    import track_manager
    saved = {name: getattr(track_manager, name) for name in
             ("RUN_DIR", "LOG_DIR", "PID_FILE", "MODE_FILE",
              "LOCK_FILE", "LOG_FILE")}
    with tempfile.TemporaryDirectory() as tmp:
        run = Path(tmp) / "run"
        log = Path(tmp) / "logs"
        run.mkdir()
        log.mkdir()
        track_manager.RUN_DIR = run
        track_manager.LOG_DIR = log
        track_manager.PID_FILE = run / "head_track.pid"
        track_manager.MODE_FILE = run / "head_track.mode"
        track_manager.LOCK_FILE = run / "head_track.lock"
        track_manager.LOG_FILE = log / "head_track.log"
        try:
            yield track_manager
        finally:
            for name, val in saved.items():
                setattr(track_manager, name, val)


def test_track_manager_state():
    with _isolated_track_manager() as track_manager:
        good = []
        # Invalid modes are rejected.
        ok, payload = track_manager.start("bogus")
        good.append(check("reject bad mode", ok, False))
        good.append(check("bad mode error", "error" in payload, True))
        # A stale PID left by a dead process is reconciled to "not running".
        track_manager.RUN_DIR.mkdir(parents=True, exist_ok=True)
        track_manager.PID_FILE.write_text("999999")
        track_manager.MODE_FILE.write_text("head")
        st = track_manager.status()
        good.append(check("stale pid cleared", st["running"], False))
        good.append(check("stale pid value", st["pid"], None))
        good.append(check("pid file removed", track_manager.PID_FILE.exists(), False))
        # Stop with nothing running is a clean no-op.
        ok, payload = track_manager.stop()
        good.append(check("stop idle ok", ok, True))

        # A tracker started by demo_manager (FOLLOW=1) is adopted into the
        # same PID/mode files, so start()/stop() find it instead of spawning
        # a second process.
        track_manager.adopt(4242, "follow")
        good.append(check("adopt records pid", track_manager._read_pid(), 4242))
        good.append(check("adopt records mode",
                          track_manager.MODE_FILE.read_text().strip(), "follow"))
        rejected = False
        try:
            track_manager.adopt(4242, "bogus")
        except ValueError:
            rejected = True
        good.append(check("adopt rejects bad mode", rejected, True))
        track_manager._clear_state()

        # Telemetry: written snapshots are read back, staleness is enforced,
        # and stop clears the file.
        track_manager.write_telemetry({"mode": "head", "distance_m": 1.23,
                                       "face_present": True, "pan": 2.0,
                                       "tilt": -60.0})
        tel = track_manager.read_telemetry()
        good.append(check("telemetry readback", tel is not None, True))
        good.append(check("telemetry distance",
                          tel and round(tel["distance_m"], 2), 1.23))
        good.append(check("telemetry timestamp added",
                          bool(tel and tel.get("ts")), True))
        # A snapshot older than the max age must be treated as stale.
        track_manager.write_telemetry({"ts": 0.0, "mode": "head"})
        good.append(check("stale telemetry None",
                          track_manager.read_telemetry(max_age_s=1.0), None))
        track_manager.write_telemetry({"mode": "follow"})
        track_manager._clear_state()
        good.append(check("telemetry cleared on stop",
                          track_manager.TELEMETRY_FILE.exists(), False))
        return all(good)


def test_track_manager_concurrency():
    """Five concurrent same-mode starts must spawn exactly one tracker.

    Reproduces the rapid double-click / web-vs-voice race that previously left
    overlapping head_track processes (visible as duplicate start markers and
    interleaved follow velocity commands in head_track.log).
    """
    import threading
    import time
    with _isolated_track_manager() as track_manager:
        spawned, issued = [], set()

        class FakeProc:
            def __init__(self, pid):
                self.pid = pid
                self.returncode = None

            def poll(self):
                return self.returncode

        real_popen = track_manager.subprocess.Popen
        real_robot = track_manager._robot_reachable
        real_alive = track_manager._alive
        real_ours = track_manager._is_our_tracker

        def fake_popen(cmd, **kw):
            time.sleep(0.3)  # widen the race window between spawn and PID write
            p = FakeProc(7000 + len(spawned))
            spawned.append(p)
            issued.add(p.pid)  # monotonic: a stopped PID is never reissued
            return p

        track_manager.subprocess.Popen = fake_popen
        track_manager._robot_reachable = lambda: True
        track_manager._alive = lambda pid: pid in issued
        track_manager._is_our_tracker = lambda pid: True
        track_manager._clear_state()  # start from no tracker despite earlier tests
        try:
            results = []
            threads = [threading.Thread(
                target=lambda: results.append(track_manager.start("head")[0]))
                for _ in range(5)]
            for t in threads:
                t.start()
            for t in threads:
                t.join()

            good = [check("concurrent spawn count", len(spawned), 1),
                    check("all starts ok", all(results), True),
                    check("one running tracker", track_manager.status()["running"], True)]

            # A mode switch under the lock still restarts cleanly exactly once.
            spawned.clear()
            ok, _ = track_manager.start("follow")
            good.append(check("mode switch ok", ok, True))
            good.append(check("mode now follow", track_manager.status()["mode"], "follow"))
            good.append(check("switch spawned once", len(spawned), 1))

            ok, _ = track_manager.stop()
            good.append(check("locked stop ok", ok, True))
            good.append(check("stopped after lock", track_manager.status()["running"], False))
            return all(good)
        finally:
            track_manager.subprocess.Popen = real_popen
            track_manager._robot_reachable = real_robot
            track_manager._alive = real_alive
            track_manager._is_our_tracker = real_ours
            track_manager._clear_state()


def test_head_authority():
    """Single-owner head lease: arbitration, renewal, expiry, and override."""
    import head_authority
    clock = {"t": 1000.0}
    auth = head_authority.HeadAuthority(lease_s=1.0,
                                        clock=lambda: clock["t"])
    good = []

    # First owner takes the free head.
    allowed, holder = auth.request("face", now=clock["t"])
    good.append(check("first owner granted", (allowed, holder), (True, "face")))
    # A different owner is refused while the lease is live.
    allowed, holder = auth.request("health", now=clock["t"] + 0.2)
    good.append(check("second owner refused", (allowed, holder),
                      (False, "face")))
    # The holder can renew, which pushes the expiry out.
    allowed, _ = auth.request("face", now=clock["t"] + 0.5)
    good.append(check("holder renews", allowed, True))
    # An unknown owner id is always refused.
    allowed, holder = auth.request("nobody", now=clock["t"] + 0.6)
    good.append(check("unknown owner refused", (allowed, holder),
                      (False, "face")))
    # Another owner still cannot release a lease it does not hold.
    good.append(check("non-holder release ignored",
                      auth.release("health", now=clock["t"] + 0.7), False))
    # After the lease lapses, the second owner can take over.
    clock["t"] += 2.0
    allowed, holder = auth.request("health", now=clock["t"])
    good.append(check("takeover after expiry", (allowed, holder),
                      (True, "health")))
    # The old owner is now the one refused.
    allowed, holder = auth.request("face", now=clock["t"] + 0.1)
    good.append(check("old owner now refused", (allowed, holder),
                      (False, "health")))
    # The holder releases, freeing the head for anyone.
    good.append(check("holder releases", auth.release("health"), True))
    allowed, holder = auth.request("teleop", now=clock["t"] + 0.2)
    good.append(check("free after release", (allowed, holder),
                      (True, "teleop")))
    # force_release overrides even a live holder.
    previous = auth.force_release()
    good.append(check("force release returns holder", previous, "teleop"))
    good.append(check("free after force", auth.status()["head_owner"], None))
    return all(good)


def test_health_gait_pipeline():
    """Offline gait math on a synthetic oscillating walk (no camera/robot).

    Locks the pure health.gait functions that previously had no offline
    coverage: depth sampling, metric analysis on body-frame foot motion, the
    empty/short-input guards, and the rule-based (non-clinical) report.
    """
    import os
    import tempfile

    import numpy as np
    from health import gait, store
    good = []

    # depth_patch: median in a window, NaN when empty/out of range.
    depth = (np.ones((20, 20), dtype=np.uint16) * 2000)  # 2.0 m at scale .001
    z = gait.depth_patch(depth, 10, 10, radius=3, scale=0.001)
    good.append(check("depth_patch median", round(z, 3), 2.0))
    good.append(check("depth_patch nan on none",
                      np.isnan(gait.depth_patch(None, 0, 0)), True))

    fps, n = 40, 40
    series = []
    for i in range(n):
        phase = 2 * np.pi * i / float(fps)  # 1 Hz gait
        series.append({
            "t": round(i / fps, 3),
            "knee_l": 120 + 30 * np.sin(phase),
            "knee_r": 120 + 30 * np.sin(phase + np.pi),
            "hip_l": 170 + 5 * np.sin(phase),
            "hip_r": 170 + 5 * np.sin(phase + np.pi),
            "trunk": 2 + 1.5 * np.sin(phase * 0.5),
            "ankle_ly": 0.5 + 0.08 * np.sin(phase),
            "ankle_ry": 0.5 + 0.08 * np.sin(phase + np.pi),
            "ankle_lx": 0.0, "ankle_rx": 0.0,
            "hip_x": 0.02 * np.sin(phase * 0.5),
            "dist_m": 2.0, "hip_x_m": 0.0,
            "foot_l_z": 2.0, "foot_r_z": 2.0,
            "foot_l_x": 0.0, "foot_r_x": 0.0, "hip_z_m": 2.0,
            "bf_l": 0.15 * np.sin(phase),
            "bf_r": 0.15 * np.sin(phase + np.pi),
            "bf_valid": True,
        })
    m = gait.analyze(series, n / fps, fps)
    good.append(check("analyze returns metrics", m is not None, True))
    good.append(check("all frames accepted", m["frames"], n))
    good.append(check("frame ratio", m["frame_ratio"], 1.0))
    good.append(check("depth used", m["depth_used"], True))
    good.append(check("body-frame detector", m["step_detector"],
                      "depth_body_frame"))
    # 40 frames at 1 Hz with two feet => peaks on both foot signals, >0 steps.
    good.append(check("steps detected (>0)", m["step_count"] > 0, True))
    good.append(check("metric step length finite",
                      isinstance(m["step_length_m"], (int, float)), True))

    # Guard: empty series yields None; metric metrics flag insufficient depth.
    good.append(check("empty analyze None", gait.analyze([], 5, 10), None))
    shallow = gait.metric_depth_metrics([{"dist_m": np.nan}] * 3)
    good.append(check("shallow depth not used", shallow["depth_used"], False))

    # plot_gait must render headlessly (regression: the package split once
    # dropped the matplotlib import, causing a NameError at capture time).
    plot_path = os.path.join(tempfile.mkdtemp(), "gait.png")
    gait.plot_gait(series, fps, plot_path)
    good.append(check("plot_gait writes png",
                      os.path.exists(plot_path) and os.path.getsize(plot_path) > 0,
                      True))

    # Report must stay non-clinical and flag the insufficient-data branch.
    _, _, risk = store.make_report(m)
    good.append(check("report risk in label set",
                      risk in ("低", "中", "高", "数据不足"), True))
    bad = {"step_count": 0, "duration_s": 1.0, "frame_ratio": 0.1,
           "depth_used": False}
    _, _, bad_risk = store.make_report(bad)
    good.append(check("weak capture labelled insufficient",
                      bad_risk, "数据不足"))

    # Quality badge thresholds.
    good.append(check("quality good",
                      store.session_quality(
                          {"frame_ratio": 0.9, "frames": 40,
                           "depth_frames": 38, "step_count": 8})["level"],
                      "good"))
    good.append(check("quality fair",
                      store.session_quality(
                          {"frame_ratio": 0.5, "frames": 20,
                           "depth_frames": 8, "step_count": 4})["level"],
                      "fair"))
    good.append(check("quality poor",
                      store.session_quality(
                          {"frame_ratio": 0.2, "frames": 8,
                           "depth_frames": 2, "step_count": 1})["level"],
                      "poor"))

    # CSV export against an isolated temp DB (never touches real data/).
    tmp_db = os.path.join(tempfile.mkdtemp(), "t_health.db")
    real_db = store.DB_PATH
    store.DB_PATH = tmp_db
    try:
        store.init_db()
        metrics = {"frame_ratio": 0.9, "frames": 36, "depth_frames": 34,
                   "step_count": 8, "duration_s": 10, "cadence_spm": 90,
                   "knee_symmetry_pct": 5, "distance_m": 2.0,
                   "step_length_m": 0.5, "depth_used": True}
        report, tips, risk = store.make_report(metrics)
        store.save_session("20990101_000000", metrics, report, tips, risk,
                           None, None, "metrics_x.json")
        rows = store.recent_sessions()
        good.append(check("export row count", len(rows), 1))
        good.append(check("export row has quality",
                          rows[0]["quality"]["level"], "good"))
        csv_text = store.sessions_csv()
        good.append(check("csv header present",
                          csv_text.splitlines()[0].startswith("ts,risk,"), True))
        good.append(check("csv has one data row",
                          len(csv_text.strip().splitlines()), 2))
    finally:
        store.DB_PATH = real_db
    return all(good)


def test_health_pointcloud_pipeline():
    """Offline depth->XYZ->ground->body segmentation on analytic geometry.

    Locks health.pointcloud under BOTH backends (open3d when importable, plus
    the numpy/scipy/sklearn fallback): back-projection against the proven
    gait._unproject formula, voxel downsampling, RANSAC ground recovery on an
    exact known plane, person-cluster segmentation, one-reference-cloud
    persistence, the backend label, and graceful degradation on degenerate
    input. No camera, robot, network or real data/ writes.
    """
    import os
    import tempfile

    import numpy as np
    from health import gait, pointcloud as pc

    good = []
    fx = fy = 386.0
    cx, cy = 320.0, 240.0
    K = (fx, fy, cx, cy)
    scale = 0.001
    H, W = 480, 640

    # numpy always runs; open3d only when importable, so the harness stays
    # green on machines without the heavy dependency.
    backends = ["numpy"]
    try:
        import open3d  # noqa: F401
        backends = ["open3d", "numpy"]
    except Exception:
        pass
    good.append(check("pointcloud backend label",
                      pc.BACKEND in ("open3d", "numpy"), True))

    saved_backend = pc.BACKEND
    fit_normals, fit_d = {}, {}
    try:
        for backend in backends:
            pc.BACKEND = backend
            tag = f"[{backend}]"

            # -- Fixture A: depth rendered from an EXACT known plane -------
            # Camera pitched DOWN by `pitch`: the upward ground normal tilts
            # toward +Z, so n0 = [0, -cos, -sin]. Floor pixels lie below the
            # horizon row and intersect in front of the camera (positive z).
            pitch = np.deg2rad(10.0)
            n0 = np.array([0.0, -np.cos(pitch), -np.sin(pitch)])
            z_center = 1.4                      # plane depth at image centre
            d0 = -(z_center * n0[2])            # plane equation n0.p + d0 = 0
            u = np.arange(W)
            v = np.arange(H)
            U, V = np.meshgrid(u, v)
            ray = np.stack([(U - cx) / fx, (V - cy) / fy,
                            np.ones_like(U, dtype=float)], axis=0)
            z_plane = (-d0) / np.tensordot(n0, ray, axes=1)
            horizon_v = cy - fx * np.tan(pitch)
            floor_mask = V >= int(np.floor(horizon_v)) + 2
            z_m = np.where(floor_mask, z_plane, 2.5)  # wall above the floor
            rng = np.random.default_rng(42)
            depth = np.clip(z_m / scale + rng.normal(0, 3.0, z_m.shape),
                            1, 65535).astype(np.uint16)

            cloud = pc.depth_to_xyz(depth, K, scale, stride=4)
            good.append(check(f"{tag} cloud key set",
                              sorted(cloud.keys()),
                              ["K", "valid_mask", "xyz"]))
            good.append(check(f"{tag} cloud xyz is Nx3",
                              cloud["xyz"].ndim == 2
                              and cloud["xyz"].shape[1] == 3, True))
            good.append(check(f"{tag} valid mask shape",
                              cloud["valid_mask"].shape, (H, W)))

            # Back-projection matches the proven analytic _unproject formula
            # at a floor pixel (valid in-range depth, on the stride grid).
            pu, pv = 320, 400
            expect = gait._unproject(pu, pv, float(depth[pv, pu]) * scale, K)
            err = float(np.linalg.norm(cloud["xyz"] - expect, axis=1).min())
            good.append(check(f"{tag} unproject err <1e-6m",
                              bool(err < 1e-6), True))

            roi_cloud = pc.depth_to_xyz(depth, K, scale,
                                        roi=(200, 200, 440, 440), stride=8)
            good.append(check(f"{tag} roi+stride shrinks cloud",
                              bool(roi_cloud["xyz"].shape[0]
                                    < cloud["xyz"].shape[0]), True))

            # -- Ground recovery versus the analytic plane ----------------
            ground = pc.fit_ground(cloud["xyz"])
            good.append(check(f"{tag} ground key set",
                              sorted(ground.keys()),
                              ["d", "inlier_ratio", "inliers",
                               "normal", "rmse"]))
            n = np.asarray(ground["normal"], dtype=float)
            cosang = float(np.clip(np.dot(n / np.linalg.norm(n), n0), -1, 1))
            ang = float(np.degrees(np.arccos(cosang)))
            fit_normals[backend] = n
            fit_d[backend] = float(ground["d"])
            good.append(check(f"{tag} ground normal within 2deg",
                              bool(ang < 2.0), True))
            good.append(check(f"{tag} ground rmse <10mm",
                              bool(ground["rmse"] is not None
                                   and ground["rmse"] < 0.010), True))
            good.append(check(f"{tag} ground inlier ratio >0.9",
                              bool(ground["inlier_ratio"] > 0.9), True))
            good.append(check(f"{tag} ground offset within 20mm",
                              bool(abs(ground["d"] - d0) < 0.020), True))
            good.append(check(f"{tag} normal canonical upward",
                              bool(n[1] < 0.0), True))

            # -- Voxel downsampling on a half-voxel lattice ---------------
            lattice = (np.arange(5) + 0.5) * 0.1
            lx, ly, lz = np.meshgrid(lattice, lattice, lattice, indexing="ij")
            lattice_pts = np.stack([lx.ravel(), ly.ravel(), lz.ravel()], 1)
            down = pc.downsample(lattice_pts, voxel=0.1)
            good.append(check(f"{tag} downsample one point per voxel",
                              int(down.shape[0]), 125))
            good.append(check(f"{tag} downsample empty stays empty",
                              pc.downsample(np.zeros((0, 3))).shape, (0, 3)))

            # -- Fixture B: exact floor grid + standing person column ------
            t1 = np.array([1.0, 0.0, 0.0])
            t2 = np.cross(n0, t1)
            base = -d0 * n0
            ii, jj = np.meshgrid(np.arange(-20, 21), np.arange(0, 24))
            floor_pts = (base[None, :]
                         + ii.ravel()[:, None] * 0.05 * t1
                         + jj.ravel()[:, None] * 0.05 * t2)
            anchor = base + 1.0 * t2
            heights = (np.arange(2, 20) * 0.1)              # 0.2 .. 1.9 m
            # Standing person: a thin 3x3 cross-section column so the cluster
            # clears segment_body's min_points guard and exercises real
            # nearest-centroid clustering rather than the size guard alone.
            offsets = np.array([[-0.04, 0.0, 0.04]])
            ox, oz = np.meshgrid(offsets, offsets)
            cross = np.stack([ox.ravel(), np.zeros(9), oz.ravel()], 1)
            person_pts = np.concatenate([
                anchor[None, :] + h * n0 + cross for h in heights], 0)
            scene = np.vstack([floor_pts, person_pts]).astype(np.float32)
            # Exact analytic ground isolates segmentation from RANSAC noise.
            exact_ground = {"normal": n0.astype(np.float32),
                            "d": float(d0)}
            column_center = anchor + float(np.mean(heights)) * n0
            seg = pc.segment_body(scene, exact_ground,
                                  centroid=column_center,
                                  centroid_radius=0.5,
                                  height_band=(0.05, 2.0))
            good.append(check(f"{tag} segment key set",
                              sorted(seg.keys()),
                              ["body", "centroid", "coverage"]))
            good.append(check(f"{tag} person cluster retained",
                              bool(seg["body"].shape[0]
                                    >= len(person_pts) - 2), True))
            body_h = np.asarray(seg["body"], dtype=float) @ n0 + d0
            good.append(check(f"{tag} no floor leaks into body",
                              bool((body_h > 0.05 - 1e-6).all()), True))
            good.append(check(f"{tag} body coverage positive",
                              bool(seg["coverage"] > 0.0), True))
            # Below min_points -> graceful empty body (the coverage fallback).
            tiny = pc.segment_body(floor_pts[:5], exact_ground,
                                   min_points=20)
            good.append(check(f"{tag} tiny scene yields empty body",
                              tiny["body"].shape, (0, 3)))

            # -- One reference cloud per session ---------------------------
            tmp = tempfile.mkdtemp()
            ref_path = pc.save_reference_cloud(
                os.path.join(tmp, "ref.ply"), seg["body"])
            good.append(check(f"{tag} reference cloud written",
                              bool(ref_path and os.path.exists(ref_path)), True))
            good.append(check(f"{tag} empty cloud save returns None",
                              pc.save_reference_cloud(
                                  os.path.join(tmp, "x.ply"),
                                  np.zeros((0, 3))), None))

            # -- Degenerate inputs must never raise ------------------------
            good.append(check(f"{tag} none depth -> empty",
                              pc.depth_to_xyz(None, K)["xyz"].shape, (0, 3)))
            good.append(check(f"{tag} zero depth -> empty",
                              pc.depth_to_xyz(
                                  np.zeros((10, 10), np.uint16), K
                              )["xyz"].shape, (0, 3)))
            good.append(check(f"{tag} missing intrinsics -> empty",
                              pc.depth_to_xyz(depth, None)["xyz"].shape,
                              (0, 3)))
            good.append(check(f"{tag} empty cloud ground no normal",
                              pc.fit_ground(np.zeros((0, 3)))["normal"]
                              is None, True))
            good.append(check(f"{tag} sparse cloud ground no normal",
                              pc.fit_ground(np.random.rand(5, 3))["normal"]
                              is None, True))
            good.append(check(f"{tag} empty segmentation graceful",
                              pc.segment_body(
                                  np.zeros((0, 3)), exact_ground
                              )["body"].shape, (0, 3)))
            good.append(check(f"{tag} missing ground graceful",
                              pc.segment_body(
                                  scene, {"normal": None, "d": None}
                              )["body"].shape, (0, 3)))

        # The two backends must agree geometrically on the same rendered scene.
        if len(backends) == 2:
            na, nb = fit_normals["open3d"], fit_normals["numpy"]
            cross_ang = float(np.degrees(np.arccos(
                np.clip(abs(float(np.dot(na, nb))), -1, 1))))
            good.append(check("backends ground normal agree <1deg",
                              bool(cross_ang < 1.0), True))
            good.append(check("backends ground offset agree <5mm",
                              bool(abs(fit_d["open3d"] - fit_d["numpy"])
                                    < 0.005), True))
    finally:
        pc.BACKEND = saved_backend
    return all(good)


def test_health_threed_pipeline():
    """Offline ground-relative 3D skeleton, frame and CoM (no camera/robot).

    Locks health.threed on an analytic standing skeleton: the ground frame
    must recover the known right/up/fwd axes (right-handed), ground-frame
    heights must match the constructed heights, joints_3d must round-trip a
    synthetic depth image, 3D knee angle and trunk lean must read the known
    geometry, CoM must be a bounded interior estimate, and degenerate input
    must degrade gracefully rather than raise.
    """
    import numpy as np
    from health import threed

    good = []
    # Flat ground: upward normal (0,-1,0), camera-frame floor at y=+0.6,
    # so up . p + d = 0 gives d = 0.6.
    ground = {"normal": np.array([0.0, -1.0, 0.0], np.float32), "d": 0.6}
    Z0 = 1.8

    def pt(right_m, height_m, fwd_m=0.0):
        # ground-frame (right, up, fwd) -> OpenCV camera (x, y, z); up=-Y.
        return np.array([right_m, 0.6 - height_m, Z0 + fwd_m])

    joints = {
        "nose": pt(0.0, 1.62),
        "ls": pt(-0.18, 1.45), "rs": pt(0.18, 1.45),
        "le": pt(-0.22, 1.15), "re": pt(0.22, 1.15),
        "lw": pt(-0.24, 0.85), "rw": pt(0.24, 0.85),
        "lh": pt(-0.10, 0.95), "rh": pt(0.10, 0.95),
        "lk": pt(-0.11, 0.50), "rk": pt(0.11, 0.50),
        "la": pt(-0.12, 0.02), "ra": pt(0.12, 0.02),
    }

    # -- Ground frame recovers the known closed-form axes ------------------
    frame = threed.build_ground_frame(ground)
    good.append(check("threed frame not None", frame is not None, True))
    good.append(check("threed up axis",
                      np.allclose(frame["up"], [0, -1, 0], atol=1e-9), True))
    good.append(check("threed right axis",
                      np.allclose(frame["right"], [1, 0, 0], atol=1e-9), True))
    good.append(check("threed fwd axis",
                      np.allclose(frame["fwd"], [0, 0, 1], atol=1e-9), True))
    good.append(check("threed axes orthonormal",
                      bool(abs(np.dot(frame["up"], frame["right"])) < 1e-9
                           and abs(np.dot(frame["right"], frame["fwd"])) < 1e-9
                           and abs(np.dot(frame["fwd"], frame["up"])) < 1e-9),
                      True))
    good.append(check("threed right-handed fwd=up x right",
                      np.allclose(frame["fwd"],
                                  np.cross(frame["up"], frame["right"]),
                                  atol=1e-9), True))

    # -- Ground-frame heights match the constructed heights -----------------
    g_ankle = threed.to_ground_frame(joints["la"], frame)
    g_nose = threed.to_ground_frame(joints["nose"], frame)
    good.append(check("threed ankle height 0.02",
                      bool(abs(g_ankle[1] - 0.02) < 1e-6), True))
    good.append(check("threed nose height 1.62",
                      bool(abs(g_nose[1] - 1.62) < 1e-6), True))
    good.append(check("threed right coordinate preserved",
                      bool(abs(g_ankle[0] - (-0.12)) < 1e-6), True))

    # -- CoM is a bounded interior estimate ---------------------------------
    com = threed.estimate_com(joints)
    com_g = threed.to_ground_frame(com, frame)
    good.append(check("threed CoM finite", bool(np.isfinite(com).all()), True))
    good.append(check("threed CoM height in (0.3, 1.2)",
                      bool(0.3 < com_g[1] < 1.2), True))

    # -- 3D knee angle reads the (near-straight) constructed leg ------------
    knee = threed.angle3d(joints["lh"], joints["lk"], joints["la"])
    good.append(check("threed straight knee ~180",
                      bool(abs(knee - 180.0) < 1.0), True))
    # A deliberately bent knee: move the knee forward 0.4 m.
    bent = dict(joints)
    bent["lk"] = pt(-0.11, 0.50, fwd_m=0.40)
    knee_bent = threed.angle3d(bent["lh"], bent["lk"], bent["la"])
    good.append(check("threed bent knee < straight",
                      bool(knee_bent < knee - 20.0), True))

    # -- frame_pose bundle, coverage and trunk lean -------------------------
    pose = threed.frame_pose(joints, ground)
    good.append(check("threed pose bundle",
                      pose is not None and pose["coverage"] == 1.0, True))
    good.append(check("threed upright lean ~0",
                      bool(abs(pose["trunk_lean_3d_deg"]) < 1.0), True))
    good.append(check("threed pose joint angles finite",
                      bool(np.isfinite(pose["angles"]["knee_3d_l"])
                           and np.isfinite(pose["angles"]["hip_3d_r"])), True))
    good.append(check("threed pose CoM ground frame",
                      pose["com_ground"] is not None
                      and pose["com_ground"].shape == (3,), True))
    tilted = dict(joints)
    tilted["ls"] = pt(-0.18, 1.45, fwd_m=0.25)
    tilted["rs"] = pt(0.18, 1.45, fwd_m=0.25)
    lean_pose = threed.frame_pose(tilted, ground)
    # arctan(0.25 / 1.45-ish shoulder height) -> clearly forward-leaning.
    good.append(check("threed tilted lean > 10deg",
                      bool(lean_pose["trunk_lean_3d_deg"] > 10.0), True))

    # -- joints_3d round-trips a synthetic depth image ----------------------
    fx = fy = 386.0
    cx, cy = 320.0, 240.0
    K = (fx, fy, cx, cy)
    scale = 0.001
    H, W = 480, 640
    depth = np.zeros((H, W), np.uint16)
    landmarks_px = {}
    for name, p in joints.items():
        z = float(p[2])
        u = int(round(cx + p[0] * fx / z))
        v = int(round(cy + p[1] * fy / z))
        if 0 <= u < W and 0 <= v < H:
            depth[max(0, v - 6):v + 7, max(0, u - 6):u + 7] = int(z / scale)
            landmarks_px[name] = (u, v)
    j3 = threed.joints_3d(landmarks_px, depth, K, scale=scale)
    good.append(check("threed joints_3d lifted all joints",
                      len(j3) == len(landmarks_px), True))
    max_err = max(float(np.linalg.norm(j3[n] - joints[n]))
                  for n in j3 if n in joints)
    good.append(check("threed joints_3d round-trip <5mm",
                      bool(max_err < 0.005), True))
    # Cloud refinement: a dense point exactly at the joint is selected.
    cloud = np.asarray(list(joints.values()), dtype=np.float32)
    j3c = threed.joints_3d(landmarks_px, depth, K, cloud_xyz=cloud,
                           scale=scale, match_radius_m=0.05)
    good.append(check("threed joints_3d cloud refinement works",
                      bool("la" in j3c and np.isfinite(j3c["la"]).all()), True))
    # Normalised-landmark input path (values in [0,1]).
    norm = {n: (landmarks_px[n][0] / W, landmarks_px[n][1] / H)
            for n in landmarks_px}
    j3n = threed.joints_3d(norm, depth, K, scale=scale, width=W, height=H)
    good.append(check("threed joints_3d normalised landmarks",
                      bool(j3n and np.isfinite(j3n["nose"]).all()), True))

    # -- Graceful degradation -----------------------------------------------
    good.append(check("threed no ground -> None frame",
                      threed.build_ground_frame(None) is None, True))
    good.append(check("threed sparse joints -> None pose",
                      threed.frame_pose({"ls": joints["ls"]}, ground)
                      is None, True))
    good.append(check("threed empty CoM None",
                      threed.estimate_com({}) is None, True))
    good.append(check("threed angle3d None -> nan",
                      bool(np.isnan(threed.angle3d(None, joints["lk"],
                                                   joints["la"]))), True))
    good.append(check("threed joints_3d no depth -> empty",
                      threed.joints_3d(landmarks_px, None, K) == {}, True))
    return all(good)


_WALK_FPS, _WALK_DUR, _WALK_TC, _WALK_STRIDE = 50.0, 6.0, 1.0, 1.2


def _synthetic_walk(stance_frac=0.5):
    """Return (bundles, bf_l, bf_r, t) for an analytic steady walk.

    Shared by the P3 gait-metrics test and the P4 fall-risk test. Each foot
    follows a stance/swing schedule (planted, then a smoothstep swing with a
    sine height arc) over flat ground while the body advances at
    stride/cycle. Joints are built in the ground frame and fed through the
    real ``threed.frame_pose``, so the returned bundles are exactly what the
    live pipeline would produce.
    """
    import numpy as np
    from health import threed

    fps, dur, tc, stride = _WALK_FPS, _WALK_DUR, _WALK_TC, _WALK_STRIDE
    step = stride / 2.0
    speed = stride / tc
    stance_h, clear, z0, d = 0.02, 0.10, 1.8, 0.6
    ground = {"normal": np.array([0.0, -1.0, 0.0], np.float32), "d": d}

    def foot_traj(t, ct, cx):
        i = int(np.searchsorted(ct, t, side="right") - 1)
        i = max(0, min(i, len(ct) - 2))
        t0, x0, t1 = ct[i], cx[i], ct[i + 1]
        stance_end = t0 + stance_frac * tc
        if t <= stance_end:
            return x0, stance_h
        u = min(max((t - stance_end) / max(t1 - stance_end, 1e-9), 0.0), 1.0)
        e = u * u * (3 - 2 * u)          # smoothstep swing
        return x0 + stride * e, stance_h + clear * np.sin(np.pi * u)

    n = int(dur * fps)
    t = 0.02 + np.arange(n) / fps
    ct_l = np.array([k * tc for k in range(-2, 16)], float)
    cx_l = np.array([k * stride for k in range(-2, 16)], float)
    ct_r = np.array([k * tc + tc / 2 for k in range(-2, 16)], float)
    cx_r = np.array([k * stride + step for k in range(-2, 16)], float)
    bundles, bf_l, bf_r = [], [], []
    for ti in t:
        s_l, h_l = foot_traj(ti, ct_l, cx_l)
        s_r, h_r = foot_traj(ti, ct_r, cx_r)
        hip = speed * ti
        com_up = 0.9 + 0.02 * np.sin(2 * np.pi * ti / tc)
        jg = {
            "la": (-0.10, h_l, z0 + s_l), "ra": (0.10, h_r, z0 + s_r),
            "lh": (-0.10, com_up - 0.10, z0 + hip),
            "rh": (0.10, com_up - 0.10, z0 + hip),
            "lk": (-0.10, (com_up - 0.10 + h_l) / 2, z0 + (hip + s_l) / 2),
            "rk": (0.10, (com_up - 0.10 + h_r) / 2, z0 + (hip + s_r) / 2),
            "ls": (-0.18, com_up + 0.45, z0 + hip),
            "rs": (0.18, com_up + 0.45, z0 + hip),
            "nose": (0.0, com_up + 0.65, z0 + hip),
        }
        # ground-frame (right, height, fwd) -> OpenCV camera (x, y, z)
        joints_cam = {k: np.array([r, d - h, f])
                      for k, (r, h, f) in jg.items()}
        bundle = threed.frame_pose(joints_cam, ground)
        bundle["t"] = round(float(ti), 4)
        bundles.append(bundle)
        bf_l.append(s_l - hip)
        bf_r.append(s_r - hip)
    return bundles, np.array(bf_l), np.array(bf_r), t


def test_health_threed_gait3d():
    """Offline temporal 3D gait events/metrics on a synthetic steady walk.

    Builds an analytic walk (known stride/step length, base-of-support width,
    swing clearance and speed) and feeds it through the real
    ``frame_pose -> analyze_3d`` chain, so the test covers P2+P3 together.
    Checks the closed-form metric values, that double support grows with
    stance fraction, the body-frame cross-check against the 2D pipeline, and
    the insufficient-data fallback.
    """
    from health import gait, threed

    good = []
    # -- Fixture A: normal walk, stance 50%, exact known geometry ----------
    series_a, bf_l, bf_r, t = _synthetic_walk(0.5)
    ma = threed.analyze_3d(series_a)
    good.append(check("gait3d sufficient", ma["sufficient"], True))
    good.append(check("gait3d not fallback", ma["fallback_2d"], False))
    good.append(check("gait3d full coverage", ma["coverage"], 1.0))
    good.append(check("gait3d direction from CoM",
                      ma["walk_dir_basis"], "com_displacement"))
    good.append(check("gait3d step count ~12",
                      bool(11 <= ma["step_count"] <= 13), True))
    good.append(check("gait3d cadence ~120spm",
                      bool(105.0 <= ma["cadence_spm"] <= 135.0), True))
    good.append(check("gait3d step length ~0.6m",
                      bool(ma["step_length_3d_m"] is not None
                           and abs(ma["step_length_3d_m"] - 0.6) < 0.05), True))
    good.append(check("gait3d stride = 2*step",
                      bool(ma["stride_length_3d_m"] is not None
                           and abs(ma["stride_length_3d_m"]
                                   - 2 * ma["step_length_3d_m"]) < 0.1), True))
    good.append(check("gait3d base-of-support ~0.2m",
                      bool(abs(ma["stride_width_m"] - 0.2) < 0.03), True))
    good.append(check("gait3d left/right step ~0.6m",
                      bool(abs(ma["step_length_left_m"] - 0.6) < 0.06
                           and abs(ma["step_length_right_m"] - 0.6) < 0.06),
                      True))
    good.append(check("gait3d symmetric gait <5%",
                      bool(ma["step_symmetry_pct"] < 5.0), True))
    good.append(check("gait3d stride variability near zero",
                      bool(ma["stride_length_cv_pct"] is not None
                           and ma["stride_length_cv_pct"] < 5.0), True))
    good.append(check("gait3d foot clearance ~0.12m",
                      bool(abs(ma["foot_clearance_max_m"] - 0.12) < 0.02), True))
    good.append(check("gait3d speed ~1.2m/s",
                      bool(abs(ma["gait_speed_mps"] - 1.2) < 0.1), True))
    good.append(check("gait3d displacement ~7.2m",
                      bool(abs(ma["displacement_m"] - 7.2) < 0.4), True))
    good.append(check("gait3d vertical CoM excursion present",
                      bool(0.005 < ma["com_excursion_vertical_m"] < 0.10), True))
    good.append(check("gait3d ML CoM sway near zero",
                      bool(ma["com_sway_ml_m"] < 0.02), True))
    good.append(check("gait3d AP CoM sway small",
                      bool(ma["com_sway_ap_m"] < 0.10), True))
    good.append(check("gait3d upright trunk lean",
                      bool(abs(ma["trunk_lean_3d_deg"]) < 2.0), True))

    # Body-frame cross-check against the current 2D metric pipeline.
    series2d = [{"t": float(t[i]), "bf_l": float(bf_l[i]),
                 "bf_r": float(bf_r[i]), "dist_m": 2.0, "hip_x_m": 0.0}
                for i in range(len(t))]
    md = gait.metric_depth_metrics(series2d)
    ratio = (ma["step_length_3d_m"] / md["step_length_m"]
             if md.get("step_length_m") else 0.0)
    good.append(check("gait3d 3D/2D step length agree (0.8-1.2)",
                      bool(0.8 < ratio < 1.2), True))

    # -- Fixture B: longer stance -> more double support -------------------
    series_b, _, _, _ = _synthetic_walk(0.7)
    mb = threed.analyze_3d(series_b)
    good.append(check("gait3d longer stance still sufficient",
                      mb["sufficient"], True))
    good.append(check("gait3d double support rises with stance fraction",
                      bool(mb["double_support_pct"]
                           > ma["double_support_pct"] + 15.0), True))
    good.append(check("gait3d double support plausible for 70% stance",
                      bool(35.0 < mb["double_support_pct"] < 70.0), True))
    good.append(check("gait3d stance time grows, swing shrinks",
                      bool(mb["stance_s"] > ma["stance_s"]
                           and mb["swing_s"] < ma["swing_s"]), True))
    good.append(check("gait3d step length stable across stance fraction",
                      bool(abs(mb["step_length_3d_m"]
                               - ma["step_length_3d_m"]) < 0.05), True))

    # -- Insufficient / degenerate input -----------------------------------
    good.append(check("gait3d empty -> None", threed.analyze_3d([]), None))
    one = [{"t": 0.0, "joints_ground": {"la": (0, 0.02, 0),
                                        "ra": (0.2, 0.02, 0)}}]
    mo = threed.analyze_3d(one)
    good.append(check("gait3d single frame insufficient",
                      mo["sufficient"], False))
    good.append(check("gait3d single frame falls back to 2D",
                      mo["fallback_2d"], True))
    good.append(check("gait3d single frame step length None",
                      mo["step_length_3d_m"], None))
    nog = threed.analyze_3d([{"t": i * 0.1} for i in range(20)])
    good.append(check("gait3d missing joints insufficient",
                      nog["sufficient"], False))
    good.append(check("gait3d missing joints zero coverage",
                      nog["coverage"], 0.0))
    return all(good)


def test_health_threed_fallrisk():
    """Offline non-clinical fall-risk index from 3D gait metrics.

    Runs the index end-to-end on the synthetic walk and on hand-built good /
    fair / poor metric sets: checks level bands, monotonicity, renormalisation
    when a feature is missing, coverage-based suppression, the explicit
    non-clinical disclaimer in both the result and the formatted text, and the
    2D fallback.
    """
    from health import threed

    good = []
    series, _, _, _ = _synthetic_walk(0.5)
    m = threed.analyze_3d(series)
    good.append(check("fallrisk walk sufficient", m["sufficient"], True))

    # New P4 inputs are derived from the same walk.
    good.append(check("fallrisk left step ~0.6m",
                      bool(abs(m["step_length_left_m"] - 0.6) < 0.06), True))
    good.append(check("fallrisk right step ~0.6m",
                      bool(abs(m["step_length_right_m"] - 0.6) < 0.06), True))
    good.append(check("fallrisk symmetry near zero",
                      bool(m["step_symmetry_pct"] < 5.0), True))
    good.append(check("fallrisk stride variability near zero",
                      bool(m["stride_length_cv_pct"] < 5.0), True))

    # End-to-end: a normal walk scores low and uses every feature.
    res = threed.fall_risk_index(m)
    good.append(check("fallrisk normal index low",
                      bool(res["index"] is not None and res["index"] <= 33),
                      True))
    good.append(check("fallrisk normal level good", res["level"], "good"))
    good.append(check("fallrisk normal Chinese label", res["label"], "低"))
    good.append(check("fallrisk full confidence", res["confidence"], 1.0))
    good.append(check("fallrisk all features used", res["feature_count"], 7))
    good.append(check("fallrisk no fallback", res["fallback_2d"], False))
    good.append(check("fallrisk flagged non-clinical",
                      res["non_clinical"], True))
    good.append(check("fallrisk disclaimer says non-diagnosis",
                      "非医学诊断" in res["disclaimer"], True))
    good.append(check("fallrisk contributions bounded",
                      all(0.0 <= c["subscore"] <= 1.0
                          for c in res["contributions"].values()), True))
    text = threed.format_fall_risk(res)
    good.append(check("fallrisk text non-clinical",
                      "非医学诊断" in text, True))
    good.append(check("fallrisk text shows low", "低" in text, True))
    good.append(check("fallrisk text no double period",
                      "。。" not in text, True))

    # Level bands on graded metric sets (index deterministic).
    fair = dict(m, gait_speed_mps=0.8, cadence_spm=85,
                stride_length_cv_pct=6.0, double_support_pct=28.0,
                trunk_lean_3d_deg=10.0, com_sway_ml_m=0.04,
                step_symmetry_pct=10.0)
    poor = dict(m, gait_speed_mps=0.5, cadence_spm=70,
                stride_length_cv_pct=10.0, double_support_pct=38.0,
                trunk_lean_3d_deg=15.0, com_sway_ml_m=0.06,
                step_symmetry_pct=18.0)
    rf = threed.fall_risk_index(fair)
    rp = threed.fall_risk_index(poor)
    good.append(check("fallrisk fair band",
                      bool(33 < rf["index"] <= 66 and rf["level"] == "fair"),
                      True))
    good.append(check("fallrisk poor band",
                      bool(rp["index"] > 66 and rp["level"] == "poor"), True))
    good.append(check("fallrisk index bounded 0-100",
                      all(0 <= r["index"] <= 100 for r in (res, rf, rp)),
                      True))

    # Monotonicity: slowing down cannot reduce the index.
    slower = dict(m, gait_speed_mps=0.4)
    good.append(check("fallrisk slower gait raises index",
                      threed.fall_risk_index(slower)["index"]
                      >= res["index"], True))
    # A single clearly-bad feature still appears in the reasons.
    asym = dict(m, step_symmetry_pct=20.0)
    good.append(check("fallrisk asymmetry reason reported",
                      any("对称" in r
                          for r in threed.fall_risk_index(asym)["reasons"]),
                      True))
    # Missing one feature renormalises and lowers confidence slightly.
    partial = dict(m)
    partial.pop("step_symmetry_pct")
    rpart = threed.fall_risk_index(partial)
    good.append(check("fallrisk missing feature count 6",
                      rpart["feature_count"], 6))
    good.append(check("fallrisk missing feature confidence <1",
                      bool(rpart["confidence"] < 1.0), True))

    # Suppression: no data, insufficient walk, low coverage -> 2D fallback.
    rnone = threed.fall_risk_index(None)
    good.append(check("fallrisk none insufficient", rnone["level"],
                      "insufficient"))
    good.append(check("fallrisk none no index", rnone["index"], None))
    good.append(check("fallrisk none fallback", rnone["fallback_2d"], True))
    rins = threed.fall_risk_index(dict(m, sufficient=False))
    good.append(check("fallrisk insufficient walk suppressed",
                      bool(rins["index"] is None and rins["fallback_2d"]),
                      True))
    slow_cov = threed.fall_risk_index(dict(m, coverage=0.3))
    good.append(check("fallrisk low coverage suppressed",
                      bool(slow_cov["index"] is None
                           and slow_cov["fallback_2d"]), True))
    low_cloud = threed.fall_risk_index(dict(m, cloud_coverage=0.2))
    good.append(check("fallrisk low cloud coverage suppressed",
                      bool(low_cloud["index"] is None
                           and low_cloud["fallback_2d"]), True))
    partial_cloud = threed.fall_risk_index(dict(m, cloud_coverage=0.7))
    good.append(check("fallrisk partial cloud coverage lowers confidence",
                      bool(partial_cloud["confidence"] <= 0.7), True))
    good.append(check("fallrisk insufficient text non-clinical",
                      "非医学诊断" in threed.format_fall_risk(rins), True))
    good.append(check("fallrisk insufficient text says data lacking",
                      "数据不足" in threed.format_fall_risk(rins), True))
    return all(good)


def test_health_capture_3d_bridge():
    """Offline 2D-row -> dense-3D bundle bridge and headless 3D overlay.

    Builds one analytic pose in the ground frame, projects it into a synthetic
    depth image exactly like the D455 does, then runs the real
    ``capture.pose3d_from_row`` path. Checks the lifted ground-frame joints,
    CoM/angles, graceful ground/missing-landmark fallbacks, and that both the
    with-cloud and skeleton-only overlays render without a display.
    """
    import os
    import tempfile

    import numpy as np
    from health import capture, pointcloud, threed

    good = []
    fx = fy = 386.0
    cx, cy = 320.0, 240.0
    K = (fx, fy, cx, cy)
    scale = 0.001
    H, W = 480, 640
    ground = {"normal": np.array([0.0, -1.0, 0.0], np.float32),
              "d": 0.6, "inlier_ratio": 0.9, "rmse": 0.003}

    # Ground frame is (right, height above floor, forward) metres.
    joints_g = {
        "nose": (0.0, 1.55, 2.0),
        "ls": (-0.18, 1.35, 2.0), "rs": (0.18, 1.35, 2.0),
        "le": (-0.22, 1.05, 2.0), "re": (0.22, 1.05, 2.0),
        "lw": (-0.24, 0.85, 2.0), "rw": (0.24, 0.85, 2.0),
        "lh": (-0.10, 0.90, 2.0), "rh": (0.10, 0.90, 2.0),
        "lk": (-0.10, 0.48, 2.0), "rk": (0.10, 0.48, 2.0),
        "la": (-0.10, 0.04, 2.02), "ra": (0.10, 0.04, 2.02),
    }
    px_keys = {
        "nose": "px_nose", "ls": "px_ls", "rs": "px_rs",
        "le": "px_le", "re": "px_re", "lw": "px_lw", "rw": "px_rw",
        "lh": "px_lh", "rh": "px_rh", "lk": "px_lk", "rk": "px_rk",
        "la": "px_ankle_l", "ra": "px_ankle_r",
    }
    row = {"t": 0.0}
    depth = np.zeros((H, W), np.uint16)
    for name, (r, h, f) in joints_g.items():
        u = int(round(cx + r * fx / f))
        v = int(round(cy + (0.6 - h) * fy / f))
        row[px_keys[name]] = np.array([u, v], float)
        depth[max(0, v - 5):v + 6, max(0, u - 5):u + 6] = int(f / scale)
    # A joint that was not detected must simply be skipped.
    row["px_lw"] = None

    cloud = pointcloud.depth_to_xyz(depth, K, scale, stride=1)
    good.append(check("capture bridge cloud has points",
                      bool(cloud["xyz"].shape[0] > 0), True))
    good.append(check("capture row_landmarks count",
                      len(capture.row_landmarks(row)), 12))
    bundle = capture.pose3d_from_row(
        row, depth, K, scale=scale, ground=ground,
        cloud_xyz=cloud["xyz"], width=W, height=H)
    good.append(check("capture bridge returns bundle",
                      bundle is not None, True))
    good.append(check("capture bridge keeps overlay frame",
                      isinstance(bundle.get("frame"), dict), True))
    good.append(check("capture bridge full core coverage",
                      bundle["coverage"], 1.0))
    errs = []
    for name in ("la", "ra", "lh", "rh", "ls", "rs", "lk", "rk"):
        errs.append(float(np.linalg.norm(
            np.asarray(bundle["joints_ground"][name])
            - np.asarray(joints_g[name]))))
    good.append(check("capture bridge joint round-trip <5mm",
                      bool(max(errs) < 0.005), True))
    good.append(check("capture bridge CoM present",
                      bundle["com_ground"] is not None, True))
    good.append(check("capture bridge upright trunk",
                      bool(abs(bundle["trunk_lean_3d_deg"]) < 2.0), True))
    good.append(check("capture bridge 3D knee angles present",
                      bool(np.isfinite(bundle["angles"]["knee_3d_l"])
                           and np.isfinite(bundle["angles"]["knee_3d_r"])),
                      True))

    # Missing ground / no landmarks / bad row all fall back to 2D.
    good.append(check("capture bridge no ground -> None",
                      capture.pose3d_from_row(row, depth, K, ground=None),
                      None))
    good.append(check("capture bridge no landmarks -> None",
                      capture.pose3d_from_row({}, depth, K, ground=ground),
                      None))
    good.append(check("capture ground accepts exact fit",
                      capture._ground_usable(ground), True))
    good.append(check("capture ground rejects empty fit",
                      capture._ground_usable(None), False))
    good.append(check("capture ground rejects low inliers",
                      capture._ground_usable(
                          dict(ground, inlier_ratio=0.05)), False))

    tmp = tempfile.mkdtemp()
    p1 = threed.plot_pose_3d(bundle, os.path.join(tmp, "with_cloud.png"),
                             cloud=cloud["xyz"])
    p2 = threed.plot_pose_3d(bundle, os.path.join(tmp, "skeleton.png"))
    good.append(check("plot_pose_3d with cloud writes png",
                      bool(p1 and os.path.getsize(p1) > 1000), True))
    good.append(check("plot_pose_3d skeleton-only writes png",
                      bool(p2 and os.path.getsize(p2) > 1000), True))
    good.append(check("plot_pose_3d empty bundle -> None",
                      threed.plot_pose_3d(None, os.path.join(tmp, "x.png")),
                      None))
    return all(good)


def test_health_store_3d():
    """Hermetic persistence/CSV/report coverage for the dense-3D fields."""
    import os
    import sqlite3
    import tempfile

    from health import store, threed, views

    good = []
    series, _, _, _ = _synthetic_walk(0.5)
    m3 = threed.analyze_3d(series)
    m3["backend"] = "numpy"
    m3["cloud_coverage"] = 0.9
    m3["ground_inlier_ratio"] = 0.95
    m3["ground_rmse_m"] = 0.004
    fr = threed.fall_risk_index(m3)
    good.append(check("store3d fixture sufficient", m3["sufficient"], True))
    good.append(check("store3d fixture has score",
                      bool(fr["index"] is not None), True))

    metrics = {
        "frame_ratio": 0.9, "frames": 300, "depth_frames": 290,
        "step_count": m3["step_count"], "duration_s": 6.0,
        "cadence_spm": m3["cadence_spm"], "knee_symmetry_pct": 4.0,
        "distance_m": 2.0, "step_length_m": 0.59, "depth_used": True,
        "metrics_3d": m3, "fall_risk": fr, "fallback_2d": False,
        "cloud_path": "cloud_test.ply", "pose3d_path": "pose3d_test.png",
    }
    report, tips, risk = store.make_report(metrics)
    good.append(check("store3d report non-clinical",
                      "非医学诊断" in report, True))
    good.append(check("store3d report names fall screening",
                      "跌倒风险筛查" in report, True))
    good.append(check("store3d report mentions 3D point cloud",
                      "点云" in report, True))
    good.append(check("store3d report no duplicated period",
                      "。。" not in report, True))
    good.append(check("store3d report risk label valid",
                      risk in ("低", "中", "高", "数据不足"), True))

    # Legacy metrics without a 3D block must not grow 3D text.
    legacy = {k: v for k, v in metrics.items()
              if k not in ("metrics_3d", "fall_risk", "fallback_2d",
                           "cloud_path", "pose3d_path")}
    legacy_report, _, _ = store.make_report(legacy)
    good.append(check("store3d legacy report has no 3D screening",
                      "跌倒风险筛查" not in legacy_report, True))

    real_db = store.DB_PATH
    store.DB_PATH = os.path.join(tempfile.mkdtemp(), "health3d.db")
    try:
        store.init_db()
        sid = store.save_session("20990103_000000", metrics, report, tips,
                                 risk, "pose_test.png", "gait_test.png",
                                 "metrics_test.json")
        good.append(check("store3d session id", bool(sid), True))
        with sqlite3.connect(store.DB_PATH) as db:
            db.row_factory = sqlite3.Row
            row = db.execute("SELECT * FROM sessions").fetchone()
        latest = store.row_to_latest(row)
        good.append(check("store3d latest metrics_3d",
                          latest["metrics_3d"]["backend"], "numpy"))
        good.append(check("store3d latest fall score",
                          latest["fall_risk"]["index"], fr["index"]))
        good.append(check("store3d latest cloud link",
                          latest["cloud"], "cloud_test.ply"))
        good.append(check("store3d latest overlay link",
                          latest["pose3d"], "pose3d_test.png"))
        good.append(check("store3d latest no fallback",
                          latest["fallback_2d"], False))

        rows = store.recent_sessions()
        good.append(check("store3d recent speed",
                          rows[0]["gait_speed_mps"],
                          m3["gait_speed_mps"]))
        good.append(check("store3d recent sway",
                          rows[0]["com_sway_ml_m"],
                          m3["com_sway_ml_m"]))
        good.append(check("store3d recent fall index",
                          rows[0]["fall_risk_index"], fr["index"]))
        good.append(check("store3d recent fall level",
                          rows[0]["fall_risk_level"], fr["level"]))
        good.append(check("store3d recent has_3d", rows[0]["has_3d"], True))
        good.append(check("store3d recent backend",
                          rows[0]["backend"], "numpy"))

        csv_text = store.sessions_csv()
        header = csv_text.splitlines()[0].split(",")
        for col in ("gait_speed_mps", "com_sway_ml_m", "fall_risk_index",
                    "fall_risk_level", "has_3d", "backend"):
            good.append(check(f"store3d csv column {col}",
                              col in header, True))
        fields = csv_text.splitlines()[1].split(",")
        good.append(check("store3d csv fall index",
                          fields[header.index("fall_risk_index")],
                          str(fr["index"])))
        good.append(check("store3d csv has_3d",
                          fields[header.index("has_3d")], "1"))
    finally:
        store.DB_PATH = real_db

    # The rendered pages must expose the 3D rows, the fall-risk card and the
    # non-clinical wording (structure check only; no browser needed).
    good.append(check("views main has 3D speed row",
                      "m_speed3d" in views.HTML, True))
    good.append(check("views main has fall-risk renderer",
                      "renderFallRisk" in views.HTML, True))
    good.append(check("views main has reference-cloud link",
                      "3D 参考点云" in views.HTML, True))
    good.append(check("views main says non-diagnosis",
                      "非医学诊断" in views.HTML, True))
    good.append(check("views history has 3D screening column",
                      "3D筛查" in views.HISTORY_HTML, True))
    good.append(check("views history reads fall-risk index",
                      "fall_risk_index" in views.HISTORY_HTML, True))
    good.append(check("views history says non-diagnosis",
                      "不是医学诊断" in views.HISTORY_HTML, True))
    return all(good)


def test_health_live_cloud():
    """Offline locks for the browser live-3D preview (health.livecloud).

    Covers the display coordinate transform in both frames, the binary
    payload encoding, the throttle/cache/busy-lock behaviour, the full
    ``build`` path with a fake depth source (success + missing-depth error),
    the Flask route wiring, and the view structure (canvas, endpoint,
    non-clinical wording, moving-camera warning).
    """
    import base64

    import numpy as np
    from health import livecloud, pointcloud as pc, state, views

    good = []
    saved_state = {k: state.STATE.get(k) for k in
                   ("source", "track", "follow")}
    real_build = livecloud.build
    real_source_cls = livecloud.source.Source
    real_backend = pc.BACKEND
    try:
        # -- display_cloud: ground frame keeps real heights, centred --------
        ground = {"normal": np.array([0.0, -1.0, 0.0], np.float32),
                  "d": 0.6, "inlier_ratio": 0.9, "rmse": 0.003}
        rng = np.random.default_rng(7)
        body_cam = np.column_stack([
            rng.uniform(-0.4, 0.4, 3000),
            0.6 - rng.uniform(0.0, 1.8, 3000),   # camera +Y down -> heights
            rng.uniform(1.5, 2.5, 3000),
        ]).astype(np.float32)
        pts, mode = livecloud.display_cloud(body_cam, ground)
        good.append(check("livecloud ground mode label", mode, "ground"))
        good.append(check("livecloud ground heights >= 0",
                          bool((pts[:, 1] >= -1e-5).all()), True))
        good.append(check("livecloud ground max height ~1.8",
                          bool(abs(float(pts[:, 1].max()) - 1.8) < 0.1), True))
        good.append(check("livecloud centred x median ~0",
                          bool(abs(float(np.median(pts[:, 0]))) < 0.05), True))
        good.append(check("livecloud centred z median ~0",
                          bool(abs(float(np.median(pts[:, 2]))) < 0.05), True))
        good.append(check("livecloud point cap",
                          pts.shape[0] <= livecloud.MAX_POINTS, True))
        pts_cap, _ = livecloud.display_cloud(body_cam, ground, max_points=300)
        good.append(check("livecloud explicit cap 300",
                          pts_cap.shape[0] <= 300, True))

        # -- display_cloud: camera fallback flips Y and rests at y=0 --------
        pts_c, mode_c = livecloud.display_cloud(body_cam, None)
        good.append(check("livecloud camera mode label", mode_c, "camera"))
        good.append(check("livecloud camera y flipped and floored at 0",
                          bool(abs(float(pts_c[:, 1].min())) < 1e-6), True))

        # -- main-cluster isolation drops a distant second person/desk ------
        rng2 = np.random.default_rng(11)
        main_p = np.column_stack([
            rng2.uniform(-0.3, 0.3, 400),
            0.6 - rng2.uniform(0.1, 1.7, 400),
            2.0 + rng2.uniform(-0.2, 0.2, 400)])
        far_p = np.column_stack([
            3.2 + rng2.uniform(-0.3, 0.3, 200),
            0.6 - rng2.uniform(0.1, 1.7, 200),
            2.0 + rng2.uniform(-0.2, 0.2, 200)])
        two = np.vstack([main_p, far_p]).astype(np.float32)
        kept = livecloud._isolate_main_cluster(two, ground)
        good.append(check("livecloud isolation removes far cluster",
                          bool(kept.shape[0] < two.shape[0]
                               and kept.shape[0] >= 20), True))
        good.append(check("livecloud isolation keeps near cluster only",
                          bool(np.abs(kept[:, 0]).max() < 1.5), True))

        # -- encode_payload round-trips float32 little-endian XYZ -----------
        payload = livecloud.encode_payload(pts, "ground", {"backend": "numpy"})
        raw = np.frombuffer(base64.b64decode(payload["points"]), dtype="<f4")
        good.append(check("livecloud payload count",
                          payload["count"], int(pts.shape[0])))
        good.append(check("livecloud payload round-trip",
                          bool(np.allclose(raw.reshape(-1, 3), pts,
                                           atol=1e-6)), True))
        good.append(check("livecloud payload dtype tag",
                          payload["dtype"], "float32le"))

        # -- throttle: two rapid calls share one build ----------------------
        calls = {"n": 0}

        def fake_build(max_points=6000, stride=5):
            calls["n"] += 1
            return {"ok": True, "ts": calls["n"], "count": 1,
                    "frame": "ground", "points": ""}

        livecloud.build = fake_build
        livecloud.reset_cache()
        livecloud.snapshot()
        livecloud.snapshot()
        good.append(check("livecloud throttle shares one build",
                          calls["n"], 1))
        livecloud.reset_cache()
        livecloud.snapshot(min_interval=0.0)
        good.append(check("livecloud reset forces rebuild", calls["n"], 2))

        # -- busy lock: a held lock returns a payload without building ------
        livecloud.reset_cache()
        livecloud._LOCK.acquire()
        try:
            busy = livecloud.snapshot()
        finally:
            livecloud._LOCK.release()
        good.append(check("livecloud busy does not build", calls["n"], 2))
        good.append(check("livecloud busy payload ok flag",
                          bool(busy.get("ok") is False), True))
        # Restore the real build before the synthetic-source integration test.
        livecloud.build = real_build
        livecloud.reset_cache()

        # -- build() with a fake depth source: synthetic floor + person -----
        H, W = 480, 640
        fx = fy = 386.0
        cx, cy = 320.0, 240.0
        scale = 0.001
        depth = np.zeros((H, W), np.uint16)
        uu, vv = np.meshgrid(np.arange(W), np.arange(H))
        floor_rows = vv > cy
        z_floor = 0.6 * fy / np.maximum(vv - cy, 1)
        depth[floor_rows] = np.clip(z_floor[floor_rows] / scale, 1, 65535)
        depth[40:350, 280:360] = 2000  # standing person at z = 2 m

        class FakeSource:
            def __init__(self, source, depth=False):
                self.depth_scale = scale

            def read(self):
                return np.zeros((H, W, 3), np.uint8)

            def read_depth(self):
                return depth, (fx, fy, cx, cy)

        livecloud.source.Source = FakeSource
        state.STATE["source"] = "fake://head"
        state.STATE["track"] = False
        state.STATE["follow"] = False
        livecloud.reset_cache()  # drop throttle leftovers from the blocks above
        ok_payload = livecloud.build()
        good.append(check("livecloud build ok", ok_payload["ok"], True))
        good.append(check("livecloud build ground frame",
                          ok_payload["frame"], "ground"))
        good.append(check("livecloud build has points",
                          ok_payload["count"] > 20, True))
        good.append(check("livecloud build moving flag",
                          ok_payload["moving"], False))
        good.append(check("livecloud build backend tag",
                          ok_payload["backend"] in ("open3d", "numpy"), True))
        state.STATE["track"] = True
        ok_payload = livecloud.build()
        good.append(check("livecloud build moving flag when tracking",
                          ok_payload["moving"], True))

        class EmptySource(FakeSource):
            def read_depth(self):
                return None, None

        livecloud.source.Source = EmptySource
        bad = livecloud.build()
        good.append(check("livecloud build missing depth graceful",
                          bad["ok"], False))
        good.append(check("livecloud build Chinese error",
                          "深度" in bad["error"], True))

        # -- Flask route wiring (test client, no server needed) -------------
        livecloud.build = real_build
        livecloud.reset_cache()
        state.STATE["track"] = False
        from health import app as health_app
        client = health_app.app.test_client()
        r = client.get("/api/cloud/live?max=999999")
        good.append(check("livecloud route 200", r.status_code, 200))
        body = r.get_json()
        good.append(check("livecloud route json payload",
                          isinstance(body, dict) and "ok" in body, True))

        # -- view structure --------------------------------------------------
        good.append(check("views has cloud canvas",
                          'id="cloud"' in views.HTML, True))
        good.append(check("views calls live cloud endpoint",
                          "/api/cloud/live" in views.HTML, True))
        good.append(check("views has cloud toggle",
                          "toggleCloud" in views.HTML, True))
        good.append(check("views keeps non-diagnosis wording",
                          "非诊断" in views.HTML, True))
        good.append(check("views has moving-camera warning",
                          'id="cloud_warn"' in views.HTML, True))
    finally:
        livecloud.build = real_build
        livecloud.source.Source = real_source_cls
        pc.BACKEND = real_backend
        livecloud.reset_cache()
        for k, v in saved_state.items():
            state.STATE[k] = v
    return all(good)


def test_pear_bridge_offline():
    """Offline locks for the Phase A PEAR planner bridge.

    Locks Chinese number/step parsing, the robot_api whitelist, limit and
    ambiguity flags, the CLI renderer/exit codes, the SSE decoder, URL
    validation and the configured base URL. No network and no robot calls.
    """
    import contextlib
    import io
    import json
    import tempfile

    from config_loader import CFG
    from pear_bridge import client, plan, plan_parser as pp

    good = []
    sample = ("当然可以，以下是分步动作指令：\n\n"
              "1. 前进1米。\n2. 左转90度。\n3. 停下。")
    parsed = pp.parse_plan(sample)
    good.append(check("pear sample step count", len(parsed["steps"]), 3))
    good.append(check("pear sample forward", parsed["steps"][0]["forward_m"], 1.0))
    good.append(check("pear sample turn", parsed["steps"][1]["turn_deg"], 90.0))
    good.append(check("pear sample stop", parsed["steps"][2]["intent"], "stop"))
    good.append(check("pear sample all executable", parsed["executable"], 3))
    good.append(check("pear sample safe", parsed["safe_to_execute"], True))
    good.append(check("pear meta line skipped",
                      any("当然" in s["raw"] for s in parsed["steps"]), False))

    back = pp.parse_plan("向后退50厘米")["steps"][0]
    good.append(check("pear backward cm -> -0.5m", back["forward_m"], -0.5))
    right = pp.parse_plan("右转90度")["steps"][0]
    good.append(check("pear right turn is negative", right["turn_deg"], -90.0))

    over = pp.parse_plan("前进5米")
    good.append(check("pear over-limit flagged",
                      over["steps"][0]["within_limits"], False))
    good.append(check("pear over-limit not safe",
                      over["safe_to_execute"], False))

    vague = pp.parse_plan("前进")
    good.append(check("pear vague distance needs amount",
                      vague["steps"][0]["status"], "needs_amount"))
    good.append(check("pear vague distance not safe",
                      vague["safe_to_execute"], False))

    arm = pp.parse_plan("把瓶子放进盒子里")["steps"][0]
    good.append(check("pear arm action unsupported", arm["status"], "unsupported"))
    good.append(check("pear arm reason names the arm",
                      "机械臂" in arm["reason"], True))
    follow = pp.parse_plan("跟着我走")["steps"][0]
    good.append(check("pear follow unsupported",
                      follow["status"], "unsupported"))

    # Negation must never be inverted into the opposite motion.
    for text in ("不要前进", "别左转", "请不要停下", "别跟着我"):
        step = pp.parse_plan(text)["steps"][0]
        good.append(check(f"pear negation refused: {text}",
                          step["status"], "unsupported"))
        good.append(check(f"pear negation reason: {text}",
                          "否定" in step.get("reason", ""), True))
    for text in ("别动", "不要动"):
        step = pp.parse_plan(text)["steps"][0]
        good.append(check(f"pear exact stop kept: {text}",
                          step.get("intent"), "stop"))
    back2 = pp.parse_plan("退后30厘米")["steps"][0]
    good.append(check("pear 退后 parses backwards", back2["forward_m"], -0.3))

    prose = pp.parse_plan("先向前走0.5米，然后右转45度，最后停下。")
    good.append(check("pear prose three steps", len(prose["steps"]), 3))
    good.append(check("pear prose forward", prose["steps"][0]["forward_m"], 0.5))
    good.append(check("pear prose turn", prose["steps"][1]["turn_deg"], -45.0))
    cn = pp.parse_plan("再向右转九十度")
    good.append(check("pear chinese angle",
                      cn["steps"][0]["turn_deg"], -90.0))
    good.append(check("pear raw strips conjunction",
                      cn["steps"][0]["raw"], "向右转九十度"))

    good.append(check("pear meta-only no steps",
                      len(pp.parse_plan("好的，希望对您有帮助！")["steps"]), 0))
    good.append(check("pear numbers",
                      [pp.cn_number(x) for x in ("十", "三十", "半", "二十三")],
                      [10.0, 30.0, 0.5, 23.0]))

    # SSE decoding: heartbeats ignored, final data wins, error events raise.
    sse = ["event: heartbeat", "data: null", "",
           "event: complete", 'data: ["1. 前进1米。"]', ""]
    good.append(check("pear sse decodes text",
                      client.parse_sse(sse), "1. 前进1米。"))
    try:
        client.parse_sse(["event: error", 'data: "404: Not Found"', ""])
        sse_error = None
    except client.PearError as e:
        sse_error = str(e)
    good.append(check("pear sse error surfaces",
                      bool(sse_error and "404" in sse_error), True))

    try:
        client.validate_base_url("ftp://x")
        ftp_ok = True
    except client.PearError:
        ftp_ok = False
    good.append(check("pear rejects ftp url", ftp_ok, False))
    good.append(check("pear strips trailing slash",
                      client.validate_base_url("https://ok.example/"),
                      "https://ok.example"))
    good.append(check("pear config has base url",
                      str(CFG.get("pear", {}).get("base_url", "")).startswith(
                          "https://"), True))

    # End-to-end two-step flow against a loopback mock of the Gradio API.
    import threading
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    seen = {}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(length))
            seen["path"] = self.path
            seen["instruction"] = body["data"][0]
            out = json.dumps({"event_id": "evt1"}).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(out)))
            self.end_headers()
            self.wfile.write(out)

        def do_GET(self):
            seen["stream"] = self.path
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.end_headers()
            self.wfile.write(
                b"event: heartbeat\ndata: null\n\n"
                b'event: complete\ndata: ["1. \\u524d\\u8fdb1\\u7c73\\u3002"]\n\n')

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{server.server_address[1]}"
        reply = client.generate_action("测试任务", base_url=base)
        good.append(check("pear client two-step reply", reply, "1. 前进1米。"))
        good.append(check("pear client post path",
                          seen.get("path"), "/gradio_api/call/generate_action"))
        good.append(check("pear client stream path",
                          seen.get("stream"),
                          "/gradio_api/call/generate_action/evt1"))
    finally:
        server.shutdown()
        server.server_close()

    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False,
                                     encoding="utf-8") as fh:
        fh.write(sample)
        path = fh.name
    try:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = plan.main(["--file", path])
        out = buf.getvalue()
        good.append(check("pear cli parse exit 0", code, 0))
        good.append(check("pear cli renders counts", "可执行 3" in out, True))
        good.append(check("pear cli renders steps", "前进1米" in out, True))

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = plan.main(["--file", path, "--json"])
        doc = json.loads(buf.getvalue())
        good.append(check("pear cli json steps", len(doc["steps"]), 3))

        with open(path, "w", encoding="utf-8") as fh:
            fh.write("把瓶子放进盒子里")
        with contextlib.redirect_stdout(io.StringIO()):
            code = plan.main(["--file", path, "--strict"])
        good.append(check("pear cli strict unsupported exit 3", code, 3))
    finally:
        os.unlink(path)
    return all(good)


def test_preflight_guards():
    """Offline locks for the preflight secret/bind scanners.

    These are the two checks that must never silently pass a real leak or a
    non-loopback bind. No filesystem or network access is required.
    """
    import preflight

    good = []
    good.append(check("preflight detects openai-style key",
                      bool(preflight.SECRET_RE.search("LLM_API_KEY=sk-" + "a" * 24)),
                      True))
    # Build the fixture at runtime so the scanner does not flag this test file.
    good.append(check("preflight detects private key block",
                      bool(preflight.SECRET_RE.search(
                          "-----BEGIN " + "RSA PRIVATE KEY-----")), True))
    good.append(check("preflight ignores env var reference",
                      bool(preflight.SECRET_RE.search(
                          'key = os.environ.get("LLM_API_KEY", "")')), False))
    dotted = "0.0.0." + "0"
    good.append(check("preflight detects 0.0.0.0 host bind",
                      bool(preflight.BIND_RE.search(
                          'app.run(host="' + dotted + '")')), True))
    good.append(check("preflight detects 0.0.0.0 tuple bind",
                      bool(preflight.BIND_RE.search(
                          'ThreadingHTTPServer(("' + dotted + '", 8084), H)')),
                      True))
    good.append(check("preflight ignores loopback bind",
                      bool(preflight.BIND_RE.search(
                          'app.run(host="127.0.0.1")')), False))
    return all(good)


def test_head_follow_alignment():
    """The follow controller turns the body to keep the head straight.

    Offline: no robot, no network. ``_post`` is replaced with a recorder so
    the test checks the sign, deadband and rate limit of the base turn.
    """
    import head_track

    class Recorder(head_track.Follower):
        def __init__(self, standoff=0.5):
            super().__init__(standoff=standoff)
            self.cmds = []
            self.on = True

        def _post(self, path, payload, timeout=0.8):
            self.cmds.append((path, payload))
            return {"ok": True}

    f = Recorder()
    good = []
    f.update(0.5, 0.0, seen=True)
    good.append(check("follow centred no turn", f.cmds[-1][1]["theta"], 0.0))

    # Head turned right (pan > 0) -> base turns right (theta < 0).
    f.update(0.5, 20.0, seen=True)
    good.append(check("follow right pan turns right",
                      f.cmds[-1][1]["theta"] < 0, True))
    # Head turned left -> base turns left (theta > 0).
    f.update(0.5, -20.0, seen=True)
    good.append(check("follow left pan turns left",
                      f.cmds[-1][1]["theta"] > 0, True))
    # Inside the deadband the base must not jitter.
    f.update(0.5, 4.0, seen=True)
    good.append(check("follow deadband no turn", f.cmds[-1][1]["theta"], 0.0))
    # No face: never spin the base on a search position.
    f.update(None, 40.0, seen=False)
    good.append(check("follow unseen no turn", f.cmds[-1][1]["theta"], 0.0))
    # Large offset is rate-limited.
    f.update(0.5, 98.0, seen=True)
    good.append(check("follow turn capped",
                      abs(f.cmds[-1][1]["theta"]) <= head_track.Follower.MAX_TURN,
                      True))
    # At 0.5 m standoff the safety floor must let the base close in.
    good.append(check("follow 0.5 m safety floor",
                      head_track.Follower.NO_FORWARD_M < 0.5, True))
    # Forward distance control still works (too close -> no forward).
    close = Recorder()
    close.update(0.42, 0.0, seen=True)
    good.append(check("follow too close no forward", close.cmds[-1][1]["x"], 0.0))
    far = Recorder()
    far.update(2.0, 0.0, seen=True)
    good.append(check("follow far drives forward", far.cmds[-1][1]["x"] > 0, True))
    # The tracker must launch at the calibrated eye-level tilt, not at floor.
    good.append(check("eye-level tilt from config",
                      head_track.EYE_TILT,
                      float(head_track.CFG["robot"]["head_eye_tilt"])))
    # While the body is turning hard toward the person, forward motion must be
    # suppressed (turn-in-place, human-like behaviour).
    turning = Recorder()
    turning.update(2.0, 30.0, seen=True)   # far, but big head-pan error
    good.append(check("follow no forward while turning",
                      turning.cmds[-1][1]["x"], 0.0))
    good.append(check("follow still turns while gating",
                      turning.cmds[-1][1]["theta"] != 0.0, True))
    aligned = Recorder()
    aligned.update(2.0, 0.0, seen=True)    # far and centred: must advance
    good.append(check("follow advances once aligned",
                      aligned.cmds[-1][1]["x"] > 0, True))
    return all(good)


def test_person_tracker_pose_mapping():
    """The pose-based follow tracker maps body landmarks like the Haar box.

    Offline: no camera, no network, no landmarker. We feed synthetic landmark
    objects straight into the pure mapping function and check the contract that
    head_track consumes (present + face.{x,y,w,h,distance_m} centre semantics).
    """
    import person_track as pt
    import numpy as np

    class LM:
        def __init__(self, x, y, vis=0.99):
            self.x, self.y, self.visibility = x, y, vis

    W, H = 640, 480
    # A centred standing person: shoulders 11/12, hips 23/24, nose 0.
    lms = [LM(0.0, 0.0)] * 33
    lms[0] = LM(0.50, 0.20)
    lms[11] = LM(0.45, 0.30)
    lms[12] = LM(0.55, 0.30)
    lms[23] = LM(0.46, 0.60)
    lms[24] = LM(0.54, 0.60)

    out = pt.map_landmarks(lms, None, W, H)
    good = []
    good.append(check("pose maps present", out["present"], True))
    good.append(check("pose detector tag", out["detector"], "pose"))
    f = out["face"]
    # The box centre must land on the torso centre within a couple of pixels.
    cx = f["x"] + f["w"] / 2.0
    cy = f["y"] + f["h"] / 2.0
    torso_cx = (0.45 + 0.55 + 0.46 + 0.54) / 4.0 * W
    torso_cy = (0.30 + 0.30 + 0.60 + 0.60) / 4.0 * H
    good.append(check("pose box centred on torso x", abs(cx - torso_cx) <= 2, True))
    good.append(check("pose box centred on torso y", abs(cy - torso_cy) <= 2, True))
    good.append(check("pose no depth -> None distance", f["distance_m"], None))

    # Depth present at the torso centre yields a finite metric distance.
    depth = np.full((H, W), 1.25, dtype=np.float32)
    out2 = pt.map_landmarks(lms, depth, W, H)
    good.append(check("pose torso depth read",
                      out2["face"]["distance_m"] is not None
                      and abs(out2["face"]["distance_m"] - 1.25) < 0.05, True))

    # All landmarks invisible -> treated as not present, never a fake person.
    hidden = [LM(0.5, 0.5, vis=0.0)] * 33
    out3 = pt.map_landmarks(hidden, None, W, H)
    good.append(check("pose invisible -> absent", out3["present"], False))

    # Upper-body only (shoulders + nose, no hips) must still track: this is the
    # close-range 0.5 m case where legs leave the frame.
    upper = [LM(0.0, 0.0, vis=0.0)] * 33
    upper[0] = LM(0.50, 0.25)
    upper[11] = LM(0.45, 0.35)
    upper[12] = LM(0.55, 0.35)
    out4 = pt.map_landmarks(upper, None, W, H)
    good.append(check("pose upper-body still present", out4["present"], True))
    return all(good)


def test_motor_limits():
    """Role limits, voltage/thermal guard and the wheel-speed clamp.

    All pure: no bus is opened. A fake bus records exactly what would be
    written so the Pro-style values are locked without hardware.
    """
    import motor_limits as ml

    good = []
    good.append(check("role arm", ml.role_of("left_arm_shoulder_pan"), "arm"))
    good.append(check("role head", ml.role_of("head_motor_2"), "head"))
    good.append(check("role wheel", ml.role_of("base_left_wheel"), "wheel"))
    good.append(check("role unknown", ml.role_of("mystery"), None))

    good.append(check("arm torque", ml.limits_for("right_arm_gripper")["Torque_Limit"], 450))
    good.append(check("arm accel", ml.limits_for("right_arm_gripper")["Acceleration"], 40))
    good.append(check("head torque", ml.limits_for("head_motor_1")["Torque_Limit"], 650))
    good.append(check("wheel accel", ml.limits_for("base_right_wheel")["Acceleration"], 20))

    # Present_Voltage: 12 V healthy, ~5 V means the wrong rail.
    for volts, want in ((12.4, "ok"), (11.0, "ok"), (10.2, "low"),
                        (8.5, "critical"), (5.0, "wrong_rail_5v"),
                        (0.0, "unknown"), (None, "unknown")):
        good.append(check(f"voltage {volts}", ml.classify_voltage(volts), want))
    for temp, want in ((40, "ok"), (60, "warn"), (65, "stop"), (None, "unknown")):
        good.append(check(f"temp {temp}", ml.thermal_state(temp), want))

    good.append(check("guard healthy", ml.guard([12.2, 12.4], [40, 44])["action"], "ok"))
    good.append(check("guard low voltage", ml.guard([10.4], [40])["action"], "slow"))
    good.append(check("guard dead rail", ml.guard([8.0], [40])["action"], "stop"))
    good.append(check("guard 5V rail", ml.guard([5.0], [40])["action"], "stop"))
    good.append(check("guard hot", ml.guard([12.2], [66])["action"], "stop"))
    good.append(check("guard empty", ml.guard([], [])["action"], "ok"))
    good.append(check("guard reports min volts",
                      ml.guard([11.4, 12.1], [40])["min_voltage_v"], 11.4))
    good.append(check("guard reports worst voltage",
                      ml.guard([12.2, 10.0], [40])["voltage_state"], "low"))
    good.append(check("guard reports worst temp",
                      ml.guard([12.2], [40, 66])["thermal_state"], "stop"))

    # 2026-12-08: one corrupted 80 °C poll (41 °C two seconds later) must not
    # stop a mapping lap; a sustained reading must still stop.
    db = ml.ThermalDebounce(2)
    r = db.update({"base_left_wheel": 80})
    good.append(check("thermal spike pends", (r["pending"], r["confirmed"]),
                      (True, False)))
    r = db.update({"base_left_wheel": 41})
    good.append(check("thermal spike clears", (r["count"], r["confirmed"]),
                      (0, False)))
    r = db.update({"base_left_wheel": 66, "base_right_wheel": 41})
    good.append(check("thermal hot 1/2", (r["count"], r["confirmed"]),
                      (1, False)))
    r = db.update({"base_left_wheel": 67, "base_right_wheel": 41})
    good.append(check("thermal hot confirms 2/2",
                      (r["count"], r["confirmed"], r["name"]),
                      (2, True, "base_left_wheel")))
    good.append(check("thermal dead bus freezes",
                      db.update({})["confirmed"], True))
    good.append(check("thermal cool resets",
                      ml.ThermalDebounce(2).update({"x": 40})["count"], 0))

    d = ml.guard([12.2], [80])
    pend = ml.ThermalDebounce(2).update({"base_right_wheel": 80})
    ml.apply_thermal_debounce(d, pend)
    good.append(check("thermal pending -> slow", d["action"], "slow"))
    good.append(check("thermal pending keeps ok voltage",
                      d["voltage_state"], "ok"))
    good.append(check("thermal pending names servo",
                      any("base_right_wheel" in r for r in d["reasons"]),
                      True))
    d = ml.guard([8.0], [80])
    ml.apply_thermal_debounce(d, pend)
    good.append(check("critical voltage beats pending thermal",
                      d["action"], "stop"))
    d = ml.guard([12.2], [80])
    conf = ml.ThermalDebounce(2)
    conf.update({"base_right_wheel": 80})
    conf.update({"base_right_wheel": 81})
    ml.apply_thermal_debounce(d, conf.status())
    good.append(check("thermal confirmed stops", d["action"], "stop"))
    good.append(check("thermal confirmed names servo",
                      any("base_right_wheel" in r for r in d["reasons"]),
                      True))
    api_src = (ROOT / "scripts" / "robot_api.py").read_text()
    good.append(check("robot_api wires thermal debounce",
                      "apply_thermal_debounce" in api_src, True))
    cfg_src = (ROOT / "config.yaml").read_text()
    good.append(check("config thermal debounce key",
                      "thermal_debounce_samples:" in cfg_src, True))

    # Wheel cap: the worst legal command (0.30 m/s + 25 deg/s) is over 3000 raw.
    left, right = ml.wheel_raw_speeds(0.30, 25.0, 0.0635, 0.414)
    good.append(check("raw speeds over cap", max(left, right) > 3000, True))
    cx, ctheta = ml.clamp_body_velocity(0.30, 25.0, 0.0635, 0.414)
    cl, cr = ml.wheel_raw_speeds(cx, ctheta, 0.0635, 0.414)
    good.append(check("clamped under cap", max(cl, cr) <= 3000.001, True))
    good.append(check("clamp keeps ratio",
                      abs((ctheta / cx) - (25.0 / 0.30)) < 1e-6, True))
    same = ml.clamp_body_velocity(0.10, 5.0, 0.0635, 0.414)
    good.append(check("no clamp when slow", same, (0.10, 5.0)))
    raised = False
    try:
        ml.clamp_body_velocity(0.1, 1.0, 0.0, 0.414)
    except ValueError:
        raised = True
    good.append(check("clamp rejects bad radius", raised, True))

    # STS3215 feedback is sign-magnitude: bit 15 is the direction, so a
    # reverse spin reads as 0x80C8 (200 steps/s backwards), not 32968.
    good.append(check("velocity zero", ml.decode_present_velocity(0), 0))
    good.append(check("velocity forward", ml.decode_present_velocity(500), 500))
    good.append(check("velocity reverse", ml.decode_present_velocity(0x81F4), -500))
    good.append(check("velocity reverse 0x80C8",
                      ml.decode_present_velocity(0x80C8), -200))
    good.append(check("velocity full scale",
                      ml.decode_present_velocity(0xFFFF), -32767))
    good.append(check("steps to m/s",
                      round(ml.wheel_steps_to_m_s(513, 0.0635), 4), 0.05))
    good.append(check("steps to m/s reverse",
                      round(ml.wheel_steps_to_m_s(-513, 0.0635), 4), -0.05))

    class FakeBus:
        def __init__(self, motors, fail=()):
            self.motors = {name: None for name in motors}
            self.writes = []
            self.fail = set(fail)

        def write(self, reg, name, value, normalize=True):
            if name in self.fail:
                raise IOError("simulated bus error")
            self.writes.append((reg, name, int(value), normalize))

    class FakeRobot:
        def __init__(self, bus1, bus2):
            self.bus1, self.bus2 = bus1, bus2

    b1 = FakeBus(["left_arm_shoulder_pan", "head_motor_1"])
    b2 = FakeBus(["right_arm_shoulder_pan", "base_left_wheel"])
    res = ml.apply_limits(FakeRobot(b1, b2))
    good.append(check("limits applied to all roles", res["count"], 4))
    good.append(check("limits no errors", res["errors"], []))
    good.append(check("limits write raw units",
                      all(w[3] is False for w in b1.writes + b2.writes), True))
    good.append(check("head torque written",
                      ("Torque_Limit", "head_motor_1", 650, False) in b1.writes, True))
    good.append(check("wheel accel written",
                      ("Acceleration", "base_left_wheel", 20, False) in b2.writes, True))

    bad = FakeBus(["left_arm_shoulder_pan"], fail={"left_arm_shoulder_pan"})
    res2 = ml.apply_limits(FakeRobot(bad, FakeBus([])))
    good.append(check("limit failure reported", len(res2["errors"]), 2))
    good.append(check("limit failure does not raise", res2["count"], 0))
    return all(good)


def test_bus_health():
    """Bus diagnostics map answering IDs to roles, offline."""
    import bus_health as bh

    good = []
    good.append(check("shared bus1 ids", sorted(bh.expected_ids("shared", 1)),
                      list(range(1, 9))))
    good.append(check("split bus1 ids", sorted(bh.expected_ids("split", 1)),
                      list(range(1, 13))))
    good.append(check("split bus2 ids", sorted(bh.expected_ids("split", 2)),
                      [7, 8, 9, 10]))

    roles = bh.roles_for_ids([1, 2, 7], "shared", 1)
    good.append(check("roles left arm+head",
                      [r["role"] for r in roles],
                      ["left_arm", "left_arm", "head"]))

    current = {1: set(range(1, 9)), 2: {1, 2, 3, 4, 5, 6, 9, 10}}
    layout, _scores = bh.detect_layout(current)
    good.append(check("detect current wiring", layout, "shared"))
    split = {1: set(range(1, 13)), 2: {7, 8, 9, 10}}
    good.append(check("detect split wiring", bh.detect_layout(split)[0], "split"))

    rep = bh.summarise(current, "shared")
    good.append(check("current wiring ok", rep["ok"], True))
    good.append(check("current bus2 roles", rep["buses"][2]["present_roles"],
                      ["right_arm", "wheels"]))
    # The failure this robot hit: adapters alive, no servo answers.
    dead = bh.summarise({1: set(), 2: set()}, "shared")
    good.append(check("dead bus not ok", dead["ok"], False))
    good.append(check("dead bus missing count", dead["missing_total"], 16))
    # A half-dead bus: left arm answers, head does not.
    half = bh.summarise({1: set(range(1, 7)), 2: {1, 2, 3, 4, 5, 6, 9, 10}},
                        "shared")
    good.append(check("missing head detected", half["buses"][1]["missing_ids"],
                      [7, 8]))

    original = bh.usb_serial
    bh.usb_serial = lambda port: "TESTSERIAL"
    try:
        rules = bh.udev_rules({"/dev/ttyACM0": ["head"]})
    finally:
        bh.usb_serial = original
    good.append(check("udev rule keyed on serial",
                      'ATTRS{serial}=="TESTSERIAL"' in rules, True))
    good.append(check("udev role symlink", 'SYMLINK+="xle_head"' in rules, True))
    return all(good)


def test_demo_record():
    """The demonstration recorder writes a trainable, self-consistent episode."""
    import demo_record as dr
    import json

    good = []
    good.append(check("slug keeps chinese", dr.slugify("把杯子拿起来"), "把杯子拿起来"))
    good.append(check("slug strips punctuation",
                      dr.slugify("pick up / the cup!"), "pick-up-the-cup"))

    good.append(check("flatten skips errors",
                      dr.flatten_joints({"left": {"a": 1.0},
                                         "right": {"error": "x"}}),
                      {"left/a": 1.0}))

    with tempfile.TemporaryDirectory() as tmp:
        with dr.EpisodeWriter(tmp, "test task", fps=10, source="synthetic",
                              stamp="20260101-000000") as writer:
            for i in range(3):
                writer.write_step(**dr.synthetic_step(i), t=100.0 + i)
        result = dr.validate_episode(writer.path)
        good.append(check("episode validates", result["ok"], True))
        good.append(check("episode steps", result["steps"], 3))
        good.append(check("episode frames", result["frames"], 3))
        good.append(check("episode schema", result["meta"]["schema"], dr.SCHEMA))
        good.append(check("episode task", result["meta"]["task"], "test task"))
        good.append(check("episode joint order",
                          len(result["meta"]["joint_order"]), 12))
        good.append(check("frame file exists",
                          (writer.path / "frames" / "000002.jpg").exists(), True))
        rows = [json.loads(line) for line in
                (writer.path / "steps.jsonl").read_text().splitlines()]
        good.append(check("step timestamps kept", rows[1]["t"], 101.0))
        good.append(check("base velocity recorded",
                          "x_vel" in rows[0]["base"], True))

        # A lost frame must be caught before training, not during it.
        (writer.path / "frames" / "000001.jpg").unlink()
        broken = dr.validate_episode(writer.path)
        good.append(check("missing frame detected", broken["ok"], False))
    return all(good)


def test_log_events():
    """Structured event lines and the rotating JSONL history."""
    import json

    import log_events as le

    good = []
    good.append(check("event basic",
                      le.format_event("robot_api", "follow.on", standoff=0.5),
                      "robot_api INFO follow.on standoff=0.5"))
    good.append(check("event level upper",
                      le.format_event("x", "y", level="warn", a=1),
                      "x WARN y a=1"))
    good.append(check("event bool", le.format_event("x", "y", on=True),
                      "x INFO y on=true"))
    good.append(check("event bool false", le.format_event("x", "y", on=False),
                      "x INFO y on=false"))
    good.append(check("event none", le.format_event("x", "y", v=None),
                      "x INFO y v=-"))
    good.append(check("event float trimmed", le.format_event("x", "y", v=12.100),
                      "x INFO y v=12.1"))
    good.append(check("event float three dp", le.format_event("x", "y", v=0.1250),
                      "x INFO y v=0.125"))
    good.append(check("event quoted space",
                      le.format_event("x", "y", note="hello world"),
                      'x INFO y note="hello world"'))
    good.append(check("event hyphen quote safe",
                      le.format_event("x", "y", reason="power/thermal"),
                      "x INFO y reason=power/thermal"))

    line = le.format_event("robot_api", "hardware.state", level="WARN",
                           action="stop", min_v=8.7, note="low rail")
    parsed = le.parse_event(line)
    good.append(check("parse component", parsed["component"], "robot_api"))
    good.append(check("parse level", parsed["level"], "WARN"))
    good.append(check("parse event", parsed["event"], "hardware.state"))
    good.append(check("parse true", parsed["fields"]["action"], "stop"))
    good.append(check("parse quoted", parsed["fields"]["note"], "low rail"))

    # History: on change, otherwise at most once per interval.
    good.append(check("history on change",
                      le.should_record_history("ok", "stop", 100.0, 99.9), True))
    good.append(check("history within interval",
                      le.should_record_history("ok", "ok", 109.0, 100.0), False))
    good.append(check("history at 11 s",
                      le.should_record_history("ok", "ok", 111.0, 100.0), True))

    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "hardware.jsonl"
        le.record_jsonl(path, {"i": 1})
        le.record_jsonl(path, {"i": 2})
        rows = [json.loads(x) for x in path.read_text().splitlines()]
        good.append(check("jsonl appends", [r["i"] for r in rows], [1, 2]))
        # A record that would exceed max_bytes rotates to .1 first.
        le.record_jsonl(path, {"i": 3}, max_bytes=path.stat().st_size + 1,
                        backup_count=1)
        good.append(check("jsonl rotated old file", path.with_name(
            "hardware.jsonl.1").exists(), True))
        good.append(check("jsonl rotated current", [json.loads(x)["i"] for x in
                                                    path.read_text().splitlines()],
                          [3]))
    return all(good)


def test_nav_math():
    """Twist -> robot_api conversion used by the ROS 2 navigation bridge."""
    import math

    sys.path.insert(0, str(ROOT / "scripts" / "nav"))
    import nav_math as nm
    from config_loader import CFG

    good = []
    good.append(check("nav forward", nm.twist_to_body(0.1, 0.0), (0.1, 0.0)))
    good.append(check("nav clamps linear", nm.twist_to_body(0.9, 0.0), (0.25, 0.0)))
    good.append(check("nav clamps reverse",
                      nm.twist_to_body(-0.9, 0.0), (-0.25, 0.0)))
    good.append(check("nav rad to deg",
                      nm.twist_to_body(0.0, math.radians(10.0))[1], 10.0))
    good.append(check("nav clamps angular",
                      nm.twist_to_body(0.0, math.radians(90.0))[1], 20.0))
    good.append(check("nav inverts angular",
                      nm.twist_to_body(0.0, math.radians(10.0),
                                       invert_angular=True)[1], -10.0))
    good.append(check("nav custom caps",
                      nm.twist_to_body(1.0, math.radians(60.0),
                                       max_linear=0.1, max_angular_deg=5.0),
                      (0.1, 5.0)))
    good.append(check("nav stale none", nm.is_stale(None, 100.0), True))
    good.append(check("nav not stale", nm.is_stale(100.0, 100.4), False))
    good.append(check("nav stale", nm.is_stale(100.0, 100.6), True))

    # Relative goals: convert a body-frame offset from the CURRENT map pose
    # into an absolute map target.  This is what stops "越走越回来".
    good.append(check("relative goal identity",
                      nm.relative_goal_from_pose(1.0, 2.0, 0.0),
                      (1.0, 2.0, 0.0)))
    good.append(check("relative goal forward",
                      nm.relative_goal_from_pose(0.0, 0.0, 0.0,
                                                forward_m=0.3),
                      (0.3, 0.0, 0.0)))
    fwd, left, yaw = nm.relative_goal_from_pose(
        0.0, 0.0, 0.0, forward_m=0.0, left_m=0.3)
    good.append(check("relative goal left", (round(fwd, 3), round(left, 3),
                                            round(yaw, 3)),
                      (0.0, 0.3, 0.0)))
    gx, gy, gyaw = nm.relative_goal_from_pose(
        1.0, 2.0, math.pi / 2.0, forward_m=0.3)
    good.append(check("relative goal rotates with heading",
                      (round(gx, 3), round(gy, 3), round(gyaw, 3)),
                      (1.0, 2.3, round(math.pi / 2.0, 3))))
    good.append(check("relative goal yaw wraps",
                      round(nm.relative_goal_from_pose(
                          0.0, 0.0, 3.0, turn_deg=30.0)[2], 3),
                      round(3.0 + math.radians(30.0) - 2 * math.pi, 3)))
    raised = False
    try:
        nm.relative_goal_from_pose(0.0, 0.0, 0.0, forward_m=float("nan"))
    except ValueError:
        raised = True
    good.append(check("relative goal rejects NaN", raised, True))

    configured_wheelbase = float(CFG["robot"]["wheelbase_m"])
    good.append(check("wheelbase mismatch detects stale api",
                      bool(nm.wheelbase_mismatch(0.414, configured_wheelbase)),
                      True))
    good.append(check("wheelbase match is silent",
                      nm.wheelbase_mismatch(configured_wheelbase,
                                            configured_wheelbase), None))

    # Guard latch release: an empty corridor is free space only when the cloud
    # itself is healthy (2026-12-09: a latched guard never released even though
    # the corridor was empty and the frame had 3.3 M valid points).
    good.append(check("guard empty corridor from healthy cloud is clear",
                      nm.guard_clearance(None, 3_300_000, 0.60, 2.5)[0], True))
    good.append(check("guard empty corridor from dead cloud stays latched",
                      nm.guard_clearance(None, 10, 0.60, 2.5)[0], False))
    good.append(check("guard far point is clear",
                      nm.guard_clearance(1.20, 100_000, 0.60, 2.5)[0], True))
    good.append(check("guard near point blocks",
                      nm.guard_clearance(0.45, 100_000, 0.60, 2.5)[0], False))

    nav = CFG.get("navigation") or {}
    good.append(check("nav config present", bool(nav), True))
    good.append(check("nav head pan", float(nav.get("head_pan", -1)), 0.0))
    good.append(check("nav speed below wheel cap",
                      0 < float(nav.get("max_linear_m_s", 1)) <= 0.29, True))
    good.append(check("nav camera height",
                      float(nav.get("camera_z_m", 0)), 1.09))
    # head_track and odom.launch must agree with navigation.camera_z_m.
    good.append(check("head camera height matches navigation",
                      float(CFG["robot"].get("head_camera_height_m", 0)),
                      float(nav.get("camera_z_m", 0))))
    return all(good)


def test_wheel_odom():
    """Encoder odometry math and the robot_api/launch glue (no ROS needed)."""
    import math

    sys.path.insert(0, str(ROOT / "scripts" / "nav"))
    import wheel_odom_math as wm

    radius = 0.0635
    wheelbase = 0.414
    m_per_count = 2.0 * math.pi * radius / 4096

    good = []
    good.append(check("odom wrap +1", wm.wrap_count(1), 1))
    good.append(check("odom wrap -1", wm.wrap_count(-1), -1))
    good.append(check("odom wrap 4095->0", wm.wrap_count(0 - 4095), 1))
    good.append(check("odom wrap 0->4095", wm.wrap_count(4095 - 0), -1))

    def pose(dl, dr, n=1):
        return wm.integrate_pose(0.0, 0.0, 0.0, dl, dr, radius, wheelbase)

    # Forward: left count +, right count - (mirrored mounting).
    x, y, th, ds, dth = pose(1000, -1000)
    good.append(check("odom forward ds", round(ds, 4),
                      round(1000 * m_per_count, 4)))
    good.append(check("odom forward straight", abs(dth) < 1e-9, True))
    good.append(check("odom forward +x", x > 0.09, True))

    # CCW: both counts increase.
    x, y, th, ds, dth = pose(1000, 1000)
    good.append(check("odom ccw no translation", abs(ds) < 1e-9, True))
    good.append(check("odom ccw +theta", dth > 0.4, True))

    # Backward: left count -, right count +.
    x, y, th, ds, dth = pose(-1000, 1000)
    good.append(check("odom reverse ds", ds < -0.09, True))

    # One metre forward, accumulated in sub-half-turn samples like the 20 Hz
    # node sees, must integrate to ~1 m rather than a wrapped fraction.
    total = int(round(1.0 / m_per_count))
    x = y = th = 0.0
    for chunk in [500] * (total // 500) + [total % 500]:
        if chunk:
            x, y, th, ds, dth = wm.integrate_pose(
                x, y, th, chunk, -chunk, radius, wheelbase)
    good.append(check("odom 1 m x", round(x, 2), 1.0))
    good.append(check("odom 1 m y", round(y, 3), 0.0))

    # 2026-12-08 regression: legitimate 0/4096 wraps must survive.  The old
    # node tested |raw| > 2048 and re-seeded on every wrap (18 per lap, each
    # losing 1.3-2.4 mm); see docs/evidence/lap25x065_abort_20261208/.
    good.append(check("odom allowance 20 Hz",
                      wm.delta_allowance(0.05, 3200), 160))
    good.append(check("odom allowance floor",
                      wm.delta_allowance(0.001, 3200), 64))
    good.append(check("odom allowance capped",
                      wm.delta_allowance(5.0, 3200), 2048))
    good.append(check("odom unwrap normal", wm.unwrap_delta(150, 160), 150))
    good.append(check("odom unwrap + wrap", wm.unwrap_delta(5 - 4080, 160), 21))
    good.append(check("odom unwrap - wrap", wm.unwrap_delta(4095 - 24, 160), -25))
    good.append(check("odom unwrap api restart",
                      wm.unwrap_delta(0 - 2219, 160), None))
    good.append(check("odom unwrap glitch", wm.unwrap_delta(3000, 160), None))

    # A 2.5 m leg (6.25 turns) sampled at 20 Hz must integrate the full count
    # total across four wraps instead of dropping each one.
    counts, per_tick = 25600, 32
    pos = prev = total_counts = 0
    for _ in range(counts // per_tick):
        pos = (pos + per_tick) % 4096
        total_counts += wm.unwrap_delta(pos - prev, 160)
        prev = pos
    good.append(check("odom 6.25 turns survive wraps", total_counts, counts))

    api_src = (ROOT / "scripts" / "robot_api.py").read_text()
    good.append(check("odom api route", '@app.get("/base/odom")' in api_src, True))
    launch_src = (ROOT / "scripts" / "nav" / "launch" /
                  "odom.launch.py").read_text()
    good.append(check("odom launch arg", 'default_value="wheel"' in launch_src,
                      True))
    good.append(check("odom launch script", "wheel_odom.py" in launch_src, True))

    # RTAB-Map inverts the covariance into a link information matrix and
    # aborts with "Linear information ... = inf" if any diagonal variance is
    # zero, so every pose/twist diagonal must be assigned a positive value.
    node_src = (ROOT / "scripts" / "nav" / "wheel_odom.py").read_text()
    good.append(check("odom node uses unwrap_delta",
                      "unwrap_delta(" in node_src, True))
    good.append(check("odom node drops flat 2048 test",
                      "MAX_DELTA_COUNTS" not in node_src, True))
    diag = (0, 7, 14, 21, 28, 35)
    good.append(check(
        "odom pose covariance 6/6",
        all(f"msg.pose.covariance[{i}] = " in node_src for i in diag), True))
    good.append(check(
        "odom twist covariance 6/6",
        all(f"msg.twist.covariance[{i}] = " in node_src for i in diag), True))
    return all(good)


def test_nav2_params():
    """Stage 2 Nav2 parameter file: safety envelope without a ROS install."""
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "validate_nav2_config",
        ROOT / "scripts" / "nav" / "validate_nav2_config.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    from config_loader import CFG

    params = ROOT / "scripts" / "nav" / "config" / "nav2_params.yaml"
    good = [check("nav2 params file exists", params.exists(), True)]
    problems = module.validate(params, CFG)
    good.append(check("nav2 params offline-valid", problems, []))

    # Negative cases: the validator must actually catch unsafe edits.
    import copy
    import yaml
    doc = yaml.safe_load(params.read_text())
    good.append(check("nav2 source parses", isinstance(doc, dict), True))

    tampered = copy.deepcopy(doc)
    tampered["amcl"] = {"ros__parameters": {}}
    good.append(check("nav2 rejects amcl",
                      any("amcl" in p for p in
                          module.validate_doc(tampered, CFG)), True))

    fast = copy.deepcopy(doc)
    fast["controller_server"]["ros__parameters"]["FollowPath"][
        "desired_linear_vel"] = 0.28
    good.append(check("nav2 rejects over-cap speed",
                      any("desired_linear_vel" in p for p in
                          module.validate_doc(fast, CFG)), True))

    rotating = copy.deepcopy(doc)
    rotating["controller_server"]["ros__parameters"]["FollowPath"][
        "use_rotate_to_heading"] = True
    good.append(check("nav2 rejects rotate-to-heading",
                      any("use_rotate_to_heading" in p for p in
                          module.validate_doc(rotating, CFG)), True))

    no_monitor = copy.deepcopy(doc)
    no_monitor["lifecycle_manager"]["ros__parameters"][
        "node_names"].remove("collision_monitor")
    good.append(check("nav2 rejects missing lifecycle node",
                      any("lifecycle manager missing" in p for p in
                          module.validate_doc(no_monitor, CFG)), True))

    # The recovery BT needs the behavior_server "wait" action; dropping the
    # plugin makes bt_navigator fail to load its BT on a real bring-up.
    no_wait = copy.deepcopy(doc)
    wait_plugins = no_wait["behavior_server"]["ros__parameters"][
        "behavior_plugins"]
    no_wait["behavior_server"]["ros__parameters"]["behavior_plugins"] = [
        p for p in wait_plugins if p != "wait"]
    good.append(check("nav2 rejects missing wait behavior",
                      any("wait" in p for p in
                          module.validate_doc(no_wait, CFG)), True))

    # The launch file must remap the controller's default cmd_vel topic,
    # otherwise Nav2 would publish straight to the bridge and silently bypass
    # the collision monitor.  Checked as source text because ROS is not on the
    # offline test interpreter's path.
    launch_src = (ROOT / "scripts" / "nav" / "launch"
                  / "nav2.launch.py").read_text()
    good.append(check("nav2 launch remaps cmd_vel",
                      'remappings=[("cmd_vel", "cmd_vel_nav")]' in launch_src,
                      True))
    import ast
    velocity_nodes = {}
    for node in ast.walk(ast.parse(launch_src)):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "Node":
            fields = {kw.arg: kw.value for kw in node.keywords}
            name = fields.get("name")
            if isinstance(name, ast.Constant) and name.value in ("controller_server", "behavior_server"):
                velocity_nodes[name.value] = ast.literal_eval(fields.get("remappings", ast.Constant(None)))
    good.append(check("all nav motion sources use collision monitor",
                      velocity_nodes == {
                          "controller_server": [("cmd_vel", "cmd_vel_nav")],
                          "behavior_server": [("cmd_vel", "cmd_vel_nav")],
                      }, True))
    good.append(check("nav2 launch has no amcl node",
                      "nav2_amcl" not in launch_src and
                      '"amcl"' not in launch_src, True))
    # The monitor's input must match the remapped output and its output must
    # match the bridge subscription, so the whole chain is one closed loop.
    monitor = doc["collision_monitor"]["ros__parameters"]
    good.append(check(
        "nav2 cmd_vel chain",
        (monitor["cmd_vel_in_topic"], monitor["cmd_vel_out_topic"]),
        ("cmd_vel_nav", "cmd_vel")))

    # The Stage 3 goal sender must keep every safety guard: pre-flight before
    # the goal, BasicNavigator (action client, not serial), and a Ctrl-C
    # cancellation path.  It must never open a servo bus itself.
    goal_src = (ROOT / "scripts" / "nav" / "send_goal.py").read_text()
    good.append(check("goal sender preflight", "preflight(" in goal_src, True))
    good.append(check("goal sender warms TF buffer",
                      "_warm_tf_buffer" in goal_src and
                      "lookup_transform" in goal_src, True))
    good.append(check("goal sender cancellable",
                      "cancelTask" in goal_src, True))
    good.append(check("goal sender uses action only",
                      "BasicNavigator" in goal_src and
                      "serial" not in goal_src.lower(), True))

    # BasicNavigator.lifecycleShutdown() finalises every Nav2 node.  Calling it
    # unconditionally made the stack unusable for a second goal (and for a 3x3 m
    # loop that sends several).  It must sit behind an opt-in flag.
    goal_tree = ast.parse(goal_src)
    shutdown_calls = [
        node for node in ast.walk(goal_tree)
        if isinstance(node, ast.Call)
        and isinstance(node.func, ast.Attribute)
        and node.func.attr == "lifecycleShutdown"
    ]
    guarded = any(
        isinstance(node, ast.If)
        and isinstance(node.test, ast.Name)
        and node.test.id == "shutdown"
        and any(isinstance(inner, ast.Call)
                and isinstance(inner.func, ast.Attribute)
                and inner.func.attr == "lifecycleShutdown"
                for inner in ast.walk(node))
        for node in ast.walk(goal_tree)
    )
    good.append(check("goal sender leaves Nav2 running by default",
                      len(shutdown_calls) == 1 and guarded
                      and "--shutdown" in goal_src, True))

    # In-place turns are not a path: a same-xy goal makes NavFn return a
    # one-point, zero-length path and RPP degenerates.  The dedicated tool must
    # drive the base through the robot_api envelope and always stop in finally.
    spin_src = (ROOT / "scripts" / "nav" / "spin.py").read_text()
    good.append(check("spin tool uses /nav/velocity only",
                      "/nav/velocity" in spin_src and
                      "serial" not in spin_src.lower(), True))
    good.append(check("spin tool zeroes and releases in finally",
                      "finally:" in spin_src and
                      '"theta": 0.0' in spin_src and
                      '{"on": False}' in spin_src, True))
    good.append(check("spin tool caps the commanded angle",
                      "MAX_ABS_DEG" in spin_src and
                      "refusing" in spin_src, True))
    # 2026-12-08: the old timer-only loop turned +90 at 10 deg/s into only
    # ~44 deg (servo accel ramp + slip).  The tool must now close the loop on
    # the wheel encoders and stop on the measured angle, not a wall-clock
    # duration, and must use the effective 0.543 m track.
    good.append(check("spin tool closes the loop on encoder counts",
                      "base_counts()" in spin_src and
                      "accum_deg" in spin_src and
                      "turn_step_deg" in spin_src, True))
    # Import the module instead of grepping its source: the value must match
    # config.yaml, and a future edit to the config must not silently pass or
    # fail a literal-string check.
    import importlib.util
    spin_spec = importlib.util.spec_from_file_location(
        "nav_spin_for_test", ROOT / "scripts" / "nav" / "spin.py")
    spin_module = importlib.util.module_from_spec(spin_spec)
    spin_spec.loader.exec_module(spin_module)
    good.append(check("spin tool uses config wheelbase",
                      spin_module.WHEELBASE_M,
                      float(CFG["robot"]["wheelbase_m"])))
    good.append(check("spin tool uses config wheel radius",
                      spin_module.WHEEL_RADIUS_M,
                      float(CFG["robot"]["wheel_radius_m"])))
    return all(good)


def test_lock_head_settle():
    """Navigation head lock must read back and hold the exact target.

    The original ramp returned as soon as the per-step delta fell under the
    0.1 degree deadband.  If the servo bus was contended during the ramp (the
    real "Port is in use" transient seen on hardware), every ramp write could
    be lost and the lock would silently return with the head still turned away
    by many degrees, corrupting the fixed camera frame RTAB-Map relies on.
    Load robot_api with the hardware driver stubbed and a fake robot whose bus
    drops writes during the ramp but accepts the later readback hold, then
    prove the settle phase recovers a lock the single-pass ramp could not.
    """
    import importlib.util
    import sys
    import types

    # Stub the one hardware driver that is absent from the offline venv.
    driver = types.ModuleType("lerobot_robot_xlerobot_2wheels")

    class _FakeConfig:  # pragma: no cover - trivial stand-in
        def __init__(self, **kw):
            for k, v in kw.items():
                setattr(self, k, v)

    class _FakeRobot:  # pragma: no cover - trivial stand-in
        pass

    driver.XLerobot2Wheels = _FakeRobot
    driver.XLerobot2WheelsConfig = _FakeConfig
    sys.modules["lerobot_robot_xlerobot_2wheels"] = driver
    try:
        spec = importlib.util.spec_from_file_location(
            "robot_api_under_test", ROOT / "scripts" / "robot_api.py")
        api = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(api)
    finally:
        sys.modules.pop("lerobot_robot_xlerobot_2wheels", None)

    class FakeBus:
        def __init__(self, holder):
            self.holder = holder

        def sync_read(self, _register, names):
            return dict(self.holder.pos)

    class FakeHeadRobot:
        """Head turned well away from the nav target on a contended bus.

        Models the real "Port is in use" transient: while the bus is
        contended, only a command that *exactly* matches the requested lock
        pose is accepted (the readback-and-hold re-issuing the true target).
        The ramp only ever sends clipped incremental goals, so every one of
        its writes is dropped and a single-pass lock would leave the head
        turned away by many degrees.  The settle phase sends the exact target
        repeatedly and those writes close the gap by half each time.
        """

        def __init__(self, start):
            self.pos = dict(start)
            self.targets = {api.PAN_MOTOR: api.NAV_PAN,
                            api.TILT_MOTOR: api.NAV_TILT}
            self.goals = []
            self.bus1 = FakeBus(self)

        def send_action(self, action):
            for key, goal in action.items():
                motor = key.split(".")[0]
                goal = float(goal)
                self.goals.append((motor, goal))
                if abs(goal - self.targets[motor]) < 1e-9:
                    # Exact-target hold on a now-free bus: drive toward goal.
                    self.pos[motor] += (goal - self.pos[motor]) * 0.5
                # Incremental ramp write while the bus is contended: dropped.

    # Head is turned away the way it can be after a follow/health-station
    # session, so a failed ramp leaves a multi-degree error rather than a
    # sub-deadband wobble.
    turned_away = {api.PAN_MOTOR: 12.0, api.TILT_MOTOR: -50.0}
    good = []
    real_sleep = api.time.sleep
    api.time.sleep = lambda *_a, **_k: None
    try:
        # Baseline: replay just the ramp portion (clipped incremental goals,
        # no exact-target hold).  Every write is dropped, so the head must stay
        # where it started -- proving a single-pass lock would silently fail.
        stuck = FakeHeadRobot(dict(turned_away))
        api.ROBOT = stuck
        api.STOP_EVENT.clear()
        for _ in range(80):
            pan_now, tilt_now = api._read_head()
            dp = float(api.np.clip(api.NAV_PAN - pan_now,
                                   -api.MAX_STEP, api.MAX_STEP))
            dt = float(api.np.clip(api.NAV_TILT - tilt_now,
                                   -api.MAX_STEP, api.MAX_STEP))
            action = {}
            if abs(dp) > 0.1:
                action[f"{api.PAN_MOTOR}.pos"] = float(
                    api.np.clip(pan_now + dp, *api.HARD_LIMIT))
            if abs(dt) > 0.1:
                action[f"{api.TILT_MOTOR}.pos"] = float(
                    api.np.clip(tilt_now + dt, *api.HARD_LIMIT))
            if not action:
                break
            stuck.send_action(action)
        stuck_pan, stuck_tilt = api._read_head()
        good.append(check("contended ramp alone cannot lock",
                          (abs(stuck_pan - api.NAV_PAN) > 1.0 and
                           abs(stuck_tilt - api.NAV_TILT) > 1.0), True))

        # Real _lock_head: the same contended ramp, then the readback hold
        # phase re-issues the exact target until the head arrives.
        fake = FakeHeadRobot(dict(turned_away))
        api.ROBOT = fake
        api.STOP_EVENT.clear()
        result = api._lock_head(api.NAV_PAN, api.NAV_TILT)
        pan_after, tilt_after = api._read_head()
        good.append(check("lock head reports not stopped",
                          result["stopped"], False))
        good.append(check("lock head pan settles on target",
                          abs(pan_after - api.NAV_PAN) <= 1.0, True))
        good.append(check("lock head tilt settles on target",
                          abs(tilt_after - api.NAV_TILT) <= 1.0, True))
        # The final held command per motor must be the exact target, not an
        # intermediate ramp step.
        last_goal = {}
        for motor, goal in fake.goals:
            last_goal[motor] = goal
        good.append(check("lock head final pan goal is target",
                          abs(last_goal[api.PAN_MOTOR] - api.NAV_PAN) < 1e-9, True))
        good.append(check("lock head final tilt goal is target",
                          abs(last_goal[api.TILT_MOTOR] - api.NAV_TILT) < 1e-9, True))

        # A stop during the lock must abort rather than keep driving the head.
        # With the stop latch set the very first read exits before any write.
        fake2 = FakeHeadRobot(dict(turned_away))
        api.ROBOT = fake2
        api.STOP_EVENT.set()
        stopped = api._lock_head(api.NAV_PAN, api.NAV_TILT)
        good.append(check("lock head honours stop event",
                          stopped["stopped"], True))
    finally:
        api.time.sleep = real_sleep
        api.STOP_EVENT.clear()
        api.ROBOT = None
    return all(good)


def test_bus_retry():
    """Bus ops must absorb the transient STS "Port is in use" error.

    On 2026-12-08 /nav entry returned 500 on that exact SDK message because
    ``stop_base`` ran outside BUS_LOCK against a 20 Hz /base/odom reader.
    The fix puts every wheel stop under the lock and retries the transient;
    this locks the policy without opening a bus.
    """
    import importlib.util
    import sys
    import types

    driver = types.ModuleType("lerobot_robot_xlerobot_2wheels")

    class _FakeConfig:  # pragma: no cover - trivial stand-in
        def __init__(self, **kw):
            for k, v in kw.items():
                setattr(self, k, v)

    class _FakeRobot:  # pragma: no cover - trivial stand-in
        pass

    driver.XLerobot2Wheels = _FakeRobot
    driver.XLerobot2WheelsConfig = _FakeConfig
    sys.modules["lerobot_robot_xlerobot_2wheels"] = driver
    try:
        spec = importlib.util.spec_from_file_location(
            "robot_api_bus_test", ROOT / "scripts" / "robot_api.py")
        api = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(api)
    finally:
        sys.modules.pop("lerobot_robot_xlerobot_2wheels", None)

    api.BUS_RETRY_S = 0.0
    good = []
    calls = {"n": 0}

    def flaky():
        calls["n"] += 1
        if calls["n"] < 3:
            raise RuntimeError(
                "Failed to sync write 'Goal_Velocity' with ids_values={9: 0, "
                "10: 0} after 1 tries. [TxRxResult] Port is in use!")
        return "done"

    good.append(check("bus retry recovers", api._rmw(flaky), "done"))
    good.append(check("bus retry attempts", calls["n"], 3))

    calls["n"] = 0

    def broken():
        calls["n"] += 1
        raise RuntimeError("Goal_Position out of range")

    raised = False
    try:
        api._rmw(broken)
    except RuntimeError:
        raised = True
    good.append(check("non-transient not retried",
                      (raised, calls["n"]), (True, 1)))

    src = (ROOT / "scripts" / "robot_api.py").read_text()
    good.append(check("every wheel stop is under the lock",
                      "ROBOT.stop_base()" not in src, True))
    good.append(check("stop_base helper present",
                      "def _stop_base()" in src, True))
    return all(good)


def test_teleop_home():
    import json
    import teleop_home as th

    good = []
    joints = th.ARM_JOINTS
    pose = {f"left_arm_{j}": float(i) for i, j in enumerate(joints)}
    pose.update({f"right_arm_{j}": float(i + 10) for i, j in enumerate(joints)})
    good.append(check("teleop home joint list", len(joints), 6))
    good.append(check("teleop validate left", th.validate_pose(pose, "left"),
                      {j: float(i) for i, j in enumerate(joints)}))
    good.append(check("teleop validate right", th.validate_pose(pose, "right")["gripper"], 15.0))

    raised = False
    try:
        th.validate_pose({k: v for k, v in pose.items()
                          if k != "left_arm_gripper"}, "left")
    except ValueError:
        raised = True
    good.append(check("teleop rejects missing joint", raised, True))

    bad = dict(pose)
    bad["right_arm_gripper"] = 101.0
    raised = False
    try:
        th.validate_pose(bad, "right")
    except ValueError:
        raised = True
    good.append(check("teleop rejects out-of-range gripper", raised, True))

    home = {"shoulder_pan": 10.0, "gripper": 50.0}
    neutral = {"shoulder_pan": 4.0, "gripper": 20.0}
    good.append(check("teleop home offset", th.joint_offset(home, neutral),
                      {"shoulder_pan": 6.0, "gripper": 30.0}))
    good.append(check("teleop clamp step",
                      th.clamp_step({"a": 0.0, "b": 5.0}, {"a": 3.0, "b": 0.0}, 2.0),
                      {"a": 2.0, "b": 3.0}))
    good.append(check("teleop clamp pose",
                      th.clamp_pose({"left_arm_shoulder_pan": 120.0, "gripper": -2.0}),
                      {"left_arm_shoulder_pan": 98.0, "gripper": 0.0}))
    good.append(check("teleop gripper scale", th.to_upstream_gripper(50.0), 45.0))
    good.append(check("teleop raw stick neutral",
                      th.arm_input_active(1900, 2100, 1900, 2100, (0, 0, 0)), False))
    good.append(check("teleop raw stick active",
                      th.arm_input_active(2400, 2100, 1900, 2100, (0, 0, 0)), True))
    good.append(check("teleop raw button active",
                      th.arm_input_active(1900, 2100, 1900, 2100, (0, 1, 0)), True))
    raised = False
    try:
        th.to_upstream_gripper(101.0)
    except ValueError:
        raised = True
    good.append(check("teleop rejects gripper >100", raised, True))

    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "home.json"
        p.write_text(json.dumps({"left": pose, "right": pose}), encoding="utf-8")
        loaded = th.load_home(p)
        good.append(check("teleop load home",
                          th.validate_pose(loaded["left"], "left")["shoulder_pan"],
                          0.0))
        good.append(check("teleop missing home", th.load_home(Path(td) / "nope.json"), None))

    launcher_src = (ROOT / "scripts" / "teleop_joycon_official.py").read_text(
        encoding="utf-8")
    upstream_src = (ROOT / "XLeRobot" / "software" / "examples" /
                    "7_xlerobot_2wheels_teleop_joycon.py").read_text(encoding="utf-8")
    for label, token in (("hold at start", "startup: holding current pose"),
                         ("reset ramp", "_teleop_ramp"),
                         ("per-tick clamp", "_clamp_action"),
                         ("home offset", "joint_offset"),
                         ("no arm drive", "--no-arm-drive"),
                         ("stick-gated hold", "arm_input_active"),
                         ("hold at start switch", "--hold-at-start"),
                         ("connect ping retry", "ping_with_retry"),
                         ("no head drive", "--no-head-drive"),
                         ("head home from config", "nav_cfg.get(\"head_tilt\""),
                         ("head zero eye-level", "self.zero_pos = dict(self._teleop_home)"),
                         ("observation retry", "for attempt in range(3)"),
                         ("time imported globally", "import time\n"),
                         ("no-head-drive skips head reads", "observation_without_head"),
                         ("neutral holds last pose", "hold the last deliberately commanded pose")):
        good.append(check(f"teleop launcher {label}", token in launcher_src, True))
    good.append(check("teleop upstream zero snap intact",
                      "self.target_positions = self.zero_pos.copy()" in upstream_src,
                      True))
    robot_api_src = (ROOT / "scripts" / "robot_api.py").read_text(encoding="utf-8")
    good.append(check("robot_api center uses eye-level",
                      "target_pan, target_tilt = NAV_PAN, NAV_TILT" in robot_api_src,
                      True))
    good.append(check("robot_api center ref is eye-level",
                      'HEAD_REF["pan"], HEAD_REF["tilt"] = NAV_PAN, NAV_TILT'
                      in robot_api_src, True))
    # The launcher's --go-home-at-start flag must default to True: this is what
    # makes both arms start from the same saved physical home pose.  Parse the
    # source offline; importing/calling main() would touch real Joy-Cons.
    import ast
    tree = ast.parse(launcher_src)
    go_home_default = None
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        if not isinstance(node.func, ast.Attribute):
            continue
        if node.func.attr != "add_argument" or not node.args:
            continue
        first = node.args[0]
        if not isinstance(first, ast.Constant) or first.value != "--go-home-at-start":
            continue
        for kw in node.keywords:
            if kw.arg == "default" and isinstance(kw.value, ast.Constant):
                go_home_default = kw.value.value
    good.append(check("teleop startup home default", go_home_default, True))
    return all(good)


def test_service_selection():
    """Selective startup used by `start_demo.sh --nav` (robot_api only)."""
    import demo_manager
    import service_readiness

    base = {"robot_api": ["r"], "camera_web": ["c"], "face_display": ["f"]}
    good = []
    good.append(check("all services", demo_manager.select_services(base, ""), base))
    good.append(check("nav only",
                      demo_manager.select_services(base, "robot_api"),
                      {"robot_api": ["r"]}))
    good.append(check("selected order",
                      list(demo_manager.select_services(
                          base, "camera_web, robot_api")),
                      ["camera_web", "robot_api"]))
    try:
        demo_manager.select_services(base, "nope")
        good.append(check("unknown service rejected", False, True))
    except ValueError:
        good.append(check("unknown service rejected", True, True))
    good.append(check("readiness nav",
                      service_readiness.selected_checks("robot_api"),
                      {"robot_api": "/status"}))
    good.append(check("readiness full",
                      len(service_readiness.selected_checks("")), 5))
    good.append(check("readiness voice mapping",
                      service_readiness.selected_checks("voice_auto_web"),
                      {"voice_web": "/"}))
    return all(good)


def test_nav_reentry_idempotent():
    """Re-entering navigation while already locked must not re-run the head ramp.

    The ROS bridge POSTs /nav on at every startup.  Unconditionally re-ramping
    an already-locked head draws enough current to sag the supply (12.0 -> 10.8
    V) and intermittently 500s, which killed the bridge.  When nav is already on
    and the readback is inside the lock tolerance the handler must keep the pose
    and touch no servos; a genuinely drifted head must still be re-locked.
    """
    import importlib.util
    import sys
    import types

    driver = types.ModuleType("lerobot_robot_xlerobot_2wheels")

    class _FakeConfig:  # pragma: no cover - trivial stand-in
        def __init__(self, **kw):
            for k, v in kw.items():
                setattr(self, k, v)

    class _FakeRobot:  # pragma: no cover - trivial stand-in
        pass

    driver.XLerobot2Wheels = _FakeRobot
    driver.XLerobot2WheelsConfig = _FakeConfig
    sys.modules["lerobot_robot_xlerobot_2wheels"] = driver
    try:
        spec = importlib.util.spec_from_file_location(
            "robot_api_nav_reentry", ROOT / "scripts" / "robot_api.py")
        api = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(api)
    finally:
        sys.modules.pop("lerobot_robot_xlerobot_2wheels", None)

    class FakeBus:
        def __init__(self, holder):
            self.holder = holder

        def sync_read(self, _register, names):
            return dict(self.holder.pos)

    class FakeRobot:
        def __init__(self, pos):
            self.pos = dict(pos)
            self.goals = []
            self.stops = 0
            self.bus1 = FakeBus(self)

        def stop_base(self):
            self.stops += 1

        def send_action(self, action):
            for key, goal in action.items():
                motor = key.split(".")[0]
                self.goals.append((motor, float(goal)))
                self.pos[motor] = float(goal)  # ideal servo: reaches goal

    good = []
    real_sleep = api.time.sleep
    api.time.sleep = lambda *_a, **_k: None
    try:
        client = api.app.test_client()

        locked = {api.PAN_MOTOR: api.NAV_PAN + 0.2,
                  api.TILT_MOTOR: api.NAV_TILT + 0.5}
        robot = FakeRobot(locked)
        api.ROBOT = robot
        api.set_state(connected=True)
        api.NAV["on"] = True
        api.STOP_EVENT.clear()
        resp = client.post("/nav", json={"on": True})
        good.append(check("nav re-entry returns ok", resp.status_code, 200))
        good.append(check("nav re-entry skips the head ramp",
                          robot.goals, []))
        good.append(check("nav re-entry still stops the base",
                          robot.stops >= 1, True))

        # A head that really drifted must still be driven back to the pose.
        drifted = {api.PAN_MOTOR: 25.0, api.TILT_MOTOR: -40.0}
        robot2 = FakeRobot(drifted)
        api.ROBOT = robot2
        api.NAV["on"] = True
        resp = client.post("/nav", json={"on": True})
        good.append(check("nav re-entry relocks a drifted head",
                          len(robot2.goals) > 0, True))
        good.append(check("nav re-entry relock reaches pose",
                          (abs(robot2.pos[api.PAN_MOTOR] - api.NAV_PAN) <= 1.0 and
                           abs(robot2.pos[api.TILT_MOTOR] - api.NAV_TILT) <= 1.0),
                          True))
    finally:
        api.time.sleep = real_sleep
        api.NAV["on"] = False
        api.ROBOT = None
        api.STOP_EVENT.clear()
    return all(good)


def test_sigterm_stops_base():
    """SIGTERM must stop the base before the process dies.

    The wheels are STS3215s in velocity mode: after the process is gone the
    last nonzero Goal_Velocity stays in the servos and the base keeps
    driving (2026-12-07 17:31, laptop power dropped mid-drive and the robot
    went straight).  demo_manager / systemd stop the service with SIGTERM,
    which by default kills the process without the SIGINT-only finally
    cleanup.  Load robot_api with the driver stubbed, install the handler
    the same way main() does, then SIGTERM the test process itself and
    prove the base was zeroed, the lease was dropped, and the process is
    going away.
    """
    import importlib.util
    import signal
    import sys
    import time
    import types

    driver = types.ModuleType("lerobot_robot_xlerobot_2wheels")

    class _FakeConfig:  # pragma: no cover - trivial stand-in
        def __init__(self, **kw):
            for k, v in kw.items():
                setattr(self, k, v)

    class _FakeRobot:  # pragma: no cover - trivial stand-in
        pass

    driver.XLerobot2Wheels = _FakeRobot
    driver.XLerobot2WheelsConfig = _FakeConfig
    sys.modules["lerobot_robot_xlerobot_2wheels"] = driver
    try:
        spec = importlib.util.spec_from_file_location(
            "robot_api_sigterm_test", ROOT / "scripts" / "robot_api.py")
        api = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(api)
    finally:
        sys.modules.pop("lerobot_robot_xlerobot_2wheels", None)

    class FakeRobot:
        def __init__(self):
            self.stops = 0

        def stop_base(self):
            self.stops += 1

    good = []
    robot = FakeRobot()
    api.ROBOT = robot
    api.NAV["on"] = True
    api.VEL.update(x=0.1, theta=4.0, lease=time.time() + 5.0, owner="nav")
    prev = signal.getsignal(signal.SIGTERM)
    try:
        api._install_sigterm_shutdown()
        exited, code = False, None
        try:
            os.kill(os.getpid(), signal.SIGTERM)
        except SystemExit as e:
            exited, code = True, e.code
        good.append(check("sigterm kills the process", exited, True))
        good.append(check("sigterm exits with 143", code, 143))
        good.append(check("sigterm zeroed the base", robot.stops >= 1, True))
        good.append(check("sigterm cleared the velocity lease",
                          (api.VEL["x"], api.VEL["theta"], api.VEL["lease"],
                           api.VEL["owner"]), (0.0, 0.0, 0.0, None)))
        good.append(check("sigterm dropped every motion mode",
                          (api.FOLLOW["on"], api.NAV["on"],
                           api.STOP_EVENT.is_set()),
                          (False, False, True)))
    finally:
        signal.signal(signal.SIGTERM, prev)
        api.ROBOT = None
        api.NAV["on"] = False
        api.STOP_EVENT.clear()
    return all(good)


def main():
    results = [test_stop_and_intent(), test_narration_guard(),
               test_run_dir_sharing(), test_head_track_routing(),
               test_track_manager_state(), test_track_manager_concurrency(),
               test_head_authority(), test_health_gait_pipeline(),
               test_health_pointcloud_pipeline(),
               test_health_threed_pipeline(),
               test_health_threed_gait3d(),
               test_health_threed_fallrisk(),
               test_health_capture_3d_bridge(),
               test_health_store_3d(),
               test_health_live_cloud(),
               test_pear_bridge_offline(),
               test_preflight_guards(),
               test_head_follow_alignment(),
               test_person_tracker_pose_mapping(),
               test_motor_limits(),
               test_bus_health(),
               test_demo_record(),
               test_log_events(),
               test_nav_math(),
               test_wheel_odom(),
               test_nav2_params(),
               test_lock_head_settle(),
               test_bus_retry(),
               test_nav_reentry_idempotent(),
               test_sigterm_stops_base(),
               test_service_selection(),
               test_teleop_home()]
    print("\nALL PASS" if all(results) else "\nFAILURES PRESENT")
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
