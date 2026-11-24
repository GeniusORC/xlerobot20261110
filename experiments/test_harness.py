#!/usr/bin/env python3
"""Regression tests for the Route A safety guards and run-directory logic.

Run with:  .venv/bin/python experiments/test_harness.py

These are offline unit tests: no robot, no network, no LLM endpoint. They lock
the two behaviors a reviewer would most want to see verified:

  1. deterministic narration/metaphor text never reaches a robot tool, while
     short imperative commands still do;
  2. every harness in one invocation writes into the same run directory.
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


def main():
    results = [test_stop_and_intent(), test_narration_guard(),
               test_run_dir_sharing(), test_head_track_routing(),
               test_track_manager_state(), test_track_manager_concurrency(),
               test_head_authority(), test_health_gait_pipeline()]
    print("\nALL PASS" if all(results) else "\nFAILURES PRESENT")
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
