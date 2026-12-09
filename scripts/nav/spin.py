#!/usr/bin/env python3
"""Encoder-feedback in-place rotation through the robot_api safety envelope.

Why this exists
---------------
A Nav2 goal that only changes yaw at the same x/y makes NavFn return a
single-pose, zero-length path.  Regulated Pure Pursuit has no segment to
follow, so it emits tiny oscillating angular commands (~0.03 rad/s) and the
goal checker times out -- see the 2026-12-06 investigation.  For a deliberate
in-place turn, drive the base directly through ``/nav/velocity`` (the same
short-lease endpoint the ROS bridge uses) instead of pretending it is a path.

Feedback control
----------------
The loop reads ``/base/odom`` at ~10 Hz, integrates the body turn with the
same effective 0.543 m track wheel odometry uses, and stops on the target
angle instead of a wall-clock duration.  A pure timer would under-rotate by
roughly half on this build: the servo acceleration ramp and wheel slip mean a
+90 command at 10 deg/s turned only ~44 deg in 9.7 s (2026-12-08).  The
0.543 effective track on the command side (config.yaml robot.wheelbase_m) is
what makes a commanded body rate equal the actual body rate; geometry 0.414
would leave every open-loop turn ~24 % short.

Safety
------
* Never opens a servo bus: motion goes through robot_api only, which still
  applies the wheel cap, torque/acceleration limits and the voltage/thermal
  watchdog.
* Refuses to start unless robot_api reports connected, navigation on, follow
  off and hardware ok.
* Polls /status while turning and aborts on any safety-state change.
* Always posts a zero command and leaves navigation mode in ``finally``.
* Caps the rate at the bridge's 17 deg/s and refuses very large angles.

Sign convention (verified on the ground 2026-12-06): +deg is counter-clockwise
(ROS +yaw).  The two wheel registers increase together for a CCW turn because
the left wheel is mounted mirrored.

Usage::

    source /opt/ros/jazzy/setup.bash
    # 30 degrees counter-clockwise at 10 deg/s (the validated first test):
    python3 scripts/nav/spin.py --deg 30
    # clockwise, slower:
    python3 scripts/nav/spin.py --deg -20 --rate 6
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config_loader import CFG

API = "http://127.0.0.1:8090"
MAX_RATE_DEG_S = 17.0      # matches cmd_vel_bridge --max-angular default
MAX_ABS_DEG = 180.0        # one command should never ask for a full spin
WHEEL_RADIUS_M = float(CFG["robot"]["wheel_radius_m"])
# Effective track shared by command conversion and wheel odometry
# (config.yaml robot.wheelbase_m).  Using the 0.543 effective value on the
# command side makes a commanded body rate equal the actual body rate; using
# geometry 0.414 leaves every open-loop turn ~24 % short (the 2026-12-08
# +90 command turned only +44.4 deg, exactly 0.414/0.543 * 90).
WHEELBASE_M = float(CFG["robot"]["wheelbase_m"])
STEPS_PER_REV = 4096


def request(method: str, path: str, payload=None, timeout: float = 3.0):
    data = None
    headers = {}
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(API + path, data=data, headers=headers,
                                 method=method)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return resp.status, json.loads(resp.read() or b"{}")
    except urllib.error.HTTPError as exc:
        try:
            body = json.loads(exc.read() or b"{}")
        except ValueError:
            body = {}
        return exc.code, body


def status():
    try:
        return request("GET", "/status", timeout=2.0)[1]
    except (urllib.error.URLError, OSError, ValueError):
        return {}


def signed_delta(before: int, after: int) -> int:
    delta = (after - before) % 4096
    if delta > 2048:
        delta -= 4096
    return delta


def base_counts():
    """Latest absolute wheel counts from robot_api (both wheels in one read)."""
    code, body = request("GET", "/base/odom", timeout=2.0)
    if code != 200:
        return None
    return int(body.get("left")), int(body.get("right"))


M_PER_COUNT = 2.0 * math.pi * WHEEL_RADIUS_M / STEPS_PER_REV


def turn_step_deg(prev_left: int, prev_right: int, left: int, right: int) -> float:
    """Body rotation (degrees) for ONE encoder sample step.

    Incremental, like ``lap_map.Odom.step``: each 10 Hz sample delta is only a
    few counts, so ``signed_delta``'s half-turn unwrap never wraps.  Computing
    the running angle from an *absolute* baseline instead would wrap at ~42 deg
    per wheel (4379 counts for a 90 deg body turn) and make the feedback loop
    think the turn had reversed.  Sign: both registers increase for CCW.
    """
    dl = signed_delta(prev_left, left)
    dr = signed_delta(prev_right, right)
    return math.degrees((dl + dr) * M_PER_COUNT / WHEELBASE_M)


def safety_problem(state: dict):
    if not state:
        return "robot_api unreachable"
    if not state.get("connected"):
        return "servo buses not connected"
    if not state.get("nav"):
        return "navigation mode turned off"
    if state.get("follow"):
        return "follow mode took the base"
    hardware = state.get("hardware") or {}
    if not hardware.get("ok"):
        return f"hardware fault: {hardware.get('action') or 'not ok'}"
    return None


def enter_nav():
    state = status()
    if state.get("nav"):
        return True, "already on"
    code, body = request("POST", "/nav", {"on": True}, timeout=40.0)
    if code != 200:
        return False, f"/nav returned {code}: {body}"
    return True, "ramped head lock"


def main(argv=None) -> int:
    global API
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--deg", type=float, required=True,
                    help="signed rotation in degrees; + is counter-clockwise")
    ap.add_argument("--rate", type=float, default=10.0,
                    help="deg/s (default 10, capped at %.0f)" % MAX_RATE_DEG_S)
    ap.add_argument("--api", default=API)
    args = ap.parse_args(argv)

    API = args.api.rstrip("/")

    if abs(args.deg) > MAX_ABS_DEG:
        print(f"refusing |deg|={abs(args.deg):.0f} > {MAX_ABS_DEG:.0f}", file=sys.stderr)
        return 2
    if not (0.5 <= args.rate <= MAX_RATE_DEG_S):
        print(f"--rate must be in [0.5, {MAX_RATE_DEG_S:.0f}] deg/s", file=sys.stderr)
        return 2

    problem = safety_problem(status())
    if problem:
        print(f"pre-flight failed: {problem}", file=sys.stderr)
        return 2

    ok, note = enter_nav()
    if not ok:
        print(f"could not enter navigation: {note}", file=sys.stderr)
        return 3
    print(f"nav ready ({note}); turning {args.deg:+.0f} deg at {args.rate:.1f} deg/s",
          flush=True)

    counts0 = base_counts()
    if counts0 is None:
        print("could not read /base/odom baseline", file=sys.stderr)
        return 2
    left0, right0 = counts0

    duration = abs(args.deg) / args.rate
    direction = 1.0 if args.deg >= 0 else -1.0
    theta = direction * args.rate
    sent = 0
    start = time.monotonic()
    last_check = 0.0
    last_poll = 0.0
    aborted = None
    reached = False
    prev = (left0, right0)
    accum_deg = 0.0
    try:
        while time.monotonic() - start < duration * 2.5 + 8.0:
            now = time.monotonic()
            # Read the encoders at ~10 Hz and stop once the measured body turn
            # crosses the target.  This is feedback control: the old timer-only
            # loop stopped after duration even when the base had moved ~45 % of
            # the requested turn (low servo acceleration ramp + slip).
            if now - last_poll >= 0.1:
                last_poll = now
                counts = base_counts()
                if counts is not None:
                    accum_deg += turn_step_deg(prev[0], prev[1], *counts)
                    prev = counts
                    if abs(accum_deg) >= abs(args.deg) - 0.8:
                        reached = True
                        break
            code, body = request("POST", "/nav/velocity",
                                 {"x": 0.0, "theta": theta}, timeout=2.0)
            if code != 200:
                aborted = f"/nav/velocity refused: {code} {body}"
                break
            sent += 1
            if now - last_check > 0.5:
                problem = safety_problem(status())
                if problem:
                    aborted = f"safety state changed: {problem}"
                    break
                last_check = now
            time.sleep(0.1)
    finally:
        request("POST", "/nav/velocity", {"x": 0.0, "theta": 0.0}, timeout=2.0)
        time.sleep(0.3)
        code, body = request("POST", "/nav", {"on": False}, timeout=10.0)

    # Report the measured turn from the same encoder source the loop used.
    time.sleep(0.3)
    after = base_counts()
    est_deg = accum_deg
    if after is not None:
        print("final counts: left=%d right=%d" % (after[0], after[1]), flush=True)
        print("measured body rotation from wheels: %+.1f deg (command %+.1f)"
              % (est_deg, args.deg), flush=True)

    print("commands sent: %d (%.1fs)" % (sent, time.monotonic() - start), flush=True)
    print("nav off ->", code, body if isinstance(body, dict) else body, flush=True)

    if aborted:
        print(f"ABORTED: {aborted}", file=sys.stderr)
        return 4
    if not reached:
        print(f"warning: encoder feedback did not reach {args.deg:+.0f} deg "
              f"within the deadline", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
