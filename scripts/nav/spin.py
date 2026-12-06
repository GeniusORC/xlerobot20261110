#!/usr/bin/env python3
"""Timed in-place rotation through the robot_api safety envelope.

Why this exists
---------------
A Nav2 goal that only changes yaw at the same x/y makes NavFn return a
single-pose, zero-length path.  Regulated Pure Pursuit has no segment to
follow, so it emits tiny oscillating angular commands (~0.03 rad/s) and the
goal checker times out -- see the 2026-12-06 investigation.  For a deliberate
in-place turn, drive the base directly through ``/nav/velocity`` (the same
short-lease endpoint the ROS bridge uses) instead of pretending it is a path.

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

API = "http://127.0.0.1:8090"
MAX_RATE_DEG_S = 17.0      # matches cmd_vel_bridge --max-angular default
MAX_ABS_DEG = 180.0        # one command should never ask for a full spin
WHEEL_RADIUS_M = 0.0635    # config.yaml robot.wheel_radius_m
WHEELBASE_M = 0.414        # config.yaml robot.wheelbase_m
WHEEL_IDS = (9, 10)        # bus 2: base_left_wheel, base_right_wheel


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


def wheel_position(mid: int):
    code, body = request("GET", f"/motor/2/{mid}")
    if code != 200:
        return None
    value = body.get("Present_Position")
    return int(value) if value is not None else None


def signed_delta(before: int, after: int) -> int:
    delta = (after - before) % 4096
    if delta > 2048:
        delta -= 4096
    return delta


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

    before = {mid: wheel_position(mid) for mid in WHEEL_IDS}

    duration = abs(args.deg) / args.rate
    direction = 1.0 if args.deg >= 0 else -1.0
    theta = direction * args.rate
    sent = 0
    start = time.monotonic()
    last_check = 0.0
    aborted = None
    try:
        while time.monotonic() - start < duration:
            code, body = request("POST", "/nav/velocity",
                                 {"x": 0.0, "theta": theta}, timeout=2.0)
            if code != 200:
                aborted = f"/nav/velocity refused: {code} {body}"
                break
            sent += 1
            now = time.monotonic()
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

    time.sleep(0.3)
    after = {mid: wheel_position(mid) for mid in WHEEL_IDS}
    left = right = None
    if before.get(9) is not None and after.get(9) is not None:
        dl = signed_delta(before[9], after[9])
        dr = signed_delta(before[10], after[10]) if before.get(10) is not None and after.get(10) is not None else 0
        left, right = dl, dr
        # Mirror-mounted wheels: for a CCW turn both registers increase.
        est_deg = (dl + dr) / 4096.0 * 360.0 * WHEEL_RADIUS_M / WHEELBASE_M
        print("wheel delta counts: left=%+d right=%+d" % (dl, dr), flush=True)
        print("estimated body rotation from wheels: %+.1f deg (command %+.1f)"
              % (est_deg, args.deg), flush=True)

    print("commands sent: %d (%.1fs)" % (sent, time.monotonic() - start), flush=True)
    print("nav off ->", code, body if isinstance(body, dict) else body, flush=True)

    if aborted:
        print(f"ABORTED: {aborted}", file=sys.stderr)
        return 4
    elapsed = time.monotonic() - start
    if elapsed < duration * 0.8:
        print(f"warning: stopped early ({elapsed:.1f}s of {duration:.1f}s)",
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
