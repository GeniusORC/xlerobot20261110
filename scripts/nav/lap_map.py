#!/usr/bin/env python3
"""Guarded mapping lap driven through ``robot_api /nav/velocity``.

Compared with the throw-away script used on 2026-12-07, this one refuses to
move when it cannot see enough free space, aborts a turn that stops making
progress, and never keeps the base moving after an error.  It still trusts the
wheel odometry for distance/heading, so the point is not accuracy: it is to
make a wrong heading or a bad placement end in a *stop*, not a wall.

Start ``scripts/nav/front_guard.py`` first; the lap reads
``/tmp/xlerobot_front_guard.json`` before every straight leg and aborts when
the corridor is shorter than the leg plus ``--clearance``.

    python3 scripts/nav/lap_map.py 5.0 1.5          # 5.0 m x 1.5 m loop
    python3 scripts/nav/lap_map.py 2.8 0.5 --speed 0.04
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
sys.path.insert(0, str(Path(__file__).resolve().parent))
from config_loader import CFG
from nav_math import wheelbase_mismatch

BASE = "http://127.0.0.1:8090"
DEFAULT_STEPS = 4096
GUARD_PATH = "/tmp/xlerobot_front_guard.json"


def api(path, payload=None, timeout=3.0):
    data = None if payload is None else json.dumps(payload).encode()
    req = urllib.request.Request(
        BASE + path, data=data, method="POST" if data else "GET",
        headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read() or b"{}")


class Odom:
    """Encoder odometry, same geometry as ``/base/odom`` reports."""

    def __init__(self, wheelbase_override=0.0):
        sample = api("/base/odom")
        self.left, self.right = sample["left"], sample["right"]
        self.radius = float(sample.get("wheel_radius_m", 0.0635))
        # config.yaml is the single source of truth.  A stale robot_api may
        # still report 0.414; never silently integrate with that.
        configured = float(CFG["robot"]["wheelbase_m"])
        reported = sample.get("wheelbase_m")
        if reported is not None:
            problem = wheelbase_mismatch(float(reported), configured)
            if problem:
                print(f"WARNING: {problem} (using config.yaml value)",
                      file=sys.stderr)
        self.wheelbase = float(wheelbase_override or configured)
        self.steps = int(sample.get("steps_per_rev", DEFAULT_STEPS))
        self.wrap = self.steps // 2
        self.m_per_count = 2.0 * math.pi * self.radius / self.steps
        self.ds = 0.0
        self.dth = 0.0
        self.last_delta = 0

    def step(self):
        # robot_api's servo-bus read can return 503 for a single poll when the
        # bus is momentarily busy.  The counts are absolute, so retrying a lost
        # sample integrates the full delta and cannot lose distance; without
        # this, one flaky poll aborts an otherwise healthy lap.
        for attempt in range(3):
            try:
                c = api("/base/odom")
                break
            except urllib.error.HTTPError as exc:
                if exc.code != 503 or attempt == 2:
                    raise
                time.sleep(0.1)
        dl = ((c["left"] - self.left + self.wrap) % self.steps) - self.wrap
        dr = ((c["right"] - self.right + self.wrap) % self.steps) - self.wrap
        self.left, self.right = c["left"], c["right"]
        self.ds += (dl - dr) * self.m_per_count / 2.0
        self.dth += (dl + dr) * self.m_per_count / self.wheelbase
        self.last_delta = abs(dl) + abs(dr)
        return dl, dr


def guard_status(max_age=2.0):
    try:
        with open(GUARD_PATH, encoding="utf-8") as fh:
            s = json.load(fh)
    except (OSError, ValueError):
        return None
    if time.time() - float(s.get("t", 0)) > max_age:
        return None
    return s


def require_free_space(distance, clearance, sensor_range):
    """Refuse a leg when the guard sees an obstacle inside it."""
    s = guard_status()
    if s is None:
        raise RuntimeError(
            "front guard is not running (or its status is stale); "
            "start scripts/nav/front_guard.py first")
    free = s.get("min_z")
    if free is None:
        raise RuntimeError("front guard has no depth data yet")
    free = float(free)
    if s.get("latched"):
        raise RuntimeError(
            "front guard is latched at %.2f m; free the path first" % free)
    # free == sensor_range means "nothing inside the corridor", which is fine
    # for any leg: the guard keeps watching while the base drives.
    if free < sensor_range - 0.05 and distance > free - clearance:
        raise RuntimeError(
            "only %.2f m free ahead, leg needs %.2f m + %.2f m clearance"
            % (free, distance, clearance))


def drive(odom, distance, speed):
    start = odom.ds
    sign = 1.0 if distance >= 0 else -1.0
    stall = 0.0
    t0 = time.monotonic()
    limit = abs(distance) / speed * 1.8 + 5.0
    while True:
        if time.monotonic() - t0 > limit:
            raise RuntimeError("leg timeout at %.3f m" % (odom.ds - start))
        if abs(odom.ds - start) >= abs(distance) - 0.004:
            break
        api("/nav/velocity", {"x": speed * sign, "theta": 0.0})
        time.sleep(0.08)
        odom.step()
        stall = stall + 0.08 if odom.last_delta < 2 else 0.0
        if stall > 0.6 and abs(odom.ds - start) > 0.02:
            raise RuntimeError(
                "stall at %.3f m: base is blocked" % (odom.ds - start))
    api("/nav/velocity", {"x": 0.0, "theta": 0.0})
    time.sleep(0.35)


def turn_to(odom, target_deg, rate):
    start = math.degrees(odom.dth)
    # Command side and odometry now share the effective 0.543 m track, so a
    # 6 deg/s command turns the body at ~6 deg/s.  Keep a generous deadline
    # (the servo acceleration ramp is still slow); the loop closes on odom.dth
    # and stops within 0.8 deg, so an accurate-but-slow turn completes safely.
    deadline = abs(target_deg - start) / rate * 3.0 + 8.0
    stall = 0.0
    t0 = time.monotonic()
    while True:
        err = target_deg - math.degrees(odom.dth)
        if abs(err) <= 0.8:
            break
        if abs(err) > 180.0:
            raise RuntimeError("heading lost: err=%.1f deg" % err)
        if time.monotonic() - t0 > deadline:
            raise RuntimeError(
                "turn timeout at %.1f deg (wanted %.1f)"
                % (math.degrees(odom.dth), target_deg))
        api("/nav/velocity", {"x": 0.0, "theta": rate if err > 0 else -rate})
        time.sleep(0.08)
        odom.step()
        stall = stall + 0.08 if odom.last_delta < 2 else 0.0
        if stall > 1.5:
            raise RuntimeError("turn stall: wheels are not moving")
    api("/nav/velocity", {"x": 0.0, "theta": 0.0})
    time.sleep(0.35)
    return math.degrees(odom.dth) - start


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("long_side", type=float, nargs="?", default=2.8)
    ap.add_argument("short_side", type=float, nargs="?", default=0.5)
    ap.add_argument("--speed", type=float, default=0.05)
    ap.add_argument("--turn-rate", type=float, default=8.0)
    ap.add_argument("--clearance", type=float, default=0.35)
    ap.add_argument("--sensor-range", type=float, default=2.5)
    ap.add_argument("--wheelbase", type=float, default=0.0,
                    help="effective track for the turn odometry; 0 = "
                         "config.yaml (stale robot_api values are ignored)")
    ap.add_argument("--clockwise", action="store_true",
                    help="turn right at each corner instead of left")
    args = ap.parse_args()

    if not api("/status").get("nav"):
        api("/nav", {"on": True}, timeout=20.0)
    time.sleep(1.0)

    odom = Odom(args.wheelbase)
    print("start heading=0  geometry L=%.3f m r=%.4f m  %s"
          % (odom.wheelbase, odom.radius,
             "clockwise" if args.clockwise else "counter-clockwise"),
          flush=True)

    s = -1.0 if args.clockwise else 1.0
    legs = [
        ("long  %+.1f m" % args.long_side, args.long_side, None),
        ("turn  %+.0f" % (s * 90), None, s * 90.0),
        ("short %+.1f m" % args.short_side, args.short_side, None),
        ("turn  %+.0f" % (s * 90), None, s * 180.0),
        ("long  %+.1f m" % args.long_side, args.long_side, None),
        ("turn  %+.0f" % (s * 90), None, s * 270.0),
        ("short %+.1f m" % args.short_side, args.short_side, None),
        ("turn  %+.0f" % (s * 90), None, s * 360.0),
    ]
    try:
        for i, (name, dist, heading) in enumerate(legs, 1):
            t0 = time.monotonic()
            if dist is not None:
                require_free_space(abs(dist), args.clearance,
                                   args.sensor_range)
                drive(odom, dist, args.speed)
            else:
                turn_to(odom, heading, args.turn_rate)
            print("[%d/%d] %-14s ds=%+.3f m heading=%+.1f deg (%.1fs)"
                  % (i, len(legs), name, odom.ds, math.degrees(odom.dth),
                     time.monotonic() - t0), flush=True)
    finally:
        try:
            api("/nav/velocity", {"x": 0.0, "theta": 0.0})
            time.sleep(0.3)
            api("/nav", {"on": False}, timeout=20.0)
        except Exception:
            pass

    print("FINAL ds=%+.3f m heading=%+.1f deg"
          % (odom.ds, math.degrees(odom.dth)))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except urllib.error.HTTPError as exc:
        body = exc.read().decode(errors="replace")[:200]
        print("HTTP %s: %s" % (exc.code, body))
        sys.exit(2)
    except Exception as exc:  # noqa: BLE001 - report and stop
        print("ABORT: %s" % exc)
        try:
            api("/nav/velocity", {"x": 0.0, "theta": 0.0})
            api("/nav", {"on": False}, timeout=20.0)
        except Exception:
            pass
        sys.exit(3)
