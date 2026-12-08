#!/usr/bin/env python3
"""Continue a 360-degree sweep from the robot's current heading.

Used when a scan was aborted (e.g. a person crossed the front corridor).
``--start`` is the absolute bearing the robot is approximately facing now;
each listed bearing is then swept to (counter-clockwise only) and sampled.
Sweeping stops at the last listed bearing, so the robot ends somewhere
between two grid sectors -- fine for clearance estimates.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/nav/scan_rest.py --start 90 120 150 180 210 240 270 300 330

Same safety envelope as scan360.py.
"""
from __future__ import annotations

import argparse
import statistics
import sys
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor

# scan360.py and this file live in the same directory.
sys.path.insert(0, __file__.rsplit("/", 1)[0])
from scan360 import Odom, ScanNode, api, guard_check, turn_ccw  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--start", type=float, required=True,
                    help="absolute bearing the robot faces now")
    ap.add_argument("bearings", type=float, nargs="+",
                    help="absolute bearings to sample, increasing, CCW")
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--range-m", type=float, default=6.0)
    ap.add_argument("--settle", type=float, default=0.6)
    ap.add_argument("--sample", type=float, default=1.0)
    ap.add_argument("--wheelbase", type=float, default=0.543)
    args = ap.parse_args()

    rate = min(args.rate, 17.0)
    bearings = sorted(set(int(round(b)) for b in args.bearings))
    if bearings[0] < args.start:
        raise SystemExit("first bearing must be >= --start (CCW only)")

    st = api("/status")
    if not st.get("connected"):
        raise SystemExit("robot_api not connected")
    if st.get("follow"):
        raise SystemExit("follow mode is on")
    if not st.get("nav"):
        api("/nav", {"on": True}, timeout=40.0)
    time.sleep(1.0)

    rclpy.init()
    node = ScanNode(args.range_m)
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)

    try:
        t0 = time.monotonic()
        while node.latest is None and time.monotonic() - t0 < 15.0:
            executor.spin_once(timeout_sec=0.1)
        if node.latest is None:
            raise SystemExit("no point cloud")

        odom = Odom(args.wheelbase)
        print("scan_rest: from ~%.0f deg, %d bearings, range %.1f m"
              % (args.start, len(bearings), args.range_m), flush=True)
        for bearing in bearings:
            target = bearing - args.start
            if target > 0.5:
                guard_check()
                turn_ccw(odom, target, rate)
            pump(args.settle)
            samples = []
            pump_end = time.monotonic() + args.sample
            while time.monotonic() < pump_end:
                d = node.corridor_min()
                if d is not None:
                    samples.append(d)
                executor.spin_once(timeout_sec=0.05)
            if samples:
                med = statistics.median(samples)
                flag = ""
                if min(samples) < med - 0.5:
                    flag = "  (transient low: %.2f)" % min(samples)
                print("%3d deg   %5.2f m%s" % (bearing, med, flag),
                      flush=True)
            else:
                print("%3d deg   clear > %.1f m" % (bearing, args.range_m),
                      flush=True)
    finally:
        try:
            api("/nav/velocity", {"x": 0.0, "theta": 0.0})
            time.sleep(0.3)
            api("/nav", {"on": False}, timeout=20.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception as exc:  # noqa: BLE001 - report and stop
        print("ABORT: %s" % exc)
        try:
            api("/nav/velocity", {"x": 0.0, "theta": 0.0})
            api("/nav", {"on": False}, timeout=20.0)
        except Exception:
            pass
        sys.exit(3)
