#!/usr/bin/env python3
"""360-degree free-space sweep in place through the robot_api envelope.

Rotates the base counter-clockwise in 30-degree steps (0 deg is the heading
at start) and, in every sector, measures the nearest depth inside the D455
front corridor (z 0.15..6.0 m, |x| < 0.5 m, |y| < 0.45 m; camera frame is
x right, y down, z forward).  A sector with no corridor data prints
"clear > 6.0 m".

Same safety envelope as scripts/nav/lap_map.py: motion only through
robot_api /nav/velocity, a front-guard check before every step, and
zero speed + nav off in ``finally``.  The person should stand 1.5-2 m to
the side of the robot; the sector that faces them reads a person, not a
wall.  Re-run the missing sectors with scan_rest.py.

System python3 with rclpy is required (like scripts/nav/front_guard.py):

    source /opt/ros/jazzy/setup.bash
    python3 scripts/nav/scan360.py
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
import urllib.error
import urllib.request

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

BASE = "http://127.0.0.1:8090"
GUARD_PATH = "/tmp/xlerobot_front_guard.json"
POINTS_TOPIC = "/camera/camera/depth/color/points"
DEFAULT_STEPS = 4096


def api(path, payload=None, timeout=3.0):
    data = None if payload is None else json.dumps(payload).encode()
    req = urllib.request.Request(
        BASE + path, data=data, method="POST" if data else "GET",
        headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read() or b"{}")


class Odom:
    """Encoder odometry, same geometry as /base/odom reports."""

    def __init__(self, wheelbase_override=0.0):
        sample = api("/base/odom")
        self.left, self.right = sample["left"], sample["right"]
        self.radius = float(sample.get("wheel_radius_m", 0.0635))
        # Effective 0.543 m track from robot_api/config; 0.414 is only a
        # fallback for a robot_api that does not report the field.
        self.wheelbase = float(wheelbase_override or
                               sample.get("wheelbase_m", 0.414))
        self.steps = int(sample.get("steps_per_rev", DEFAULT_STEPS))
        self.wrap = self.steps // 2
        self.m_per_count = 2.0 * math.pi * self.radius / self.steps
        self.dth = 0.0
        self.last_delta = 0

    def step(self):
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
        self.dth += (dl + dr) * self.m_per_count / self.wheelbase
        self.last_delta = abs(dl) + abs(dr)


def guard_status(max_age=2.0):
    try:
        with open(GUARD_PATH, encoding="utf-8") as fh:
            s = json.load(fh)
    except (OSError, ValueError):
        return None
    if time.time() - float(s.get("t", 0)) > max_age:
        return None
    return s


def guard_check():
    s = guard_status()
    if s is None:
        raise RuntimeError(
            "front guard is not running (or its status is stale)")
    if s.get("latched"):
        raise RuntimeError("front guard is latched; free the path first")


def turn_ccw(odom, target_deg, rate):
    """Rotate counter-clockwise until the integrated sweep reaches target."""
    stall = 0.0
    t0 = time.monotonic()
    deadline = target_deg / rate * 3.0 + 8.0
    while True:
        err = target_deg - math.degrees(odom.dth)
        if err <= 0.8:
            break
        if err > 180.0:
            raise RuntimeError("heading lost: err=%.1f deg" % err)
        if time.monotonic() - t0 > deadline:
            raise RuntimeError("turn timeout at %.1f deg" % math.degrees(
                odom.dth))
        api("/nav/velocity", {"x": 0.0, "theta": rate})
        time.sleep(0.08)
        odom.step()
        stall = stall + 0.08 if odom.last_delta < 2 else 0.0
        if stall > 1.5:
            raise RuntimeError("turn stall: wheels are not moving")
    api("/nav/velocity", {"x": 0.0, "theta": 0.0})
    time.sleep(0.35)


class ScanNode(Node):
    def __init__(self, range_m):
        super().__init__("xlerobot_scan360")
        self.range_m = range_m
        self.latest = None
        self.create_subscription(PointCloud2, POINTS_TOPIC, self.on_cloud,
                                 qos_profile_sensor_data)

    def on_cloud(self, msg):
        pts = point_cloud2.read_points_numpy(
            msg, field_names=("x", "y", "z"), skip_nans=True)
        if pts.size:
            self.latest = pts.astype(np.float32, copy=False)

    def corridor_min(self):
        pts = self.latest
        if pts is None:
            return None
        m = ((pts[:, 2] > 0.15) & (pts[:, 2] < self.range_m)
             & (np.abs(pts[:, 0]) < 0.5) & (np.abs(pts[:, 1]) < 0.45))
        if not m.any():
            return None
        return float(pts[m, 2].min())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", type=float, default=30.0)
    ap.add_argument("--rate", type=float, default=10.0,
                    help="deg/s, CCW only (capped at 17)")
    ap.add_argument("--range-m", type=float, default=6.0)
    ap.add_argument("--settle", type=float, default=0.6)
    ap.add_argument("--sample", type=float, default=1.0,
                    help="seconds to sample the corridor per sector")
    ap.add_argument("--wheelbase", type=float, default=0.543)
    args = ap.parse_args()

    rate = min(args.rate, 17.0)
    sectors = list(range(0, 360, int(round(args.step))))

    st = api("/status")
    if not st.get("connected"):
        raise RuntimeError("robot_api not connected")
    if st.get("follow"):
        raise RuntimeError("follow mode is on")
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
            raise RuntimeError("no point cloud on %s" % POINTS_TOPIC)

        odom = Odom(args.wheelbase)
        print("scan360: %d sectors x %.0f deg CCW, range %.1f m, %.0f deg/s"
              % (len(sectors), args.step, args.range_m, rate), flush=True)
        for i, sector in enumerate(sectors, 1):
            if i > 1:
                guard_check()
                turn_ccw(odom, sector, rate)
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
                print("%3d deg   %5.2f m%s" % (sector, med, flag),
                      flush=True)
            else:
                print("%3d deg   clear > %.1f m" % (sector, args.range_m),
                      flush=True)
        print("sweep done: %.1f deg integrated" % math.degrees(odom.dth),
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
    except (urllib.error.HTTPError, RuntimeError,
            ExternalShutdownException) as exc:
        body = ""
        if isinstance(exc, urllib.error.HTTPError):
            body = " " + exc.read().decode(errors="replace")[:150]
        print("ABORT: %s%s" % (exc, body))
        try:
            api("/nav/velocity", {"x": 0.0, "theta": 0.0})
            api("/nav", {"on": False}, timeout=20.0)
        except Exception:
            pass
        sys.exit(3)
