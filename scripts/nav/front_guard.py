#!/usr/bin/env python3
"""Forward proximity guard: stop the base before it touches anything.

The mapping lap and Nav2 both trust odometry that can under- or over-rotate,
so a single heading error is enough to drive the robot into a wall.  This node
watches the D455 point cloud and turns navigation off as soon as something
solid enters a forward corridor, which makes *any* client abort (a client that
keeps posting to ``/nav/velocity`` gets HTTP 409).

It is deliberately independent of Nav2: one sensor, one rule, one HTTP call.
It never opens a servo bus and never commands motion directly, so the
``robot_api`` safety envelope still owns the wheels.

Geometry (``camera_color_optical_frame``): x right, y down, z forward.  The
camera sits ~1.09 m above the floor and is horizontal, so the floor leaves the
vertical field of view closer than ~1.8 m: anything inside the corridor is a
wall, furniture, a person or a pet, never the ground.

    source /opt/ros/jazzy/setup.bash
    python3 scripts/nav/front_guard.py --stop-m 0.60
"""
from __future__ import annotations

import argparse
import json
import os
import time
import urllib.error
import urllib.request

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

from nav_math import guard_clearance

STATUS_PATH = "/tmp/xlerobot_front_guard.json"


class FrontGuard(Node):
    def __init__(self, args):
        super().__init__("xlerobot_front_guard")
        self.args = args
        self.hits = 0
        self.latched = False
        self.last_stop = 0.0
        self.last_log = 0.0
        self.min_z = None
        self.nav_on = None
        self.last_nav_check = 0.0
        self.n_frames = 0
        self.create_subscription(PointCloud2, args.points_topic, self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_timer(1.0, self.write_status)
        self.get_logger().info(
            "front guard: %.2f m stop / %.2f m wide corridor on %s"
            % (args.stop_m, args.width, args.points_topic))

    # -- point cloud --------------------------------------------------------
    def on_cloud(self, msg):
        self.n_frames += 1
        if self.n_frames % max(1, self.args.decimate) != 0:
            return
        pts = point_cloud2.read_points_numpy(
            msg, field_names=("x", "y", "z"), skip_nans=True)
        if pts.size == 0:
            return
        pts = pts.astype(np.float32, copy=False)
        half = self.args.width / 2.0
        m = ((pts[:, 2] > 0.15) & (pts[:, 2] < self.args.range_m)
             & (np.abs(pts[:, 0]) < half) & (np.abs(pts[:, 1]) < 0.45))
        # An empty corridor is real free space only when the cloud itself is
        # healthy; a dead/NaN depth stream must keep the latch (2026-12-09).
        corridor_min = float(pts[m, 2].min()) if m.any() else None
        clear, reason = guard_clearance(
            corridor_min, pts.shape[0], self.args.stop_m, self.args.range_m)
        if corridor_min is None:
            self.min_z = self.args.range_m
        else:
            self.min_z = corridor_min
        if clear:
            self.hits = 0
            if self.latched:
                self.latched = False
                self.get_logger().info("front guard: clear again (%s)" % reason)
            return
        if corridor_min is None:
            # Unknown, not empty: do not count hits, but keep the latch.
            return
        d = corridor_min
        self.hits += 1
        if self.hits < self.args.confirm:
            return
        if self.latched and time.monotonic() - self.last_stop < 1.0:
            return
        self.latched = True
        self.last_stop = time.monotonic()
        self.get_logger().error(
            "front guard: obstacle at %.2f m, stopping the base" % d)
        self.stop_base()

    # -- HTTP ---------------------------------------------------------------
    def nav_enabled(self):
        now = time.monotonic()
        if now - self.last_nav_check < 1.0:
            return self.nav_on
        self.last_nav_check = now
        try:
            with urllib.request.urlopen(self.args.base + "/status",
                                        timeout=1.5) as r:
                self.nav_on = bool(json.loads(r.read()).get("nav"))
        except (urllib.error.URLError, OSError, ValueError):
            self.nav_on = None
        return self.nav_on

    def post(self, path, payload, timeout=2.0):
        data = json.dumps(payload).encode()
        req = urllib.request.Request(
            self.args.base + path, data=data, method="POST",
            headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=timeout):
                return True
        except urllib.error.HTTPError:
            return False
        except (urllib.error.URLError, OSError):
            return False

    def stop_base(self):
        self.post("/nav/velocity", {"x": 0.0, "theta": 0.0})
        if self.nav_enabled():
            self.post("/nav", {"on": False}, timeout=20.0)

    # -- status file --------------------------------------------------------
    def write_status(self):
        payload = {
            "t": round(time.time(), 3),
            "min_z": None if self.min_z is None else round(self.min_z, 3),
            "stop_m": self.args.stop_m,
            "latched": self.latched,
            "frames": self.n_frames,
        }
        tmp = STATUS_PATH + ".tmp"
        try:
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(payload, fh)
            os.replace(tmp, STATUS_PATH)
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base", default="http://127.0.0.1:8090")
    ap.add_argument("--points-topic",
                    default="/camera/camera/depth/color/points")
    ap.add_argument("--stop-m", type=float, default=0.60)
    ap.add_argument("--range-m", type=float, default=2.5)
    ap.add_argument("--width", type=float, default=1.0)
    ap.add_argument("--confirm", type=int, default=3)
    ap.add_argument("--decimate", type=int, default=3)
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = FrontGuard(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
