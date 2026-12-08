#!/usr/bin/env python3
"""Single-shot point-cloud probe: NO motion, no nav, no robot_api writes.

Collects point clouds for a few seconds and prints depth statistics for
three regions of the D455 cloud (camera frame: x right, y down, z forward):

    gate: z 0.15..6.0 m, |x| < 0.5 m, |y| < 0.45 m   (front corridor, 6 m)
    wide: z 0.15..6.0 m, |x| < 1.5 m, |y| < 0.75 m
    far : z  6.0..12.0 m                              (beyond the gate)

    source /opt/ros/jazzy/setup.bash
    python3 scripts/nav/probe_object.py [--t 3.0]
"""
from __future__ import annotations

import argparse
import statistics
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

TOPIC = "/camera/camera/depth/color/points"


class Probe(Node):
    def __init__(self):
        super().__init__("xlerobot_probe")
        self.frames = []
        self.create_subscription(PointCloud2, TOPIC, self.on_cloud,
                                 qos_profile_sensor_data)

    def on_cloud(self, msg):
        pts = point_cloud2.read_points_numpy(
            msg, field_names=("x", "y", "z"), skip_nans=True)
        if pts.size:
            self.frames.append(pts.astype(np.float32, copy=False))


def region(pts, zmin, zmax, hx, hy):
    m = ((pts[:, 2] > zmin) & (pts[:, 2] < zmax)
         & (np.abs(pts[:, 0]) < hx) & (np.abs(pts[:, 1]) < hy))
    if not m.any():
        return None
    return pts[m, 2]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--t", type=float, default=3.0,
                    help="collection window in seconds")
    args = ap.parse_args()

    rclpy.init()
    node = Probe()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    end = time.monotonic() + args.t
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

    if not node.frames:
        print("no point clouds on %s" % TOPIC)
        return 1

    allpts = np.vstack(node.frames)
    regions = [
        ("gate (corridor 0.15-6.0 m)", 0.15, 6.0, 0.5, 0.45),
        ("wide (0.15-6.0 m)", 0.15, 6.0, 1.5, 0.75),
        ("far (6.0-12.0 m)", 6.0, 12.0, 2.5, 1.5),
    ]
    print("frames: %d, total points: %d" % (len(node.frames), allpts.shape[0]))
    for name, zmin, zmax, hx, hy in regions:
        d = region(allpts, zmin, zmax, hx, hy)
        if d is None:
            print("%-28s no data" % name)
        else:
            print("%-28s n=%-7d min=%.2f m  median=%.2f m  max=%.2f m"
                  % (name, d.size, float(d.min()),
                     float(statistics.median(d)), float(d.max())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
