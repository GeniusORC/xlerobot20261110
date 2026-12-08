#!/usr/bin/env python3
"""Record the D455 gyro and integrate base heading. No motion: pure subscriber.

The head is locked during navigation (pan 0, tilt NAV_TILT, see
scripts/robot_api.py), so the camera body rotates exactly with the base.
The gyro rate is published in the camera optical frame (x right, y down,
z forward); the base yaw rate is its projection onto the base vertical:

    yaw_rate = cos(tilt) * wx + sin(tilt) * wz        (tilt in radians)

Run it alongside a lap for an independent (non-wheel) check of the
360-degree turn and of accumulated wheel slip over the whole loop:

    source /opt/ros/jazzy/setup.bash
    python3 scripts/nav/imu_heading.py --out /tmp/opencode/nav/imu_20261208.csv &

CSV columns: t_s, wx, wy, wz, yaw_rate, heading_rad, heading_deg
(rate in rad/s, heading accumulated from the start of the recording; a
``# end`` row with the total delta is written on SIGTERM/SIGINT).
Flushes ~every second so a hard kill loses at most ~1 s of samples.
"""
from __future__ import annotations

import argparse
import csv
import math
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


class Recorder:
    def __init__(self, path: str, tilt_rad: float):
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["t_s", "wx", "wy", "wz", "yaw_rate",
                         "heading_rad", "heading_deg"])
        self.f.flush()
        self.cos_t, self.sin_t = math.cos(tilt_rad), math.sin(tilt_rad)
        self.heading = 0.0
        self.n = 0
        self._last_t = None
        self._last_yr = 0.0

    def sample(self, wx: float, wy: float, wz: float) -> None:
        yr = self.cos_t * wx + self.sin_t * wz
        t = time.time()
        if self._last_t is not None:
            self.heading += 0.5 * (yr + self._last_yr) * (t - self._last_t)
        self._last_t, self._last_yr = t, yr
        self.n += 1
        if self.n % 199 == 0:          # ~1 s at the 199 Hz gyro rate
            self._row(t, wx, wy, wz, yr)

    def _row(self, t: float, wx: float, wy: float, wz: float,
             yr: float) -> None:
        self.w.writerow([f"{t:.3f}", f"{wx:.5f}", f"{wy:.5f}",
                         f"{wz:.5f}", f"{yr:.5f}", f"{self.heading:.5f}",
                         f"{math.degrees(self.heading):.3f}"])
        self.f.flush()

    def stop(self, _sig=None, _frame=None) -> None:
        self._row(time.time(), 0.0, 0.0, 0.0, 0.0)
        self.w.writerow(["# end", self.n,
                         f"delta_heading={self.heading:.4f} rad",
                         f"{math.degrees(self.heading):.2f} deg"])
        self.f.flush()
        self.f.close()
        rclpy.shutdown()


class GyroNode(Node):
    def __init__(self, topic: str, rec: Recorder):
        super().__init__("xlerobot_imu_heading")
        self.create_subscription(
            Imu, topic,
            lambda m: rec.sample(m.angular_velocity.x,
                                 m.angular_velocity.y,
                                 m.angular_velocity.z),
            qos_profile_sensor_data)


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Record the D455 gyro and integrate base heading.")
    ap.add_argument("--out", required=True, help="CSV output path")
    ap.add_argument("--topic", default="/camera/camera/gyro/sample")
    ap.add_argument("--tilt-deg", type=float, default=-63.6,
                    help="locked-head tilt, NAV_TILT in scripts/robot_api.py")
    args = ap.parse_args()

    rclpy.init()
    rec = Recorder(args.out, math.radians(args.tilt_deg))
    signal.signal(signal.SIGTERM, rec.stop)
    signal.signal(signal.SIGINT, rec.stop)
    print(f"imu_heading: {args.topic} tilt={args.tilt_deg} deg -> {args.out}",
          flush=True)
    node = GyroNode(args.topic, rec)
    rclpy.spin(node)
    print(f"imu_heading: {rec.n} samples, "
          f"delta_heading={math.degrees(rec.heading):.2f} deg", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
