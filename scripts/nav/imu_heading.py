#!/usr/bin/env python3
"""Record the D455 gyro and integrate base heading. No motion: pure subscriber.

The head is locked during navigation (pan 0, tilt NAV_TILT, see
scripts/robot_api.py), so the camera body rotates exactly with the base.
The gyro rate is published in the camera optical frame (x right, y down,
z forward).  The locked camera is level: the base_link->camera_link TF is
an identity rotation (z offset only), so the base vertical is the camera
y axis and, with y pointing DOWN, a counter-clockwise base yaw (positive
world-z spin) reads as negative wy:

    yaw_rate = -wy

Note: NAV_TILT=-63.6 is the tilt *servo* position that makes the camera
level, not the optical depression angle.  An earlier revision projected
cos(tilt)*wx + sin(tilt)*wz, which assumes the camera looks 63.6 deg down;
on the real (level) camera that expression reads only the tiny wz
component (~4% of the true rate) and was wrong by a factor of ~20.
Verified 2026-12-08 on a 330 deg in-place sweep: this formula gives
327.4 deg vs 329.3 deg from wheel odometry (1.9 deg apart).

Run it alongside a lap for an independent (non-wheel) check of the
360-degree turn and of accumulated wheel slip over the whole loop:

    source /opt/ros/jazzy/setup.bash
    python3 scripts/nav/imu_heading.py --out /tmp/opencode/nav/imu_20261208.csv &

CSV columns: t_s, wx, wy, wz, yaw_rate, heading_rad, heading_deg
(rate in rad/s, heading accumulated from the start of the recording; a
``# end`` row with the estimated bias and the total delta is written on
SIGTERM/SIGINT).  The gyro bias is estimated over the first second and
subtracted, so the robot must be static when the recorder starts.
Heading rows are written at ~10 Hz and flushed immediately.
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
    def __init__(self, path: str):
        self.f = open(path, "w", newline="")
        self.w = csv.writer(self.f)
        self.w.writerow(["t_s", "wx", "wy", "wz", "yaw_rate",
                         "heading_rad", "heading_deg"])
        self.f.flush()
        self.heading = 0.0
        self.n = 0
        self.bias = None                # rad/s, estimated over the first 1 s
        self._t0 = None
        self._bias_sum = 0.0
        self._bias_n = 0
        self._last_t = None
        self._last_yr = 0.0
        self._last_row_t = 0.0

    def sample(self, wx: float, wy: float, wz: float) -> None:
        yr = -wy                        # level camera: base yaw = -wy
        t = time.time()
        if self._t0 is None:
            self._t0 = t
        if self.bias is None:           # startup bias window (robot static)
            self._bias_sum += yr
            self._bias_n += 1
            if t - self._t0 >= 1.0:
                self.bias = self._bias_sum / self._bias_n
            return
        if self._last_t is not None:
            self.heading += 0.5 * ((yr - self.bias)
                                   + (self._last_yr - self.bias)) \
                * (t - self._last_t)
        self._last_t, self._last_yr = t, yr
        self.n += 1
        if t - self._last_row_t >= 0.1:     # ~10 Hz trace
            self._row(t, wx, wy, wz, yr)

    def _row(self, t: float, wx: float, wy: float, wz: float,
             yr: float) -> None:
        self._last_row_t = t
        self.w.writerow([f"{t:.3f}", f"{wx:.5f}", f"{wy:.5f}",
                         f"{wz:.5f}", f"{yr:.5f}", f"{self.heading:.5f}",
                         f"{math.degrees(self.heading):.3f}"])
        self.f.flush()

    def stop(self, _sig=None, _frame=None) -> None:
        self._row(time.time(), 0.0, 0.0, 0.0, 0.0)
        bias = "none" if self.bias is None else f"{self.bias:.5f} rad/s"
        self.w.writerow(["# end", self.n, f"bias={bias}",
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
    args = ap.parse_args()

    rclpy.init()
    rec = Recorder(args.out)
    signal.signal(signal.SIGTERM, rec.stop)
    signal.signal(signal.SIGINT, rec.stop)
    print(f"imu_heading: {args.topic} -> {args.out}", flush=True)
    node = GyroNode(args.topic, rec)
    try:
        rclpy.spin(node)
    except Exception:
        # stop() calls rclpy.shutdown() from the signal handler; the spin
        # loop then raises RCLError on its next wait.  The CSV was already
        # finalized, so treat this as a clean exit.
        pass
    print(f"imu_heading: {rec.n} samples, "
          f"delta_heading={math.degrees(rec.heading):.2f} deg", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
