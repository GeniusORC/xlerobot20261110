#!/usr/bin/env python3
"""Wheel odometry: ``robot_api /base/odom`` -> ROS ``/odom`` + ``odom->base_link``.

Why this exists
---------------
Nav2 localises the base through ``odom->base_link``.  On 2026-12-06 the D455
RGB-D odometry published only a few millimetres while the wheels turned
enough for ~0.3 m, so the controller believed the robot never moved.  The
wheel encoders are the one odometry source that follows the actual base; this
node integrates them and publishes the standard ROS messages RTAB-Map and
Nav2 already consume.

What it does *not* do
---------------------
It never opens a servo bus and never commands motion.  ``robot_api`` stays the
only bus owner and keeps its safety envelope.  This node is a read-only
observer: one HTTP GET per tick, converted by the pure functions in
``wheel_odom_math``.

Usage::

    source /opt/ros/jazzy/setup.bash
    python3 scripts/nav/wheel_odom.py --rate 20
"""
from __future__ import annotations

import argparse
import json
import math
import time
import urllib.error
import urllib.request

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config_loader import CFG
from nav_math import wheelbase_mismatch
from wheel_odom_math import delta_allowance, integrate_pose, unwrap_delta

# A sample can hide at most this many raw counts per second: robot_api caps a
# wheel at 3000 raw/s (config.yaml wheel_max_raw_speed) and 3200 leaves margin.
# Anything beyond the time-aware allowance that is not a 0/4096 wrap means the
# bus restarted or a register read was corrupt, so the node re-seeds instead of
# teleporting the map (2026-12-08: 18 legitimate wraps were thrown away by the
# old flat `|delta| > 2048` test).
MAX_COUNTS_PER_S = 3200
MIN_STEP_ALLOWANCE = 64


class WheelOdom(Node):
    def __init__(self, api, args):
        super().__init__("xlerobot_wheel_odom")
        self.api = api
        self.args = args
        # RTAB-Map (rtabmap_ros Rtabmap.cpp::process) treats an *exactly*
        # identity odometry pose as "odometry was reset" and increments the
        # map id on every processed frame.  Parked at the origin that split one
        # map into 600+ sessions and ballooned the DB (seen 2026-12-07), so
        # start 1 mm off the origin: far below any real accuracy claim, and
        # enough that isIdentity() is false.
        self.x = 0.001
        self.y = 0.0
        self.theta = 0.0
        self.last_left = None
        self.last_right = None
        self.last_time = time.monotonic()
        self.last_error_log = 0.0
        self.pub = self.create_publisher(Odometry, args.odom_topic, 10)
        self.tf = TransformBroadcaster(self)
        self.create_timer(1.0 / args.rate, self.tick)
        self.get_logger().info(
            f"wheel odometry: {api.base_url}/base/odom -> {args.odom_topic} "
            f"+ TF odom->{args.child_frame} at {args.rate:.0f} Hz")

    # -- HTTP ---------------------------------------------------------------
    def read_counts(self):
        with urllib.request.urlopen(self.api.base_url + "/base/odom",
                                    timeout=self.args.timeout) as resp:
            body = resp.read()
        return json.loads(body) if body else {}

    # -- main loop ----------------------------------------------------------
    def tick(self):
        try:
            sample = self.read_counts()
        except (urllib.error.URLError, OSError, ValueError) as exc:
            self.log_throttled(f"robot_api /base/odom unreachable: {exc}")
            # Keep publishing the last pose with a fresh stamp: a frozen TF
            # makes Nav2 drop the whole tree, and robot_api being down also
            # means the base cannot be commanded.
            self.publish()
            return

        left = int(sample.get("left", 0))
        right = int(sample.get("right", 0))
        radius = float(sample.get("wheel_radius_m", 0.0635))
        configured_wheelbase = float(CFG["robot"]["wheelbase_m"])
        reported = sample.get("wheelbase_m")
        if reported is not None:
            problem = wheelbase_mismatch(float(reported), configured_wheelbase)
            if problem:
                self.log_throttled(problem + " (ignoring reported geometry)")
        wheelbase = configured_wheelbase if reported is None else float(reported)
        if self.args.wheelbase > 0.0:
            # Effective track, now also the config.yaml / robot_api command-side
            # value (0.543).  2026-12-07 depth-registration calibration: a
            # closed-loop 45 deg turn read as 35.2 deg (+45) / 34.7 deg (-45)
            # against the depth cloud, so geometry 0.414 over-reported yaw by
            # ~31 % on this floor (caster drag / wheel slip while pivoting).
            # 0.543 made a closed-loop turn land within ~1 deg of its target;
            # lap4 three-way check agreed 360.1/361.2/359.3 deg.
            wheelbase = self.args.wheelbase
        steps = int(sample.get("steps_per_rev", 4096))

        if self.last_left is None:
            self.last_left, self.last_right = left, right
            self.last_time = time.monotonic()
            self.publish()
            return

        now = time.monotonic()
        dt = max(0.0, now - self.last_time)
        raw_left = left - self.last_left
        raw_right = right - self.last_right
        allow = delta_allowance(dt, MAX_COUNTS_PER_S, steps, MIN_STEP_ALLOWANCE)
        d_left = unwrap_delta(raw_left, allow, steps)
        d_right = unwrap_delta(raw_right, allow, steps)
        self.last_left, self.last_right, self.last_time = left, right, now
        if d_left is None or d_right is None:
            self.log_throttled(
                f"encoder jump left={raw_left} right={raw_right} "
                f"dt={dt:.2f}s allow={allow}; re-seeding")
            self.publish()
            return

        self.x, self.y, self.theta, ds, dtheta = integrate_pose(
            self.x, self.y, self.theta, d_left, d_right, radius, wheelbase,
            steps)
        if abs(ds) > 0.0 or abs(dtheta) > 0.0:
            self.get_logger().debug(
                f"ds={ds:+.4f} m dtheta={dtheta:+.4f} rad -> "
                f"({self.x:+.3f}, {self.y:+.3f}, {self.theta:+.3f})")
        self.publish()

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        qz = math.sin(0.5 * self.theta)
        qw = math.cos(0.5 * self.theta)

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.args.frame_id
        msg.child_frame_id = self.args.child_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        # Modest, constant uncertainty: wheel odometry is good over a lap but
        # has no absolute reference, so do not pretend to be sub-millimetre.
        # Every diagonal entry must be finite and non-zero: RTAB-Map inverts
        # this matrix into the link information matrix, and a zero variance on
        # an axis (z / roll / pitch are unmodelled here) becomes an infinite
        # information term that crashes it in Link::setInfMatrix().
        # Keep these small but *sane*: RTAB-Map warns "Very large angular
        # variance (1000)" and its graph optimization then fails on a value
        # like 1e3, which left map->odom tilted ~57 deg and the grid map a
        # blob (seen 2026-12-07).  The base is planar, so z/roll/pitch are
        # tightly constrained by construction, not unknown.
        # 0.005 rad / 3 mm per update.  RTAB-Map treats an odometry variance
        # of 4e-4 (0.02^2, the first value tried) as "high variance" and
        # increments the map id on *every* update, which split the map into
        # 632 sessions while the base was parked (seen 2026-12-07).  Keeping
        # the max diagonal below 1e-4 avoids that reset path.
        msg.pose.covariance[0] = 0.003 ** 2     # x
        msg.pose.covariance[7] = 0.003 ** 2     # y
        msg.pose.covariance[14] = 0.003 ** 2    # z
        msg.pose.covariance[21] = 0.005 ** 2    # roll
        msg.pose.covariance[28] = 0.005 ** 2    # pitch
        msg.pose.covariance[35] = 0.003 ** 2    # yaw
        msg.twist.covariance[0] = 0.005 ** 2    # vx
        msg.twist.covariance[7] = 0.005 ** 2    # vy
        msg.twist.covariance[14] = 0.005 ** 2   # vz
        msg.twist.covariance[21] = 0.005 ** 2   # wx
        msg.twist.covariance[28] = 0.005 ** 2   # wy
        msg.twist.covariance[35] = 0.005 ** 2   # wz
        self.pub.publish(msg)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = self.args.frame_id
        tf.child_frame_id = self.args.child_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf.sendTransform(tf)

    def log_throttled(self, message):
        now = time.monotonic()
        if now - self.last_error_log < 5.0:
            return
        self.last_error_log = now
        self.get_logger().warning(message)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot-url", default="http://127.0.0.1:8090")
    ap.add_argument("--odom-topic", default="/odom")
    ap.add_argument("--frame-id", default="odom")
    ap.add_argument("--child-frame", default="base_link")
    ap.add_argument("--rate", type=float, default=20.0,
                    help="HTTP poll / publish rate in Hz (default 20)")
    ap.add_argument("--timeout", type=float, default=0.4,
                    help="HTTP timeout in seconds (default 0.4)")
    ap.add_argument("--wheelbase", type=float, default=0.0,
                    help="override the effective track (m); 0 = use "
                         "config.yaml (warn if robot_api reports stale)")
    args = ap.parse_args(argv)

    if args.rate <= 0:
        ap.error("--rate must be positive")
    if args.timeout <= 0:
        ap.error("--timeout must be positive")

    class _Api:
        def __init__(self, base_url):
            self.base_url = base_url.rstrip("/")

    rclpy.init()
    node = None
    try:
        node = WheelOdom(_Api(args.robot_url), args)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
