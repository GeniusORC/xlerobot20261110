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

from wheel_odom_math import integrate_pose

# A jump larger than half a wheel turn between two samples cannot be real at
# the base's 0.29 m/s cap (20 Hz x 0.29 m/s is ~46 counts); treat it as a bus
# glitch and re-seed instead of teleporting the map.
MAX_DELTA_COUNTS = 2048


class WheelOdom(Node):
    def __init__(self, api, args):
        super().__init__("xlerobot_wheel_odom")
        self.api = api
        self.args = args
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_left = None
        self.last_right = None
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
        wheelbase = float(sample.get("wheelbase_m", 0.414))
        steps = int(sample.get("steps_per_rev", 4096))

        if self.last_left is None:
            self.last_left, self.last_right = left, right
            self.publish()
            return

        d_left = left - self.last_left
        d_right = right - self.last_right
        if abs(d_left) > MAX_DELTA_COUNTS or abs(d_right) > MAX_DELTA_COUNTS:
            self.log_throttled(
                f"encoder jump left={d_left} right={d_right}; re-seeding")
            self.last_left, self.last_right = left, right
            self.publish()
            return

        self.last_left, self.last_right = left, right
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
        msg.pose.covariance[0] = 0.01 ** 2      # x
        msg.pose.covariance[7] = 0.01 ** 2      # y
        msg.pose.covariance[14] = 1e3           # z (unobserved)
        msg.pose.covariance[21] = 1e3           # roll (unobserved)
        msg.pose.covariance[28] = 1e3           # pitch (unobserved)
        msg.pose.covariance[35] = 0.02 ** 2     # yaw
        msg.twist.covariance[0] = 0.05 ** 2     # vx
        msg.twist.covariance[7] = 0.05 ** 2     # vy
        msg.twist.covariance[14] = 1e3          # vz (unobserved)
        msg.twist.covariance[21] = 1e3          # wx (unobserved)
        msg.twist.covariance[28] = 1e3          # wy (unobserved)
        msg.twist.covariance[35] = 0.10 ** 2    # wz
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
