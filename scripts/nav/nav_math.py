#!/usr/bin/env python3
"""Pure conversion helpers for the ROS 2 <-> robot_api navigation bridge.

Kept free of ``rclpy`` and ``requests`` so the numeric behaviour (unit
conversion, clamping, stale-command detection) is covered by the offline
harness on a machine without a ROS environment.

Units
-----
ROS ``geometry_msgs/Twist``:
    linear.x   m/s      positive = forward
    angular.z  rad/s    positive = counter-clockwise (left)

``robot_api`` ``/nav/velocity``:
    x          m/s      positive = forward (this build inverts at the driver)
    theta      deg/s    positive = left
"""
from __future__ import annotations

import math


def _clip(value: float, limit: float) -> float:
    limit = abs(float(limit))
    return max(-limit, min(limit, float(value)))


def twist_to_body(linear_x, angular_z, max_linear=0.25, max_angular_deg=20.0,
                  invert_angular=False) -> tuple[float, float]:
    """Convert one Twist command to robot_api ``(x, theta)``.

    Clamps before sending so an over-eager planner cannot ask for a speed the
    base should never reach; robot_api clamps again from ``config.yaml``, which
    is the authoritative limit.
    """
    x = _clip(linear_x, max_linear)
    theta = math.degrees(float(angular_z))
    if invert_angular:
        theta = -theta
    theta = _clip(theta, max_angular_deg)
    return float(x), float(theta)


def is_stale(last_seen, now, timeout_s=0.5) -> bool:
    """True when no ``/cmd_vel`` has arrived recently enough to keep driving.

    On a stale command the bridge must send an explicit zero velocity: the
    robot_api lease would stop the base anyway, but sending zero also stops it
    immediately instead of after the 0.6 s lease expires.
    """
    if last_seen is None:
        return True
    return (float(now) - float(last_seen)) > float(timeout_s)
