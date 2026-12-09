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


def _finite(name: str, value) -> float:
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{name} must be finite")
    return value


def normalize_angle(rad: float) -> float:
    """Wrap an angle to [-pi, pi] without changing its physical direction."""
    rad = _finite("rad", rad)
    return math.atan2(math.sin(rad), math.cos(rad))


def guard_clearance(
    corridor_min_m: float | None,
    frame_points: int,
    stop_m: float,
    range_m: float,
    min_frame_points: int = 1000,
) -> tuple[bool, str]:
    """Decide whether the forward guard may release its latch.

    Returns ``(clear, reason)``.  ``corridor_min_m`` is the nearest point inside
    the forward corridor, or ``None`` when the corridor contains no points at
    all.  ``frame_points`` is the number of valid points in the whole cloud and
    is what separates "nothing ahead" from "the depth stream is broken".

    The 2026-12-09 field run latched at 0.37 m and never released even though
    the corridor was empty and the cloud had 3.3 M valid points, because the
    empty-corridor branch returned early.  An empty corridor from a healthy
    cloud is real free space; an empty corridor from a dead/NaN cloud is
    "unknown" and must keep the latch.
    """
    stop_m = _finite("stop_m", stop_m)
    range_m = _finite("range_m", range_m)
    frame_points = int(frame_points)
    if frame_points < int(min_frame_points):
        return False, "depth stream looks empty; keeping the latch"
    if corridor_min_m is None:
        return True, f"corridor empty within {range_m:.2f} m"
    corridor_min_m = _finite("corridor_min_m", corridor_min_m)
    if corridor_min_m >= stop_m:
        return True, f"nearest point {corridor_min_m:.2f} m"
    return False, f"nearest point {corridor_min_m:.2f} m is inside {stop_m:.2f} m"


def relative_goal_from_pose(
    x: float, y: float, yaw: float,
    forward_m: float = 0.0, left_m: float = 0.0, turn_deg: float = 0.0,
) -> tuple[float, float, float]:
    """Convert a body-relative offset into a map-frame absolute goal.

    ``forward_m`` is along the robot's current heading, ``left_m`` is to its
    left, and ``turn_deg`` is counter-clockwise from the current heading.  The
    returned yaw is radians wrapped to [-pi, pi].

    This function is deliberately free of ROS/HTTP dependencies so it can be
    unit-tested offline (see ``experiments/test_harness.py``).  Callers must
    read the current map pose from TF and call this *before* sending a goal;
    never reuse a stale absolute ``--x/--y/--yaw`` triplet.
    """
    x = _finite("x", x)
    y = _finite("y", y)
    yaw = _finite("yaw", yaw)
    forward_m = _finite("forward_m", forward_m)
    left_m = _finite("left_m", left_m)
    turn_deg = _finite("turn_deg", turn_deg)

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    goal_x = x + forward_m * cos_yaw - left_m * sin_yaw
    goal_y = y + forward_m * sin_yaw + left_m * cos_yaw
    goal_yaw = normalize_angle(yaw + math.radians(turn_deg))
    return float(goal_x), float(goal_y), float(goal_yaw)


def wheelbase_mismatch(
    reported_m: float, configured_m: float, tol: float = 0.005,
) -> str | None:
    """Return a human-readable stale-config problem, or ``None`` if consistent.

    ``robot_api`` reads ``config.yaml`` only at process start, so a service
    started before an edit keeps using the old track.  Navigation pre-flight
    compares what the service reports with what the file says; on mismatch the
    goal sender must refuse to move and ask the operator to restart it.
    """
    reported_m = _finite("reported_m", reported_m)
    configured_m = _finite("configured_m", configured_m)
    tol = _finite("tol", tol)
    if tol < 0:
        raise ValueError("tol must be non-negative")
    if abs(reported_m - configured_m) > tol:
        return (
            f"robot_api reports wheelbase {reported_m:.3f} m but config.yaml "
            f"has {configured_m:.3f} m; restart robot_api before navigation"
        )
    return None
