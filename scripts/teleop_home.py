"""Pure helpers for Joy-Con teleoperation home poses.

This module deliberately has no ROS, LeRobot, network or hardware imports so it
can be unit-tested offline.  Values use robot_api's normalised joint units:
non-gripper joints are -98..98, gripper is 0..100 (0 = fully closed).

The upstream Joy-Con example uses short joint names (``shoulder_pan`` etc.),
while robot_api saves poses with bus-qualified names
(``left_arm_shoulder_pan`` etc.).  ``validate_pose`` converts one side of a
saved pose to the short-name form expected by the teleoperation controllers.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Mapping

ARM_JOINTS = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
NON_GRIPPER_MIN = -98.0
NON_GRIPPER_MAX = 98.0
GRIPPER_MIN = 0.0
GRIPPER_MAX = 100.0
UPSTREAM_GRIPPER_MAX = 90.0


def load_home(path: str | Path | None) -> dict[str, Any] | None:
    """Load a saved two-arm pose file; return ``None`` when absent."""
    if path is None:
        return None
    p = Path(path)
    if not p.exists():
        return None
    with p.open("r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError("home pose must be a JSON object")
    return data


def _joint_limit(joint: str) -> tuple[float, float]:
    return ((GRIPPER_MIN, GRIPPER_MAX) if joint == "gripper"
            else (NON_GRIPPER_MIN, NON_GRIPPER_MAX))


def _finite_float(value: Any, label: str) -> float:
    try:
        value = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{label} must be numeric") from exc
    if not math.isfinite(value):
        raise ValueError(f"{label} must be finite")
    return value


def validate_pose(pose: Mapping[str, Any], arm: str) -> dict[str, float]:
    """Convert one side of a saved pose to short-name joints and validate it."""
    if arm not in ("left", "right"):
        raise ValueError("arm must be 'left' or 'right'")
    if not isinstance(pose, Mapping):
        raise ValueError("pose must be an object")
    result: dict[str, float] = {}
    for joint in ARM_JOINTS:
        key = f"{arm}_arm_{joint}"
        if key not in pose:
            raise ValueError(f"missing joint {key}")
        value = _finite_float(pose[key], key)
        low, high = _joint_limit(joint)
        if not (low <= value <= high):
            raise ValueError(f"{key} out of range [{low}, {high}]: {value}")
        result[joint] = value
    return result


def joint_offset(home: Mapping[str, float], neutral: Mapping[str, float]) -> dict[str, float]:
    """Return per-joint ``home - neutral`` offsets for neutral-position alignment."""
    offset: dict[str, float] = {}
    for joint, home_value in home.items():
        if joint not in neutral:
            raise ValueError(f"neutral pose missing joint {joint}")
        offset[joint] = _finite_float(home_value, joint) - _finite_float(neutral[joint], joint)
    return offset


def clamp_step(current: Mapping[str, float], target: Mapping[str, float],
               max_step: float) -> dict[str, float]:
    """Move each joint at most ``max_step`` toward ``target`` for one control tick."""
    max_step = _finite_float(max_step, "max_step")
    if max_step < 0:
        raise ValueError("max_step must be non-negative")
    result: dict[str, float] = {}
    for joint, target_value in target.items():
        if joint not in current:
            raise ValueError(f"current pose missing joint {joint}")
        now = _finite_float(current[joint], joint)
        goal = _finite_float(target_value, joint)
        delta = max(-max_step, min(max_step, goal - now))
        result[joint] = now + delta
    return result


def clamp_pose(pose: Mapping[str, Any]) -> dict[str, float]:
    """Clamp joint values to robot_api's absolute ranges (used after IK)."""
    result: dict[str, float] = {}
    for joint, value in pose.items():
        name = "gripper" if joint == "gripper" or joint.endswith("_gripper") else joint
        low, high = _joint_limit(name)
        result[joint] = min(high, max(low, _finite_float(value, joint)))
    return result


def to_upstream_gripper(value: float) -> float:
    """Convert robot_api gripper 0..100 to the upstream example's 0..90 scale."""
    value = _finite_float(value, "gripper")
    if not (GRIPPER_MIN <= value <= GRIPPER_MAX):
        raise ValueError(f"gripper out of range [{GRIPPER_MIN}, {GRIPPER_MAX}]: {value}")
    return value * UPSTREAM_GRIPPER_MAX / GRIPPER_MAX


def arm_input_active(stick_v: float, stick_h: float,
                     center_v: float, center_h: float,
                     buttons: tuple[float, ...] | list[float],
                     threshold: int = 300) -> bool:
    """True when a raw Joy-Con stick or arm button is deliberately active.

    The upstream ``get_control()`` returns an accumulated pose that can drift
    on its own.  Neutral detection must use raw stick values and the stick
    centres stored in the controller, matching upstream's 300-count deadband.
    """
    return (abs(float(stick_v) - float(center_v)) > int(threshold)
            or abs(float(stick_h) - float(center_h)) > int(threshold)
            or any(float(b) != 0.0 for b in buttons))
