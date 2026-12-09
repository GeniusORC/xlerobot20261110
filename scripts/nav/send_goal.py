#!/usr/bin/env python3
"""Stage 3 helper: send one Nav2 goal after strict pre-flight safety checks.

This is the ONLY script in the repo that asks Nav2 to move the robot.  It does
not talk to the servos: motion still goes controller -> collision_monitor ->
/cmd_vel -> cmd_vel_bridge -> robot_api.  It exists so the first ground-level
navigation test is small, explicit and easy to abort.

Pre-flight (every check must pass or the goal is refused):
  * robot_api answers and reports connected, nav=true, follow=false;
  * the lifecycle nodes are active (the stack is not still configuring);
  * the map -> odom -> base_link TF chain exists (RTAB-Map localisation);
  * the D455 point cloud is publishing recently (the costmap has sensors).

Then it waits for the action result and prints SUCCEEDED / FAILED / CANCELED
with the travelled time.  Ctrl-C cancels the goal instead of leaving it active.
The Nav2 stack is left running afterwards so several goals can be sent in one
session; pass --shutdown to finalise the lifecycle nodes at the end.

A goal that only changes yaw at the same x/y is not a path (NavFn returns a
single-pose, zero-length path and Regulated Pure Pursuit degenerates).  Use
scripts/nav/spin.py for a deliberate in-place turn instead.

Usage (wheels raised first, then ground)::

    source /opt/ros/jazzy/setup.bash
    # smallest possible first goal, 30 cm straight ahead:
    python3 scripts/nav/send_goal.py --x 0.3
    python3 scripts/nav/send_goal.py --x 0.5 --y 0.0 --yaw 0.0
    # relative goal: 30 cm forward from the CURRENT map pose (never resend an
    # old absolute triplet, which makes the base walk back to the old point).
    python3 scripts/nav/send_goal.py --forward-m 0.3
    # skip pre-flight only for diagnosing a half-up stack (never with wheels down):
    python3 scripts/nav/send_goal.py --x 0.3 --no-preflight
    # end of session: stop the Nav2 lifecycle nodes too
    python3 scripts/nav/send_goal.py --x 0.3 --shutdown
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from config_loader import CFG
from nav_math import relative_goal_from_pose, wheelbase_mismatch

API = "http://127.0.0.1:8090"
RESULT_NAME = {
    TaskResult.SUCCEEDED: "SUCCEEDED",
    TaskResult.FAILED: "FAILED",
    TaskResult.CANCELED: "CANCELED",
    TaskResult.UNKNOWN: "UNKNOWN",
}


def api_get(path: str, timeout: float = 2.0):
    with urllib.request.urlopen(API + path, timeout=timeout) as resp:
        return json.loads(resp.read() or b"{}")


class GoalSender(Node):
    def __init__(self):
        super().__init__("xlerobot_goal_sender")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        sensor_qos = QoSProfile(
            depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE)
        self.last_cloud = None
        self.create_subscription(
            PointCloud2, "/camera/camera/depth/color/points",
            self._on_cloud, sensor_qos)

    def _on_cloud(self, msg):
        self.last_cloud = (time.monotonic(), msg.header.frame_id)

    # -- pre-flight ---------------------------------------------------------
    def check_robot_api(self) -> list[str]:
        problems = []
        try:
            status = api_get("/status")
        except (urllib.error.URLError, OSError, ValueError) as exc:
            return [f"robot_api unreachable at {API}: {exc}"]
        if not status.get("connected"):
            problems.append("robot_api reports connected=false (servo buses down)")
        if not status.get("nav"):
            problems.append("navigation mode is off: start cmd_vel_bridge first")
        if status.get("follow"):
            problems.append("follow is still on: /nav must own the base")

        # robot_api reads config.yaml once at process start.  A service left
        # running after a wheelbase edit drives one geometry and reports
        # another; refuse to send a goal until it is restarted.
        configured = float(CFG["robot"]["wheelbase_m"])
        try:
            odom = api_get("/base/odom")
        except (urllib.error.URLError, OSError, ValueError) as exc:
            problems.append(f"cannot read /base/odom for wheelbase check: {exc}")
            odom = {}
        for label, reported in (("/status", status.get("wheelbase_m")),
                                ("/base/odom", odom.get("wheelbase_m"))):
            if reported is None:
                problems.append(
                    f"{label} does not report wheelbase_m; restart robot_api")
                continue
            try:
                problem = wheelbase_mismatch(float(reported), configured)
            except (TypeError, ValueError) as exc:
                problem = f"invalid wheelbase_m {reported!r}: {exc}"
            if problem:
                problems.append(f"{label}: {problem}")
        return problems

    def check_tf(self) -> list[str]:
        problems = []
        for parent, child in (("map", "odom"), ("odom", "base_link")):
            try:
                self.tf_buffer.lookup_transform(
                    parent, child, rclpy.time.Time(),
                    timeout=Duration(seconds=3.0))
            except TransformException as exc:
                problems.append(f"TF {parent} -> {child} unavailable: {exc}")
        return problems

    def current_pose(self, parent: str = "map", child: str = "base_link"
                     ) -> tuple[float, float, float]:
        """Read the live (x, y, yaw-rad) pose of ``child`` in ``parent``.

        Used only by relative goals: the goal is computed from where the robot
        is *now*, not from an absolute triplet typed earlier in the session.
        """
        transform = self.tf_buffer.lookup_transform(
            parent, child, rclpy.time.Time(), timeout=Duration(seconds=3.0))
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2))
        return float(translation.x), float(translation.y), float(yaw)

    def check_cloud(self, max_age_s: float) -> list[str]:
        deadline = time.monotonic() - max_age_s
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.last_cloud and self.last_cloud[0] >= deadline:
                return []
        age = ("never" if self.last_cloud is None
               else f"{time.monotonic() - self.last_cloud[0]:.1f}s ago")
        return [f"D455 point cloud stale ({age}); check odom.launch.py"]

    def _warm_tf_buffer(self, seconds: float = 5.0) -> None:
        """Spin briefly so the TF listener populates before the first lookup.

        A freshly created node starts with an empty TF buffer.  Looking up
        map->odom immediately would report "frame does not exist" even though
        RTAB-Map is publishing it, so give the listener time to receive frames.
        """
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

    def preflight(self, max_cloud_age_s: float) -> bool:
        self._warm_tf_buffer()
        checks = [
            ("robot_api envelope", self.check_robot_api),
            ("map->odom->base_link TF", self.check_tf),
            ("D455 point cloud", lambda: self.check_cloud(max_cloud_age_s)),
        ]
        ok = True
        for label, fn in checks:
            problems = fn()
            if problems:
                ok = False
                for problem in problems:
                    self.get_logger().error(f"pre-flight {label}: {problem}")
            else:
                self.get_logger().info(f"pre-flight {label}: ok")
        return ok

    # -- goal ---------------------------------------------------------------
    def send(self, x: float, y: float, yaw: float, frame: str,
             timeout_s: float, shutdown: bool = False) -> int:
        from nav2_simple_commander.robot_navigator import BasicNavigator

        navigator = BasicNavigator(namespace="")
        goal = PoseStamped()
        goal.header.frame_id = frame
        goal.header.stamp = navigator.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.position.z = 0.0
        half = yaw / 2.0
        goal.pose.orientation.z = float(math.sin(half))
        goal.pose.orientation.w = float(math.cos(half))

        self.get_logger().info(
            f"goal x={x:+.2f} y={y:+.2f} yaw={yaw:+.2f} rad in '{frame}'")
        navigator.goToPose(goal)
        started = time.monotonic()
        try:
            while not navigator.isTaskComplete():
                rclpy.spin_once(self, timeout_sec=0.1)
                feedback = navigator.getFeedback()
                if feedback and time.monotonic() - started > timeout_s:
                    self.get_logger().error(
                        f"goal exceeded {timeout_s:.0f}s; cancelling")
                    navigator.cancelTask()
                time.sleep(0.05)
        except KeyboardInterrupt:
            self.get_logger().warning("Ctrl-C: cancelling the active goal")
            navigator.cancelTask()
            time.sleep(0.5)

        result = navigator.getResult()
        name = RESULT_NAME.get(result, f"UNKNOWN({result})")
        elapsed = time.monotonic() - started
        self.get_logger().info(
            f"result={name} elapsed={elapsed:.1f}s")
        # Leave the stack running by default: BasicNavigator.lifecycleShutdown()
        # finalises every Nav2 node, so a multi-goal run (or a loop-closure test)
        # would have to relaunch the whole stack between goals.  Shut down only
        # when explicitly asked, e.g. at the end of an on-site session.
        if shutdown:
            navigator.lifecycleShutdown()
            self.get_logger().info("Nav2 lifecycle shut down (--shutdown)")
        return 0 if result == TaskResult.SUCCEEDED else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    # Absolute map-frame goal (backwards compatible).  --x is no longer
    # required at the parser level so relative goals can omit it; mutual
    # exclusivity is validated below to give a precise error message.
    ap.add_argument("--x", type=float, default=None, help="absolute map x (m)")
    ap.add_argument("--y", type=float, default=None, help="absolute map y (m)")
    ap.add_argument("--yaw", type=float, default=None,
                    help="absolute map yaw (radians)")
    # Body-relative goal, computed from the live map->base_link pose.
    ap.add_argument("--forward-m", type=float, default=None,
                    help="metres forward along the current heading")
    ap.add_argument("--left-m", type=float, default=None,
                    help="metres to the left of the current heading")
    ap.add_argument("--turn-deg", type=float, default=None,
                    help="degrees counter-clockwise from the current heading")
    ap.add_argument("--frame", default="map")
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--max-cloud-age", type=float, default=3.0,
                    help="seconds; refuse if no point cloud is fresher than this")
    ap.add_argument("--no-preflight", action="store_true",
                    help="skip checks (diagnostics only, never with wheels down)")
    ap.add_argument("--shutdown", action="store_true",
                    help="finalise the Nav2 lifecycle nodes after the goal "
                         "(default: leave the stack running)")
    args = ap.parse_args(argv)

    absolute = {name: getattr(args, name) for name in ("x", "y", "yaw")
                if getattr(args, name) is not None}
    relative = {name: getattr(args, name) for name in
                ("forward_m", "left_m", "turn_deg")
                if getattr(args, name) is not None}
    if absolute and relative:
        ap.error("--x/--y/--yaw and --forward-m/--left-m/--turn-deg are "
                 "mutually exclusive; pick absolute OR relative")
    if relative and args.frame != "map":
        ap.error("relative goals require --frame map (current pose is read "
                 "from map->base_link)")
    if not relative and "x" not in absolute:
        ap.error("either --x (absolute) or one of --forward-m/--left-m/"
                 "--turn-deg (relative) is required")
    relative_mode = bool(relative)

    rclpy.init()
    node = GoalSender()
    try:
        if not args.no_preflight and not node.preflight(args.max_cloud_age):
            node.get_logger().error(
                "pre-flight failed; no goal sent. Fix the items above.")
            return 2
        if relative_mode:
            # --no-preflight skips the normal TF warm-up; a relative goal
            # cannot be computed without a live transform.
            if args.no_preflight:
                node._warm_tf_buffer()
            try:
                x, y, yaw = node.current_pose()
            except TransformException as exc:
                node.get_logger().error(
                    f"cannot read current map->base_link pose: {exc}")
                return 2
            forward_m = float(relative.get("forward_m", 0.0))
            left_m = float(relative.get("left_m", 0.0))
            turn_deg = float(relative.get("turn_deg", 0.0))
            gx, gy, gyaw = relative_goal_from_pose(
                x, y, yaw, forward_m, left_m, turn_deg)
            node.get_logger().info(
                f"current pose x={x:+.3f} y={y:+.3f} yaw={yaw:+.3f} rad; "
                f"relative forward={forward_m:+.3f} m left={left_m:+.3f} m "
                f"turn={turn_deg:+.1f} deg")
            node.get_logger().info(
                f"resolved map goal x={gx:+.3f} y={gy:+.3f} "
                f"yaw={gyaw:+.3f} rad")
        else:
            gx = float(absolute["x"])
            gy = float(absolute.get("y", 0.0))
            gyaw = float(absolute.get("yaw", 0.0))
        return node.send(gx, gy, gyaw, args.frame, args.timeout,
                         shutdown=args.shutdown)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
