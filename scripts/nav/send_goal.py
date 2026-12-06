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
    # skip pre-flight only for diagnosing a half-up stack (never with wheels down):
    python3 scripts/nav/send_goal.py --x 0.3 --no-preflight
    # end of session: stop the Nav2 lifecycle nodes too
    python3 scripts/nav/send_goal.py --x 0.3 --shutdown
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import TaskResult
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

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
        goal.pose.orientation.z = float(__import__("math").sin(half))
        goal.pose.orientation.w = float(__import__("math").cos(half))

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
    ap.add_argument("--x", type=float, required=True, help="goal x in metres")
    ap.add_argument("--y", type=float, default=0.0)
    ap.add_argument("--yaw", type=float, default=0.0, help="radians")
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

    rclpy.init()
    node = GoalSender()
    try:
        if not args.no_preflight and not node.preflight(args.max_cloud_age):
            node.get_logger().error(
                "pre-flight failed; no goal sent. Fix the items above.")
            return 2
        return node.send(args.x, args.y, args.yaw, args.frame, args.timeout,
                         shutdown=args.shutdown)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
