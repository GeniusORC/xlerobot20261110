#!/usr/bin/env python3
"""ROS 2 ``/cmd_vel`` -> ``robot_api`` ``/nav/velocity`` bridge.

Why a bridge instead of a direct serial node
--------------------------------------------
``robot_api`` is the only component that opens the servo buses, and it holds
the safety envelope: role torque/acceleration limits, the wheel-speed clamp,
the voltage/temperature watchdog, the 0.6 s lease and the three independent
stop paths (page, voice, ``/estop``).  A ROS 2 node that talked to the servos
directly would bypass all of that, so this node is deliberately dumb: it turns
one Twist into one HTTP request and nothing else.

Behaviour
---------
* On start it POSTs ``/follow {"on": false}`` and ``/nav {"on": true}``.  The
  latter revokes follow, force-releases the head and ramps it to the fixed
  navigation pose (``navigation.head_pan`` / ``head_tilt`` in ``config.yaml``).
  The ramp is synchronous and can take a few seconds, so ``/nav`` uses
  ``--nav-timeout`` (not the 0.4 s velocity timeout).  From then on ``/head``
  is refused until navigation ends, because RTAB-Map is using that camera as
  its only odometry source.
* Every timer tick it sends the latest ``/cmd_vel`` converted to m/s + deg/s.
  If no command arrived within ``--cmd-timeout`` it sends zero, so the base
  stops immediately rather than at the end of the 0.6 s lease.
* If ``robot_api`` refuses the command (409/503: stop, e-stop, power fault,
  navigation revoked) it stops sending and shuts down with an error.  It never
  retries its way past a safety refusal.
* On exit it POSTs ``/nav {"on": false}``.

Prerequisites
-------------
The demo stack must be stopped first: ``camera_web`` owns the D455 and ROS
``realsense2_camera`` cannot open it at the same time.  Head tracking must not
run either (navigation refuses ``/head``, but the clean path is to stop it).

Usage::

    source /opt/ros/jazzy/setup.bash
    ./scripts/stop_demo.sh
    python3 scripts/nav/cmd_vel_bridge.py --max-linear 0.20

    # then drive it with any ROS 2 publisher, e.g.
    ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
      "{linear: {x: 0.1}, angular: {z: 0.0}}"

Only loopback is used (``--robot-url`` defaults to http://127.0.0.1:8090).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
import urllib.error
import urllib.request

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from nav_math import is_stale, twist_to_body


class RobotApi:
    """Minimal JSON client for the local robot service (stdlib only)."""

    def __init__(self, base_url: str, timeout: float = 0.4):
        self.base_url = base_url.rstrip("/")
        self.timeout = float(timeout)

    def _request(self, method: str, path: str, payload=None, timeout=None):
        data = None
        headers = {}
        if payload is not None:
            data = json.dumps(payload).encode("utf-8")
            headers["Content-Type"] = "application/json"
        req = urllib.request.Request(self.base_url + path, data=data,
                                     headers=headers, method=method)
        with urllib.request.urlopen(
                req, timeout=self.timeout if timeout is None else timeout) as resp:
            body = resp.read()
            return resp.status, (json.loads(body) if body else {})

    def get(self, path: str, timeout=None):
        return self._request("GET", path, timeout=timeout)

    def post(self, path: str, payload=None, timeout=None):
        return self._request("POST", path, payload or {}, timeout=timeout)

    def wait_connected(self, timeout_s: float = 15.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                status, body = self.get("/status")
                if status == 200 and body.get("connected"):
                    return True
            except (urllib.error.URLError, OSError, ValueError):
                pass
            time.sleep(0.5)
        return False


class CmdVelBridge(Node):
    def __init__(self, api: RobotApi, args):
        super().__init__("xlerobot_cmd_vel_bridge")
        self.api = api
        self.args = args
        self.last_msg = None
        self.last_msg_at = None
        self.last_error_log = 0.0
        self.refusals = 0
        self._last_sent = None
        self.create_subscription(Twist, args.cmd_vel, self.on_cmd_vel, 10)
        self.create_timer(1.0 / args.rate, self.tick)
        self.get_logger().info(
            f"bridging {args.cmd_vel} -> {api.base_url}/nav/velocity "
            f"at {args.rate:.0f} Hz (max {args.max_linear:.2f} m/s, "
            f"{args.max_angular:.0f} deg/s)")

    # -- ROS side -----------------------------------------------------------
    def on_cmd_vel(self, msg: Twist):
        self.last_msg = msg
        self.last_msg_at = time.monotonic()
        self.refusals = 0

    # -- bridge -------------------------------------------------------------
    def tick(self):
        now = time.monotonic()
        stale = is_stale(self.last_msg_at, now, self.args.cmd_timeout)
        if stale or self.last_msg is None:
            x, theta = 0.0, 0.0
        else:
            x, theta = twist_to_body(
                self.last_msg.linear.x, self.last_msg.angular.z,
                max_linear=self.args.max_linear,
                max_angular_deg=self.args.max_angular,
                invert_angular=self.args.invert_angular)
        try:
            status, body = self.api.post("/nav/velocity",
                                         {"x": x, "theta": theta})
        except urllib.error.HTTPError as exc:
            self.handle_refusal(exc.code, self._body_of(exc))
            return
        except (urllib.error.URLError, OSError, ValueError) as exc:
            # robot_api down: the 0.6 s lease stops the base by itself.  Keep
            # trying so a service restart recovers without operator action.
            self.log_throttled(f"robot_api unreachable: {exc}", "warn")
            return
        if status != 200:
            self.handle_refusal(status, body)
            return
        if (x, theta) != self._last_sent:
            self._last_sent = (x, theta)
            self.get_logger().debug(f"send x={x:+.2f} m/s theta={theta:+.1f} deg/s")

    def handle_refusal(self, code, body):
        self.refusals += 1
        reason = (body or {}).get("error", "?")
        self.log_throttled(
            f"robot_api refused /nav/velocity ({code}: {reason}); "
            f"refusal {self.refusals}/{self.args.max_refusals}", "error")
        if self.refusals >= self.args.max_refusals:
            self.get_logger().error(
                "navigation was revoked or the robot faulted; stopping bridge")
            rclpy.shutdown()

    def log_throttled(self, message, level="warn"):
        now = time.monotonic()
        if now - self.last_error_log < 5.0:
            return
        self.last_error_log = now
        getattr(self.get_logger(), level)(message)

    @staticmethod
    def _body_of(exc):
        try:
            raw = exc.read()
            return json.loads(raw) if raw else {}
        except (ValueError, OSError):
            return {}

    def deactivate(self):
        try:
            self.api.post("/nav", {"on": False})
            self.get_logger().info("navigation mode off")
        except Exception as exc:  # noqa: BLE001 - best effort on shutdown
            self.get_logger().warning(f"could not turn navigation off: {exc}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--robot-url", default="http://127.0.0.1:8090")
    ap.add_argument("--cmd-vel", default="/cmd_vel")
    ap.add_argument("--rate", type=float, default=10.0,
                    help="HTTP send rate in Hz (default 10)")
    ap.add_argument("--max-linear", type=float, default=0.25,
                    help="m/s, must stay below the 0.29 m/s wheel cap")
    ap.add_argument("--max-angular", type=float, default=17.0,
                    help="deg/s (default 17.0 ~= RPP's 0.3 rad/s; the "
                         "robot_api envelope allows up to 20.0)")
    ap.add_argument("--cmd-timeout", type=float, default=0.5,
                    help="seconds without /cmd_vel before sending zero")
    ap.add_argument("--invert-angular", action="store_true",
                    help="flip theta if a hardware test shows it turns the wrong way")
    ap.add_argument("--max-refusals", type=int, default=3,
                    help="consecutive 409/503 replies before exiting")
    ap.add_argument("--nav-timeout", type=float, default=20.0,
                    help="seconds to wait for /nav to finish the head ramp")
    args = ap.parse_args(argv)

    if args.max_linear <= 0 or args.max_linear > 0.29:
        ap.error("--max-linear must be in (0, 0.29]")
    if args.rate <= 0:
        ap.error("--rate must be positive")
    if args.nav_timeout <= 0:
        ap.error("--nav-timeout must be positive")

    api = RobotApi(args.robot_url)
    if not api.wait_connected():
        print(f"robot_api is not connected at {args.robot_url}; "
              "start it and run scripts/bus_health.py first", file=sys.stderr)
        return 2
    try:
        api.post("/follow", {"on": False})
        status, body = api.post("/nav", {"on": True},
                                timeout=args.nav_timeout)
        if status != 200:
            print(f"could not enter navigation mode: {status} {body}",
                  file=sys.stderr)
            return 3
    except (urllib.error.URLError, OSError, ValueError) as exc:
        print(f"robot_api request failed: {exc}", file=sys.stderr)
        return 2

    rclpy.init()
    node = None
    try:
        node = CmdVelBridge(api, args)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # ExternalShutdownException is how rclpy reports the shutdown requested
        # by handle_refusal() from inside the timer callback.
        pass
    finally:
        if node is not None:
            node.deactivate()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
