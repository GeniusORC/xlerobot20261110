#!/usr/bin/env python3
"""Run the official XLeRobot Joy-Con teleop with this robot's calibration.

This is a thin launcher around the unmodified upstream example

    XLeRobot/software/examples/7_xlerobot_2wheels_teleop_joycon.py

The example constructs ``XLerobot2WheelsConfig`` with library defaults
(``wheel_radius=0.05``, ``wheelbase=0.25`` and a full camera set).  This robot
has 63.5 mm wheels on a 543 mm effective wheelbase and its cameras are owned by
``camera_web.py``, so the launcher injects the measured values and disables the
cameras.  The base ramp, arm IK, head d-pad and gripper logic come from the
official file; startup/reset are patched here so the arms and head hold their
current pose instead of snapping to the calibration zero pose.

Official control map (see the upstream docstring):

    base      X = rotate left   B = rotate right
              Y = forward       A = backward        (ramped accel/decel)
    arms      stick  = end-effector X/Z (vertical) and Y (horizontal)
              R / L shoulder = Z up, stick click = Z down
              ZR / ZL = hold to toggle and then ramp the gripper
    head      left Joy-Con d-pad (up/down = tilt, left/right = pan)
    reset     right + (plus) -> both arms and head back to the saved home pose
              (or hold current / upstream zero via --reset-target)

Requirements (both need root once):

    sudo apt install -y libhidapi-hidraw0
    sudo tee /etc/udev/rules.d/70-joycon.rules <<'EOF'
    KERNEL=="hidraw*", ATTRS{idVendor}=="057e", MODE="0666"
    EOF
    sudo udevadm control --reload-rules && sudo udevadm trigger

Then ``import hid`` must be the ctypes build (``hid`` on PyPI), not the
``hidapi`` wheel, which only ships the USB backend and cannot see Bluetooth
Joy-Cons.

Stop ``robot_api.py`` first: this script talks to the motor buses directly.

    .venv-robot/bin/python scripts/teleop_joycon_official.py
"""
import argparse
import importlib.util
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from config_loader import CFG, project_path
from teleop_home import (arm_input_active, clamp_pose, clamp_step,
                         joint_offset, load_home, to_upstream_gripper,
                         validate_pose)

SOFTWARE = os.path.join(ROOT, "XLeRobot", "software")
EXAMPLE = os.path.join(
    SOFTWARE, "examples", "7_xlerobot_2wheels_teleop_joycon.py")

# The example imports ``joyconrobotics`` and the vendored plugins by plain
# module name, exactly as the official docs describe.
if SOFTWARE not in sys.path:
    sys.path.insert(0, SOFTWARE)

# Measured on this build (see docs/setup.md).
WHEEL_RADIUS = CFG["robot"]["wheel_radius_m"]
WHEELBASE = CFG["robot"]["wheelbase_m"]
ROBOT_ID = "xlerobot"
PORT1 = CFG["motors"]["port_bus1"]
PORT2 = CFG["motors"]["port_bus2"]


def check_hidraw():
    """Fail early with an actionable message instead of a deep traceback."""
    try:
        import hid
    except Exception as e:
        print(f"import hid failed: {e}\nInstall it: uv pip install hid",
              file=sys.stderr)
        return False

    bt = [d for d in hid.enumerate() if d.get("vendor_id") == 0x057E]
    if bt:
        return True

    print("No Bluetooth Joy-Con visible through hidapi.\n", file=sys.stderr)
    print("Two common causes:", file=sys.stderr)
    print("  1. The installed 'hid' is the hidapi wheel (USB backend only). "
          "Bluetooth pads need the ctypes build:\n"
          "       uv pip install --force-reinstall hid\n"
          "     plus the system library: sudo apt install libhidapi-hidraw0",
          file=sys.stderr)
    print("  2. /dev/hidraw* for the pad is root-only. Check with:\n"
          "       ls -l /dev/hidraw*  &&  cat /sys/class/hidraw/hidraw*/"
          "device/uevent | grep Joy-Con\n"
          "     and install the udev rule shown at the top of this file.",
          file=sys.stderr)
    return False


def load_example():
    spec = importlib.util.spec_from_file_location(
        "xlerobot_official_joycon", EXAMPLE)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def main():
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--no-rerun", action="store_true", default=True,
                    help="skip the rerun viewer (default)")
    ap.add_argument("--check-only", action="store_true",
                    help="only verify Joy-Con visibility, do not move")
    ap.add_argument("--preflight", action="store_true",
                    help="read both Joy-Cons (sticks, buttons, gyro) without "
                         "connecting to the robot or moving anything")
    ap.add_argument("--fps", type=float, default=20.0,
                    help="control loop rate; the upstream loop has no sleep, "
                         "so it runs at ~50 Hz and overloads the motor bus")
    ap.add_argument("--home", default=str(project_path("data/poses/home.json")),
                    help="saved two-arm home pose (robot_api /arm/poses format)")
    ap.add_argument("--no-home-offset", action="store_true",
                    help="do not shift neutral joystick targets to the home pose")
    ap.add_argument("--no-arm-drive", action="store_true",
                    help="verify base/head only; suppress all arm actions")
    ap.add_argument("--no-head-drive", action="store_true",
                    help="suppress head actions (use when head motor 2 is hot)")
    ap.add_argument("--reset-target", choices=("home", "hold", "zero"),
                    default="home",
                    help="reset button target: saved home (default), hold "
                         "current, or upstream calibration zero")
    ap.add_argument("--max-step", type=float,
                    default=float(CFG["arms"]["max_step"]),
                    help="max normalised joint change per 20 Hz control tick")
    ap.add_argument("--go-home-at-start", action="store_true", default=True,
                    help="ramp to home at startup (default; fixes asymmetric "
                         "startup poses)")
    ap.add_argument("--hold-at-start", dest="go_home_at_start",
                    action="store_false",
                    help="hold current pose at startup instead of ramping home")
    args, rest = ap.parse_known_args()

    if not check_hidraw():
        return 1
    if args.check_only:
        print("Joy-Cons visible through hidapi")
        return 0

    mod = load_example()

    # A single missed ping on a warm servo must not prevent the whole robot
    # from connecting.  bus_health sees all 16 IDs, but LeRobot's startup ping
    # has num_retry=0 and intermittently misses head motor 2 (ID 8).  Retry a
    # few times without changing any calibration or servo parameters.
    from lerobot.motors.feetech.feetech import FeetechMotorsBus
    original_ping = FeetechMotorsBus.ping

    def ping_with_retry(self, motor, num_retry=3, raise_on_error=False):
        return original_ping(self, motor, num_retry=num_retry,
                             raise_on_error=raise_on_error)

    FeetechMotorsBus.ping = ping_with_retry

    # Record Joy-Con instances and seed the fields upstream's solve_loop()
    # accesses before its subclass __init__ sets them.  This patch must be
    # installed before --preflight, which constructs both controllers.
    joycons: dict = {}
    original_joy_init = mod.FixedAxesJoyconRobotics.__init__

    def joy_init(self, device, **kwargs):
        is_right = str(device).lower().startswith("right")
        self.joycon_stick_v_0 = 1900 if is_right else 2300
        self.joycon_stick_h_0 = 2100 if is_right else 2000
        self.gripper_speed = 0.4
        self.gripper_direction = 1
        self.gripper_min = 0
        self.gripper_max = 90
        self.last_gripper_button_state = 0
        original_joy_init(self, device, **kwargs)
        try:
            side = "right" if self.joycon.is_right() else "left"
            joycons[side] = self
        except Exception:
            pass

    mod.FixedAxesJoyconRobotics.__init__ = joy_init

    if args.preflight:
        print("opening both Joy-Cons through joyconrobotics (no robot) ...")
        jr = mod.FixedAxesJoyconRobotics("right", dof_speed=[2, 2, 2, 1, 1, 1])
        jl = mod.FixedAxesJoyconRobotics("left", dof_speed=[2, 2, 2, 1, 1, 1])
        try:
            for _ in range(5):
                pr, gr, br = jr.get_control()
                pl, gl, bl = jl.get_control()
                print(f"R pose={[round(float(v), 3) for v in pr]} "
                      f"grip={gr:.2f} btn={br}")
                print(f"L pose={[round(float(v), 3) for v in pl]} "
                      f"grip={gl:.2f} btn={bl}")
                time.sleep(0.2)
            print("buttons  A/B/X/Y  R:",
                  jr.joycon.get_button_a(), jr.joycon.get_button_b(),
                  jr.joycon.get_button_x(), jr.joycon.get_button_y(),
                  " L:",
                  jl.joycon.get_button_up(), jl.joycon.get_button_down(),
                  jl.joycon.get_button_left(), jl.joycon.get_button_right())
        finally:
            jr.disconnect()
            jl.disconnect()
        print("preflight ok")
        return 0

    # Inject this robot's geometry and skip the cameras (camera_web owns them).
    base_cfg = mod.XLerobot2WheelsConfig

    def config(**kw):
        kw.setdefault("wheel_radius", WHEEL_RADIUS)
        kw.setdefault("wheelbase", WHEELBASE)
        kw.setdefault("cameras", {})
        return base_cfg(**kw)

    mod.XLerobot2WheelsConfig = config
    mod.init_rerun = lambda *a, **k: None

    # Upstream calls robot.get_observation() four times per iteration (right
    # arm, left arm, head, plus the trailing observation) and send_action()
    # reads three more times, so one iteration is ~15 sync_reads on a bus with
    # eight motors.  At 20 Hz that overruns the CH343 link and bus1 stops
    # answering after a minute or two.  Serve the repeated calls from one
    # snapshot per iteration: all three controllers then act on the same state,
    # which is what they assume anyway.
    cls = mod.XLerobot2Wheels
    original_get_observation = cls.get_observation
    snapshot = {"valid": False, "obs": None}

    def observation_without_head(self):
        """Read arms + wheels only; head values are supplied from config.

        The upstream get_observation() always reads head IDs 7/8 on bus1, which
        share the cable with the left arm.  When --no-head-drive is active a
        flaky head servo must not kill the whole loop, so skip those reads and
        provide a fixed head observation instead.  No head action is generated
        by the patched head controller in this mode.
        """
        left_pos = self.bus1.sync_read("Present_Position", self.left_arm_motors)
        right_pos = self.bus2.sync_read("Present_Position", self.right_arm_motors)
        wheel_vel = self.bus2.sync_read("Present_Velocity", self.base_motors)
        obs = {f"{k}.pos": v for k, v in left_pos.items()}
        obs.update({f"{k}.pos": v for k, v in right_pos.items()})
        nav = CFG.get("navigation") or {}
        obs["head_motor_1.pos"] = float(nav.get("head_pan", 0.0))
        obs["head_motor_2.pos"] = float(nav.get("head_tilt", 92.2))
        obs.update(self._wheel_raw_to_body(
            wheel_vel["base_left_wheel"], wheel_vel["base_right_wheel"]))
        return obs

    def get_observation_once(self, *a, **k):
        if not snapshot["valid"]:
            # One missing status packet on the head bus must not abort teleop:
            # retry briefly, then re-raise if the bus is really down.
            read = (observation_without_head if args.no_head_drive
                    else original_get_observation)
            last_error = None
            for attempt in range(3):
                try:
                    snapshot["obs"] = read(self) if read is observation_without_head \
                        else original_get_observation(self, *a, **k)
                    snapshot["valid"] = True
                    return snapshot["obs"]
                except ConnectionError as e:
                    last_error = e
                    if attempt < 2:
                        time.sleep(0.05)
            raise last_error
        return snapshot["obs"]

    cls.get_observation = get_observation_once

    # Load and validate the saved home pose before any motor action.  Gripper
    # values are converted from robot_api's 0..100 to the upstream 0..90 scale.
    home_raw = load_home(args.home)
    home = {}
    if home_raw:
        try:
            for arm in ("left", "right"):
                if arm not in home_raw:
                    raise KeyError(f"missing '{arm}' side")
                pose = validate_pose(home_raw[arm], arm)
                pose["gripper"] = to_upstream_gripper(pose["gripper"])
                home[arm] = pose
        except (KeyError, TypeError, ValueError) as e:
            print(f"invalid home pose {args.home}: {e}", file=sys.stderr)
            return 2
    elif not args.no_home_offset or args.reset_target == "home":
        print(f"home pose not found: {args.home}\n"
              "  Re-capture it while robot_api is running:\n"
              "    curl -s -X POST http://127.0.0.1:8090/arm/poses/home\n"
              "  Or pass --no-home-offset --reset-target hold/zero.",
              file=sys.stderr)
        return 2

    # Patches below all live in this launcher; the vendored example is intact.
    max_step = max(0.0, float(args.max_step))
    registry: list = []

    def _clamp_action(action, obs):
        """Limit one control tick and clamp absolute ranges like robot_api."""
        out = {}
        for key, value in action.items():
            low, high = ((0.0, 100.0) if "gripper" in key else (-98.0, 98.0))
            goal = min(high, max(low, float(value)))
            current = float(obs.get(key, goal))
            delta = max(-max_step, min(max_step, goal - current))
            out[key] = min(high, max(low, current + delta))
        return out

    original_arm_init = mod.SimpleTeleopArm.__init__
    original_arm_handle = mod.SimpleTeleopArm.handle_joycon_input
    original_arm_p_control = mod.SimpleTeleopArm.p_control_action
    original_arm_zero = mod.SimpleTeleopArm.move_to_zero_position

    def arm_init(self, joint_map, initial_obs, kinematics, prefix="right", kp=1):
        original_arm_init(self, joint_map, initial_obs, kinematics,
                          prefix=prefix, kp=kp)
        registry.append(self)
        self._teleop_home = home.get(prefix)
        self._teleop_started = False
        self._teleop_ramp = None
        self._teleop_hold = None
        # Compute the upstream neutral baseline once from a single offline call.
        # It does not move the robot; it only writes target_positions.
        saved = dict(self.target_positions)
        try:
            neutral_pose = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            joycon = joycons.get(prefix)
            if joycon is not None:
                pose, _, _ = joycon.get_control()
                if len(pose) >= 6:
                    neutral_pose = tuple(float(v) for v in pose[:6])
                print(f"[{prefix}] neutral joycon pose "
                      f"{[round(v, 3) for v in neutral_pose]}", flush=True)
            original_arm_handle(self, neutral_pose, 0.0)
            neutral = dict(self.target_positions)
            self._teleop_offset = (None if args.no_home_offset or not self._teleop_home
                                   else joint_offset(self._teleop_home, neutral))
        except Exception as e:
            print(f"[{prefix}] neutral baseline failed: {e}", file=sys.stderr)
            self._teleop_offset = None
        finally:
            self.target_positions = saved

    def arm_handle(self, joycon_pose, gripper_state):
        # During a reset ramp, ignore joystick input until the bounded target
        # has been reached; otherwise the next tick would overwrite the ramp.
        if getattr(self, "_teleop_ramp", None) is not None:
            goal = self._teleop_ramp
            self.target_positions = clamp_step(
                self.target_positions, goal, max_step)
            self.target_positions = clamp_pose(self.target_positions)
            if all(abs(self.target_positions[j] - goal[j]) <= 1e-6
                   for j in goal):
                self._teleop_ramp = None
                self._teleop_hold = dict(self.target_positions)
                print(f"[{self.prefix}] reset ramp done", flush=True)
            return
        # Gyro drift from a resting Joy-Con is interpreted by upstream as wrist
        # motion (left pad drifted ~1.3 rad in 20 s).  Only run the upstream
        # IK/wrist gyro path while a raw stick or arm button is deliberately
        # active; otherwise hold the captured pose.  Raw sticks are used here
        # because upstream's accumulated pose drifts by itself.
        jc = getattr(joycons.get(self.prefix), "joycon", None)
        active = True
        if jc is not None:
            right = self.prefix == "right"
            try:
                v = (jc.get_stick_right_vertical() if right
                     else jc.get_stick_left_vertical())
                h = (jc.get_stick_right_horizontal() if right
                     else jc.get_stick_left_horizontal())
                buttons = ((jc.get_button_r(), jc.get_button_r_stick(),
                            jc.get_button_zr()) if right else
                           (jc.get_button_l(), jc.get_button_l_stick(),
                            jc.get_button_zl()))
                j = joycons[self.prefix]
                active = arm_input_active(
                    v, h, j.joycon_stick_v_0, j.joycon_stick_h_0, buttons)
            except Exception:
                active = True
        if not active and getattr(self, "_teleop_hold", None):
            self.target_positions = dict(self._teleop_hold)
            self.target_positions = clamp_pose(self.target_positions)
            return
        original_arm_handle(self, joycon_pose, gripper_state)
        if self._teleop_offset:
            for joint, delta in self._teleop_offset.items():
                if joint == "gripper":
                    # main() writes raw 0..90 gripper_state before handle();
                    # shift it into the home gripper range, then clamp below.
                    self.target_positions[joint] = gripper_state + delta
                else:
                    self.target_positions[joint] += delta
        self.target_positions = clamp_pose(self.target_positions)
        # Upstream gripper_state is 0..90 (degrees), not robot_api's 0..100.
        self.target_positions["gripper"] = min(
            90.0, max(0.0, float(self.target_positions["gripper"])))
        # Neutral sticks hold the last deliberately commanded pose.  Without
        # this, releasing a stick or the gripper button would snap back to home.
        self._teleop_hold = dict(self.target_positions)

    def arm_p_control(self, robot):
        if args.no_arm_drive:
            return {}
        action = original_arm_p_control(self, robot)
        return _clamp_action(action, robot.get_observation())

    def arm_zero(self, robot):
        if args.no_arm_drive:
            return
        if not self._teleop_started and not args.go_home_at_start:
            # Startup: hold the pose read at connect; never jump to zero/home.
            self.target_positions = dict(self.joint_positions)
            self._teleop_hold = dict(self.joint_positions)
            print(f"[{self.prefix}] startup: holding current pose "
                  f"(no zero-position snap)", flush=True)
            self._teleop_started = True
            action = _clamp_action(self.p_control_action(robot),
                                   robot.get_observation())
            robot.send_action(action)
            return
        self._teleop_started = True
        goal = dict(self._teleop_home or self.joint_positions)
        if args.reset_target == "hold":
            goal = dict(self.joint_positions)
        elif args.reset_target == "zero":
            goal = dict(self.zero_pos)
        # The upstream reset branch does not send a base action.  Stop the
        # wheels explicitly so a held Y/A/X/B cannot keep driving during ramp.
        robot.send_action({"x.vel": 0.0, "theta.vel": 0.0})
        self.target_positions = clamp_pose(self.target_positions)
        goal = clamp_pose(goal)
        steps = max((abs(goal[j] - self.target_positions[j])
                     for j in goal), default=0.0) / max(max_step, 1e-6)
        print(f"[{self.prefix}] reset ramp -> {args.reset_target}: "
              f"{int(steps) + 1} tick(s) to {goal}", flush=True)
        self._teleop_ramp = goal

    mod.SimpleTeleopArm.__init__ = arm_init
    mod.SimpleTeleopArm.handle_joycon_input = arm_handle
    mod.SimpleTeleopArm.p_control_action = arm_p_control
    mod.SimpleTeleopArm.move_to_zero_position = arm_zero

    original_head_init = mod.SimpleHeadControl.__init__
    original_head_zero = mod.SimpleHeadControl.move_to_zero_position
    original_head_p_control = mod.SimpleHeadControl.p_control_action

    def head_init(self, initial_obs, kp=1):
        original_head_init(self, initial_obs, kp=kp)
        registry.append(self)
        self._teleop_started = False
        # The upstream head zero (midpoint) points at the table on this build.
        # Use the measured eye-level/navigation pose instead of the pose at
        # connect, so a bad tilt is never latched in as "home".
        nav_cfg = CFG.get("navigation") or {}
        self._teleop_home = {
            "head_motor_1": float(nav_cfg.get("head_pan", 0.0)),
            "head_motor_2": float(nav_cfg.get("head_tilt", 92.2)),
        }
        # Upstream zero_pos={0,0} points the camera at the table.  Replace it:
        # "zero" must mean the measured eye-level pose on this robot.
        self.zero_pos = dict(self._teleop_home)
        self._teleop_ramp = None

    original_head_handle = mod.SimpleHeadControl.handle_joycon_input

    def head_handle(self, joycon):
        if getattr(self, "_teleop_ramp", None) is not None:
            goal = self._teleop_ramp
            self.target_positions = clamp_step(
                self.target_positions, goal, max_step)
            if all(abs(self.target_positions[j] - goal[j]) <= 1e-6
                   for j in goal):
                self._teleop_ramp = None
                print("[HEAD] reset ramp done", flush=True)
            return
        original_head_handle(self, joycon)

    def head_zero(self, robot):
        if args.no_head_drive:
            self._teleop_started = True
            print("[HEAD] suppressed (--no-head-drive)", flush=True)
            return
        if not self._teleop_started and not args.go_home_at_start:
            self.target_positions = dict(self._teleop_home)
            print("[HEAD] startup: holding current pose (no zero-position snap)",
                  flush=True)
            self._teleop_started = True
            action = _clamp_action(self.p_control_action(robot),
                                   robot.get_observation())
            robot.send_action(action)
            return
        self._teleop_started = True
        goal = dict(self._teleop_home)
        if args.reset_target == "hold":
            goal = dict(self.target_positions)
        elif args.reset_target == "zero":
            goal = dict(self.zero_pos)
        robot.send_action({"x.vel": 0.0, "theta.vel": 0.0})
        print(f"[HEAD] reset ramp -> {args.reset_target} {goal}", flush=True)
        self._teleop_ramp = goal

    def head_p_control(self, robot):
        if args.no_head_drive:
            return {}
        action = original_head_p_control(self, robot)
        return _clamp_action(action, robot.get_observation())

    mod.SimpleHeadControl.__init__ = head_init
    mod.SimpleHeadControl.handle_joycon_input = head_handle
    mod.SimpleHeadControl.move_to_zero_position = head_zero
    mod.SimpleHeadControl.p_control_action = head_p_control

    # The upstream loop never calls precise_sleep, so it spins at ~50 Hz.
    # log_rerun_data() is its last call: pace the loop there and drop the
    # observation snapshot so the next iteration reads fresh state.
    from lerobot.utils.robot_utils import precise_sleep
    frame = 1.0 / max(args.fps, 1.0)

    def paced_log(*a, **k):
        snapshot["valid"] = False
        precise_sleep(frame)

    mod.log_rerun_data = paced_log

    # ``robot.connect()`` asks "Press ENTER to restore calibration from file,
    # or type 'c' ...".  Answering ENTER is the documented default and is what
    # robot_api.py does too; without this the script dies with EOFError when it
    # is not attached to a terminal.
    import builtins
    original_input = builtins.input
    builtins.input = lambda *a, **k: ""

    # Default the ports to this robot's udev symlinks unless the caller
    # overrides them.
    argv = list(rest)
    joined = " ".join(argv)
    if "--robot.port1" not in joined:
        argv.append(f"--robot.port1={PORT1}")
    if "--robot.port2" not in joined:
        argv.append(f"--robot.port2={PORT2}")
    if "--robot.id" not in joined:
        argv.append(f"--robot.id={ROBOT_ID}")
    sys.argv = [EXAMPLE] + argv
    print("running:", EXAMPLE)
    print("ports:", PORT1, PORT2, "| id:", ROBOT_ID,
          f"| wheel_radius={WHEEL_RADIUS} wheelbase={WHEELBASE}")
    try:
        mod.main()
    except ConnectionError as e:
        print(f"\nmotor bus stopped answering: {e}", file=sys.stderr)
        print("Power-cycle the 12 V rail / reseat the USB cables, then "
              "rerun.  A lower --fps (e.g. 20) also helps.", file=sys.stderr)
        return 2
    finally:
        builtins.input = original_input
    return 0


if __name__ == "__main__":
    sys.exit(main())
