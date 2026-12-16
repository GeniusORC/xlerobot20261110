# XLeRobot Elder-Care Project

Working repository for the 智能养老服务领域轮式机器人关键技术攻关 project.

**Project status & roadmap:** [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md)
— what is verified, what is blocked, and the current risk register.

**New machine:** [`docs/FRESH_CLONE.md`](docs/FRESH_CLONE.md)
— clone, upstream `XLeRobot/` dependency, venvs, udev, and the offline gate.

## Hardware

- XLeRobot 0.4.0, two-wheel differential base (5-inch wheels)
- 2 × SO-101 arms + 360° head
- Intel RealSense D455 (serial `333422300185`, firmware `5.13.0.55`)
- 2 × CH343 USB-serial boards (`/dev/xlerobot_serial_a`, `/dev/xlerobot_serial_b`)
- Host: Gigabyte AERO 15-SA, i7-9750H, 16 GB RAM, GTX 1660 Ti 6 GB, Ubuntu 24.04

## Software

| Environment | Python | Key packages | Purpose |
|---|---|---|---|
| `.venv` | 3.11 | FunASR/SenseVoice, Silero VAD, edge-tts, pyrealsense2 | Voice loop / ASR / TTS |
| `.venv-robot` | 3.12 | LeRobot 0.6.1, torch 2.11.0+cu130, XLeRobot 2-wheel plugin | Main robot control |
| `.venv-robot07` | 3.12 | LeRobot 0.7.0, XLeRobot 2-wheel plugin | Compatibility test only |
| system | 3.12 | ROS 2 Jazzy, Nav2, RTAB-Map, realsense2_camera | Navigation / perception |

## Architecture

![XLeRobot system architecture (English)](docs/images/xlerobot_architecture.png)

*English edition above; [中文版架构图](docs/images/xlerobot_architecture_cn.png)
([SVG](docs/images/xlerobot_architecture_cn.svg) · [English SVG](docs/images/xlerobot_architecture.svg)).
Sources and regeneration instructions: [`docs/images/`](docs/images/README.md).*

Four layers with two cross-cutting bands:

- **Application layer** — voice chat (`:8082`), health station (`:8084`),
  camera web (`:8080`) and gamepad teleop.
- **Localhost HTTP bus** — `robot_api.py` REST API (`:8090`); localhost-only
  JSON over ports 8080 / 8082 / 8084 / 8086 / 8090.
- **Service layer** — motion & arms, head tracking + base follow, D455
  MediaPipe/depth vision, FunASR + edge-tts voice, and ROS 2 RTAB-Map visual
  odometry (head-locked; Nav2 planner still gated on base power).
- **Hardware layer** — differential base, 2 × SO-101 arms, 360° head,
  RealSense D455, mic/speaker (PipeWire AEC) and face display.
- **Lifecycle (top band)** — systemd user service + `demo_manager` supervisor.
- **In-code safety (bottom band)** — stop-keyword cut-off, follow latch with a
  0.6 s velocity lease, the 1 m / 0.85 m / 0.55 m distance rules, and e-stop.

## Health station

Web service (fixed station, served on port 8084):

```bash
source scripts/env.sh voice
python scripts/health_station_web.py --port 8084
# then open http://127.0.0.1:8084/
```

The implementation lives in the `scripts/health/` package (gait geometry,
camera source, motion, pose, capture, store, views, Flask app);
`health_station_web.py` is a thin compatibility shim that re-exports the same
public names and starts the same service. The robot stops, the head D455
captures a full-body walk (colour + aligned depth), MediaPipe extracts 2D pose,
and the result includes a pose screenshot, gait curves and metrics JSON under
`data/health/`. With depth, the report also gives the standing distance and the
step length in **metres**; the head can follow the person, and during a capture
the base can hold a fixed standoff (`采集时跟随`, requested 1 m, automatically
pulled back to the closest distance that keeps the full body in frame) without
losing metric accuracy. The page is also in the desktop application menu as
**XLeRobot 固定健康站**, which opens the web station in the browser.

With aligned depth, every capture also runs a dense 3D pass: the floor plane is
fitted, the person's body cloud is segmented, 2D joints are lifted to 3D, and
the session gains `metrics_3d` (gait speed, step/stride, support width, foot
clearance, double support, CoM sway, trunk lean, symmetry) plus a transparent
0–100 **fall-risk screening index**. That index is a trend reference, **not a
medical diagnosis**. Each session stores one downsampled reference cloud
(`cloud_<ts>.ply`) and one 3D overlay (`pose3d_<ts>.png`); full frame sequences
are never persisted.

The same page has a **实时 3D 点云** card: it streams a ≤6000-point, current-frame
cloud at ~5 fps from `/api/cloud/live` and draws it with a dependency-free WebGL
canvas (orbit, zoom, floor grid). It is display-only — gait metrics come from a
completed capture — and shows a warning when head/base following is on because
the ground plane is only valid while the camera is static.

## Chat LLM

`scripts/env.sh` loads `~/.config/xlerobot/llm.env` if present (chmod 600).
Set `LLM_BASE_URL`, `LLM_API_KEY`, `LLM_MODEL` (e.g. DeepSeek `deepseek-chat`)
to use the real LLM; otherwise the local companion fallback is used.

## Companion demo (voice, face, head tracking, follow)

One command brings the whole stack up:

```bash
./scripts/start_demo.sh     # FOLLOW=0 for head-only tracking
./scripts/stop_demo.sh
```

| Service | Port | What it does |
|---|---|---|
| `camera_web.py` | 8080 | web page with four live streams (head, left, right, head depth) |
| `voice_auto_web.py` | 8082 | always-on voice (no push-to-talk), chat, lip-sync |
| `health_station_web.py` | 8084 | gait capture and reports |
| `robot_api.py` | 8090 | base / head / arms |
| `face_display.py` | 8086 | the robot's face: full screen on `face.monitor`, with its own minimise / maximise / close buttons |
| `head_track.py` | — | turns the head to keep your face centred; `--follow` drives the base too |

The interaction loop is not a keyword bot: one DeepSeek function-calling turn
decides chat vs. robot action, the head camera contributes one sentence of
context ("看到一个人，距离约1.1米，在画面中间"), and long-term facts live in
`data/chat/chat.db` (`facts` table).

Safety is enforced in code, not in the prompt:

- emergency/crisis phrases never reach the model; `停下` is a hard keyword stop;
- misfired movement tool calls on sentences without motion words are re-asked
  with tools disabled;
- base following needs an explicit latch (`POST /follow`), `stop`/`estop`
  revoke it, and `/velocity` returns 409 without it — a voice stop cannot be
  overridden by the follow loop 100 ms later;
- follow holds 1 m, never drives forward below 0.85 m, backs off below 0.55 m.

Voice commands: `往前走三十厘米`, `左转九十度`, `过来`, `看我`, `停下`,
`跟着我`, `别跟着我了`.

Barge-in works because PipeWire software echo cancellation removes the robot's
own TTS from the microphone (~34 dB measured), so the VAD can keep listening
while it speaks.

Details: `docs/setup.md` sections 26–29.

## Navigation (head-locked, Stages 0–2 verified)

Navigation is a **separate motion owner**, not part of the companion demo. It is
split into stages so the robot is never driven by an unverified stack:

```bash
# Stop the demo first: camera_web owns the D455 exclusively.
./scripts/stop_demo.sh

# Stage 0: D455 + RTAB-Map visual odometry (no servo power needed)
source /opt/ros/jazzy/setup.bash
ros2 launch scripts/nav/launch/odom.launch.py

# Stage 1 (base power available): robot_api only — no camera_web, so the ROS
# driver can own the D455 — plus the /cmd_vel bridge.
./scripts/start_demo.sh --nav
python3 scripts/nav/cmd_vel_bridge.py --max-linear 0.10
```

`POST /nav` revokes follow, force-releases the head lease and ramps the head to
one fixed pose (`navigation.head_pan` / `head_tilt`) **before** returning 200.
While navigation is on, `/head`, `/follow`, `/velocity` and non-stop `/command`
intents are refused with 409; `/nav/velocity` is a separate 0.6 s lease so nav
never appears as "follow". Stop, e-stop, voice "停下" and power/thermal faults
all clear navigation. The bridge only speaks HTTP: it never opens the servo
serial ports, so every limit, watchdog and stop path in `robot_api` still
applies.

Stage 0 proves the odometry chain (nodes, TF, ~23–30 Hz colour,
odom quality 167–201). Stage 1 passed a wheels-up drive test on 2026-12-01:
±0.05 m/s commands hold ±0.049 m/s per wheel (≤3% error, mirrored signs for
straight motion, same sign for rotation), motion-time `/report` returns body
m/s, and e-stop while moving zeroes the base and makes the bridge exit on 409.
The STS3215 `Present_Velocity` word is sign-magnitude (bit 15 = direction),
decoded centrally in `motor_limits.decode_present_velocity()`.
**Ground-level driving, turn-direction sign-off and loop-closure accuracy are
still unverified.** Stage 2 adds a Nav2 parameter file and launch under
`scripts/nav/` (voxel costmap from the D455 cloud, collision monitor, no AMCL)
plus an offline validator that is part of `check.sh`; a no-base launch smoke
test brings all eight Nav2 nodes through configuration without errors and
confirms the controller is remapped onto `cmd_vel_nav` so it cannot bypass the
collision monitor. A Stage 3 full-stack static validation (2026-12-01, no goal
sent) then brought all four layers up together and fixed three real integration
bugs: RTAB-Map needed an empty namespace so `/map` and the map->odom->base_link
TF land at the root, the behavior server was missing the `wait` plugin the
recovery BT requires, and `_lock_head` now reads back and re-holds the exact
target (bounded retries, 1.0 degree tolerance matching the STS3215 deadband) so
a contended-bus ramp can no longer silently leave the head turned away. All six
lifecycle nodes reach `active` with zero FATAL, both costmaps consume the D455
cloud, the cmd_vel chain stays one-publisher/one-subscriber, and the bridge
holds zero velocity with both wheels stationary. `scripts/nav/send_goal.py` is
the only goal-sending entry point and refuses to move unless nav mode, the
map->odom->base_link TF and a fresh point cloud are all present (warming its TF
buffer first). No navigation goal has ever been sent. See
`scripts/nav/README.md` for the Chinese runbook.

## PEAR task planner (planning only)

`scripts/pear_plan.py` sends one short Chinese task sentence to the public PEAR
Gradio demo and parses the returned step list into a whitelist of actions. It is
a **planner, not a controller**: in this phase it never calls `robot_api`.

```bash
# Live call (reads pear.base_url from config.yaml)
.venv/bin/python scripts/pear_plan.py "任务：前进1米，然后左转90度，再停下。请输出分步动作指令。"

# Parse a saved reply offline (no network)
.venv/bin/python scripts/pear_plan.py --file /tmp/pear_reply.txt --json

# Exit code 3 if any step is unsupported, missing an amount, or out of range
.venv/bin/python scripts/pear_plan.py --file /tmp/pear_reply.txt --strict
```

Only base `move` (`forward_m`, `turn_deg`) and `command`
(stop/come/look/report) are marked executable. Arm manipulation, follow mode,
unknown text and negated instructions (`不要前进`) are refused. Missing
distances/angles become `needs_amount`; ±2 m / ±180° are the hard limits. The
Gradio domain is temporary — update `pear.base_url` when the demo restarts, and
never send health or identity data through it. See `docs/plan_pear_bridge.md`.

## Quick checks

```bash
# One-command offline gate: compile everything + hermetic harness (no robot,
# camera, network or LLM). Run this before every commit.
./scripts/check.sh

# Offline pre-flight: config, venvs, tracked secrets, loopback binds, hardware
# presence. Does not start services or move the robot. --network also probes PEAR.
.venv/bin/python scripts/preflight.py

# D455 (USB3, ~30 Hz color + depth)
.venv/bin/python scripts/test_d455.py

# Depth-assisted gait maths + /snapshot/head_npz transport
.venv/bin/python scripts/test_health_depth.py

# Proof that step length and step count survive a moving head and base
.venv/bin/python scripts/test_metric_camera_motion.py

# Head pan/tilt hardware test (power the robot, start robot_api.py first)
.venv/bin/python scripts/test_head.py --move

# Joystick / gamepad teleop (start robot_api.py first)
.venv-robot/bin/python scripts/teleop_joy.py --list
.venv-robot/bin/python scripts/teleop_joy.py --takeover

# Official Joy-Con full-body teleop: save home while robot_api is up,
# then stop robot_api and preflight the pads before enabling motors.
curl -s -X POST http://127.0.0.1:8090/arm/poses/home
.venv-robot/bin/python scripts/teleop_joycon_official.py --check-only
.venv-robot/bin/python scripts/teleop_joycon_official.py --preflight
.venv-robot/bin/python scripts/teleop_joycon_official.py --fps 20 --no-arm-drive

# Voice loop (built-in mic; use headset/USB array mic for far field)
.venv/bin/python scripts/voice_loop.py --record 5

# Motor bus scan (power the robot first)
.venv-robot/bin/python scripts/test_motor_bus.py

# Which roles answer, at what voltage/temperature, with what limits
.venv-robot/bin/python scripts/bus_health.py --limits

# Record a demonstration episode (read-only; ACT/VLA prerequisite)
.venv/bin/python scripts/demo_record.py --task "pick up the cup" --seconds 30

# ROS 2 RealSense
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py \
  depth_module.depth_profile:=640x480x30 \
  rgb_camera.color_profile:=640x480x30
```

## Logs / 日志位置

All runtime logs are written under **`data/logs/`** (relative to the project
root; `data/` is git-ignored). `demo_manager` prefixes each line with a
timestamp, and every service writes with the same `%(asctime)s %(message)s`
format, so one `tail` works everywhere:

| File | Written by | Contents |
|---|---|---|
| `data/logs/robot_api.log` | `robot_api.py` (`:8090`) | connect/limits, follow on/off, velocity clamp/stop, e-stop, hardware state changes |
| `data/logs/head_track.log` | `head_track.py` | tracker lifecycle, `person.found` / `person.lost` / `search.start` |
| `data/logs/camera_web.log` | `camera_web.py` (`:8080`) | camera open/lease, snapshot errors |
| `data/logs/voice_auto_web.log` | `voice_auto_web.py` (`:8082`) | ASR/TTS lifecycle, intents |
| `data/logs/health_station_web.log` | `health_station_web.py` (`:8084`) | capture sessions, 3D pipeline |
| `data/logs/face_display.log` | `face_display.py` (`:8086`) | face-display state |
| `data/logs/supervisor.log` | `demo_manager` | service start/stop/restart |
| `data/logs/watchdog.log` | `demo_manager` | child exit codes, restart decisions, backoff |
| `data/logs/hardware.jsonl` | `robot_api` | 10 s (+on-change) supply-voltage / servo-temperature timeline |
| `data/run/head_track.pid` / `.mode` / `.telemetry.json` | `track_manager` | live PID, tracker mode, 5 Hz telemetry |

Each service log rotates at 10 MB × 3 (`config.yaml` → `logs.max_bytes`,
`logs.backup_count`), so `robot_api.log.1/2/3` are older copies.
`hardware.jsonl` rotates to `hardware.jsonl.1` at the same size limit.

```bash
# Follow everything live
tail -F data/logs/robot_api.log data/logs/head_track.log

# Only the structured events (skip Flask/Werkzeug noise)
grep -E " (INFO|WARN|ERROR) " data/logs/robot_api.log | tail -50

# Why did the base stop / did the supply sag?
grep -E "hardware.state|motion.stop|velocity.blocked|velocity.end" data/logs/robot_api.log
tail -20 data/logs/hardware.jsonl | jq -c .

# Did the tracker see the person, and how long was the gap?
grep -E "person.found|person.lost" data/logs/head_track.log
```

Werkzeug access lines (`GET /status 200`) are **quiet by default** — they used
to fill `robot_api.log` with 10 MB of polls. Set `ROBOT_API_ACCESS_LOG=1` before
starting the service if you need them for request-level debugging.

## Known issues

- The XLeRobot config defaults to `wheel_radius=0.05`; the 5-inch wheel radius is
  **0.0635 m**. The measured turn test gives a **0.414 m** wheelbase for the
  IKEA RÅSKOG build; measure center-to-center to confirm.
- This build drives backwards for positive `x.vel`. The local clone is patched
  with `INVERT_LINEAR_DIRECTION = True` (x only, rotation unchanged); re-apply
  with `./scripts/apply_xlerobot_patches.sh`.
- D455 is now the head camera (serial `333422300185`, color + aligned depth via
  RealSense SDK). Only one process can own the D455 at a time
  (`camera_web.py` vs. LeRobot camera connections). If it wedges
  (`xioctl(VIDIOC_S_FMT) failed`), send `device.hardware_reset()` and wait ~8 s.
- The two wrist cameras are addressed by **USB port**, not `/dev/videoN`
  (indices move on every re-enumeration): left = `by-path/...usb-0:1.2...`,
  right = `...usb-0:2.2...`. Both are identical Sonix `USB2.0_CAM1` units with
  no serial number, so the port is the only stable identity. See
  `docs/setup.md` §30.
- Motor-bus mapping (1 Mbaud):
  - `/dev/xlerobot_serial_b` → IDs 1–8 → **bus1** (left arm + head), use as `port1`
  - `/dev/xlerobot_serial_a` → IDs 1–6, 9, 10 → **bus2** (right arm + 2 wheels), use as `port2`
- **Servo power is the weak point.** An arm sharing a bus with the head can brown
  out the whole bus: the adapters stay enumerated but every servo goes silent.
  `robot_api` now applies role-based torque/acceleration limits on connect and a
  voltage/temperature watchdog (`GET /health/hardware`); `scripts/bus_health.py`
  says which roles answer and at what voltage. The durable fix is the Pro-style
  split (both arms on one feed, head + wheels on another) — see
  `docs/RUNBOOK_ONSITE.md` §0b.
- D455 must be on a direct USB3 port where possible. A hub plus stale ROS nodes caused
  stream drops/1–3 Hz; after killing stale nodes it runs at ~30 Hz.
- LeRobot 0.7 now passes `connect()/configure()/disconnect()`, calibration restore,
  normalized joint reads, and the lifted-wheel speed test. Values/commands are
  equivalent to 0.6.1. On-ground odometry and a 10-minute teleop are still pending;
  keep 0.6.1 as the main environment until then.
- **3D vs. 2D hardware validation (P6) is still pending.** The dense-3D gait
  metrics and fall-risk screening index are validated only against synthetic
  scenes and the offline harness. One real walk must be captured with the head
  and base static to compare 3D/2D step length and check the floor fit.
- **Left wrist camera is currently unavailable** (`VIDIOC_REQBUFS errno=19` on
  its `by-path` node). The head D455 and the right wrist camera are unaffected;
  reseat the USB cable / try another port and re-confirm the `by-path` name.
- **PEAR's `*.gradio.live` domain is temporary.** As of 2026-11-26 the configured
  demo returns HTTP 404. The client fails closed with a Chinese error and exit
  code 1; update `pear.base_url` when a new URL is published. Do not send health,
  identity or other private data through this third-party service.

See `docs/setup.md` for details, `docs/RUNBOOK_ONSITE.md` for the step-by-step
on-site session (start stack, P6 3D validation, PEAR live check, wrist camera),
and `docs/PROJECT_STATUS.md` for the verified vs. unverified boundary and the
current risk register.
