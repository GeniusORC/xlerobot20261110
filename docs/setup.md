# Setup log — 2026-11-08

## 1. System

- Ubuntu 24.04.2, kernel 7.0.0-42, X11
- ROS 2 Jazzy installed via apt; verified packages:
  `nav2_bringup`, `rtabmap_ros`, `realsense2_camera`, `depthimage_to_laserscan`,
  `robot_localization`, `slam_toolbox`
- RealSense: `librealsense2` + `ros-jazzy-realsense2-camera`
- Serial udev rules:
  - `5B14030560` → `/dev/xlerobot_serial_a`
  - `5B8E114819` → `/dev/xlerobot_serial_b`
  - mode `0666`, so no re-login for `dialout` is required

Source ROS in each shell:

```bash
source /opt/ros/jazzy/setup.bash
```

## 2. D455

Verified with `pyrealsense2`:

- Device: RealSense D455, serial `333422300185`, firmware `5.13.0.55`, USB 3.2
- 640×480 depth + color, 30 fps
- Depth intrinsics: fx=fy≈389.0, cx≈321.9, cy≈244.9
- Center depth in test scene: ~2.72 m

Verified with ROS 2:

```bash
ros2 launch realsense2_camera rs_launch.py \
  depth_module.depth_profile:=640x480x30 \
  rgb_camera.color_profile:=640x480x30
```

Topics are under `/camera/camera/...`; color and depth measured at ~29.8/30.0 Hz.
If the stream drops to 1–3 Hz or the device disappears, kill stale
`realsense2_camera_node` processes and/or move the D455 to a direct USB3 port.

## 3. Voice loop

Environment: `.venv` (Python 3.11, torch CPU).

Pipeline:

```
arecord -> Silero VAD -> SenseVoiceSmall -> edge-tts -> aplay
```

Verified with a TTS-generated WAV and with acoustic loopback through the built-in
speaker/microphone. Example:

```bash
.venv/bin/python scripts/voice_loop.py --record 5
```

The built-in microphone works but is not suitable for 1–3 m far-field use; a USB
array mic with AEC is the next hardware step.

## 4. LeRobot environments

### Main: 0.6.1

```bash
cd /home/adminchen/Documents/xlerobot
uv venv --python 3.12 .venv-robot
uv pip install --python .venv-robot/bin/python \
  torch torchvision --index-url https://download.pytorch.org/whl/cpu
uv pip install --python .venv-robot/bin/python \
  "lerobot[feetech]==0.6.1"
uv pip install --python .venv-robot/bin/python -e \
  XLeRobot/software/plugins/xlerobot_model --no-deps
uv pip install --python .venv-robot/bin/python -e \
  XLeRobot/software/plugins/lerobot_robot_xlerobot_2wheels --no-deps
uv pip install --python .venv-robot/bin/python pyzmq
```

Installed versions: `lerobot 0.6.1`, `torch 2.11.0+cu130`, CUDA works on the
GTX 1660 Ti (sm_75). Note: the CPU torch install was replaced by LeRobot's
CUDA 13 pin; this is fine on driver 595.

### Test: 0.7.0

```bash
uv venv --python 3.12 .venv-robot07
uv pip install --python .venv-robot07/bin/python \
  "lerobot[feetech]==0.7.0"
uv pip install --python .venv-robot07/bin/python -e \
  XLeRobot/software/plugins/xlerobot_model --no-deps
uv pip install --python .venv-robot07/bin/python -e \
  XLeRobot/software/plugins/lerobot_robot_xlerobot_2wheels --no-deps
uv pip install --python .venv-robot07/bin/python pyzmq
```

Verified on 0.7.0:

- `from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode` works
  (deprecated alias, but importable)
- `XLerobot2WheelsConfig` and `XLerobot2Wheels` construct successfully
- Both motor buses are built with the expected SO-101/head/base motor maps

Powered-robot test on 0.7.0:

- `connect()` → `configure()` → `disconnect()` passes, including the register
  writes for operating mode / P-I-D coefficients and torque enable/disable.
- Calibration file restore (`write_calibration`) passes.
- Raw and normalized joint-position reads are numerically identical to 0.6.1
  on the same calibrated robot (all 16 motors, same values).
- Still pending: wheel velocity commands and a 10-minute teleop. Keep 0.6.1
  as the main environment until these pass.

Normalized read is a read-only observation, not a motion command:

```python
robot.bus1.sync_read("Present_Position", robot.left_arm_motors)  # normalize=True
robot.bus1.sync_read("Present_Position", robot.left_arm_motors, normalize=False)  # raw ticks
```

The calibration file is at
`~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels/xlerobot.json`.

## 5. XLeRobot 2-wheel notes

Config fields (`XLerobot2WheelsConfig`):

```python
port1: str = "/dev/ttyACM0"   # left arm + head
port2: str = "/dev/ttyACM1"   # right arm + 2 wheels
wheel_radius: float = 0.05
wheelbase: float = 0.25
```

For the 5-inch wheels, set `wheel_radius=0.0635` (measured value preferred).
The upstream default `wheelbase=0.25` is too small for the IKEA RÅSKOG build.

### Wheelbase (measured by the 80° turn test)

The RÅSKOG cart is 350 mm wide and the CAD base spans 367 mm, so 0.367 m was
the initial estimate. The first on-ground turn test then commanded 90° but the
robot actually turned **80°**, which gives:

```text
L = 0.5779 m (wheel arc difference) / radians(80°) = 0.4139 m
```

Use **0.414 m** as the current value (expect 0.41–0.42 m). Measure the
center-to-center distance with a tape to confirm; update if needed.

Example override when running a LeRobot CLI:

```bash
--robot.wheel_radius=0.0635 --robot.wheelbase=0.414
```

With the wrong wheelbase, straight motion is mostly unaffected but turns are
wrong: using 0.25 m when the real value is 0.414 m makes a commanded turn about
40% smaller than requested.

### Direction inversion patch

This build moves **backwards** when `x.vel` is positive. The initial global
inversion fixed forward but also reversed the turn direction; the final patch
inverts only the linear (x) component:
`INVERT_LINEAR_DIRECTION = True` in
`software/src/robots/xlerobot_2wheels/xlerobot_2wheels.py`. Reproduce with:

```bash
./scripts/apply_xlerobot_patches.sh
```

Patch file: `patches/0001-invert-wheel-direction.patch`.

### Verified motor mapping (1 Mbaud)

`FeetechMotorsBus.scan_port()` found:

| Port | IDs | Bus |
|---|---|---|
| `/dev/xlerobot_serial_b` | 1–8 | bus1: left arm + head |
| `/dev/xlerobot_serial_a` | 1–6, 9, 10 | bus2: right arm + 2 wheels |

So the correct config is:

```python
port1="/dev/xlerobot_serial_b"   # left arm + head
port2="/dev/xlerobot_serial_a"   # right arm + wheels
```

Both environments passed a powered `connect()/configure()/disconnect()` test:

```bash
.venv-robot/bin/python   scripts/test_lerobot_connect.py --yes --skip-calibration
.venv-robot07/bin/python scripts/test_lerobot_connect.py --yes --skip-calibration
```

The only skipped step is the interactive calibration (and therefore position reads).

### Servo limits and power guards (XLeRobot-Pro inspired)

Upstream XLeRobot leaves every STS3215 at its factory maximum and
`configure()` writes `Acceleration = 254` (the fastest ramp) to one bus. On a
bus that carries an arm plus the head, that is enough to brown out the supply:
the adapters stay enumerated, but every servo stops answering.

`scripts/robot_api.py` now applies role-based limits on every connect
(`scripts/motor_limits.py`), and `config.yaml` is the single place to change
them:

```yaml
motors:
  limits:
    arm:   {torque: 450, acceleration: 40}
    head:  {torque: 650, acceleration: 20}
    wheel: {torque: 650, acceleration: 20}
  wheel_max_raw_speed: 3000    # 4096 steps/rev; ~0.29 m/s
```

`Torque_Limit` is 0–1000 = 0.1 % of peak torque. The values come from
XLeRobot-Pro's published table and are a **starting point, not a measurement
on this build** — check `Present_Load` and `Present_Temperature` on the first
real run.

Two guards run alongside them:

* `hardware_monitor()` polls `Present_Voltage` / `Present_Temperature` every
  2 s and publishes the result on `GET /health/hardware` (also mirrored in
  `/status`). Voltage < 9 V, a ~5 V rail, or ≥ 65 °C stops the base and
  revokes follow with a message; 11 V / 60 °C is a "slow down" warning.
  While the guard reports `stop`, `/velocity` and `/follow` return **409**, so
  a client cannot re-lease motion during a fault.
* `clamp_body_velocity()` scales `x` and `theta` together until both wheels
  are under `wheel_max_raw_speed`, so a capped turn stays a turn.

Verify after a power-on:

```bash
curl -s http://127.0.0.1:8090/health/hardware | python3 -m json.tool
.venv-robot/bin/python scripts/bus_health.py --limits
```

`bus_health.py` is also the first thing to run when a bus looks dead: it
reports which roles answer, the supply voltage per servo, and the limits that
are actually in the firmware. See `docs/RUNBOOK_ONSITE.md` §0b for the
power/rewiring checklist.

## 6. Calibration and teleop

Run this in an interactive terminal; the robot must be free to move:

```bash
source scripts/env.sh robot
lerobot-calibrate \
  --robot.type=xlerobot_2wheels \
  --robot.port1=/dev/xlerobot_serial_b \
  --robot.port2=/dev/xlerobot_serial_a \
  --robot.id=xlerobot
```

Follow the prompts: move the left arm + head to the middle, press Enter, then move
each joint through its full range and press Enter; repeat for the right arm + wheels.
Calibration files are compatible between LeRobot 0.6.1 and 0.7.0.

Then:

```bash
# 0.6.1 main
lerobot-teleoperate \
  --robot.type=xlerobot_2wheels \
  --robot.port1=/dev/xlerobot_serial_b \
  --robot.port2=/dev/xlerobot_serial_a \
  --robot.id=xlerobot \
  --robot.wheel_radius=0.0635 \
  --robot.wheelbase=<measured>

# 0.7 comparison
source scripts/env.sh robot07
# same command
```

## 7. Wheel-speed smoke test

Run with the wheels lifted/on blocks and a physical E-stop within reach:

```bash
source scripts/env.sh robot
python scripts/test_wheel_speed.py --yes
```

Verified on both environments (0.6.1 and 0.7.0), 0.03 m/s / 10 deg/s, 0.8 s per command:

| Command | Left raw | Right raw | Result |
|---|---:|---:|---|
| forward | +300 | -300 | both wheels forward (after patch) |
| reverse | -300 | +300 | both wheels backward (after patch) |
| rotate left | -200 | -200 | left backward / right forward |
| rotate right | +200 | +200 | left forward / right backward |

Interactive field check after the final patch:

```text
FORWARD_OK
LEFT_OK
```

After the direction-inversion patch, a positive `x.vel` should move forward.
The raw signs above are from the patched build; confirm the physical direction
on the floor before relying on teleop. After `stop_base()` the wheel velocities
return to 0 within about 0.4 s. 0.6.1 and 0.7.0 produce the same commands and
comparable feedback.

## 8. Next steps

1. Measure wheelbase; run 1 m straight + 90° turn on the ground.
2. Record 10–20 teleop episodes; compare 0.6.1 vs 0.7 for 10 minutes.
3. Add a USB mic array/speaker; test 1–3 m ASR with servo noise.
4. Map the lab with RTAB-Map/Nav2.

## 8. Odometry test (2026-11-10)

Script: `scripts/test_odometry.py`

Straight phase:

- command: 0.15 m/s for 6.7 s (expected 1.005 m)
- encoder wheel angle: 893.85 deg average
- encoder distance with r=0.0635 m: **0.991 m**
- the robot went straight, but the direction was reversed; fixed by the
  direction-inversion patch above
- tape measurement still needed to refine the wheel radius

Turn phase:

- first run: 20 deg/s for 4.5 s, wheel arc difference 0.5779 m;
  measured actual rotation 80 deg → wheelbase **0.4139 m**
- second run after the direction fix: 0.1 m/s for 5 s, encoder distance
  magnitude **0.490 m** (target 0.5 m); 20 deg/s for 4.5 s, wheel arc
  difference **0.6226 m**
- if the second run actually turned 86.2 deg, the inferred wheelbase is 0.414 m
- current value: **0.414 m**; measure the final actual angle on the floor to
  confirm (0.6226 / radians(angle))

Formula:

```text
L_actual = wheel_arc_difference / actual_body_angle_rad
```

### RGB camera configuration

The D455 replaced the old head camera. The three robot cameras are configured in
`config_xlerobot_2wheels.py` (patch `0002-configure-rgb-cameras.patch`):

| Name | Stable identity (do **not** hardcode `/dev/videoN`) | Resolution | Notes |
|---|---|---|---|
| `left_wrist` | `/dev/v4l/by-path/pci-0000:00:14.0-usb-0:1.2:1.0-video-index0` | 640x480@30 | left wrist, USB port 1.2 |
| `right_wrist` | `/dev/v4l/by-path/pci-0000:00:14.0-usb-0:2.2:1.0-video-index0` | 640x480@30 | right wrist, USB port 2.2 |
| `head` | D455 serial `333422300185` | 640x480@30 | RealSense SDK, color + depth |

The raw `/dev/videoN` numbers are enumeration order and change on every re-plug
or reboot (observed: left wrist on `video6`, right wrist on `video8`, while
`video0`/`video2` are D455 nodes). All code therefore addresses the wrists by
physical USB-port symlink and the head by RealSense serial; there is no
`/dev/videoN` fallback, because a silently wrong camera is worse than a visible
error. Optionally install `scripts/udev/99-xlerobot-cameras.rules` to also get
the short aliases `/dev/xlerobot_cam_left` and `/dev/xlerobot_cam_right`.

Verify all three simultaneously:

```bash
source scripts/env.sh robot
python scripts/test_cameras.py
```

Verified: all three open together, `get_observation()` returns
`left_wrist`, `right_wrist`, `head` as `(480, 640, 3) uint8`, and 20 rounds of
three frames take ~0.75 s (~26.5 rounds/s total).

Device nodes shift whenever a camera is re-plugged or the machine reboots, so
the current raw numbers must not be relied upon. At the time of writing the left
wrist enumerates as `/dev/video6` and the right wrist as `/dev/video8`, while
`/dev/video0` and `/dev/video2` are D455 nodes (which explains why an earlier
note mislabeled the right wrist as `/dev/video2`). The software ignores these
numbers and opens the wrists through their USB-port `by-path` symlinks and the
head through the RealSense serial.

Measured with `scripts/test_cameras.py` (raw nodes shown only for that session):

- left wrist, USB 1.2 (`/dev/video6` at the time): sharpness ~152
- right wrist, USB 2.2 (`/dev/video8` at the time): sharpness ~69
- D455 head: sharpness ~825, color `(480,640,3)`, aligned depth
  `(480,640,1) uint16` (max ~7.4 m)
- three-camera round: ~26.9 rounds/s

The D455 color and aligned depth are streamed by `camera_web.py` at
`/snapshot/head` and `/snapshot/head_depth` (also `/stream/head` and
`/stream/head_depth`). Only one process can own the D455 at a time: stop
`camera_web.py` before using the RealSense head camera inside LeRobot
teleoperation/recording, and stop LeRobot camera connections before starting
`camera_web.py`.

## 9. Direction check and short validation

After the final `INVERT_LINEAR_DIRECTION` patch, the interactive direction check
reported:

```text
FORWARD_OK
LEFT_OK
```

Short validation on the ground:

- straight: 0.1 m/s for 5.0 s (target 0.5 m); encoder distance magnitude 0.490 m
- turn: 20 deg/s for 4.5 s (target 90 deg); wheel arc difference 0.6226 m
- with wheelbase 0.414 m, the implied body angle is
  `0.6226 / 0.414 = 1.504 rad = 86.2 deg`; measure the actual floor angle to
  confirm 0.414 m
- the encoder sign is negative for physical forward on this build; magnitude is
  used for distance/wheelbase calculations

## 10. Keyboard teleop

```bash
source scripts/env.sh robot
python scripts/teleop_base.py
```

Keys:

```text
w / s      forward / backward
a / d      rotate left / right
space      stop
1 / 2 / 3  speed level
q or Esc   quit
```

The script holds the current arm pose and commands only the base. It stops the
base on every idle loop and disconnects in `finally`.

## 11. Voice/chat commands

The web demo (`scripts/voice_web.py`, port 8082) routes these commands to the
robot, and everything else to the companion chat:

| Intent | Example phrases | Action |
|---|---|---|
| `stop` | 停下、停止、别动 | stop base |
| `come` | 过来、靠近 | forward 0.2 m (stub) |
| `forward` | 前进、往前 | forward 0.2 m |
| `backward` | 后退、往后 | backward 0.2 m |
| `turn_left` | 左转、向左转 | rotate ~90° |
| `turn_right` | 右转、向右转 | rotate ~90° |
| `look` | 看我、看着我、面向我 | face detection + base turn to center |
| `report` | 报告、状态 | return robot status |

All motion commands are 0.05 m/s / 20 deg/s, stop on timeout, and can be
preempted by “停下”. The `look` command fetches `/snapshot/head` from the camera
server and rotates the base until the largest detected face is centered; if no
face is found it reports “没有看到您的脸”.

## 12. Always-on voice agent

No push-to-talk button is needed. `scripts/voice_auto_web.py` runs a server-side
microphone loop:

```text
arecord (default) -> Silero VAD -> SenseVoice -> intent/chat -> TTS -> aplay
```

- `default` is used for capture/playback because the ALSA card indices changed
  from `2` to `0`; `plughw:2,0` is no longer valid.
- Speech end is detected after ~0.6 s of silence; replies are spoken through the
  laptop speaker.
- The microphone is muted during TTS playback plus a 2 s tail; an additional
  text-similarity filter ignores the robot's own voice.
- Web UI: `http://127.0.0.1:8082`; messages are polled from `/api/messages`.
- “暂停监听/继续监听” toggles the mic loop without stopping the web server.

Run:

```bash
source scripts/env.sh voice
python scripts/voice_auto_web.py --port 8082
```

`CAPTURE_DEV`/`PLAYBACK_DEV` can override the ALSA device names.

## 13. Fixed health station (D455 colour + depth + MediaPipe)

`scripts/health_station_web.py` implements the fixed-station gait/posture demo:

```bash
source scripts/env.sh voice
python scripts/health_station_web.py --port 8084
```

Open `http://127.0.0.1:8084`.

- “准备（停车）” calls the robot API stop.
- “开始采集 10 秒” captures head-camera frames from
  `http://127.0.0.1:8080/snapshot/head_npz` at 10 Hz. That endpoint returns the
  colour JPEG **and** the D455 depth aligned to colour, plus camera intrinsics,
  so one request gives both 2D pose and metric depth.
- MediaPipe PoseLandmarker (Tasks API, `models/pose_landmarker_lite.task`)
  extracts 33 landmarks per frame.
- Outputs:
  - `data/health/pose_<ts>.png` — annotated full-body screenshot
  - `data/health/gait_<ts>.png` — knee/hip/ankle curves, plus foot excursion
    and body distance in metres when depth is available
  - `data/health/metrics_<ts>.json` — step count, cadence, knee/hip angles,
    trunk angle, symmetry, normalized step length, sway, `distance_m`,
    `step_length_m`, `walk_axis`, `depth_frames`
- The page shows live head colour, progress, metrics and the result images.

The person must stand 2–3 m in front of the robot with the full body visible.
If no full body is detected, the page reports “没有检测到完整人体”.

A static-image pipeline test with MediaPipe's sample `pose.jpg` produced
15 valid frames, knee/hip/trunk metrics, a pose overlay and a gait plot.

## 14. Health-station web service (port 8084)

The health station is web-only. `scripts/health_station_web.py` is a thin shim
that starts the Flask app implemented in the `scripts/health/` package:

```bash
source scripts/env.sh voice
python scripts/health_station_web.py --port 8084
# open http://127.0.0.1:8084/
```

The application-menu entry **XLeRobot 固定健康站**
(`~/.local/share/applications/xlerobot-health.desktop`) opens that page in the
browser. The earlier Tk desktop app was removed; the web service is the single
supported UI.

- Package layout: `gait` (pure, offline-tested geometry/analysis), `source`
  (camera frames), `motion` (head/base clients), `pose` (MediaPipe, auto-framing,
  idle tracking), `capture` (timed capture loop), `store` (SQLite + report),
  `views` (HTML), `app` (routes/wiring), `state` (shared runtime state).
- Defaults to `http://127.0.0.1:8080/snapshot/head` and automatically uses the
  depth-packed endpoint; `--source realsense:333422300185` opens the D455
  directly (stop `camera_web.py` first, single owner).
- Calls `robot_api.py` on port 8090 to stop the base before capture.
- Saves `pose_*.png`, `gait_*.png`, `metrics_*.json` under `data/health/`
  and writes the session to `health.db`.
- Uses `models/pose_landmarker_lite.task` and MediaPipe Tasks.
- Head motion goes through the single-owner head lease (owner `health`), so it
  cannot fight the face tracker or manual teleop for the same servos.

## 15. LLM chat backend

The auto voice agent uses an OpenAI-compatible LLM if these variables are set:

```bash
export LLM_BASE_URL=https://api.deepseek.com/v1
export LLM_API_KEY=...
export LLM_MODEL=deepseek-chat
```

For local use, put them in a git-ignored, user-only file:

```text
~/.config/xlerobot/llm.env   (chmod 600)
```

`scripts/env.sh` sources that file automatically. Never commit the key.

Verified with DeepSeek `deepseek-chat`: `/api/chat` returned `engine: "llm"` and
a natural reply, then TTS spoke it. Without the variables it falls back to the
local rule-based companion.

## 16. Health report, tips and SQLite history

After each capture the health station now:

1. generates a Chinese screening report from the metrics;
2. generates 3–5 health tips;
3. assigns a risk level (`低` / `中` / `高` / `数据不足`);
4. saves everything to `data/health/health.db` (SQLite).

Database table `sessions` stores: timestamp, duration, frames, steps, cadence,
symmetry, risk, full metrics JSON, report text, tips JSON, pose/gait/json paths,
`created_at`, `distance_m`, `step_length_m` and a `depth` flag. Older databases
are migrated in place with `ALTER TABLE` on startup.

The web page at 8084 shows the report, tips, risk level and a history table
(`/api/history`, `/api/session/<id>`); the newest DB row is loaded on startup.

Important: a partial-body close-up can make MediaPipe hallucinate leg landmarks.
`extract()` now rejects landmarks outside the image bounds; if the full body is
not visible, the session reports “数据不足” instead of inventing gait numbers.

The report is a 2D RGB screening aid, not a medical diagnosis. Persistent pain,
dizziness, chest tightness or sudden instability should be evaluated by a
clinician.

## 17. Chat database

The always-on voice/chat agent persists every message to SQLite:

```text
data/chat/chat.db
```

Table `messages`:

| column | meaning |
|---|---|
| id | message id |
| role | user / bot / sys |
| text | message text |
| engine | `llm` (DeepSeek), `fallback`, `safety`, `local` |
| intent | command intent, or `chat` |
| created_at | ISO timestamp |

`/api/messages?after=<id>` reads from the DB, so the page restores history after
a restart. The initial greeting is only inserted when the database is empty.
Verified with DeepSeek: the user message and the `engine: "llm"` reply were
written, and both reappeared after restarting the service.

## 18. D455 head camera replacement

The D455 is configured as the head camera with the LeRobot RealSense backend:

```python
"head": RealSenseCameraConfig(
    serial_number_or_name="333422300185",
    fps=30,
    width=640,
    height=480,
    color_mode=ColorMode.RGB,
    rotation=Cv2Rotation.NO_ROTATION,
    use_depth=True,
)
```

The wrist cameras moved to `/dev/video2` (left) and `/dev/video0` (right) after
the old head camera was removed. The D455 is not opened as a `/dev/video*` node
by the robot configuration; it uses the RealSense SDK.

`camera_web.py` now streams D455 color and aligned depth:

```text
http://127.0.0.1:8080/stream/head
http://127.0.0.1:8080/stream/head_depth
http://127.0.0.1:8080/snapshot/head
http://127.0.0.1:8080/snapshot/head_depth
```

The health station uses `/snapshot/head`. The web service can instead open the
D455 directly with:

```bash
python scripts/health_station_web.py --source realsense:333422300185
```

In that mode, stop `camera_web.py` first (single D455 owner).

## 19. Depth-assisted gait: metric distance and step length

The health station previously reported a *normalized* step length (pixels
divided by shoulder width), which depends on camera distance. With the D455 the
station now reports metres.

### Transport

`camera_web.py` adds a packed snapshot endpoint:

```text
GET /snapshot/head_npz
```

It returns a compressed NumPy archive with:

| key | type | meaning |
|---|---|---|
| `color_jpeg` | uint8[] | JPEG bytes of the colour frame |
| `depth` | uint16[480,640] | depth aligned to colour, millimetres |
| `fx`, `fy`, `cx`, `cy` | float | colour intrinsics |
| `depth_scale` | float | metres per depth unit (0.001) |

Measured on the D455: ~170 KiB per request, 20 requests in 0.52 s (~38 fps
round-trip on localhost), colour `(480,640,3)`, depth `(480,640)` uint16,
`fx=386.8 fy=386.3 cx=323.6 cy=248.2`.

### Metric conversion

For a landmark at pixel `(u,v)` with median depth `Z` in a small window:

```text
X = (u - cx) * Z / fx        (metres, camera frame)
```

Depth samples outside 0.15–9 m or invalid (0) are discarded; a window median is
used so a single missing pixel cannot create a spike.

### Distance

`distance_m` is the median of the hip-midpoint depth over all valid frames. It
drives the "stand at 2–3 m" check: the report adds a warning when the measured
distance is outside 1.2–4.5 m.

### Step length

Step length is *not* the lateral ankle separation (that is stance width). It is
the peak-to-peak forward excursion of each foot **relative to the body** along
the walking axis:

```text
fwd_foot(t) = body_axis(t) - foot_axis(t)
step_length = mean_over_feet( P95(fwd) - P5(fwd) )
```

The walking axis is chosen per session by comparing the body's depth range with
its lateral range, so both "walk towards the robot" (axis Z) and "walk across
the frame" (axis X) work. Excursions outside 0.02–1.2 m are rejected as tracking
jumps. The gait plot gets a fourth panel with foot excursion and body distance.

### Validation

`scripts/test_health_depth.py` checks the transport and the maths:

```text
PASS npz endpoint reachable   170 KiB
PASS depth shape matches colour
PASS intrinsics plausible     fx=386.8 fy=386.3 cx=323.6 cy=248.2
PASS hip distance is 2.5 m    2.500
PASS ankle X from pinhole model   -0.250 / 0.250
PASS step length recovers synthetic swing   got=0.59 true=0.59
PASS lateral walk selects x axis
PASS lateral step length recovered   0.48
PASS no-depth still produces metrics
PASS report mentions metre step length
```

Limitations: monocular-depth step length is an estimate (D455 depth noise,
loose clothing, foot occlusion). It is suitable for trend monitoring, not for
diagnosis or for replacing motion capture.

## 20. Moving camera: head tracking, auto-framing, metric invariance

The D455 sits on the 2-DoF head, so both the head (pan/tilt) and the base can
move. A moving camera normally corrupts metric gait measurement, so the
measurement was changed to be invariant to camera motion, and then the camera
was allowed to move.

### 20.1 Body-frame step length (camera-motion invariant)

Earlier the step length was measured along a camera axis (`X` or `Z`). That is
only valid for a static camera. Now every pose frame is unprojected to 3D with
its own depth:

```text
P = ((u-cx)*Z/fx, (v-cy)*Z/fy, Z)
```

and the person's own frame is built from their shoulders and hips:

```text
up    = normalize(P_shoulder_mid - P_hip_mid)
right = normalize((P_RS - P_LS) - ((P_RS - P_LS).up) up)
fwd   = normalize(cross(up, right))

step  = P95( (P_ankle - P_hip_mid).fwd ) - P5( ... )
```

Because the foot vector and the axis are expressed in the same camera frame,
rotating or translating the camera does not change the result.

### 20.2 Simulation validation

`scripts/test_metric_camera_motion.py` simulates a walking person, projects the
joints through the real pinhole model while the head pans to follow them
(±18° yaw) and the base sways, rasterises a depth map, and runs the real
`extract -> add_depth -> analyze` pipeline.

```text
=== walking lateral (ground-truth step length 0.59 m) ===
static camera          body=0.58 m (err 0.009)  camera-axis=0.58 m (err 0.009)
panning/swaying camera body=0.59 m (err 0.001)  camera-axis=0.53 m (err 0.059)

=== walking towards (ground-truth 0.59 m) ===
static camera          body=0.57 m (err 0.019)  camera-axis=0.57 m (err 0.019)
panning/swaying camera body=0.59 m (err 0.001)  camera-axis=0.59 m (err 0.001)
```

The body-frame estimate stays within 2 cm under camera motion; the old
camera-axis estimate drifts by 6 cm in the lateral case.

### 20.3 Head and base control

`robot_api.py` gained:

```text
GET  /head                      -> {"pan":..,"tilt":..}
POST /head  {"pan":..,"tilt":..}   absolute, normalized -100..100
POST /head  {"dpan":..,"dtilt":..} relative
POST /head  {"center":true}        back to mid-range
POST /drive {"x":..,"theta":..,"duration":..}   bounded fine positioning
GET  /status                    -> also reports head/busy state
```

Limits: each command moves at most 8 normalized units (a slew limit), and the
only envelope is the calibrated motor range −98..98. An earlier version also
clamped to ±30 tilt around the pose captured at connect time; that could trap
the camera looking up at the ceiling with no way to tilt down, so the whole
full-body capture failed. `center` ramps smoothly back to 0 (opt-in, can be a
large move). Drive |x| ≤ 0.08 m/s, |theta| ≤ 25 °/s, duration ≤ 3 s. All bus
access goes through one lock so the 10 Hz tracker, the voice commands and the
status endpoint cannot interleave.

Important: `POST /command {"intent":"stop"}` (called by the health station
before every capture) sets the internal `STOP_EVENT`. Head commands now clear
it explicitly — without that, the first capture of a session left the camera
frozen for the rest of the session.

`GET /head` reports the raw pose plus `pan_ref`/`tilt_ref` and the effective
`pan_window`/`tilt_window`.

Head mapping: `head_motor_1` = pan (yaw), `head_motor_2` = tilt (pitch), IDs 7
and 8 on bus1.

### 20.4 Health-station behaviour

| Mode | Base | Head | Metric |
|---|---|---|---|
| Idle + 头部跟随 | still | pans/tilts to keep the person centred | live distance shown |
| 自动取景 | drives to 2.6 ± 0.45 m | aims at the person | full-body framing |
| 采集 | still | follows, keeps the body framed | body-frame step length |
| 采集 + 采集时跟随 | holds the standoff (see §21) | follows | body-frame step length |

Without following, the base deliberately stays still during a capture. Run
自动取景 first, then start the capture; §21 adds optional base following.

The tracker closes the loop on pixels, so no motor-angle calibration is
needed. On this build, a positive `dpan` turns the camera **right** and a
negative `dtilt` tilts it **up**; those are the defaults. Each axis watches its
own error and flips its own sign after three worsening updates, so a
differently assembled head self-corrects. Commands are rate-limited to one per
0.20 s so a move based on an already-stale frame cannot stack up and overshoot.
During a capture the torso is held at 42 % of the frame height, which leaves
room for head and feet.

Two bugs made real captures produce nonsense (9 accepted frames and then a
crash) and are now fixed:

* MediaPipe `detect_for_video` needs a monotonically increasing timestamp.
  The capture loop used `int(elapsed*1000)`, which restarted at 0 for every
  capture and raised `ValueError: Input timestamp must be monotonically
  increasing` on the second one. It now uses `time.monotonic()`.
* Accepted frames are not evenly spaced (a frame is dropped whenever a knee or
  ankle leaves the image). Step peaks are now detected after resampling onto
  the nominal fps grid using each row's real timestamp, instead of assuming
  contiguous samples.

The report also refuses to score a capture when fewer than 35 % of the frames
were usable, and says so, rather than printing a plausible-looking but wrong
step length.

### 20.5 Hardware test

```bash
source scripts/env.sh robot
python scripts/robot_api.py --port 8090      # power the robot first
python scripts/test_head.py                  # read-only
python scripts/test_head.py --move           # 5-unit nudge, then re-centre
```

## 21. Following during capture ("采集时跟随")

Requested behaviour: during a capture the base should also follow the person
and hold a fixed standoff (1 m), instead of standing still. Two things had to
be fixed first: step counting, and the fact that a full adult does not fit in
the frame at 1 m.

### 21.1 The 1 m target is physically impossible, so it is clamped

The D455 colour stream is 640x480 with a vertical FOV of about 57-63 deg, so at
1 m it sees roughly 1.1-1.2 m of height. A 1.7 m adult therefore cannot be
fully framed at 1 m, and `extract()` deliberately rejects partial bodies.

The station measures the person's height from the pose + depth and derives the
closest distance that still keeps the whole body in frame:

```text
body_h_m = (v_ankle - v_nose) * depth / fy * 1.08     # nose is below head top
d_min    = body_h_m * fy / (0.85 * frame_h)
```

`0.85` leaves a 7-8 % margin so the ankles are not clipped. Examples:

| Person height | Requested | Effective standoff |
|---|---|---|
| 1.82 m | 1.0 m | 1.72 m |
| 1.42 m | 1.0 m | 1.53 m |

The requested value is stored in `follow_distance`, the clamped value in
`follow_target`, and the UI says when it pulled the robot back:

> 跟随 1.5 m：1.0 m 时全身会出框，已自动拉远以保证准度

Requests are clamped to at least the person's `d_min`, never above it. If the
height cannot be measured the robot does **not** move at all until a valid
full-body frame arrives.

### 21.2 Step counting no longer uses image space

The old detector took peaks of the ankle image height (`ankle_ly`). A base that
moves adds a trend to that signal, which corrupts the cadence. The detector now
prefers the body-frame foot excursion `bf_l` / `bf_r` (metres, §20.1), which is
already invariant to camera motion:

```text
step_count = peaks(bf_l) + peaks(bf_r)   # prominence 0.04 m, 0.35 s gap
step_detector = "depth_body_frame"
```

The image-space detector remains only as a no-depth fallback.

### 21.3 Short-lease velocity endpoint

Continuous following needs a velocity that persists between HTTP calls, but a
dead client must never leave the base driving.

```text
POST /velocity {"x": m/s, "theta": deg/s}    -> lease 0.6 s
POST /velocity {"stop": true}                -> immediate stop
```

`robot_api.py` applies the value in its 20 Hz worker loop (queue timeout
0.05 s) and stops the base as soon as the lease expires, `POST /estop` is
called, or a normal command arrives. Limits: `x` in [-0.20, +0.12] m/s,
`theta` in ±25 deg/s. Approaching a person is deliberately slower than
retreating.

### 21.4 Controller and safety envelope

```text
deadband = 0.15 m
speed    = clip(0.30 * (dist - target), -0.20, +0.12) m/s
```

| Condition | Action |
|---|---|
| target not measured yet | no motion |
| person not detected | stop in the same frame |
| `dist < 0.60 m` | retreat at 0.20 m/s |
| forward request while `dist < 0.85 m` | refused |
| capture ends / `/api/stop` | `{"stop": true}` |

### 21.5 Test results

`scripts/test_metric_camera_motion.py` now simulates three cases: a static
camera, a panning head with sway, and a panning head **plus a base that dollies
to hold the standoff**. Ground truth step length 0.59 m, 24 steps:

```text
lateral                body   cam-axis  steps  detector
  static camera        0.59 m   0.50     24    depth_body_frame
  panning head         0.59 m   0.46     24    depth_body_frame
  head + base follow   0.59 m   0.43     24    depth_body_frame

towards
  static camera        0.59 m   0.59     24    depth_body_frame
  panning head         0.59 m   0.59     24    depth_body_frame
  head + base follow   0.59 m   0.59     24    depth_body_frame
```

Step length error stays at 0.001 m and the step count stays at 24 while the
base drives; the old camera-axis estimate degrades to 0.43 m.

`scripts/test_health_depth.py` also checks the controller: no motion before a
height is measured, approach when too far, idle inside the deadband, retreat
when too close, stop when the person is lost, and the 0.85 m forward floor.

An end-to-end run of the real `run_capture()` with a synthetic camera confirmed
that a requested 1.0 m is raised to 1.53 m, the base is driven, and `stop` is
sent when the capture ends.

### 21.6 How to use

```bash
source scripts/env.sh voice
python scripts/health_station_web.py --port 8084 --follow --follow-distance 1.0
```

or in the web UI: set **目标距离** and press **采集时跟随**, then **开始采集 10 秒**.
The button shows the effective standoff (e.g. `1.5 m`), not the requested one.
The same **采集时跟随** control and **目标距离** field are available on the web
page, with matching `--follow` / `--follow-distance` command-line flags.

Recommended sequence:

1. Stand 2-3 m away with the full body visible.
2. Press **自动取景** so the base reaches the working distance and the head
   aims at you.
3. Press **采集时跟随**, then **开始采集 10 s** and walk naturally.
4. The base keeps the standoff; if you walk toward it, it backs away at up to
   0.2 m/s. Remove obstacles behind the robot first — there is no rear sensor.

## 22. Joystick / gamepad teleop

`scripts/teleop_joy.py` drives the base from any Linux joystick. It uses the
same short-lease `/velocity` endpoint as the follower, refreshed at 20 Hz, so
releasing the stick, unplugging the controller or killing the script stops the
robot within 0.6 s.

```bash
source scripts/env.sh robot
python scripts/teleop_joy.py --list        # what is connected?
python scripts/teleop_joy.py --probe       # print raw axis/button numbers
python scripts/teleop_joy.py --connect     # connect paired Joy-Cons, then drive
python scripts/teleop_joy.py --takeover    # drive (turns follow off first)
python scripts/teleop_joy.py --single-stick # one Joy-Con: stick X/Y only
python scripts/teleop_joy.py --dry-run     # print velocities, no motion
```

Default mapping: left stick up/down = forward/back, right stick left/right =
turn, A = stop, B = emergency stop, Start = quit. Use `--axis-x`,
`--axis-theta`, `--invert-x`, `--invert-theta` to match a different pad.

With a Joy-Con pair the buttons do more than drive:

| Input | Action |
|---|---|
| left stick | forward/back + turn |
| left d-pad up/down | head tilt up/down |
| left d-pad left/right | head pan left/right |
| right **A** | stop (centre the stick to drive again) |
| right **B** | emergency stop |
| right **X** | cycle speed preset (slow → medium → fast) |
| right **Y** | health station auto-aim (自动取景) |
| right **R** shoulder | centre the head |
| right **ZR** trigger | start a 10 s capture |
| right **＋** | quit |
| right stick click | print robot + health status |

Each binding accepts a symbolic name (`R:A`) or a raw number (`3`):
`--btn-stop`, `--btn-estop`, `--btn-quit`, `--btn-speed`, `--btn-aim`,
`--btn-center`, `--btn-capture`, `--btn-status`. `--no-actions` disables all
of them and leaves only driving. Head steps are tuned with `--head-step`
(default 3 units per tick) and `--head-rate` (8 Hz).

`--takeover` turns off both the health station's 采集时跟随 and its head
tracking, so the joystick is in full control.

Every joystick node is opened at once, so a Joy-Con **pair** works as two
devices: left stick drives, right stick turns. The second device's numbers are
offset by 100 (`theta=100` on the `js` backend, `102` on `evdev`). A single
Joy-Con uses its one stick. Joy-Con sticks are auto-inverted so up = forward and
left = left; pass `--no-auto-invert` to keep the raw polarity. If the chosen
axis is not reported, the script prints the axes it did see and the matching
`--axis-x` / `--axis-theta` to pass.

Two backends:

* **js** (`/dev/input/js*`) — used automatically when present. Usually
  world-readable, no group change needed.
* **evdev** (`/dev/input/event*`) — needed for Bluetooth controllers such as a
  Nintendo Joy-Con. The user must be able to read the event node. Either add
  the user to the `input` group (then log out/in), or add a udev rule:

  ```bash
  echo 'SUBSYSTEM=="input", ENV{ID_INPUT_JOYSTICK}=="1", MODE="0660", GROUP="plugdev"' \
    | sudo tee /etc/udev/rules.d/99-xlerobot-joystick.rules
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```

Axis centres are learned at startup, so a trigger that rests at −1 does not
drive the base. If the reader thread dies (controller unplugged) the script
sends a stop instead of repeating the last command.

Pairing a Bluetooth Joy-Con:

```bash
bluetoothctl
> scan on
> pair <MAC>
> trust <MAC>
> connect <MAC>
```

After that, `teleop_joy.py --connect` reconnects both pads in one step. A
Joy-Con that has gone to sleep still has to be woken by pressing a button on
it; BlueZ cannot wake it, and reports `br-connection-create-socket` until then.

## 23. Official Joy-Con teleop (arms + head + base)

`XLeRobot/software/examples/7_xlerobot_2wheels_teleop_joycon.py` is the
upstream full-body Joy-Con teleop. Run it through the launcher so this robot's
geometry and ports are used and the upstream bus-overload bugs are worked
around:

```bash
# 1. one-time system setup (needs root)
sudo apt install -y libhidapi-hidraw0
sudo tee /etc/udev/rules.d/70-joycon.rules >/dev/null <<'RULE'
SUBSYSTEM=="hidraw", ATTRS{modalias}=="hid:b0005*v0000057Ep00002006", MODE="0666", TAG+="uaccess"
SUBSYSTEM=="hidraw", ATTRS{modalias}=="hid:b0005*v0000057Ep00002007", MODE="0666", TAG+="uaccess"
SUBSYSTEM=="hidraw", ATTRS{modalias}=="hid:b0005*v0000057Ep00002009", MODE="0666", TAG+="uaccess"
RULE
sudo udevadm control --reload-rules && sudo udevadm trigger
# 2. python side: the ctypes build, not the hidapi wheel (USB backend only)
uv pip install --python .venv-robot/bin/python hid PyGLM scipy
```

Then capture the arm home pose **while `robot_api` is still running** (this is
a read-only pose save; it does not move the arms):

```bash
curl -s -X POST http://127.0.0.1:8090/arm/poses/home
curl -s http://127.0.0.1:8090/arm/state      # verify both arms answered
python3 -m json.tool data/poses/home.json
```

Only then stop `robot_api` (and its supervisor) so the official teleop can own
the serial ports:

```bash
bash scripts/stop_demo.sh                   # stops the supervised stack
pgrep -af robot_api.py || echo 'ports free'
.venv-robot/bin/python scripts/teleop_joycon_official.py --check-only
.venv-robot/bin/python scripts/teleop_joycon_official.py --preflight
# Stage 1: base/head only, arms suppressed
.venv-robot/bin/python scripts/teleop_joycon_official.py --fps 20 --no-arm-drive
# Stage 2: full body once stage 1 is clean
.venv-robot/bin/python scripts/teleop_joycon_official.py --fps 20
```

`data/poses/home.json` is in git's `data/` exclusion; `home.raw.json` is a
raw backup. The working file is clamped to the robot_api joint ranges.

The head does **not** use `data/poses/home.json`: its home is the measured
eye-level pose from `config.yaml` (`navigation.head_pan` / `head_tilt`,
currently `0.0` / `92.2`). The 2026-12-11 re-measurement moved the head-tilt
calibration range from `1688..3145` to `2638..4095` (backup:
`~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels/xlerobot.json.bak-20261211-head-tilt`);
raw `4038` now reads as normalized `92.176`. Using the pose at connect as head home latched a
bad `tilt=-100` as "correct"; startup now ramps the head to the configured
pose instead. `POST /head {"center": true}` and the launcher's
`--reset-target zero` also use the eye-level pose; calibration midpoint `0`
points at the table on this build. If `head_motor_2` is hot (the bus probe has
seen 71 °C), pass `--no-head-drive` and let it cool before moving the head.
A tilt reading of `-100` is outside the configured `[-98, 98]` hard limit and
rapid reheating under command indicates a mechanical stall/limit; support the
head and inspect the bracket/cable before trying again.

Control map (official):

| Input | Action |
|---|---|
| right Y / A | forward / backward (ramped) |
| right X / B | turn left / right (ramped) |
| right stick | right arm end-effector X/Z and Y |
| right R / stick click | right arm Z up / down |
| right ZR | toggle + ramp the right gripper |
| left stick | left arm end-effector |
| left L / stick click | left arm Z up / down |
| left ZL | toggle + ramp the left gripper |
| left d-pad | head tilt (up/down) and pan (left/right) |
| right ＋ | ramp both arms and head back to home (default) |

Two upstream issues the launcher patches without editing the example:

1. The loop imports `precise_sleep` and accepts `--fps` but never calls either,
   so it spins at ~50 Hz. The launcher paces it through `log_rerun_data`
   (the last call in the loop) at `--fps`, default 20.
2. Each iteration calls `get_observation()` four times and `send_action()`
   reads three more, i.e. ~15 sync reads on a bus with eight motors. At 20 Hz
   bus1 (left arm + head) stopped answering after 1-2 minutes
   (`ConnectionError: no status packet`). The launcher serves all four calls
   from one snapshot per iteration, bringing it down to ~6 reads like
   `robot_api.py`.
3. Startup and the reset button called `move_to_zero_position()`, which set all
   arm joints to calibration zero in **one unclamped step** and closed both
   grippers instantly. The launcher now holds the current pose at startup,
   aligns neutral joystick input to the saved home pose, ramps reset over
   multiple ticks, clamps each tick, and stops the wheels on reset.

The left Joy-Con's gyro also drifts while resting (observed ~1.3 rad over
20 s). The launcher therefore keeps the captured pose while all stick axes are
centred; the upstream gyro/IK path only runs while a stick is deliberately
moved. If a pad is left resting on an unstable surface, expect the wrist to
respond to that motion.

Startup now ramps both arms to the saved home by default. This fixes the
"two zero poses are different" bug: the upstream calibration-zero is per-motor
and physically asymmetric, so holding an arbitrary current pose or using the
raw zero target gave different arm shapes. `--hold-at-start` keeps the current
pose instead. Neutral detection uses raw Joy-Con stick/button values, so a
resting pad's gyro drift cannot move the wrist.

Useful switches: `--reset-target {home,hold,zero}` (default `home`),
`--no-home-offset`, `--hold-at-start`, `--max-step N`, `--no-arm-drive`.
For rollback to upstream behaviour use
`--no-home-offset --reset-target zero --max-step 100 --hold-at-start`.

`--preflight` opens both Joy-Cons, runs the gyro calibration and prints pose
and buttons without connecting to the robot.

Note: the official teleop and `robot_api.py` both need exclusive access to
`/dev/xlerobot_serial_a|b`, so the health station and voice robot commands are
unavailable while it runs. Restart `robot_api.py` afterwards:

```bash
nohup .venv-robot/bin/python scripts/robot_api.py --port 8090 \
  > /tmp/opencode/robot_api.log 2>&1 & echo $! > /tmp/opencode/robot_api.pid
```

## 24. Laptop screen as the robot's face

The laptop is bolted to the cart and faces the user, so it doubles as the
robot's face — no extra screen and no HDMI cable.

```bash
DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority \
  .venv/bin/python scripts/face_display.py --monitor 1
```

`--monitor N` picks the Nth `xrandr` output (1 = the laptop panel, 2 = the
external monitor). `--windowed` is for testing, `--debug` prints the emotion
name on screen, `--list-monitors` prints the layout.

The face is a plain Tk canvas: two eyes with pupils and highlights, brows, a
parametric mouth, breathing, random blinks, and lip-sync to the TTS wav
(RMS envelope at 50 Hz). It costs almost no CPU and runs at 30 fps.

Emotions: `neutral happy surprised sad concerned listening thinking sleepy`.
Each has eye openness, brow offset, mouth curve, mouth openness and pupil
scale, blended by `intensity`.

HTTP control (default port 8086):

| Endpoint | Body | Effect |
|---|---|---|
| `GET /state` | — | current emotion, mouth level, look |
| `POST /emotion` | `{"emotion":"happy","intensity":0.8,"hold":3}` | show an emotion, then fall back |
| `POST /say` | `{"audio":"reply_xxx.wav","emotion":"happy"}` | lip-sync that wav |
| `POST /say` | `{"duration":2.5}` | open the mouth for N seconds |
| `POST /look` | `{"dx":0.2,"dy":-0.1}` | move the pupils |
| `POST /blink` | — | blink once |

`scripts/face_client.py` is a best-effort client: if the face is not running
every call is a no-op and the robot still talks.

Wiring that is already in place:

- `voice_web.speech_file()` calls `face.say(wav, emotion=emotion_for(reply))`,
  so every spoken reply is lip-synced and leaves a matching expression.
- `voice_auto_web.py` sets `listening` when VAD detects speech and `thinking`
  while the ASR/LLM turn runs.

## 25. Tool-calling brain and measured moves

Phase A of the omni-agent plan: the keyword intent table is no longer the
router. `scripts/agent_brain.py` makes **one DeepSeek function-calling turn**
per utterance. The model either calls a robot tool or answers in prose, so
"聊天还是控车" and the wording come from the same context.

Tools exposed to the model:

| Tool | Args | Maps to |
|---|---|---|
| `stop_robot` | — | `POST /command {"intent":"stop"}` |
| `move_robot` | `forward_m`, `turn_deg` | `POST /move` |
| `come_here` | — | `POST /command {"intent":"come"}` |
| `look_at_me` | — | `POST /command {"intent":"look"}` |
| `report_status` | — | `POST /command {"intent":"report"}` |

`forward_m` is positive forward, `turn_deg` is positive left. "往前走三十厘米"
becomes `{"forward_m": 0.3}` instead of being flattened to a fixed-duration
`forward`, and "左转九十度" becomes `{"turn_deg": 90}`.

```bash
curl -X POST 127.0.0.1:8090/move \
  -H 'Content-Type: application/json' -d '{"forward_m":0.3,"turn_deg":0}'
```

`_move_relative()` turns first (20 deg/s), then drives (0.20 m/s forward,
0.16 m/s back), clipped to 2 m and 180 deg. There is no trustworthy odometry,
so distance is duration at a fixed speed; treat it as "about 30 cm".

Safety and robustness rules that live in code, not in the prompt:

1. **Emergency and crisis wording** is answered from the rule table and never
   goes through the model.
2. **"停下" is a hard keyword stop**: `map_intent(text) == "stop"` runs before
   the model, so a chatty model can never talk instead of stopping.
3. **Misfire guard**: if the model calls `move_robot` / `come_here` /
   `look_at_me` on a sentence with no motion words, the turn is re-asked with
   tools disabled. Without this, "我今天睡不好" once became a `move_robot`.
4. **No false success**: when `robot_api` returns an error the reply is
   "我这边连不上机器人，请检查电源和串口", never "好的，已停止".

Long-term memory lives in the `facts` table of `data/chat/chat.db`
(`key`, `value`, `updated_at`). After each user turn a background thread asks
the model for durable facts (称呼、年龄、慢病、用药、家人) and upserts them; at
most 12 are injected into the system prompt, and the table keeps 36 rows.
Extraction never blocks the spoken reply.

```bash
sqlite3 data/chat/chat.db 'select key,value from facts'
```

Fallback chain when the LLM is unreachable: keyword table -> rule-based
companion (`fallback_chat`). The service keeps talking offline.

## 26. Barge-in (interrupt the robot) and vision in the chat context

### Echo cancellation (system config, done once)

The robot has to hear you while its own speaker is talking, otherwise it can
never be interrupted. That needs acoustic echo cancellation:

```bash
mkdir -p ~/.config/pipewire/pipewire.conf.d
cat > ~/.config/pipewire/pipewire.conf.d/90-echo-cancel.conf <<'CONF'
context.modules = [
    { name = libpipewire-module-echo-cancel
      args = {
          library.name = aec/libspa-aec-webrtc
          source.props = {
              node.name = "echo-cancel-source"
              node.description = "Echo-cancelled microphone"
          }
          sink.props = {
              node.name = "echo-cancel-sink"
              node.description = "Echo-cancel reference sink"
          }
      }
    }
]
CONF
systemctl --user restart pipewire wireplumber
wpctl status | sed -n '/Audio/,/Video/p'
```

The module `libpipewire-module-echo-cancel` (PipeWire 1.0.5 here) creates a
virtual source + sink and they become the defaults, so `arecord -D default`
and `aplay -D default` already go through it.

Measured on this laptop, playing a TTS wav while recording both sources:

| Recording source | RMS during playback |
|---|---|
| raw microphone | 0.73 |
| echo-cancelled source | 0.015 |

That is ~34 dB of suppression, enough for the VAD to ignore our own voice.

Undo with `rm ~/.config/pipewire/pipewire.conf.d/90-echo-cancel.conf` and
restarting PipeWire again.

### Barge-in

`voice_auto_web.play_audio()` now starts `aplay` with `Popen` and keeps the
listener thread alive. While the robot speaks the VAD runs at 0.60 and needs
four consecutive frames (~128 ms) before it terminates playback, logs
`barge-in: stopped playback` and starts collecting the user's speech. The
post-playback guard drops from 2.0 s to 0.4 s, and is skipped entirely after a
barge-in so the first syllable is not lost.

### Vision in the chat context

`scripts/vision_context.py` fetches `/snapshot/head_npz` (colour + depth +
intrinsics in one request), finds a face with a Haar cascade and reports it as
one sentence:

```
看到一个人，距离约1.1米，在画面中间
画面里有一个人，但背对或侧对着机器人，看不到正脸
画面里没有看到正脸
```

Two physical filters keep the cascade honest, because it otherwise fires on
bright wall patches:

* **metric face width** — width = `face_px * depth / fx` must be 0.10–0.30 m;
* **exposure** — a "face" with mean intensity > 245 is a light source.

The sentence is injected as a system message every turn, so the model can
answer "你看我气色怎么样" with what the camera actually sees instead of
"I have no camera". A single call costs ~230 ms and is cached for 1.2 s.

```bash
.venv/bin/python scripts/vision_context.py     # dump state + sentence + latency
```

## 27. Motor IDs on this robot (for scanning)

Worth writing down because a scan of "1-8" looks like missing motors when it
is only the wrong range:

| Bus | Port | IDs |
|---|---|---|
| bus1 | `/dev/xlerobot_serial_b` (USB serial `5B8E114819`) | 1–6 left arm, 7–8 head pan/tilt |
| bus2 | `/dev/xlerobot_serial_a` (USB serial `5B14030560`) | 1–6 right arm, **9–10 wheels** |

The wheels are 9 and 10 (`config_xlerobot_2wheels.py`), not 7 and 8, so scan
1–10 on bus2:

```bash
timeout 90 .venv-robot/bin/python - <<'PY'
from lerobot.motors.feetech import FeetechMotorsBus
from lerobot.motors import Motor, MotorNormMode
motors = {i: Motor(i, "sts3215", MotorNormMode.DEGREES) for i in range(1, 11)}
for port in ("/dev/xlerobot_serial_a", "/dev/xlerobot_serial_b"):
    bus = FeetechMotorsBus(port=port, motors=motors)
    found = {}
    try:
        bus.connect(handshake=False)
        for i in range(1, 11):
            try:
                if bus.ping(i):
                    found[i] = True
            except Exception:
                pass
    finally:
        try:
            bus.disconnect()
        except Exception:
            pass
    print(port, sorted(found))
PY
```

Verified on 2026-11-15 after power-on: bus_a `[1,2,3,4,5,6,9,10]`,
bus_b `[1..8]`. A `/move` of 8 cm forward/back and a 15 deg left turn both
reported "已停稳", and the voice path "往前走十厘米" drove the base through
`move_robot{"forward_m":0.1}`.

## 28. The whole companion demo on one command

```bash
./scripts/start_demo.sh     # start everything
./scripts/stop_demo.sh      # stop everything
```

| Service | Port | What you get |
|---|---|---|
| `camera_web.py` | 8080 | web page with four live streams: head, left, right, head depth |
| `voice_auto_web.py` | 8082 | always-on voice, chat, face lip-sync |
| `health_station_web.py` | 8084 | gait capture and reports |
| `robot_api.py` | 8090 | base / head / arms |
| `face_display.py` | 8086 | a full-screen face on the monitor chosen by `face.monitor` |
| `head_track.py` | — | turns the head to keep your face centred |

Open `http://127.0.0.1:8080/` in a browser to watch the video.  By default the
face owns the laptop panel (`face.monitor: 1`), so use the second monitor
(DP-1) for the browser.  To put the face on the external monitor instead, set
`face.monitor: 2` in `config.yaml` and restart the stack; check the numbering
with `.venv/bin/python scripts/face_display.py --list-monitors`.

The face window has no title bar, so it draws its own three controls in the
top-right corner, in title-bar order:

| Control | What it does |
|---|---|
| `−` minimize | hides the face and leaves a small face in the corner of the same monitor; tap it to restore |
| `□` maximize / restore | toggles between the whole monitor and a centred 60 % window |
| `✕` close | stops the display; the supervisor leaves it closed until you ask for it back |

`Esc` also closes.  To bring a closed face back without touching the rest of
the stack:

```bash
./scripts/start_demo.sh --face      # SIGHUP to the supervisor, face only
curl -s -X POST http://127.0.0.1:8086/window -H 'Content-Type: application/json' \
     -d '{"state":"full"}'          # same actions over HTTP: full|windowed|hidden|toggle
curl -s http://127.0.0.1:8086/window   # current state and monitor geometry
```

### Agent prompt and model settings

Open `http://127.0.0.1:8082/` and expand **智能体设置** to change the
robot's name, additional prompt, temperature, output token limit, history
message count, and request timeout. Save applies to the next conversation
without restarting. **恢复默认** resets these settings. Overrides are stored
in `data/agent/settings.json`; credentials stay in `~/.config/xlerobot/llm.env`.
The existing safety and tool instructions remain in the assembled prompt;
prompt instructions are not a substitute for the robot API's motion checks.

Under **LLM 设置**, Volcengine Ark uses the OpenAI-compatible base URL
`https://ark.cn-beijing.volces.com/api/v3`, an Ark API key, and a model ID or
inference endpoint ID copied from the Ark console. A speech-service key is
not interchangeable with an Ark chat key. Leave the key field blank to keep
the current credential. Connection settings alone do not establish tool-call
compatibility; verify that separately before using a new model for robot control.

### Head tracking

`head_track.py` closes the loop on **pixels**, not motor angles:

1. `vision_context.state_fast()` gives the face box (~50 ms, no HOG, 0.2 s cache).
2. The box centre offset becomes `dpan` / `dtilt` (deadband 6% of the image,
   steps clipped to 9 / 6, at most one command every 0.18 s so a stale frame
   cannot overshoot).
3. robot_api `/head` moves the servos; the next frame measures the result.

No calibration is needed and the direction signs are self-correcting: if the
pixel error grows three steps in a row, `PAN_SIGN` / `TILT_SIGN` flip.

Extras:

* a smile in the camera is mirrored as a `happy` face for 4 s;
* after 5 s without a face it sweeps ±7 units at a time to look for you.

```bash
.venv/bin/python scripts/head_track.py --verbose   # print face position + pan/tilt
.venv/bin/python scripts/head_track.py --no-face   # head only, do not touch the face
```

Measured on 2026-11-15: starting at pan +9 with the face at x=78 (far left),
the loop walked the face to x=290 (centre) in about 3 s and then held it with
`offset=-0.04`, i.e. inside the deadband.

Base following is deliberately **not** part of `head_track.py`: driving while
someone is talking to the robot needs the health station's distance safety
(0.85 m minimum, hard stop 0.60 m), so it stays in that code path.

## 29. Base following (`--follow`)

The head tracker can also drive the base, so the robot follows you around and
keeps its head on you at the same time:

```bash
.venv/bin/python scripts/head_track.py --follow               # hold 1.0 m
.venv/bin/python scripts/head_track.py --follow --standoff 1.2
.venv/bin/python scripts/head_track.py --follow --verbose     # print the loop
```

`scripts/start_demo.sh` starts it with `--follow` by default; use
`FOLLOW=0 ./scripts/start_demo.sh` for head-only tracking.

### Two loops that cannot fight

| Loop | Input | Output | Gain |
|---|---|---|---|
| distance | face depth (median of 5, jump gate 0.70 m) | forward speed | 0.35, clamped ±0.26 / −0.16 m/s |
| turning | **head pan** | base theta | 0.55, clamped ±12 deg/s |

Turning is driven by the head angle, not by the pixel offset: the head keeps
the face centred for small movements and the base only turns once the head has
used 42 of its 98 units of travel. Two controllers on the same pixel error
would otherwise push against each other.

The base does **not** turn while the head is sweeping to look for you — `pan`
is then a search position, not an error, and turning on it spun the robot
around the room during the first test. `update(..., seen=False)` holds theta
at zero.

### Distance safety (enforced in code, not in the prompt)

| Rule | Value | Why |
|---|---|---|
| never drive forward below | 0.85 m | cannot walk into the person |
| back off | below 0.55 m for 0.6 s | being walked into, not someone leaning in |
| deadband | 0.15 m | no hunting around the setpoint |
| max forward / back | 0.26 / 0.16 m/s | slower than walking |
| depth jump gate | 0.70 m in one frame | a different bright box is not the person |
| person lost | x = 0, theta = 0 | never creep forward blind |

### The follow latch, and why it exists

`/velocity` has a 0.6 s lease, which stops the base if the client dies. That is
not enough for a *live* client: a voice "停下" would be overridden 100 ms later
by the next control step. So `robot_api` has an explicit follow mode:

```
POST /follow {"on": true|false}      # required by /velocity
POST /follow/heartbeat               # client liveness, once a second
```

* `/velocity` returns **409** unless follow mode is on;
* `/command {"intent":"stop"}` and `/estop` switch follow mode **off**;
* `/status` reports `follow` (the latch) and `follow_client` (a heartbeat in
  the last 3 s), so the voice side can tell "follow is on" from "something is
  actually following".

`head_track.py` re-reads the latch every second, so a stop pauses it and a
later "跟着我" resumes it without restarting the process.

### Voice control

| You say | What happens |
|---|---|
| 跟着我 / 跟我走 / 跟着我走 | follow mode on, replies "好的，我跟着您，保持一米左右。" |
| 别跟着我了 / 不用跟了 | follow mode off, replies "好，我不跟了。" |
| 停下 | stop command, which also revokes follow mode |

Both directions are handled **in code** (`FOLLOW_ON_WORDS` / `FOLLOW_OFF_WORDS`
in `voice_web.py`), not left to the model, for the same reason "停下" is:

* a chat answer to "别跟着我了" left the base following while the robot said
  it had stopped — a false claim about motion;
* a chat answer to "跟着我" said "好，跟上了" with the latch still off.

The on-rule only fires for **short** sentences (≤ 8 characters), so "我孙子跟着我去公园"
stays a chat turn.

If follow mode is on but no follower is heartbeating (head_track not running),
the reply says so instead of promising to follow.

### Measured on 2026-11-16

* distance loop unit test: `d=2.00 → +0.260 m/s`, `1.20 → +0.070`,
  `1.10/1.00/0.90 → 0`, `0.80 → −0.070`, `0.60 → −0.140`;
* turn cascade: `pan ±43 → ∓0.55 deg/s`, `pan ±98 → ∓12.0 deg/s`, dead inside ±42;
* back-off debounce: 0.6 s at zero before reversing;
* live run with the person at 0.59 m: `x=-0.14 m/s` until 0.66 m, then a voice
  stop paused follow (`head_track: follow paused by a stop command`);
* `/velocity` without follow → 409; after `/command stop` → 409 again.

### Limitations

* no rear sensor: backing off can reverse into something behind the robot, so
  keep 0.5 m clear behind it;
* following needs the face visible — if you turn away it holds still rather
  than guessing;
* depth comes from the face, so a very close face (< 0.4 m) is unreliable;
* the base is two-wheel differential with no odometry in this loop: distance is
  closed on the camera, not on wheel counts.

## 30. Camera identity: by-path, not `/dev/videoN`

On 2026-11-16 the web view showed the laptop webcam as `right` and nothing at
all as `left`. Nothing in the code had changed — the device indices had.

`/dev/videoN` is assigned in enumeration order. Re-plugging a wrist camera, or
the D455 re-enumerating after a reset, shifts every index after it. The day it
broke, the mapping was:

| Role | Before | That day |
|---|---|---|
| left wrist | `/dev/video2` | `/dev/video8` → later `/dev/video3` |
| right wrist | `/dev/video0` | `/dev/video10` |
| laptop webcam | `/dev/video4` | `/dev/video0` ← silently became "right" |

Both wrist cameras are the same Sonix `USB2.0_CAM1` unit with the same
`ID_SERIAL`, so `by-id` cannot tell them apart either. The only stable identity
is the **USB port** they are plugged into:

```text
1.2 -> left wrist     2.2 -> right wrist     (verified, see below)
3   -> D455 head (accessed by serial, not by node)
```

### Which port is which arm

Do not trust the silkscreen. Prove it:

```bash
fuser -k 8090/tcp                      # robot_api owns the serial bus
.venv-robot/bin/python scripts/identify_wrist_cameras.py
```

The script captures both wrist cameras, swings `left_arm_shoulder_pan` by 6
units, captures again, and prints the mean absolute pixel difference. The
camera on the moved arm changes much more (measured 51.5 vs 22.8). It restores
the arm position and disconnects. Frames are written to
`/tmp/opencode/ident_{a,b}_{before,after}.jpg` if you want to look.

### The fix

`scripts/camera_web.py` and the LeRobot plugin config now resolve the port:

```python
WRIST_PATHS = {
    "left":  ["/dev/xlerobot_cam_left",
              "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:1.2:1.0-video-index0"],
    "right": ["/dev/xlerobot_cam_right",
              "/dev/v4l/by-path/pci-0000:00:14.0-usb-0:2.2:1.0-video-index0"],
}
```

* there is **no `/dev/videoN` fallback**: a wrong camera is worse than a visible
  503, and the fallback is exactly what put the laptop webcam in the wrist view;
* `CAM_LEFT` / `CAM_RIGHT` environment variables override the path;
* the plugin change is `patches/0003-stable-wrist-camera-paths.patch`
  (re-apply with `./scripts/apply_xlerobot_patches.sh`).

Optional, nicer names — the code does not need it, but it is easier to type:

```bash
sudo cp scripts/udev/99-xlerobot-cameras.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=video4linux
```

### The D455 wedge

While debugging the mapping the head camera also returned 503. The tell was

```text
RuntimeError: xioctl(VIDIOC_S_FMT) failed, errno=5 Last Error: Input/output error
```

with **no process holding** `/dev/video12`–`17`. That is the firmware, not a
permission problem. Recover with:

```bash
.venv-robot/bin/python - <<'PY'
import pyrealsense2 as rs, time
for d in rs.context().query_devices():
    d.hardware_reset()
    print("reset", d.get_info(rs.camera_info.serial_number))
time.sleep(8)
PY
```

Then restart whatever owned the camera. The reset re-enumerates the whole USB
bus, so wrist indices move again — which is the reason for §30 in the first
place.

### Check

```bash
for p in head left right head_depth; do
  curl -s -m 8 -o /tmp/opencode/$p.jpg -w "$p %{http_code}\n" \
    http://127.0.0.1:8080/snapshot/$p
done
```

All four must be 200, and `left`/`right` must show the two grippers, not the
room from the laptop lid.

### One head controller at a time

The head has three possible drivers and they do not negotiate:

| Driver | When |
|---|---|
| `scripts/head_track.py` | companion demo (face tracking + smile mirror) |
| health page **头部跟随** toggle | gait capture, aim loop, idle framing |
| `/head` commands | teleop, voice, `test_head.py` |

On 2026-11-16 the health page's toggle had been left on. Its idle loop kept
pulling the head toward the subject's torso every ~0.5 s, so every manual
`/head` command was undone within a second — it looked exactly like a broken
servo: command `dtilt -8`, the head moves 8 units, then drifts back over 1 s.

Symptoms if two controllers run:

```text
POST /head every ~0.5 s in /tmp/opencode/robot_api.log
the head returns to a pose you did not command, pan and tilt both
GET /api/status on 8084 shows "track": true
```

Turn the health page's toggle off (`POST /api/track {"on": false}`) before
starting `head_track.py`. The toggle no longer calls `/head {"center": true}`
when switched off: that ramp goes to the calibration midpoint, which on this
build points at the table, so switching tracking off used to leave the robot
staring at the desk.

### The tilt guard

The Haar cascade fires on desk clutter (a phone, a white box, the dark
monitor), and the metric face-width filter passes some of them. Left alone,
the tilt loop walked the head down until the camera was staring at the table
and held it there — the "head camera is not good" symptom.

`head_track.py` now bounds tracking to `REST_SPAN = 25` normalized units
around the pose the process was **launched** in, and returns the tilt to that
pose whenever no face is visible. Launch it with the head at eye level
(`tilt ≈ 92.2` on this build after the 2026-12-11 recalibration):

```bash
# with nothing else driving the head:
curl -X POST localhost:8090/head -H 'Content-Type: application/json' \
     -d '{"pan":0,"tilt":92.2}'
.venv/bin/python scripts/head_track.py            # head only
.venv/bin/python scripts/head_track.py --follow   # + base (turns the latch on)
```

On exit (including `pkill`, i.e. SIGTERM) it walks back to the launch pose
instead of calling `center`, which would redefine "forward" as wherever the
head happened to be.
