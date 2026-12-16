# Fresh clone setup

This is the minimum setup for another computer to clone this repository and run the project.

## 1. Clone this project and the upstream XLeRobot dependency

This repository intentionally ignores `XLeRobot/` because the upstream project is large. A fresh clone must fetch it separately:

```bash
git clone https://github.com/GeniusORC/xlerobot20261110.git
cd xlerobot20261110

# Upstream XLeRobot plugins/examples used by scripts/robot_api.py and
# scripts/teleop_joycon_official.py.
git clone https://github.com/Vector-Wangel/XLeRobot.git XLeRobot
```

If your local `XLeRobot/` is already present, do not clone into it; just update it.

## 2. System dependencies

This project was developed on Ubuntu 24.04.

Required for the robot venv and offline gate:

```bash
sudo apt update
sudo apt install -y python3-venv python3-pip git curl
curl -LsSf https://astral.sh/uv/install.sh | sh
```

Required for navigation / perception:

```bash
# ROS 2 Jazzy, Nav2, RTAB-Map, RealSense ROS driver, LibreRealSense.
# Follow the standard Ubuntu 24.04 ROS 2 Jazzy installation.
sudo apt install -y ros-jazzy-nav2-bringup ros-jazzy-rtabmap-ros \
  ros-jazzy-realsense2-camera libhidapi-hidraw0
```

Source ROS in each shell:

```bash
source /opt/ros/jazzy/setup.bash
```

## 3. Python environments

Main robot environment (LeRobot 0.6.1):

```bash
uv venv --python 3.12 .venv-robot
uv pip install --python .venv-robot/bin/python -r requirements-robot.txt
uv pip install --python .venv-robot/bin/python -e \
  XLeRobot/software/plugins/xlerobot_model --no-deps
uv pip install --python .venv-robot/bin/python -e \
  XLeRobot/software/plugins/lerobot_robot_xlerobot_2wheels --no-deps
```

Offline test / voice environment:

```bash
uv venv --python 3.11 .venv
uv pip install --python .venv/bin/python -r requirements-voice.txt
```

Optional LeRobot 0.7 compatibility test:

```bash
uv venv --python 3.12 .venv-robot07
uv pip install --python .venv-robot07/bin/python -r requirements-robot07.txt
uv pip install --python .venv-robot07/bin/python -e \
  XLeRobot/software/plugins/xlerobot_model --no-deps
uv pip install --python .venv-robot07/bin/python -e \
  XLeRobot/software/plugins/lerobot_robot_xlerobot_2wheels --no-deps
```

## 4. Hardware setup

The repository does not contain live data, venvs, RTAB-Map databases, or the D455 camera.

For the physical robot:

- Two CH343 USB serial adapters with udev symlinks:
  - `/dev/xlerobot_serial_a`
  - `/dev/xlerobot_serial_b`
- D455 connected on USB 3 for navigation
- 12 V servo rail on
- User must be beside the robot with physical e-stop available

Create the Joy-Con udev rule if using Joy-Con teleop:

```bash
sudo tee /etc/udev/rules.d/70-joycon.rules >/dev/null <<'RULE'
KERNEL=="hidraw*", ATTRS{idVendor}=="057e", MODE="0666", TAG+="uaccess"
RULE
sudo udevadm control --reload-rules
sudo udevadm trigger
```

## 5. Offline gate before touching the robot

```bash
./scripts/check.sh
```

Expected: `ALL PASS`.

If this fails, do not start the robot.

## 6. Start the real robot

Main API:

```bash
./scripts/start_demo.sh
```

Navigation-only API:

```bash
./scripts/start_demo.sh --nav
```

Check:

```bash
curl -s http://127.0.0.1:8090/status
```

Expected: `connected=true`, `nav=false`, `x_vel=0`, `theta_vel=0`.

## 7. Joy-Con teleop

First capture the arm home pose while `robot_api` is running:

```bash
curl -s -X POST http://127.0.0.1:8090/arm/poses/home
```

Then stop `robot_api` and start the official teleop launcher:

```bash
bash scripts/stop_demo.sh
.venv-robot/bin/python scripts/teleop_joycon_official.py --check-only
.venv-robot/bin/python scripts/teleop_joycon_official.py --preflight
.venv-robot/bin/python scripts/teleop_joycon_official.py --fps 20 --no-head-drive
```

Use `--no-head-drive` while head motor 2 is warm or under inspection.

## 8. What is intentionally not in GitHub

- `.venv*`
- `XLeRobot/` upstream tree
- `data/` runtime data and RTAB-Map databases
- local calibration backup under `~/.cache/huggingface/lerobot/`
- `.codebuddy/`
- large raw logs such as `docs/evidence/nav2_finish_20261208/loc_goalstability.log`

Experiment design, results, and small evidence files are in `docs/experiments/` and `docs/evidence/`.
