# Transferring local data to another computer

Code and documentation are in GitHub:

```bash
git clone https://github.com/GeniusORC/xlerobot20261110.git
cd xlerobot20261110
git clone https://github.com/Vector-Wangel/XLeRobot.git XLeRobot
```

Runtime data is intentionally **not** in Git. Use the portable backup archives or copy these paths manually.

## What to copy

### 1. Project runtime data

From the old computer:

```text
/home/adminchen/Documents/xlerobot/data/
```

This includes:

- `data/experiments/` — archived experiment raw data and ROS bags
- `data/poses/home.json` — current arm home pose
- `data/poses/home.raw.json` — raw home pose backup
- `data/logs/` — robot_api / service logs
- `data/audio/`, `data/health/`, screenshots, captures

On the new computer, copy it to:

```text
<repo>/data/
```

### 2. RTAB-Map databases

From:

```text
/home/adminchen/.ros/*.db
```

On the new computer, copy to:

```text
~/.ros/
```

Important maps:

```text
xlerobot_nav_lap4_20261208.db                 61 MB  one map with real loop closures
xlerobot_nav_corridor2_20261209.db           130 MB  current corridor map, 0 accepted loop closures
xlerobot_nav_corridor_before_room_20261209.db 61 MB  corridor backup
xlerobot_nav_room_20261209.db                 31 MB  room map, invalid after moving the robot
```

Do not open a live RTAB-Map database while another RTAB-Map process is writing it.

### 3. LeRobot calibration

From:

```text
~/.cache/huggingface/lerobot/calibration/robots/xlerobot_2wheels/
```

Copy both files:

```text
xlerobot.json
xlerobot.json.bak-20261211-head-tilt
```

to the same path on the new computer.

The 2026-12-11 head-tilt recalibration is included in `xlerobot.json`:

```text
head_motor_2 range_min = 2638
head_motor_2 range_max = 4095
```

Raw head tilt `4038` represents the measured eye-level pose. The backup file is the pre-recalibration version.

### 4. Upstream XLeRobot dependency

The upstream dependency can be cloned:

```bash
git clone https://github.com/Vector-Wangel/XLeRobot.git XLeRobot
```

If the archive includes `XLeRobot/`, extract it to the repository root and skip the clone.

## After restoring

Run:

```bash
cd <repo>
./scripts/check.sh
curl -s http://127.0.0.1:8090/status
```

Do not start motion until:

```text
connected = true
x_vel = 0
theta_vel = 0
bus_health shows the expected servo count
```

## Secrets

`~/.config/xlerobot/llm.env` is intentionally excluded because it may contain API keys. Copy it manually only if needed, and keep it `chmod 600`.
