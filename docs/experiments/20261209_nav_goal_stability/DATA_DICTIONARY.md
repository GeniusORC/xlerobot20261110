# 数据字典（原始数据说明）

> 原始数据**不入 git**（体积原因），存放在：
> `data/experiments/20261209_nav_goal_stability/`（272 MB / 107 文件）
> 校验清单：`MANIFEST.sha256`（同目录，另有一份副本在本目录用于引用）

## 1. 目录结构

```
data/experiments/20261209_nav_goal_stability/
├── MANIFEST.sha256            # 107 个文件的 SHA256（按路径排序）
├── raw/                       # 2026-12-08 ~ 12-09 会话原始数据（原 /tmp/opencode/nav2_20261208）
│   ├── corridor2_map_20261209/    # 本次走廊建图 + 目标测试
│   ├── corridor_retest_20261209/  # 走廊定位模式复测（lap4 地图）
│   ├── goal_stability_20261209/   # 房间内 Nav2 目标测试（已废弃地图）
│   ├── goal_retry_20261209/       # 房间内右偏 30° 复测（失败）
│   ├── room_map_20261209/         # 房间建图尝试（墙距不足，中止）
│   ├── bag_lap3/ bag_lap4/        # rosbag2（mcap），12-08 环线
│   └── *.csv *.log                # 12-08 的 IMU / 轮计数 / 扫描 / Nav2 日志
└── maps/                      # 地图库副本（RTAB-Map SQLite）
    ├── xlerobot_nav_corridor2_20261209.db          # 本次走廊图（130 MB）
    ├── xlerobot_nav_room_20261209.db               # 房间图（31 MB，搬车后作废）
    └── xlerobot_nav_corridor_before_room_20261209.db  # 走廊 lap4 活库备份（61 MB）
```

## 2. CSV 格式

### 2.1 IMU 航向（`imu_heading.py` 输出）

文件：`imu_map.csv`、`imu_heading_goals.csv`、`imu_lap4_20261208.csv`、
`imu_finescan2_20261208.csv`、`imu_diag_20261208.csv`、`imu_scan.csv`

| 列 | 单位 | 说明 |
|---|---|---|
| `t_s` | s（Unix epoch） | 采样时刻 |
| `wx` `wy` `wz` | rad/s | D455 陀螺三轴原始角速度 |
| `yaw_rate` | rad/s | **= −wy**（相机平视，底座竖直轴即相机 y 轴，y 向下） |
| `heading_rad` | rad | 积分航向（累计，未去偏置） |
| `heading_deg` | deg | 同上，角度 |

注意：文件末尾可能有 `# end,<样本数>,bias=...,delta_heading=...` 注释行。
**偏置约 1.5% 尺度误差**，只用于短窗口相对变化（见 DESIGN §6.2）。

### 2.2 轮计数（`base_odom_sampler.py` 输出）

文件：`base_odom_lap3.csv`、`base_odom_lap4.csv`

| 列 | 单位 | 说明 |
|---|---|---|
| `t` | s（Unix epoch） | 采样时刻 |
| `left` `right` | counts（0–4095） | 左右轮 `Present_Position` 原始值 |

换算：`m_per_count = 2π·0.0635/4096 = 9.74e-5 m`。
前进时 **left 增、right 减**（两轮镜像安装）。

> **坑**：单次读取前后做差会因 4096 回绕而错（本次直行 1.0 m 实测
> `dL=-1911 dR=+1929`，朴素公式给出 `ds=-0.187 m`，实际为 1.0 m）。
> 必须用 `wheel_odom_math.unwrap_delta()` 逐 tick 解绕后累加。

### 2.3 目标复现记录器（本次自建，只读）

文件：`repro_100.csv`（修复前）、`repro_100_yaw035.csv`、`repro_100_xy015.csv`

| 列 | 单位 | 说明 |
|---|---|---|
| `t` | s（Unix epoch） | 10 Hz 定时器采样时刻 |
| `cmd_x` | m/s | `/cmd_vel`（collision_monitor 输出，bridge 实际执行）线速度 |
| `cmd_wz` | rad/s | `/cmd_vel` 角速度 |
| `nav_x` `nav_wz` | m/s, rad/s | `/cmd_vel_nav`（controller 原始输出，未过 collision monitor） |
| `plan_n` | 个 | `/plan` 路径位姿数 |
| `plan_len` | m | 路径总长 |
| `p0x` `p0y` `p1x` `p1y` | m（map） | 路径第 1、2 个位姿（用于算路径初始方向） |
| `px` `py` `pyaw` | m, m, deg | `map→base_link` 位姿（TF 实时读取） |

分析要点：
- 目标坐标需从对应 `*_goal.log` 的 `resolved map goal` 行读取
- 路径方向 = `atan2(p1y-p0y, p1x-p0x)`，与 `pyaw` 作差得相对角
- `plan_n` 降到 2–3、`plan_len` < 0.1 m 表示**末段路径退化**（本次 1.0 m 失控特征）

## 3. 日志格式

| 文件 | 生产者 | 关键内容 |
|---|---|---|
| `scan30.log` / `finescan10*.log` | `scan360.py` | 每行 `<方位 deg>  <净空 m>`；`clear > 6.0 m` 表示量程内无点；末尾 `sweep done: <积分角度>` |
| `straight_1m_test.log` | 直行对照脚本 | `pre/post counts`、`dL/dR`、`lap_map ds/heading` |
| `nav2.log` / `nav2_after_rpp.log` / `nav2_yaw035.log` / `nav2_xy015.log` | Nav2 | 生命周期、`Passing new path`、`detected collision ahead`、`Failed to make progress`、`Running spin`、`Goal succeeded/canceled` |
| `guard.log` / `guard_fixed.log` | `front_guard.py` | `obstacle at <m>, stopping the base` / `clear again (<m>)` |
| `bridge.log` / `bridge2.log` | `cmd_vel_bridge.py` | 限速参数、`robot_api refused /nav/velocity (409)`、退出 |
| `launch.log` / `loc*.log` / `loc_goalstability.log` | odom.launch | RTAB-Map `local map / WM` 节点数、`Loop closure detected`、`Rejected loop closure ... inliers a/b` |
| `imu*.log` | `imu_heading.py` | 订阅话题、输出路径、结束时 `delta_heading` |
| `repro_*_goal.log` | `send_goal.py` | 预检结果、`current pose`、`resolved map goal`、`result=...` |

## 4. rosbag

`raw/bag_lap3/`、`raw/bag_lap4/`：rosbag2（`metadata.yaml` + `*.mcap`），
对应 2026-12-08 的两次环线。回放：

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag play data/experiments/20261209_nav_goal_stability/raw/bag_lap4
```

## 5. 地图库

RTAB-Map SQLite。**不要在 RTAB-Map 写入时用 sqlite3 读活库**（会撞
`database is locked` 并导致 RTAB-Map FATAL，`scripts/nav/README.md` §8.5）。
离线分析请先 `cp` 副本。

```bash
cp <库>.db /tmp/check.db
python3 -c "
import sqlite3
c=sqlite3.connect('file:/tmp/check.db?mode=ro',uri=True)
print('integrity', c.execute('PRAGMA integrity_check').fetchone()[0])
print('nodes', c.execute('select count(*) from Node').fetchone()[0])
print('closures', c.execute('select count(*) from Link where type=1').fetchone()[0])
"
```

`scripts/nav/db_report.py` 给出回环清单与位姿距离口径（< 0.5 m 判「原地重访」）。

## 6. 已入 git 的小体积证据

`docs/evidence/nav2_finish_20261208/`（约 1.6 MB）：
`summary.txt`、`corridor2_retest_summary.txt`、`rootcause_100m_yaw_tolerance.txt`、
`repro_100*.csv`、`repro_100*_goal.log`、`straight_1m_test.log`、
`goal_0*.log`、`nav2*.log`、`guard.log`、`bridge*.log`、`imu_heading_goals.csv`。
