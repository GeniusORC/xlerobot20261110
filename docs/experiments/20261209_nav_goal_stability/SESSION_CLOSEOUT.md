# 会话收尾记录（2026-12-09）

> **关键前提**：本次实验所用的 **Intel RealSense D455 是借用设备**，现已不在位
> （`lsusb` 已无 RealSense）。没有 D455 就没有点云与陀螺，
> **所有依赖视觉的实验（导航建图/定位/costmap/护栏/健康站 3D）都无法复现**。
> 本文件记录归档状态、硬件溯源、被冻结的能力与恢复条件。

## 1. 归档状态（已冻结，可长期引用）

```
data/experiments/20261209_nav_goal_stability/
├── MANIFEST.sha256        107 条 SHA256（不含自身），校验 107/107 通过
├── raw/                   107 个原始文件中的 103 个（原 /tmp/opencode/nav2_20261208）
│   ├── IMU 航向 CSV、轮计数 CSV、10°/30° 扫描日志
│   ├── Nav2 / front_guard / cmd_vel_bridge / RTAB-Map 日志
│   ├── repro_*.csv        只读记录器（10 Hz：/cmd_vel、/plan、TF 位姿）
│   └── bag_lap3/ bag_lap4/  rosbag2（mcap），12-08 环线
└── maps/                  4 张 RTAB-Map 库
    ├── xlerobot_nav_lap4_20261208.db            61 MB  **唯一带真实回环**（134 节点 / 50 闭合）
    ├── xlerobot_nav_corridor2_20261209.db       130 MB 本次走廊图（0 回环通过）
    ├── xlerobot_nav_room_20261209.db            31 MB  房间图（搬车后作废）
    └── xlerobot_nav_corridor_before_room_20261209.db  61 MB 走廊活库备份
总计 333 MB
```

`raw/` 与 `/tmp/opencode/nav2_20261208` 内容**逐文件一致**（已 diff 验证）。

论文材料（入 git）：`docs/experiments/20261209_nav_goal_stability/`
`DESIGN.md` / `PROCEDURE.md` / `DATA_DICTIONARY.md` / `RESULTS.md` / `MANIFEST.sha256`
与本文件；代码提交 `a78c216`，文档提交 `487f566`。

## 2. 硬件溯源（论文可复现性必需）

| 项 | 值 | 来源 |
|---|---|---|
| 相机 | Intel RealSense **D455**（**借用**，已离场） | — |
| 序列号 | `333422300185` | `config.yaml cameras.head_serial` + 启动日志 |
| 固件 | `5.13.0.55` | `README.md` |
| SDK | LibRealSense **v2.58.4**（ROS 2 Jazzy `realsense2_camera`） | 归档 `launch.log` |
| 深度 profile | Z16 640×480@30 | 归档 `launch.log` |
| 彩色 profile | 640×480@30 | `odom.launch.py` |
| 陀螺 | ~199–200 Hz | 归档日志 / `imu_heading.py` |
| **IMU 标定** | **缺失** —— 日志原文：`IMU Calibration is not available, default intrinsic and extrinsic will be used.` | 归档 `launch.log` |
| `unite_imu_method` | 传入字符串被拒（期望 integer），实际未生效 | 归档 `launch.log` |
| 安装位姿 | 相机光心高 **1.09 m**；导航时锁头 `pan=0.0 / tilt=-63.6` | `config.yaml` + 实测 |
| 航向换算 | `yaw_rate = −wy`（相机平视，底座竖直轴 = 相机 y 轴，y 向下） | `imu_heading.py` |

**IMU 标定缺失是重要限制**：陀螺用默认内外参，存在约 **1.5% 尺度偏置**
（12-08：odom 349.2° vs IMU 354.47°；12-09：预期约 719° vs IMU 730.1°）。
论文中 IMU 只能作为**短窗口相对变化**的独立参考，不能作长程绝对角度真值。

## 3. D455 离场后被冻结的能力

| 能力 | 依赖 | 状态 |
|---|---|---|
| RTAB-Map 建图 / 定位 | D455 彩色 + 对齐深度 | **冻结** |
| Nav2 costmap（voxel/obstacle 层） | D455 点云 | **冻结** |
| `collision_monitor` | D455 点云 | **冻结** |
| `front_guard`（净空护栏） | D455 点云 | **冻结** |
| `imu_heading`（航向校核） | D455 陀螺 | **冻结** |
| `scan360` / `lap_map` / `send_goal` | 以上全部 | **冻结** |
| 健康站 3D 步态 / 实时点云 | D455 深度 | **冻结** |
| 头部相机网页流 | D455 | **冻结** |
| 底盘 / 头部 / 手臂 / 轮速 / 急停 | 仅舵机总线 | **仍可用** |
| 离线门禁 `./scripts/check.sh` | 无硬件 | **仍可用**（616 ok / 0 not ok） |

## 4. 已验证 vs 未验证（收尾快照）

**已验证（有原始数据支撑）**

- 相对目标单调前进、绝不回到旧点（原始「越走越回来」为操作层缺陷，已消除）
- 0.3 m / 0.5 m / 1.0 m 相对目标全部 SUCCEEDED
- 航向漂移随距离增大：+1.89° / +4.58° / −13.7°~−16.6°
- **对照实验**：直发 `theta=0` 走 1.0 m 仅漂 0.46° → 漂移来自 RPP 而非底盘
- 1.0 m 超时根因：`yaw_goal_tolerance` 0.15 rad 不可满足 + 末段路径退化
- 4 个现场缺陷已修复（陈旧 wheelbase、绝对目标复用、护栏 latch 不解除、偏航容差）
- 安全链路有效：护栏多次正确拉停，零速停车，无碰撞

**未验证 / 开放**

- 幽灵障碍假设（局部 costmap 把地面/噪声标成障碍）
- RPP `lookahead_dist 0.25 m` 是否偏短；NavFn 路径锯齿
- 3×3 m 闭环 —— **本场地无此空间**；建议改为走廊尺度（2.0 × 0.8 m，残差 < 0.15 m）
- 视觉回环：本次 0 次通过（inliers 19/20、17/20 被拒）
- `navigate_through_poses`（Nav2 多路点）从未测试
- 独立硬件 deadman 未接线 → 任何自主运动必须有人守在车旁

## 5. 恢复实验所需条件

1. **一台 RGB-D + IMU 相机**（D455 或同等）：
   - 若换设备：更新 `config.yaml cameras.head_serial`；重新标定
     `navigation.camera_z_m`（当前 1.09 m）与锁头位姿（pan 0 / tilt −63.6）；
   - 重新核对 `imu_heading.py` 的 `yaw_rate = −wy` 假设是否仍成立。
2. **地图需重建或重新验证**：`xlerobot_nav_lap4_20261208.db` 只在其原始起点位姿有效；
   `xlerobot_nav_corridor2_20261209.db` 无回环闭合，仅可用于本地短目标。
3. **参数已被本次实验修改**：`yaw_goal_tolerance 0.35`、`xy_goal_tolerance 0.15`、
   `allow_unknown true`、`use_rotate_to_heading false`。
4. **场地**：走廊开阔角（正前 ≥ 2.5 m、左右 ≥ 1.2 m）；房间墙距 0.60–0.68 m 不足以建闭环图。

## 6. 现场最终状态

- 所有导航/建图/记录进程已停止；`robot_api` 在跑：
  `connected=true`、`nav=false`、`follow=false`、`x_vel=0`、`theta_vel=0`
- 舵机总线可用（16/16，约 12 V）
- 相机不在位 → 导航实验全部冻结
- 未提交项仅 `.codebuddy/`（IDE 数据）与
  `docs/evidence/nav2_finish_20261208/loc_goalstability.log`（20 MB，
  内容已在归档 `raw/` 中，属重复副本，建议删除）
