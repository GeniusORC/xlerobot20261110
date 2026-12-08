# Nav2 0.30 m 前向目标 — 首次在已闭环地图上的地面移动（2026-12-08）

## 结论

Nav2 在 **RTAB-Map 定位模式（clean lap4 库，61 MB / 134 节点 / 50 闭合）** 上执行 0.30 m
前向目标，**SUCCEEDED（elapsed 4.9 s）**。这是 Nav2 栈在本场地闭环地图上的首次真实地面移动。

## 关键数据

| 项 | 值 |
|---|---|
| 目标（map 系） | `x=0.330 y=-0.003 yaw=-0.1449 rad`（车头前向 −8.30°） |
| 运动前 map pose | `x=0.033 y=0.040 yaw=-8.298°` |
| 运动后 map pose | `x=0.272 y=0.009 yaw=-10.662°` |
| 位移（map） | `dx=0.239 dy=-0.031` → **0.241 m**（目标 0.30，`xy_goal_tolerance=0.08` 内达标） |
| 航向变化 | **−2.36°**（`yaw_goal_tolerance=0.15 rad` 内） |
| `/odom`（轮式里程计） | `x=0.2416 y=0.0035`，与 map 位移一致 |
| `map→odom` 校正 | 运动前后不变 `(0.032, 0.041, -8.298°)` → RTAB 完全信任轮式里程计 |
| 编码器回绕分析 | `dL=+2356`（跨 0 点）、`dR=−2585`（跨 0 点）→ `ds=0.2408 m`、`dθ=−2.36°`，三方一致 |
| 结果 | **SUCCEEDED**，elapsed 4.9 s（18:42:48 → 18:42:53） |

## 0.5 m 目标（后续同会话，见 `goal050_summary.txt`）

- 目标 `x=0.7634 y=-0.0835 yaw=-0.1861 rad`，**SUCCEEDED（6.1 s）**。
- 位移正确：map `dx=0.443 dy=-0.067`（**0.448 m**）↔ odom `x=0.6898`，与 0.30 m 起点差 0.448 m 一致。
- **航向漂移 −11.99°（−10.66°→−22.65°）**：标称直线 0.5 m 却转了 12° 左。0.30 m 目标仅 −2.36°/0.241 m
  （−9.8°/m），0.5 m 目标 −11.99°/0.448 m（−26.8°/m）——**非线性，非恒定轮距漂移**。
- **静态 costmap 探针**：当前车头（−22.65°）前方 1.0–1.6 m 有 cost 53/74/70/51 障碍；
  原起点 −10.66° 方向到 1.2 m 全 cost 0（干净）——**漂移是"转入障碍"，不是"绕开障碍"**。
- **待查项（下次运动前必做）**：`imu_heading` 全程记录（t=0 起），区分真实物理转向（IMU 一致）
  与 odom/RTAB 航向漂移（IMU 反对）；并核查 RPP `rotate_to_heading_min_angle=0.4 rad` 在目标
  yaw 处的行为。`map→odom` 校正全程冻结，localization 模式可能未做主动视觉修正。

## 漂移诊断结论（同会话，见 `straight030_summary.txt`）

**−12° 不是里程计/RTAB 漂移，是控制器执行的真实物理转向。** 判定证据（直线 0.3 m + 原地 44° 转）：

1. **原地转 +90° 命令实测 +44.35°**，三方一致：IMU +44.37° / 轮式 odom（wb 0.543，`dL=+2170 dR=+2145`，`ds=0.0012` 纯转）/ map yaw −22.64→+21.72。**wheelbase 0.543 再次三方验证**（spin.py 用 0.414 报 −52° 是显示 bug）。
2. **直线 0.3 m 偏航仅 +1.11°**（odom=map=+1.11°，IMU +2.21° 含陀螺残偏）——非系统性 −12°。
3. **map→odom 校正会更新**（本轮 −8.298→−22.637）：RTAB 视觉修正正常，短直线无回环锚点时校正保持不变属正常瞬态。
4. **命令回路失配待修**：robot_api 命令侧 wheelbase 用 `0.414`（config 默认），物理 0.543 → 角速度命令被缩小 ×0.762（另含伺服 acceleration=20 的 ramp 损失，合计 90° 只转 44°）。`--wheelbase 0.543` 参数存在但未传。

## 安全与护栏

- `front_guard` 0.60 m 全程在线；本段 4.9 s 运动**无护栏拉停**。
- 18:46–18:52 有**十余次 0.30–0.58 m 真实急停**——现场确认是**多人经车门**路过，
  护栏按设计拉停（`/nav off` → bridge 自停），非误报。
- 事后 6 s 点云采样：前方走廊 2.5 m 内无点（最近有效点 3.06 m，门/墙方向）→ 前方确已清空。

## 配置（本次改动）

- `scripts/nav/config/nav2_params.yaml`：footprint 由占位 `±0.45×±0.35` 改为实测
  `±0.20×±0.20`（0.40×0.40 m 含手臂，2026-12-08 实测）；`allow_unknown: false`；
  global/local costmap 与 inflation 注释同步。
- `scripts/nav/validate_nav2_config.py`：footprint 安全下限同步为 ≥0.20 m（0.40×0.40 实测包络）。
- `scripts/nav/launch/odom.launch.py`：新增 `localization` 启动参数（默认 false=增量建图），
  Nav2 跑已保存地图时用 `localization:=true`（`Mem/IncrementalMemory=false`，不加关键帧）。
- 定位模式关闭视觉里程计时已由 `wheel_odom`（20 Hz）承担 `/odom`。

## 事故与修复（本轮现场）

1. **双 `wheel_odom` 冲突**：18:30 旧栈残留 + 新栈各起一个 `/odom` 发布者 → `map→base_link`
   在 ±8.7° 来回跳。已全栈停机并核对只剩唯一发布者。**教训：起栈前先 `pgrep` 核对单实例。**
2. **活库被污染（18:30–18:43）**：冲突期 RTAB 增量模式加了 ~2900 个抖动关键帧，库涨到 91 MB
   （Word 表 39708 vs 查询 45250 对不上）。已备份为 `~/.ros/xlerobot_nav_polluted_20261208.db`，
   从干净快照 `xlerobot_nav_lap4_20261208.db` 恢复活库。

## 复现

```bash
source /opt/ros/jazzy/setup.bash
# 终端1：定位模式（加载 clean 库，不加关键帧）
ros2 launch scripts/nav/launch/odom.launch.py localization:=true
# 终端2：bridge + 护栏
./scripts/start_demo.sh --nav
python3 scripts/nav/cmd_vel_bridge.py --max-linear 0.20
python3 scripts/nav/front_guard.py --stop-m 0.60
# 终端3：Nav2
ros2 launch scripts/nav/launch/nav2.launch.py
# 发 0.30 m 前向目标（map 系）
python3 scripts/nav/send_goal.py --x 0.330 --y -0.003 --yaw -0.1449
```

## 证据文件

- `summary.txt` — 三方核对与 wrap 分析
- `send_goal_run2.log` — 目标已到位后的复测（0.2 s SUCCEEDED，确认车未动）
- `bridge.log` / `guard.log` / `nav2.log` / `rtabmap_loc.log` — 栈日志
