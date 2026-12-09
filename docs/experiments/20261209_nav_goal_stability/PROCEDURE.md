# 实验流程（可复现步骤）

> 复现前必读：以下步骤涉及**真实底盘运动**。必须有人在车旁、急停在手；
> `front_guard` 必须在线。搬车前**必须先停掉建图栈**（规程：搬车时不能开着栈）。

## 0. 前置检查（只读，不动电机）

```bash
cd /home/adminchen/Documents/xlerobot
./scripts/check.sh                                   # 离线门禁，期望 ALL PASS / 616 ok
.venv-robot/bin/python scripts/bus_health.py --limits # 期望 16/16、约 12 V
curl -s http://127.0.0.1:8090/status                 # connected=true, nav=false, x_vel=theta_vel=0
```

**中止条件**：总线不是 16/16、电压 < 11 V、`hardware.ok != true`、门禁未通过。

## 1. 建图（增量模式，写新库）

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch scripts/nav/launch/odom.launch.py localization:=false \
  database_path:=$HOME/.ros/xlerobot_nav_<场地>_<日期>.db
```

起护栏与 IMU（**IMU 必须在同一 shell 内 source ROS 后启动**）：

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/nav/front_guard.py --stop-m 0.60
python3 scripts/nav/imu_heading.py --out <out>/imu_map.csv
```

### 1a. 净空扫描（决定环线尺寸）

```bash
python3 scripts/nav/scan360.py --step 30      # 粗扫，12 扇区
python3 scripts/nav/scan360.py --step 10      # 密扫，36 扇区（摆位依据必须用密扫）
```

判读：扇区净空 < `0.60 m` 会被护栏拦下；环线边长上限 = 实测净空 − 0.35 m 余量。

### 1b. 往返/环线建图

直线腿（绕开 Nav2，`theta=0`，走 `lap_map` 的 `require_free_space` + `drive`）：

```python
import lap_map as lm
lm.api("/nav", {"on": True}, timeout=40.0)   # 锁头
odom = lm.Odom(0.0)                           # wheelbase 取 config.yaml
lm.require_free_space(距离, 0.35, 2.5)        # 净空不足则拒跑
lm.drive(odom, 距离, 0.05)
lm.api("/nav/velocity", {"x": 0.0, "theta": 0.0}); lm.api("/nav", {"on": False})
```

**建图完成后应立刻切换到定位模式**（`localization:=true`）或停栈，
否则建图模式会在后续测试中持续加关键帧（本次教训：库 49 MB → 130 MB）。

## 2. 目标稳定性测试

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch scripts/nav/launch/nav2.launch.py          # 六节点 active
python3 scripts/nav/cmd_vel_bridge.py --max-linear 0.10 --max-angular 17.0
```

**同一时刻只允许一个 `/nav/velocity` 客户端**（`scripts/nav/README.md` §8.4）。

### 2a. 可选：挂只读记录器（复现失败时必做）

记录器订阅 `/cmd_vel`、`/cmd_vel_nav`、`/plan` 与 TF，10 Hz 写 CSV：

```
t,cmd_x,cmd_wz,nav_x,nav_wz,plan_n,plan_len,p0x,p0y,p1x,p1y,px,py,pyaw
```

（本次实现见 `docs/evidence/nav2_finish_20261208/` 对应的 `repro_*.csv` 格式）

### 2b. 逐个目标（**必须用相对目标**）

```bash
python3 scripts/nav/send_goal.py --forward-m 0.3 --timeout 90
python3 scripts/nav/send_goal.py --forward-m 0.5 --timeout 90
python3 scripts/nav/send_goal.py --forward-m 1.0 --timeout 90
```

每个目标前后都记录：

```bash
ros2 run tf2_ros tf2_echo map base_link      # 位姿（位移/航向）
curl -s http://127.0.0.1:8090/base/odom      # 轮计数
cat /tmp/xlerobot_front_guard.json           # 护栏
curl -s http://127.0.0.1:8090/status         # nav / x_vel / theta_vel
```

**不要**用 `--x 0.3` 表达「再前进 0.3 m」：`--x` 是 map 绝对坐标，重复下发会让车走回旧点。

### 2c. 中止条件

- `front_guard` latch → 立即停止，先查净空，**不要清 latch 后硬推**
- 目标 CANCELED / 超时 → 停止后续目标，先看 Nav2 日志
- 位移/航向与 IMU 差异 > 5° → 停止，先查定位

## 3. 收尾（必须按顺序）

```bash
# 1) 停 Nav2 / bridge / 护栏 / IMU / 建图栈（按明确 PID，不要用宽模式 pkill）
# 2) 确认
curl -s http://127.0.0.1:8090/status   # nav=false, x_vel=theta_vel=0
# 3) 归档
cp -a /tmp/opencode/<会话目录>/. data/experiments/<日期>_<名称>/raw/
cp ~/.ros/<相关地图库>.db data/experiments/<日期>_<名称>/maps/
cd data/experiments/<日期>_<名称> && find . -type f -exec sha256sum {} + | sort -k2 > MANIFEST.sha256
```

## 4. 复现本次实验的注意事项

1. **摆位无法逐厘米复现**：本实验结论依赖「同一摆位、同一朝向」，换位置后
   绝对数值不可直接比较（见 DESIGN §6.3）。
2. **地图必须重做或明确引用**：本次走廊图 `xlerobot_nav_corridor2_20261209.db`
   无回环闭合；`xlerobot_nav_lap4_20261208.db` 仅在其原始起点位姿有效。
3. **IMU 需从 t=0 记录**，且只用于短窗口相对变化（偏置约 1.5%）。
4. **参数已被本次实验修改**：`yaw_goal_tolerance 0.35`、`xy_goal_tolerance 0.15`、
   `allow_unknown true`、`use_rotate_to_heading false`。复现「修复前」行为需临时改回
   `0.15 / 0.08 / false / true`。
