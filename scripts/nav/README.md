# 导航（ROS 2 + RTAB-Map + Nav2）— 现场手册

更新：2026-12-01
状态：**Stage 0 链路 + Stage 1 抬轮实测已真机通过**（D455 + RTAB-Map 视觉里程计
节点/TF/话题正常，odom quality 167–201；前进/后退/原地转的轮速与方向已实测，
稳态误差 ≤3%）；**闭环定位精度尚未测量**。舵机总线 2026-12-01 现场
`bus_health.py` 16/16、约 11.8–12.1 V。下一步是 Stage 2 Nav2 参数。
对应路线图：`docs/plan_nav2_vla.md` §6。

---

## 0. 已定策略：导航时锁头

D455 装在 360° 头部上，而 RTAB-Map 把**相机**当作唯一的里程计来源。
如果导航时头部还在跟随/扫视，`camera_link → base_link` 一直在变，
视觉里程计会把“头部转动”误当成“底盘运动”。

因此导航模式（`POST /nav {"on": true}`）会：

1. 先停车并清空速度租约，再关闭 follow（`FOLLOW on=false`）；
2. 清空排队中的运动命令；已在执行的动作会在下一次 50 ms 循环检查到
   `NAV` 后自行停止，不会在锁头期间再发速度；
3. 强制释放头部租约（face / health / teleop 都不能再抢）；
4. 把头部**同步** ramp 到固定位姿并锁住：
   - `navigation.head_pan`（默认 `0.0`，跟随律里的“正前方”）；
   - `navigation.head_tilt`（默认 `-63.6`，已测的平视位姿；**需在真机确认**）；
5. 在导航模式下，`POST /head` 一律返回 409，直到 `POST /nav {"on": false}`；
   `/follow`、`/velocity` 和非 stop 的 `/command` 也返回 409。

锁头是**模式**，不是建议：`/nav` 返回 200 时头部已经到位，bridge 才会开始发速度。
语音“停下”、页面急停、`/estop` 都会同时关闭导航并清空速度租约。

> 2026-12-01 真机实测：pan 23.1→0.46、tilt -36.2→-62.5（目标 0 / -63.6），
> `/nav` 约 **4.1 s**，期间 `/head` 返回 409。因为锁头是同步的，bridge 的
> `/nav` 请求超时用 `--nav-timeout`（默认 20 s），不能用 0.4 s 的速度超时。

> 启动导航前仍应停掉 `head_track`（跟随/头部跟踪进程），
> 锁头只是最后一道保险，不是让两个控制器同时跑的许可。

---

## 1. 文件

| 文件 | 作用 |
|---|---|
| `scripts/nav/launch/odom.launch.py` | D455 + 静态 TF + RTAB-Map 视觉里程计（不控制底盘） |
| `scripts/nav/cmd_vel_bridge.py` | ROS 2 `/cmd_vel` → `robot_api /nav/velocity`，带租约与限速 |
| `scripts/nav/nav_math.py` | 纯函数：Twist→(m/s, deg/s)、限幅、指令超时（离线可测） |
| `scripts/robot_api.py` | `POST /nav`、`POST /nav/velocity`、锁头、409 互斥 |

---

## 2. 前置条件

```bash
# 1) 停掉演示栈：camera_web 独占 D455，ROS 驱动打不开同一个设备
./scripts/stop_demo.sh

# 2) 确认相机在
lsusb | grep -i "RealSense"
rs-enumerate-devices 2>/dev/null | head    # 可选

# 3) 确认相机没有被占用
fuser -v /dev/video0 2>/dev/null
```

导航与健康站**不能同时**运行：健康站也假设底盘固定。

---

## 3. Stage 0：只验证视觉里程计（不需要底盘供电）

```bash
source /opt/ros/jazzy/setup.bash

ros2 launch scripts/nav/launch/odom.launch.py \
  database_path:=$HOME/.ros/xlerobot_stage0.db
```

另开一个终端检查：

```bash
source /opt/ros/jazzy/setup.bash

ros2 topic hz /camera/camera/color/image_raw          # ~30 Hz
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
ros2 topic hz /odom                                   # 视觉里程计输出
ros2 run tf2_ros tf2_echo odom base_link              # 位姿
ros2 run tf2_ros tf2_echo map base_link
```

### 采集（人推着机器人，或手拿相机）

1. 从起点开始，让相机看到有纹理的地面/墙面；
2. 走一个 **3 m × 3 m 的闭环**，回到起点，速度慢（< 0.3 m/s）；
3. 在 RTAB-Map 日志里确认发生回环闭合（`Loop closure detected`）；
4. 观察 `map → base_link` 的平移。

### 通过标准

| 项 | 期望 |
|---|---|
| 图像/深度/IMU | 稳定 30 Hz，无大段丢帧 |
| `/odom` | 连续、无跳变；静止时漂移小 |
| 回环闭合 | 走完一圈后日志出现 loop closure |
| 回到起点误差 | **< 0.3 m**（`map → base_link` 平移） |
| CPU | RTAB-Map + 驱动不超过机器可承受范围（`top` 观察） |

> 2026-12-01 已完成的只是**链路 smoke test**：节点/话题/TF 正常、彩色约
> 23–30 Hz、odom quality 167–201、std dev 约 2–4 mm。**闭环误差还没测**，
> 所以现在不能写“建图精度达标”；上面这张表仍然要人推着走完一圈才算数。
> 注意：停 launch 时 RealSense 驱动偶发在退出阶段 segfault（librealsense
> 已知问题），只要 `pgrep -af "realsense|rtabmap"` 为空、`/odom` 不再发布即可。

不通过时先查：纹理太少、速度太快、深度对齐失败、头部未锁（Stage 0 没有 `/nav`，
所以**不要让头动**——把头部保持不动，或直接手拿相机）。

### 已知限制

- D455 最小深度约 0.4 m，近处盲区；导航速度必须低。
- 没有轮式编码器：尺度完全来自深度，长走廊会漂；靠回环闭合修正。
- 未启用 IMU 融合；Stage 0 先验证纯 RGB-D，再决定是否加 `imu_topic`。

---

## 4. Stage 1：`/cmd_vel` bridge（需要底盘供电）

> 2026-12-01 现场 `scripts/bus_health.py` 已 16/16、约 12 V。先确认总线仍正常，
> 并且 `/health/hardware` 的 `limits.count=16`；再**把轮子架空**做第一次测试。

```bash
# 终端 A：只启动 robot_api（不启动 camera_web，D455 留给 ROS）
./scripts/start_demo.sh --nav

# 终端 B：里程计
source /opt/ros/jazzy/setup.bash
ros2 launch scripts/nav/launch/odom.launch.py

# 终端 C：bridge（先给 0.1 m/s 的小速度）
source /opt/ros/jazzy/setup.bash
python3 scripts/nav/cmd_vel_bridge.py --max-linear 0.10

# 终端 D：手动发速度
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.05}, angular: {z: 0.0}}"
```

`start_demo.sh --nav` 通过 `XLEROBOT_SERVICES=robot_api` 只拉起底盘服务，
所以 `camera_web` 不会抢占 D455；`service_readiness.py` 也只等待 robot_api。
普通演示仍然用 `./scripts/start_demo.sh`（或 `FOLLOW=1 ...`）。

停止发速度 0.5 s 后，bridge 会主动发 0；即使 bridge 崩溃，`robot_api` 的
0.6 s 租约也会停车。

### 已完成：零速联调（2026-12-01，未驱动轮子）

- `start_demo.sh --nav` + `odom.launch.py` + `cmd_vel_bridge.py` 同时运行；
  D455 彩色约 **26.8 Hz**，`odom -> base_link` TF 存在，`/nav` 锁头成功。
- `/status`：`nav=true`、`follow=false`、`nav_client=true`；连续发
  `/cmd_vel` 零速度 6 s，`x_vel`/`theta_vel` 保持 0。
- `POST /estop` 后 bridge 收到 409 并**自行退出**，`/nav` 关闭、`nav_client=false`。

### 已完成：抬轮实测（2026-12-01，轮子离地）

测量方式不依赖命令回显，而是读两个轮子的 `Present_Position` 增量再换算
（`2πr / 4096`，r=0.0635 m），同时用 `/motor/2/9`、`/motor/2/10` 的
`Present_Velocity` 交叉核对：

| 相位 | 指令 | 左轮 | 右轮 | 结果 |
|---|---|---|---|---|
| 静止 | 0 | 0 | 0 | 归零 |
| 前进 | +0.05 m/s | +0.0488 m/s | −0.0488 m/s | 方向相反，误差 2.4% |
| 后退 | −0.05 m/s | −0.0490 m/s | +0.0490 m/s | 方向对调，误差 2% |
| 原地转 | +0.171 rad/s | +0.0343 m/s | +0.0340 m/s | 同向；理论 0.0354，误差 3% |
| 静止 | 0 | 0 | 0 | 归零 |

- 用 `rclpy` 同进程按 10 Hz 发 `/cmd_vel`，避免 `ros2 topic pub` 启动延迟污染采样；
  稳态取每个相位后半段（前半段是加减速斜坡）。
- `nav_client` 全程为 true；`/report` 在运动中返回 `x_vel=0.05 m/s`（**不是** raw 计数）。
- 运动中 `POST /estop`：`nav=false`、`x_vel=0`，bridge 下一次请求收到 409 后退出。

> **坑：`Present_Velocity` 是 sign-magnitude，不是补码。** STS3215 用 bit 15
> 表示方向、低 15 位表示 steps/s 幅值（LeRobot 自己的 `tables.py` 也这么标注）。
> 直接走 packet handler 读原始字时，倒转会读成 `0x81F4`（33268）而不是 −500，
> 看起来像 −3.14 m/s 的飞车。`motor_limits.decode_present_velocity()` 统一解码，
> `motor_limits.wheel_steps_to_m_s()` 统一换算，`/motor` 返回 `velocity_m_s`。

> **仍未目视确认**：+θ 指令对应物理左转还是右转。差速模式（平移=两轮反向、
> 旋转=两轮同向）已用位置增量证明正确；若现场看到转向相反，在 bridge 上加
> `--invert-angular` 即可，不需要改代码。这一项要在 Stage 3 闭环前定下来。

### 通过标准

- `curl -s :8090/status` 中 `nav=true`、`follow=false`、`nav_client=true`；
- ~~0.1 m/s 指令下实际速度在 ±20%~~ **已通过**：0.05 m/s 稳态误差 ≤3%；
- ~~方向正确~~ **差速模式已通过**：前进/后退两轮反向、旋转两轮同向；
  +θ 对应物理左/右转待现场目视，必要时加 `--invert-angular`；
- 触发页面急停 / `curl -X POST :8090/estop` 后，bridge 收到 409 并退出，
  底盘不能自行恢复（**已通过**，运动中急停实测）；
- 杀掉 bridge（Ctrl-C / `kill -9`）后 1 s 内停车（0.6 s 租约逻辑，待复测）。

### 安全边界

- bridge 只走 HTTP，**绝不直接开串口**；
- `robot_api` 仍然执行力矩/加速度限幅、轮速 3000 raw 上限、电压/温度看门狗；
- `navigation.max_linear_m_s` 默认 0.25，低于 0.29 m/s 的轮速上限；
- 页面急停、语音“停下”、`/estop` 三条通道都能撤销。

---

## 5. Stage 2：Nav2（尚未实现）

计划：

1. RTAB-Map 负责 `map → odom → base_link`（**不要再开 AMCL**）；
2. Nav2 只做规划/控制：`navigation_launch.py` + RTAB-Map 的 `/map`；
3. 局部 costmap 用深度点云 `voxel_layer`（限高 0.1–1.5 m），不要只用单线激光；
4. 打开 `nav2_collision_monitor`，速度上限低于 `navigation.max_linear_m_s`；
5. 按含手臂的实测 footprint 配置，不按轮距。

Nav2 参数文件与 launch 在 Stage 1 通过后再加，避免现在写入未验证的配置。

---

## 6. 需要真机测量 / 确认的值

| 值 | 现在 | 怎么测 |
|---|---|---|
| `navigation.head_tilt` | `-63.6`（平视） | 锁头后看画面：应能看到 0.5–3 m 前方地面与障碍 |
| `camera_pitch_deg` | `0.0` | 锁头后用水平仪/标定板测相机俯仰；Stage 1 前必须填 |
| `camera_z_m` | `1.05` | 卷尺量 D455 光心高度 |
| `camera_y_m` / `x_m` | `0.0` | 光心相对底盘中心的前后/左右偏移 |
| 底盘 footprint | 未测 | 含手臂的最外沿 |
| `--invert-angular` | 未定 | 抬轮发 +z，确认左转 |

---

## 7. 明确不做

- 不在头部未锁、或跟踪进程仍在跑时建图；
- 不让 Nav2 绕过 `robot_api` 直接驱动舵机；
- 不在 Stage 0 通过前写 Nav2 参数并宣称“能导航”；
- 不把视觉里程计说成“可信轮式里程计”；长距离仍会漂。
