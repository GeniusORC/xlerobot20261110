# 导航（ROS 2 + RTAB-Map + Nav2）— 现场手册

> **2026-12-01 首次地面短目标实测**：人在机器人旁、急停可及，清空前方后，
> 从实时 map 位姿向前生成 0.30 m 目标。bridge 限速 0.05 m/s、角速度限为 0；
> Nav2 返回 SUCCEEDED（动作耗时 4.5 s）。视觉里程计测得前进约 0.199 m、
> 横向偏移约 −0.005 m、航向变化约 −0.00054 rad；当前 xy 容差 0.15 m，
> 因此 SUCCEEDED 不代表走满 0.30 m，也不代表有外部真值验证。结束后 nav/follow
> 关闭、两轮 Present_Velocity=0，测试进程已停止。旋转方向与 3×3 m 闭环仍未测。
> 本轮另修 behavior_server 的 cmd_vel remap：所有恢复运动也经过 collision_monitor；
> 实时图确认 /cmd_vel 唯一发布者为 collision_monitor、唯一订阅者为 bridge。
> 以上记录更新下文此前“从未发目标”的历史状态；完整导航验收仍未完成。
> 证据：`/tmp/opencode/nav/ground_20261201_231812_goal_retry.log` 及同前缀 trial JSON
> （临时现场日志，以实际 ground_session 为准）。
>
> **2026-12-06 地面原地转方向实测通过**：在无人入镜的办公室地面，经
> `robot_api /nav/velocity` 以 **+10 °/s 持续 3 s** 指令旋转。左轮
> `Present_Position` +1081 counts、右轮 +1062（两轮镜像安装，左退右进 = 逆时针），
> odom 航向 +18°，现场目视**逆时针约 30°**，与指令一致 →
> **+θ = 逆时针（ROS 约定）正确，不要加 `--invert-angular`**。
> 同轮次还暴露一个待修项：Nav2 原地转时 RPP 只给到约 **0.03 rad/s（1.7 °/s）**，
> 低于轮子静摩擦，机器人几乎不动；此时 odom 纯旋转漂移会把方向判读带偏。
> 3×3 m 闭环前需提高原地转角速度，或先确认 collision_monitor 的 approach 压速。
> 该轮 `/nav` 重复进入的幂等修复（见 `robot_api.py`）也已现场验证：第二次
> `POST /nav on` 返回 `moved=false`，不再重跑锁头斜坡。

更新：2026-12-07
状态：**Stage 0 链路、Stage 1 抬轮/地面转向、Stage 2 启动冒烟、Stage 3 全栈静态验证均已通过**；
2026-12-06 起 `odom → base_link` 默认改由**轮式编码器**发布
（`robot_api /base/odom` → `scripts/nav/wheel_odom.py`），RTAB-Map 只负责建图/定位，
D455 视觉里程计保留为 `odom_source:=rgbd` 的对照模式。0.30 m 短目标已成功；
**3 m × 3 m 闭环导航与真机 footprint 仍未做**。
舵机总线 2026-12-07 现场 16/16、约 11.9 V、最高 33 °C。
对应路线图：`docs/plan_nav2_vla.md` §6。

---

## 0. 已定策略：导航时锁头

D455 装在 360° 头部上。现在 `odom → base_link` 来自轮式编码器，头部转动不再
直接污染 `odom`；但 D455 仍是 costmap/建图的唯一传感器，头部一动
`camera_link → base_link` 就变，点云会被投影到错误位置。因此导航时仍须锁头；
`odom_source:=rgbd` 对照模式下，头部转动还会直接破坏视觉里程计。

因此导航模式（`POST /nav {"on": true}`）会：

1. 先停车并清空速度租约，再关闭 follow（`FOLLOW on=false`）；
2. 清空排队中的运动命令；已在执行的动作会在下一次 50 ms 循环检查到
   `NAV` 后自行停止，不会在锁头期间再发速度；
3. 强制释放头部租约（face / health / teleop 都不能再抢）；
4. 把头部**同步** ramp 到固定位姿并锁住：
   - `navigation.head_pan`（默认 `0.0`，跟随律里的“正前方”）；
   - `navigation.head_tilt`（2026-12-11 重测平视位姿 `92.2`；旧值 `-63.6`
     对应机械下限位，不再使用）；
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
| `scripts/nav/launch/odom.launch.py` | D455 + 静态 TF + RTAB-Map；`odom_source` 选 `wheel`（默认）或 `rgbd` |
| `scripts/nav/wheel_odom.py` | 只读轮式里程计：`robot_api /base/odom` → `/odom` + `odom→base_link`；`--wheelbase` 可覆盖有效轮距（本场地 0.543）；增量按 tick 间隔做 dt 感知解绕（`wheel_odom_math.unwrap_delta`，2026-12-08 修正常 0/4096 回绕被丢） |
| `scripts/nav/front_guard.py` | 前方净空护栏：D455 点云走廊 `min_z` < `--stop-m` 即 `POST /nav off`（latching），让任何速度客户端收到 409；状态写 `/tmp/xlerobot_front_guard.json` |
| `scripts/nav/lap_map.py` | 守护式建图往返：走 `/nav/velocity`，每段直行前查护栏净空（需 `dist+clearance`），转向按整段扫角超时、无进展即中止；异常结束必发零速并 `nav off` |
| `scripts/nav/stop_now.sh` | 任意终端软急停：零速 + 关 nav/follow；`--estop` 上锁到 `/reset`。**不是硬件急停**（见 §9.4） |
| `scripts/nav/estop_key.sh` | 桌面 F12 钩子：调 `stop_now.sh --estop` 并弹通知 |
| `scripts/nav/wheel_odom_math.py` | 纯函数：编码器计数→`(ds, dθ)`，含 4096 回绕（离线可测） |
| `scripts/nav/launch/nav2.launch.py` + `config/nav2_params.yaml` | Nav2 六节点与 costmap/collision_monitor 参数 |
| `scripts/nav/cmd_vel_bridge.py` | ROS 2 `/cmd_vel` → `robot_api /nav/velocity`，带租约与限速 |
| `scripts/nav/send_goal.py` | 唯一发 Nav2 目标的入口，三项预检；默认不拆栈 |
| `scripts/nav/spin.py` | 原地转专用：走 `/nav/velocity` 安全包络，避免 Nav2 零长度路径退化 |
| `scripts/nav/scan360.py` | 360° 原地净空扫描：CCW 30°/扇区、6.0 m 量程、每步前查护栏、退出必零速 + nav off；人站的那一扇区读到人而非墙（缺的扇区用 `scan_rest.py` 补） |
| `scripts/nav/scan_rest.py` | 补扫被中止的 360° 扫描缺的扇区：`--start <当前朝向> <绝对方位列表>`（仅 CCW），安全包络同 `scan360.py` |
| `scripts/nav/db_report.py` | 离线 RTAB-Map 库报告（v3 schema）：type=1 全局回环清单 + **位姿距离**（两关键帧最终优化 map 位姿的欧氏距离，<0.5 m = 原地重访）。注意：`Link.transform` 平移被归一化（\|t\|≡1.000），不能当距离用 |
| `scripts/nav/probe_object.py` | 不动点云探针：D455 走廊 gate/wide/far 统计（不动车量近障距离） |
| `scripts/nav/imu_heading.py` | D455 陀螺航向记录器（纯订阅、无运动）：锁头后相机平视（TF 纯平移），底座竖直轴即相机 y 轴（y 向下），故 **yaw_rate = −wy**，积分航向 → CSV，作 360° 转向独立校核与整圈打滑对比。注意：`NAV_TILT=−63.6` 是 tilt **舵机位**（使相机平视），不是光轴俯角；早期版本按 63.6° 俯角投影 `cos·wx+sin·wz`，平视相机上只读到 ~4% 的速率（2026-12-08 330° 复扫实测 13.25° vs 真值 327°），已修正 |
| `scripts/nav/nav_math.py` | 纯函数：Twist→(m/s, deg/s)、限幅、指令超时（离线可测） |
| `scripts/robot_api.py` | `POST /nav`、`POST /nav/velocity`、`GET /base/odom`、锁头、409 互斥 |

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

## 3. Stage 0：视觉里程计对照（`odom_source:=rgbd`）

> 默认 `odom_source:=wheel` 需要 `robot_api` 与底盘供电。本节只在没有底盘、
> 或要与轮式里程计对比时使用，启动时显式加 `odom_source:=rgbd`。

```bash
source /opt/ros/jazzy/setup.bash

ros2 launch scripts/nav/launch/odom.launch.py odom_source:=rgbd \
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
- 轮式里程计没有绝对参考：一圈内够准，长距离仍会漂；靠 RTAB-Map 回环/定位修正。
- 视觉模式（`odom_source:=rgbd`）的尺度来自深度，低纹理/长走廊会漂；本页保留它作为对照。
- 默认不启用 IMU 融合；D455 的 Motion Module 在本机曾报硬件错误，IMU 不可依赖。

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

> **已目视确认（2026-12-06 地面）**：+θ 指令对应物理**逆时针**（俯视左转）。
> 差速模式（平移=两轮反向、旋转=两轮同向）用位置增量证明正确，地面 +10 °/s × 3 s
> 实测逆时针约 30°，与轮子寄存器、odom 航向一致。**不要加 `--invert-angular`。**

### 通过标准

- `curl -s :8090/status` 中 `nav=true`、`follow=false`、`nav_client=true`；
- ~~0.1 m/s 指令下实际速度在 ±20%~~ **已通过**：0.05 m/s 稳态误差 ≤3%；
- ~~方向正确~~ **差速模式与地面转向均已通过**：前进/后退两轮反向、旋转两轮同向；
  +θ = 逆时针已地面目视确认（2026-12-06）；
- 触发页面急停 / `curl -X POST :8090/estop` 后，bridge 收到 409 并退出，
  底盘不能自行恢复（**已通过**，运动中急停实测）；
- 杀掉 bridge（Ctrl-C / `kill -9`）后 1 s 内停车（0.6 s 租约逻辑，待复测）。

### 安全边界

- bridge 只走 HTTP，**绝不直接开串口**；
- `robot_api` 仍然执行力矩/加速度限幅、轮速 3000 raw 上限、电压/温度看门狗；
- `navigation.max_linear_m_s` 默认 0.25，低于 0.29 m/s 的轮速上限；
- 页面急停、语音“停下”、`/estop` 三条通道都能撤销。

---

## 5. Stage 2：Nav2（脚手架已就位，未闭环）

参数与 launch 已在 Stage 1 通过后写入，并做过**不带底盘的启动冒烟**：

- `scripts/nav/config/nav2_params.yaml`：8 个 Nav2 节点的完整参数；
- `scripts/nav/launch/nav2.launch.py`：只拉起 Nav2，D455/TF/RTAB-Map 仍由
  `odom.launch.py` 负责；
- `scripts/nav/validate_nav2_config.py`：离线校验（YAML、生命周期节点、
  速度包络、点云限高、footprint、禁止 AMCL），已纳入 `check.sh`（528 项）。

速度链（没有任何节点直开串口）：

```
Nav2 controller -> /cmd_vel_nav -> collision_monitor -> /cmd_vel
   -> cmd_vel_bridge.py -> robot_api /nav/velocity（HTTP，127.0.0.1）
```

设计要点：

1. RTAB-Map 负责 `map → odom → base_link`，参数里**没有 AMCL**，校验器会拦；
2. 局部 costmap 用 D455 点云 `voxel_layer`（限高 0.1–1.5 m，`z_voxels=16`，
   受 VoxelGrid 最多 16 层的硬限制）；全局用 `obstacle_layer` + 静态层；
3. `collision_monitor` 是最后一道软件停车（点云超时/footprint 逼近即减速），
   `robot_api` 的 3000 raw 轮速上限、电压温度看门狗、0.6 s 租约仍然生效；
4. 期望线速度 0.20 m/s（< 导航 0.25 < 轮速上限 ≈0.29），原地转向 0.3 rad/s
   （≈17°/s，低于 20°/s 包络）；
5. footprint 是含手臂的保守占位 `±0.45 × ±0.35 m`，**必须真机测量后替换**；
6. 刻意不加 `velocity_smoother`：停车链路上已经有 collision_monitor +
   robot_api 两道，再加第三道速度级会让停车语义变难审计。

### 冒烟测试结果（2026-12-01，无 odom、无底盘）

`ros2 launch scripts/nav/launch/nav2.launch.py` 连开 4 轮，修掉了参考参数里
三个真实坑，现在 8 个节点全部 configure 成功、无 FATAL：

| 问题 | 现象 | 修复 |
|---|---|---|
| `bt_loop_duration` 类型 | Nav2 1.3.13 要求整数毫秒，写 0.05 浮点导致 bt_navigator 崩 | 改 `50` |
| VoxelGrid 层数 | `z_voxels=32` 超过实现上限 16 | `z_resolution=0.08`、`z_voxels=16`（覆盖 1.28 m） |
| 膨胀半径 | 0.30/0.35 小于 footprint 内切半径 0.36 | 两层都改 `0.42` |
| polygon 参数名 | 1.3.13 用 `footprint_topic`，旧名 `polygon_topic` 配置失败 | 改 `footprint_topic`，action_type=`approach` |
| controller 话题 remap | controller 默认发 `cmd_vel`，不 remap 会**绕过 collision_monitor** 直连 bridge | launch 里 `remappings=[("cmd_vel","cmd_vel_nav")]`，离线用例锁定 |

冒烟末轮还在 ROS 图层面确认了整条速度链：`/cmd_vel_nav` 为 1 发布者
（controller）+ 1 订阅者（collision_monitor），monitor 参数
`cmd_vel_in_topic=cmd_vel_nav` / `cmd_vel_out_topic=cmd_vel` 已加载。
高负载下若 `lifecycle_manager` 报 `change_state (timeout)`，是机器负载导致的
响应超时（插件其实已建好），清掉残留节点重跑即可，不是配置错误。

未启动 `odom.launch.py` 时节点停在 `inactive` 并等 `odom→base_link` TF，
这是预期依赖顺序；全栈（Stage 3）时 odom 先就绪即可激活。**还没有发过任何
导航目标，也没有让底盘走过。**

### Stage 3 安全目标工具

`scripts/nav/send_goal.py` 是仓库里唯一请求 Nav2 移动的脚本，同样不碰串口。
下发前强制三项预检，任一不过就拒绝发目标：

1. `robot_api /status`：`connected=true`、`nav=true`、`follow=false`；
2. TF：`map→odom` 与 `odom→base_link` 都存在；
3. D455 点云新鲜（默认 3 s 内有数据），否则 costmap 没有传感器输入。

Ctrl-C 会 `cancelTask()` 而不是把目标留在半路；超时（默认 60 s）自动取消。
第一次地面测试用最小目标：

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/nav/send_goal.py --x 0.3      # 绝对 map 坐标，先架空，再落地
```

**绝对目标 vs 相对目标（2026-12-09）**：`--x/--y/--yaw` 始终是 **map 绝对坐标系**，
不是“再前进多少米”。现场反复重发同一个绝对目标会让机器人走回旧点，表现为
“越走越回来”。为避免误用，脚本新增相对目标入口：

```bash
python3 scripts/nav/send_goal.py --forward-m 0.3
python3 scripts/nav/send_goal.py --forward-m 0.5 --turn-deg 0
python3 scripts/nav/send_goal.py --left-m 0.2
```

相对目标从当前 `map→base_link` 位姿计算，脚本会同时打印：
`current pose`、`relative forward/left/turn` 与 `resolved map goal`。
绝对参数和相对参数不能混用；相对目标要求 `--frame map`。预检还会比对
`robot_api /status` 与 `/base/odom` 的 `wheelbase_m` 与 `config.yaml`，
不一致就拒绝发目标并提示重启 `robot_api`。

### 原地转 / 可视化（2026-12-06）

- **原地转不要用同位置 Nav2 目标**：`x,y` 不变、只改 yaw 时 NavFn 返回**单点、
  零长度路径**，RPP 的纯追踪几何退化，实测角速度只在 0 附近抖动（±0.08，最大
  0.2 rad/s），既到不了 `rotate_to_heading_angular_vel=0.3`，也会
  `Failed to make progress`。带位移的目标（0.6 m / 20 点）转向正常。
  专用工具：`python3 scripts/nav/spin.py --deg 30 [--rate 10]`，走
  `/nav/velocity` 安全包络，结束必发零速并退出导航模式；`+deg` 为逆时针。
- **`send_goal.py` 默认不再拆栈**：以前每次结束都 `lifecycleShutdown()`，多目标
  或 3×3 m 闭环必须重启 Nav2。现在默认保留栈，只有显式 `--shutdown` 才关。
- **现场可视化**：默认无头；临时加 `rtabmap_viz:=true` 和/或 `rviz:=true`：

  ```bash
  ros2 launch scripts/nav/launch/odom.launch.py \
      rtabmap_viz:=true rviz:=true
  ```

  RViz 使用 `rtabmap_launch` 自带的 `rgbd.rviz`（地图、TF、点云、轨迹）。

### Stage 3 全栈静态验证（2026-12-01，已通过，未发目标）

把四层（`robot_api` → D455/RTAB-Map → `cmd_vel_bridge` → Nav2）全部拉起、
**不发任何运动指令**，验证生命周期、TF、costmap 与速度链。这一轮抓到并修掉
三个真实集成问题，全部固化进离线校验（`check.sh` 现 547 项）：

| # | 现象 | 根因 | 修复 |
|---|---|---|---|
| 1 | Nav2 static_layer 收不到地图，`map` 帧不存在 | RTAB-Map launch 默认 `namespace=rtabmap`，地图/TF 都在 `/rtabmap/` 下 | `odom.launch.py` 传 `namespace:=""`，地图落到根 `/map`、`/odom`，TF 链 `map→odom→base_link→camera_link` 全通 |
| 2 | `bt_navigator` 报 `"wait" action server not available`，无法激活 | `behavior_plugins` 漏了 `wait`，但恢复行为树要调它 | 补 `nav2_behaviors::Wait`，校验器新增“必须有 wait 插件”规则 |
| 3 | 锁头后实测偏目标 0.3°/0.8°，且 `Port is in use` 会让单次斜坡静默失败 | `_lock_head` 斜坡一旦步长 <0.1° 就返回，不读回、不重试 | 斜坡后追加“读回 + 保持精确目标”闭环（有界 20 次），离线用总线竞争假件锁定 |

另外修掉两个会误判的小问题：

- `send_goal.py` 新建节点的 TF 缓存是空的，立刻查 `map→odom` 会误报
  “frame does not exist”；预检前先 `_warm_tf_buffer()` 自转 5 s。
- 桥的 `--max-angular` 单位是**度/秒**（内部 `math.degrees` 转换），正确
  上限是 `--max-angular 17.0`（0.3 rad/s ≈ 17.2°/s，低于 20°/s 包络），
  不是 `0.30`。

**关于锁头精度的诚实结论**：STS3215 头部舵机本身有定位死区（实测 pan
≈0.15°、tilt ≈0.8°，合 2–6 个 raw step）。死区内改 goal 物理上不会动，
所以保持闭环的容差设为 1.0°——它防的是“整段斜坡写失败、头还偏着十几度”
的真故障，而不是逼硬件做不到的亚死区精度。舵机扭矩使能、负载 2.8–3.6%、
大角度动作正常，机械无卡死。

静态验证最终状态：Nav2 六个生命周期节点全部 `active [3]`、零 FATAL；
`/navigate_to_pose` 等三个 action 在线；`/cmd_vel_nav` 1 发 1 订、
`/cmd_vel` 唯一运动订阅者是 bridge；两层 costmap 都订阅 `d455_cloud`
（local 在 odom 帧、global 在 map 帧，0.05 m）；bridge 以 10 Hz 发零速，
两轮 `Present_Velocity=0`，全程底盘静止。`send_goal.py` 三项预检在全新节点上
PASS。**导航目标仍未下发过，闭环移动未测。**

### Stage 2 全栈启动顺序（待真机闭环）

```bash
./scripts/stop_demo.sh                      # 释放 D455
./scripts/start_demo.sh --nav               # 终端 1：robot_api（/base/odom 的后端）
source /opt/ros/jazzy/setup.bash
ros2 launch scripts/nav/launch/odom.launch.py        # 终端 2：D455 + wheel odom + RTAB-Map
# 先确认 /odom ~20 Hz、odom→base_link 存在，再起 Nav2
# --max-angular 单位是度/秒：17 deg/s ≈ 0.3 rad/s，低于 20 deg/s 包络
python3 scripts/nav/cmd_vel_bridge.py --max-linear 0.10 --max-angular 17.0  # 终端 3
ros2 launch scripts/nav/launch/nav2.launch.py        # 终端 4
# 发目标（先用 send_goal.py 的预检，再架空、最后落地）：
python3 scripts/nav/send_goal.py --x 0.3
# 原地转用 spin.py，不要发同位置只改 yaw 的 Nav2 目标：
python3 scripts/nav/spin.py --deg 30
# 等价的原生命令（无预检，仅调试用）：
# ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
#   "{pose: {header: {frame_id: map}, pose: {position: {x: 0.3, y: 0.0, z: 0.0}}}}"
```

---

## 6. 需要真机测量 / 确认的值

| 值 | 现在 | 怎么测 |
|---|---|---|
| `navigation.head_tilt` | `92.2`（2026-12-11 重测平视） | 锁头后看画面：应能看到 0.5–3 m 前方地面与障碍 |
| `camera_pitch_deg` | `0.0` | 锁头后用水平仪/标定板测相机俯仰；Stage 1 前必须填 |
| `camera_z_m` | `1.09` | 卷尺量 D455 光心高度（2026-12-07 实测 1.090 m） |
| `camera_y_m` / `x_m` | `0.0` | 光心相对底盘中心的前后/左右偏移 |
| 底盘 footprint | 未测 | 含手臂的最外沿 |
| `--invert-angular` | **不需要** | +θ=CCW 已地面目视确认（2026-12-06） |

---

## 7. 明确不做

- 不在 Stage 2 闭环验证前宣称“能自主导航”；Nav2 参数冒烟通过只代表配置可加载；
- 不让 Nav2 绕过 `robot_api` 直接驱动舵机；
- 不在头部未锁、或跟踪进程仍在跑时建图；
- 不把视觉里程计当成轮式里程计；两种 odom 都要靠回环/外部真值校正。

---

## 8. 已知坑（2026-12-07 补充）

### 8.1 RTAB-Map 因 odom 协方差为 0 崩溃

现象：`rtabmap` 启动几秒后
`terminate called ... Link.cpp:138::setInfMatrix() Condition
(uIsFinite(infMatrix.at<double>(1,1)) ...)`，进程 `exit -6`。
根因：`wheel_odom.py` 早期只填了 pose/twist 的 x、y、yaw 方差，z / roll / pitch
仍是 0；RTAB-Map 对协方差求逆得到无穷大信息量。
修复：6×6 对角全部填有限非零值（未建模轴用 `1e3`），见 `wheel_odom.py`
的 `msg.pose.covariance[...]` / `msg.twist.covariance[...]`。换任何新 odom 源都要满足。

### 8.2 视觉里程计 `Odom/ResetCountdown=0` 会把 TF 树劈成两半

仅 `odom_source:=rgbd` 相关。RTAB-Map 默认失败后保留上一次猜测且永不重置；
一帧坏图（人走过、白墙）就会让估计跑到几百米外，`odom→base_link` 停止发布，
`map/odom` 与 `base_link` 分成两棵树，costmap 报
“Message Filter dropping message … earlier than all the data in the transform cache”，
planner 报 extrapolation 错误。`odom.launch.py` 已用
`--Odom/ResetCountdown 1` 让它在一次连续失败后自动重置（日志会出现
“Odometry automatically reset to latest computed pose!”）。

> `ros2 param get /rgbd_odometry Odom/ResetCountdown` 仍显示 ROS 参数默认值，
> 因为原生 RTAB-Map 参数不走 ROS 参数服务器；以进程命令行和日志为准。
> 另外 `rtabmap.launch.py` 的 `odom_args` 会把多个 `--参数 值` 合成**一个** argv，
> RTAB-Map 解析不了；必须像本仓库一样用独立 `Node(arguments=[...])`，
> 或每个 `--参数=值` 单独一个 token。

### 8.3 D455 深度整幅无效时先做 USB re-authorize

现象：`aligned_depth_to_color` 有图像但有效像素≈0（大量 65535），彩色正常。
常在异常杀掉驱动后出现。修复（不需要重启机器）：

```bash
sudo sh -c 'echo 0 > /sys/bus/usb/devices/2-3/authorized; \
  sleep 1; echo 1 > /sys/bus/usb/devices/2-3/authorized'
```

随后重启 `odom.launch.py`，用深度中位数（约 1–5 m）确认恢复。
`2-3` 是当前 D455 的 USB 端口；换口后先用 `dmesg | grep -i realsense` 找端口。

### 8.4 手动 `/nav/velocity` 测速与 bridge 不能同时跑

`cmd_vel_bridge.py` 在导航模式下以 10 Hz 持续 POST `/nav/velocity`；Nav2 没有
目标时它发的是零速。此时若另一个脚本（`spin.py`、临时 move_test、另一条
`curl` 循环）也直接 POST `/nav/velocity`，两个客户端会交替覆盖，轮子只得到
很短的脉冲，看起来像“轮子不转、里程计只有几毫米”。

2026-12-07 14:31 的 2 s 前进测试就是这种情况：`DELTA_LEFT +32 /
DELTA_RIGHT −10`（约 2 mm），而同一时刻 bridge 正在运行并在发零速。
该测试每 0.25 s 才发一次（4 Hz），bridge 每 0.1 s 发一次零速（10 Hz）；
后者占多数时轮子只得到零星脉冲，所以是 2 mm 而不是 5 cm。
重新在**没有第二个客户端**的情况下测，才能判断底盘是否真的不动。

规则：**同一时刻只允许一个 `/nav/velocity` 客户端**。手动测速前先停掉
bridge（`systemctl --user stop xlerobot-nav-bridge` 或 Ctrl-C），确认
`/status` 的 `nav=false`，再按测试脚本自己的流程开 `/nav` 并发速度；
结束后发零速并 `nav off`。

### 8.5 不要在 RTAB-Map 写库时用 sqlite3 读活库

`~/.ros/xlerobot_nav.db` 是活动库，RTAB-Map 持续在写；直接 `sqlite3` 读会撞上
`database is locked`（2026-12-07 18:43 RTAB-Map 因此 FATAL 崩溃，库只剩 1 节点）。
要看闭合/统计，**先 `cp` 一个副本**再离线读（如 `db_report.py`）。字段坑：
`Node.Pose` 是 3×4 行主序，平移在 `v[3]/v[7]/v[11]`；`Link` 列是
`from_id, to_id, type, transform`（`From`/`To` 是 SQLite 保留字，要加引号）。
另外**搬车时不要开着建图栈**：手搬会被当成重访，虽然回环门限会拒（见 §9.3），
但会污染里程计/地图尾部，得归档清库重启。

---

## 9. 2026-12-07 守护式建图往返与回环闭合（现场实测）

### 9.1 为什么加护栏（`front_guard.py`）

建图和 Nav2 都信任里程计，而里程计会欠转/过转（本场地要用 0.543 m 有效轮距才把
4×90° 原地转回正到 0.7° 内）；一次航向偏差就够把车撞墙。所以加一个**独立于 Nav2**
的净空护栏：

- 只看 D455 点云，一条 1.0 m 宽的前方走廊（相机高 1.09 m、水平，<1.8 m 内走廊里
  不可能是地面，只能是墙/家具/人/宠物）；
- 走廊 `min_z` 跌破 `--stop-m`（默认 0.60 m）就 `POST /nav {"on":false}` 并 **latch**，
  之后任何还在发 `/nav/velocity` 的客户端都会收到 409 → 全部停下；
- 状态写 `/tmp/xlerobot_front_guard.json`（`min_z` / `latched` / 时间戳），
  `lap_map.py` 每段直行前读它；
- 不碰串口、不直接发速度，`robot_api` 的安全包络仍是最后一道。

### 9.2 守护式往返（`lap_map.py`）

走 `/nav/velocity`（同一时刻唯一客户端，见 §8.4）。每段直行前
`require_free_space(dist, 0.35, 2.5)`：护栏 `min_z` 需 ≥ `dist + 0.35`，否则**原地拒、
不倒车**；转向按整段扫角给超时、无进展即中止；任何异常结束必发零速并 `nav off`。

### 9.3 2026-12-07 实测与回环证据

在 10 m × 3 m 场地、`front_guard` 守护下跑了 360° 原地全景 + 1.8 m 外伸（走 0° 那条
2.56 m 走廊，不横移、不碰 0.73 m 那侧墙）。归档库
`~/.ros/xlerobot_nav_outback18_20261207.db`（35 M）：77 关键帧、80 节点、
**21 条回环闭合（type=1）**：

- **13 条原地重访 + 8 条带位移（0.59–1.12 m）**（2026-12-08 按 `db_report.py` 的位姿距离
  口径复测，<0.5 m 判原地；旧版"9 原地 + 12 带位移 0.15–1.79 m"出自后已丢失的 /tmp 脚本
  口径，与最终优化位姿不符，以本版为准，证据 `docs/evidence/20261208_db_report_outback18.txt`）；
- 带位移 8 条：帧 703–711 → kf 1（0.60–1.12 m）+ 帧 945–950 → kf 640（≈0.595 m）——
  外伸腿重看到起点区域时闭合，证明回环匹配确实跟上了底盘位移；
- 原地重访集中在帧 713–719 → kf 1 与 918–921 → kf 1（0.02–0.46 m）——同处反复重看
  的自匹配。

**回环门限可信性的直接证据**：把车**手搬**回原点时栈仍开着，RTAB-Map 连续生成
`3314→717`、`3321→717` 等闭合候选，**全部被拒**（平移 ~0.9 m、航向 ~141°，
24–37× `RGBD/OptimizeMaxError` 的 3σ 门限）。真的重访会被接受（上面 21 条），
假的重访（手搬）会被拒——这条比“能闭合”更值钱。

### 9.4 诚实边界（仍未验证 / 仍是临时值）

- 机器人**并未真正走回原点**：回程因护栏只读到 2.07 / 1.58 m 被拒，之后是**手动搬回**。
  所以这是“回环在带位移下被触发 + 假回环被拒”，**不是**“走出去再走回来、量原点残差”
  的闭环精度测试。**3×3 m 闭环、走回原点的残差、真机 footprint 仍未做。**
- **独立硬件 deadman/急停尚未实现**：2026-12-07 17:31 笔记本断电时机器人被确认**直行**
  （最后一条 x 速度残留在轮舵机里——STS3215 速度模式下 `Goal_Velocity` 会持久化到
  舵机，控制进程与 0.6 s 软件租约随笔记本一起消失，就没人再写 0）。**软件侧已补强**：
  `robot_api` 现在捕获 SIGTERM/SIGINT，先写零速再退出（2026-12-07，离线回归 5 项；
  **同日抬轮现场验证**：0.05 m/s 行进中 `stop_demo.sh`，SIGTERM→`shutdown` 事件
  242 ms，停后两轮编码器 9/10≈0——`systemctl stop` / `stop_demo.sh` / `kill <pid>`
  在运动中是安全停机）。但
  `stop_now.sh` / `estop_key.sh` 仍是**软急停**（依赖笔记本 + 人在场），`kill -9` /
  进程崩溃 / 笔记本断电仍会漏掉，本机物理急停只是底盘电源开关 / 电池接头。
  设计见 `docs/plan_deadman_estop.md`（Pico + NO 继电器只断轮子 12 V）。实现独立
  deadman 前，任何自主运动必须有人守在车旁、急停在手。
- `nav2_params.yaml` 的 `allow_unknown:true` 仍是临时值，footprint 仍是 `±0.45 × ±0.35 m`
  保守占位；Nav2 尚未在本张干净地图上启动过。

### 9.5 2026-12-08：/tmp 工具版本化、DB 复测口径与摆位几何更正

服务器重启清掉 /tmp，四个现场脚本重建并**版本化进本目录**（§1 新增行），日志归档
`docs/evidence/`。`db_report.py` 的口径 = 两关键帧最终优化 map 位姿的欧氏距离
（<0.5 m 判原地）；旧口径脚本已丢失，文内新旧数字不一致处以 `docs/evidence/` 报告为准
（含 1mloop 库"0 条回环"误述的修正：实有 4 条原地重访闭合、0 条带位移）。

摆位几何更正：环线矩形从**起点朝车头方向延伸**，起点即矩形后角——正后只需 ~0.4 m
（车身余量），不是居中后"前后各 4.5 m"。按此标准开阔角（0° clear >6.0 / 30° 3.62 /
60° 2.73 / 90° 2.71 / 120° 2.91 / 150° 1.71 / 180° 1.11 / 210° 0.68 / 240° 0.73 m）
满足 **4.0×1.2 m** 环线（长边 4.0+0.35 余量、短边 1.2 在 2.71 m 左侧净空内）。
当天用户换位（走廊中间）的全扫描四周 1.14–3.31 m，过窄否决。

IMU 校核：D455 陀螺 `/camera/camera/gyro/sample` 199 Hz 在流；跑圈时后台起
`imu_heading.py` 记录航向，圈结束与轮式积分对 360°（独立传感器差值 = 纯打滑）。

2026-12-08 下午（GPU USB 控制器挂死后重启恢复，D455 回到 2-3 口 5 Gbps）开阔角
360° 复扫（补 270–330° 缺角）：0° clear >6.0 / 30° 2.90 / 60° 1.99 / 90° 1.99 /
120° 1.71 / 150° 3.56 / 180° 1.07 / 210° 1.10 / 240° 1.23 / 270° 1.44 / 300° 1.51 /
330° 2.00 m。上午 210°/240° 的 0.68/0.73 m 近障确认为**用户本人**（插电站位），
复扫时人在车侧，真实环境为 1.10/1.23 m。全向最小 1.07 m（正后），4.0×1.2 m 环线
四项余量（前 >6.0≥4.35 / 左 1.99≥1.55 / 右 2.00≥0.45 / 后 1.07≥0.4）全部满足。

同一复扫完成三方交叉校核（独立传感器第一次真实数据）：轮式 odom 积分 329.3°、
IMU（修正后 yaw=−wy）327.4°、环境裁决（终点车头前方实测 1.99 m，与复扫表 330°
方位的 2.00 m 一致）≈330°——三者差 1.9°（0.6%）。有效轮距 0.543 m 验证通过；
scan360 设计上限即 330°（`range(0,360,30)`，0° 扇区在起点采样），非缺失。

**上段"4.0×1.2 m 四项余量全部满足"的结论 2026-12-08 下午被推翻**（保留原文作记录）：
4.0×1.2 m 环线开跑后第 3 腿（1.2 m 短边，朝 90°）前护栏拉闸——车头前方 0.58 m 处
是**墙根**（用户确认"就是靠墙头底下的那个，这个测试环境空间没那么大"）。根因是
**30° 扇区走廊扫描的盲区**：护栏/扫描的 1 m 宽走廊在 4 m 距离只覆盖扇区轴 ±7.1°，
偏离轴 8.3° 的墙根同时落在 0° 与 30° 两个采样走廊之外（0° 采样"clear >6.0 m"、
30° 采样 2.90 m 都不包含它），于是"前 >6.0 / 左 1.99 m"的表高估了可摆位空间。
事件全程（时间线、IMU 记录的手动转动、RTAB 被拒回环）见
`docs/evidence/lap4x12_abort_20261208/`。

教训与规程（2026-12-08 起）：
1. **摆位依据必须用 10° 级密扫**（`scan360.py --step 10`，36 扇区，~75 s）重建
   r(θ) 边界曲线，30° 扇区表只作粗筛；
2. 环线尺寸按**实测边界 − 0.35 m 护栏余量**定（该场地预期 ~2.0×0.8 m 量级）；
3. 圈中/圈后车一旦被手动搬扶，里程计↔真值对应即失效，该库证据作废：
   停栈 → 归档删除库 → 重新摆位（IMU 与 RTAB 拒绝回环都是事后发现手动搬动的
   独立通道，但都只能"事后"，不能替代规程）。

### 9.6 2026-12-08 傍晚：10° 密扫 + 2.5×0.65 m 环线（5/8 中止）

按 §9.5 的规程先做 10° 密扫（`scan360.py --step 10`，36 扇区，6.0 m，odom 349.5°；
IMU 修正后 353.4° → **odom 少读 3.9°**）。关键净空：0/10° clear >6.0，20° 4.09，
50° 2.27，60–90° 2.13–2.16，100–140° 1.96–2.09，150° 3.79，160–250° 1.06–1.18，
260–320° 1.26–1.37，330° 1.81，340° 3.52，350° clear。据此定 **2.5×0.65 m 逆时针**，
清距 0.35 m、速度 0.05 m/s、`--wheelbase 0.543`；全程护栏 0.60 m + 锁头。

实际结果（`lap_map.py`）：

```
[1/8] long  +2.5   ds=+2.499  heading=+1.2    (51.7s)
[2/8] turn  +90                 heading=+89.3   (17.7s)
[3/8] short +0.7   ds=+3.160  heading=+90.9   (13.8s)
[4/8] turn  +90                 heading=+179.5  (17.8s)
[5/8] long  +2.5   ds=+5.670  heading=+181.7  (51.6s)
HTTP 409: navigation is off
```

第 6 腿只转到 68.2°（IMU）/ 55.4°（ROS `/odom`）就被 `robot_api` 停车。IMU 独立校核：
两 90° 转为 88.65° / 89.05°（odom 89.3° / 90.2°），第 5 腿末 IMU 修正 179.9° vs
自报 181.7°（差 1.8°）；5°/s 段实测 5.11–5.15°/s。结论：**直腿和转向的重复性通过，
但没走到 A 点闭合，不能称环线成功**。

中止主因（不是护栏、不是墙）：

- `robot_api` `hardware_monitor` 在 **16:43:42.904 读到 max_temp=80 °C**，立即
  `_stop()` + nav off；**16:43:44.910 回到 41 °C**（2.0 s，物理上不可能）。
  18 分钟内同类还有 66 °C×2、63 °C×1（其中两次在空闲期），当前实现**无去抖、
  不记录是哪颗舵机**。环线下一次速度 POST 收到 409，干净中止、零速。
- 16:46:34–45 用户把车搬去充电：IMU 峰值 76°/s、航向 +106.5°，`/odom` 位姿不变
  （轮子没滚）→ 纯搬运；16:46:45 护栏 0.49 m 见人 latch（正确）。该库按规程作废：
  归档 `~/.ros/xlerobot_nav_abort_lap25x065_20261208.db`（55.7 MB），活路径已清空。

两个问题当晚已修（离线回归新增 25 项，`./scripts/check.sh` 594 项全绿；未动车）：

1. **温度保护去抖**：`motor_limits.ThermalDebounce` + `apply_thermal_debounce`，
   默认 `config.yaml robot.thermal_debounce_samples: 2`。连续 2 个 2 s 采样 ≥65 °C
   才停车；第一个超温采样降级为 `slow`（警告，不切运动），真实过热最多晚 2 s 停车；
   电压故障仍即时、且不会被温度去抖降级。`hardware.state` / `hardware.jsonl` /
   `/health/hardware` 现在带 `hot_motor`、`hot_motor_temp_c`、`thermal_confirm`
   （如 `base_left_wheel`、`2/2`），坏读数可定位到具体舵机。无读数时计数器冻结
   （掉总线不等于降温）。
2. **`wheel_odom.py` 回绕**：旧的 `MAX_DELTA_COUNTS=2048` 把正常的 0/4096 回绕
   （如 `right=4071`、`left=-4083`）也当跳变 `re-seeding`，每次丢 13–25 counts
   （1.3–2.4 mm），本圈 18 次。现改为 `wheel_odom_math.unwrap_delta` +
   `delta_allowance`：按 **tick 间隔 × 物理上限 3200 counts/s** 算允许增量，
   近整圈（|raw| 补到 4096 后 ≤ 允许量）判为正常回绕并保留，只有“既非小步、
   也非回绕”的跳变（API 重启清计数、寄存器坏读）才重播种。20 Hz 下限 64 counts，
   上限半圈（12 位编码器的固有歧义）。
   中止点 ROS `/odom` 237.1° vs IMU 248.2°（差 11°）仍未定论，下一圈带 rosbag
   复现后再判断是否还有停车瞬间的读时序问题。

证据：`docs/evidence/lap25x065_abort_20261208/`（README + 密扫表 + 环线日志 +
两份 IMU CSV + 硬件 66/63/80 °C 迁移 + DB 报告）。

### 9.7 2026-12-08 晚间：新位置全 8 腿闭环（lap4）+ 总线争用修复

车被搬动后**重新摆位 + 新 10° 密扫**（36 扇区、6.0 m；odom 349.2° / IMU 354.5°；
护栏未 latch）。关键净空：0/10° >6.0/5.74 m，20–100° 2.02–3.59，110–140° 1.86–2.07，
150–160° 3.75/3.69，170–250° 1.15–1.26（后墙），260–320° 1.36–1.51，330–350° 2.15/4.31/>6。

**起跑两次失败，根因是 `/nav` 入口总线争用**（`robot_api` 的 `stop_base()` 直接写总线，
绕过 `BUS_LOCK`，与 20 Hz `/base/odom` 读并发触发 STS `Port is in use`，`/nav on` 回 500）：
修复 = `_stop_base()` 全部走 `_rmw` 锁 + `_rmw` 对 `Port is in use` 重试 2 次
（`BUS_RETRY_S=0.15`，不持锁等待）；离线回归新增 `test_bus_retry` 5 项 → **599 项全绿**；
现场连续 2 次 `/nav on` HTTP 200、头部锁定、轮子计数不变。

随后完整 8 腿跑通：

```
[1/8] long  +2.5   ds=+2.499  heading=+1.0   (51.6s)
[2/8] turn  +90                heading=+89.5  (17.8s)
[3/8] short +0.7   ds=+3.160  heading=+91.1  (13.9s)
[4/8] turn  +90                heading=+179.6 (17.8s)
[5/8] long  +2.5   ds=+5.673  heading=+181.6 (51.7s)
[6/8] turn  +90                heading=+269.6 (17.7s)
[7/8] short +0.7   ds=+6.337  heading=+271.1 (13.9s)
[8/8] turn  +90                heading=+359.3 (17.7s)
FINAL ds=+6.351 m heading=+359.3 deg   (rc=0)
```

**三方航向核对（终点）**：原始编码器积分（轮距 0.543，5 Hz 采样解绕）**+360.1°**、
IMU **+361.2°**、lap_map 自报 **+359.3°**——最大偏差 1.2°，**11° 差不再复现**。
结论：11° 差来自上次 409 掐断瞬间 `/odom` 与 IMU 的时间对齐 + 旧代码 18 次回绕丢增量，
不是 wheel_odom 的系统缺陷。

**两修复现场验证**：中途一次 `base_right_wheel 74 °C` → `thermal_confirm=1/2` **未停车**
（下采样回 41 °C）；全程 `grep -c "encoder jump" launch.log` = **0**（上一圈 18 次），
>2048 counts 的 39 个 tick 全部为正常回绕。

**未达成 → 修正为达成**：RTAB 运行时 432 条 loop-closure WARN 曾被误读为"全 rejected=未闭环"。
其实那些是 inliers 不足（`Rtabmap.cpp:3172`）与图优化后超 `RGBD/OptimizeMaxError=3σ` 的批次回滚
（`Rtabmap.cpp:4018/4062`），被回滚条目不进最终库。**最终库 `~/.ros/xlerobot_nav.db`
（18:23 停栈落盘）有 50 条全局闭合 = 36 原地 + 14 带位移**，含环线途中带位移闭合
（99→1081/1084/1087/1090/1093，pose_dist ≈0.55 m），地图已被回环优化——**视觉闭环达成**。
护栏在环线后静止期按 0.60 m 拉停 13 次（最小 0.33 m，后墙方向）。

证据：`docs/evidence/lap25x065_full_20261208/`（README + lap 日志 + IMU/计数采样 CSV +
分析脚本/输出 + `db_report_lap4.txt` 50 条闭合 + 密扫表 + 护栏日志）。活地图
`~/.ros/xlerobot_nav.db`（61 MB，134 关键帧）。
