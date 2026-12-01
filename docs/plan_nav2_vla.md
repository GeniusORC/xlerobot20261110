# P5 — 能力扩展路线：Nav2 / RTAB-Map 与 ACT/VLA 策略

更新：2026-11-29
状态：**规划 + 第一步已实现（演示数据录制）；其余未实现、未验证。**
范围：Route A（离线/本地安全演示）之上的可选能力，不改变“非医学诊断”的对外口径。

---

## 0. 先说结论（诚实边界）

| 阶段 | 现在能不能做 | 阻塞 |
|---|---|---|
| 录制演示数据 | ✅ 已实现（`scripts/demo_record.py`） | 无（合成模式离线可测） |
| 转成 LeRobot 数据集 | 🟡 需要真机录一段真实数据 | 舵机总线未恢复 |
| 训练 ACT | 🟡 笔记本 CPU 可跑小模型，但需要数据 | 同上 |
| 机上跑策略 | 🔴 未实现 | 需要真机 + 安全包络验证 |
| Nav2 / RTAB-Map | 🟡 Stage 0/1/2 + Stage 3 全栈静态验证已通过（六节点 active、零 FATAL），闭环移动未做 | 落地目视确认转向；闭环定位精度待测 |

没有真机数据之前，任何“已经会做 XX”的说法都不成立。

---

## 1. 现有可复用的东西

| 能力 | 入口 | 说明 |
|---|---|---|
| 头部 RGB | `GET :8080/snapshot/head` | D455 彩色图 |
| 深度 | `GET :8080/snapshot/head_npz` | 彩色 + 深度 + 内参 |
| 12 个关节角 | `GET :8090/arm/state` | 归一化位置，左右各 6 |
| 头部姿态 | `GET :8090/head` | pan/tilt |
| 底盘速度 | `POST :8090/velocity` | 0.6 s 租约，超时自停 |
| 跟随开关 | `POST :8090/follow` | 急停/“停下”会撤销 |
| 电压/温度 | `GET :8090/health/hardware` | 2 s 轮询 |

这些接口就是策略运行时的输入/输出边界。**策略只能通过它们动，不能直接开串口。**

---

## 2. 阶段 A：演示数据（已实现）

```bash
# 离线自检
.venv/bin/python scripts/demo_record.py --synthetic --seconds 2 --out /tmp/demo

# 真机录制（只读，不发命令）
.venv/bin/python scripts/demo_record.py --task "把杯子拿起来" --seconds 30
```

产物：

```
data/demos/<stamp>-<task>/
  meta.json     schema=xlerobot-demo/1, fps, steps, frames, joint_order
  steps.jsonl   {i, t, frame, joints{12}, head{pan,tilt}, base{x_vel,theta_vel}}
  frames/NNNNNN.jpg
```

**通过标准**：`validate_episode()` 返回 `ok: true`；缺帧/步数不一致时退出码非 0。
建议每个任务录 20–50 段，每段 20–40 s，同一初始位姿。

已知限制：
- 10 Hz 采样，不是 30 Hz；ACT 训练前需要插值或按时间戳重采样。
- 只录头部相机；手腕相机修好后应加入第二路。
- 没有动作标签之外的“成功/失败”标注，需要人工在 `meta.json` 补 `outcome`。

---

## 3. 阶段 B：转 LeRobot 数据集

目标格式：LeRobot 0.6.1 的 `LeRobotDataset`（`observation.images.head`、
`observation.state`、`action`）。转换脚本**尚未实现**，计划：

1. 按 `meta.json.fps` 对齐时间戳，丢掉落帧；
2. `observation.state` = 12 关节角 + 头部 pan/tilt；
3. `action` = 下一帧的 12 关节角（位置控制），底盘速度单独存为
   `observation.base_velocity`，暂不参与动作；
4. 用 `lerobot.datasets` 写 parquet + 视频；
5. 逐 episode 用 `validate_episode()` 预检。

**通过标准**：`LeRobotDataset` 能被 `lerobot` 的 dataloader 读出一整个 batch，
图像/状态/动作形状与 `meta.json` 一致。

---

## 4. 阶段 C：训练与离线评估

- 模型：ACT（小参数量）优先，VLA 需要更大算力与更多数据。
- 训练在笔记本/工作站离线进行，**不接机器人**。
- 评估：先在同一批演示上做开环误差；再做“回放同一初始位姿”的闭环。
- 通过标准：开环关节误差 < 5°（暂定），闭环能完成 3/5 次简单抓取。

**红线**：训练失败不等于机器人坏；不要在真机上边训练边调参。

---

## 5. 阶段 D：机上策略运行（安全包络）

策略输出必须经过和遥操作同一条通道：

```
policy -> /velocity (x, theta)  +  /arm/pose 或关节目标
        -> robot_api 的限幅（力矩/加速度/轮速/电压/温度）
        -> 舵机
```

必须同时满足：

- `clamp_body_velocity` 轮速上限（3000 raw）；
- `hardware_monitor` 电压/温度看门狗（<9 V 或 ≥65 °C 停车）；
- 0.6 s 速度租约（客户端崩溃自停）；
- 页面急停、语音“停下”、`/estop` 三条独立通道都能撤销；
- 手臂动作只在**无人靠近**的空地验证，先禁用夹爪闭合。

**通过标准**：人为拔掉策略进程，底盘 0.6 s 内停下；触发急停后策略无法自行恢复。

---

## 6. 阶段 E：Nav2 / RTAB-Map（Stage 0/1 已验证，Stage 2 冒烟通过）

现状：底盘**没有可信的轮式里程计**（`docs/setup.md` 明确写了没有可信编码器），
而 Nav2/SLAM 需要稳定的 `odom -> base_link`。

两条可行路径：

| 路径 | 需要 | 代价 |
|---|---|---|
| A. 视觉里程计（已选） | D455 + RTAB-Map（RGB-D odometry） | 免费，但 CPU 占用高、弱纹理易漂 |
| B. 轮式编码器 | 换带编码器的轮组 / 加外部编码器 | 硬件成本 + 驱动改动 |

### 已定架构

- **RTAB-Map 独占 `map -> odom -> base_link`**，Nav2 只负责规划/控制；
  **不再同时开 AMCL**（两个定位源会互相覆盖 TF）。
- **导航时锁头**（用户 2026-12-01 决定）：D455 装在 360° 头部上，而
  RTAB-Map 把相机当唯一里程计来源；头部一动，`camera_link -> base_link`
  就变，视觉里程计会把“转头”误判成“底盘运动”。因此：
  - `POST /nav {"on": true}` 先关闭 follow、强制释放头部租约，
    再**同步**把头部 ramp 到固定位姿（`navigation.head_pan=0.0`、
    `navigation.head_tilt=-63.6`，后者需真机确认）并锁住；
  - 导航期间 `POST /head` 一律 409；`/follow`、`/velocity`、非 stop 的
    `/command` 也 409，保证**同一时刻只有一个运动所有者**；
  - `/nav` 返回 200 表示头部已到位，bridge 之后才开始发速度。
- **速度通道独立**：ROS 2 `/cmd_vel` → `nav/cmd_vel_bridge.py` →
  `POST /nav/velocity`（0.6 s 租约、m/s + deg/s）。故意不复用 `/velocity`，
  这样“导航”不会在 `/status` 和语音里显示成“跟人”。
- **不允许绕过安全包络**：bridge 只走 HTTP，串口与限幅仍由 `robot_api`
  独占；轮速 3000 raw 上限（≈0.29 m/s）照旧生效。

### 已实现（未提交前先记录）

| 文件 | 作用 |
|---|---|
| `scripts/nav/launch/odom.launch.py` | D455（640×480×30、对齐深度、点云、IMU）+ 静态 TF + RTAB-Map 里程计/SLAM（headless）。角度参数按**度**输入、launch 内转**弧度**。 |
| `scripts/nav/cmd_vel_bridge.py` | `/cmd_vel` → `/nav/velocity`，10 Hz，限速，指令超时发 0，连续 3 次拒绝后退出，退出时 `/nav off`。 |
| `scripts/nav/nav_math.py` | 纯函数：Twist→(m/s, deg/s)、限幅、指令超时；离线 harness 覆盖。 |
| `scripts/robot_api.py` | `NAV` 状态、`/nav`、`/nav/velocity`、`_lock_head`、owner-aware 速度、409 互斥、status `nav`/`nav_client`/`nav_head`。 |
| `scripts/nav/README.md` | 中文现场手册（锁头策略、Stage 0/1 命令、验收、相机冲突）。 |

### Stage 0 结果（真实 D455，2026-12-01）

- 节点全部起来：`/camera/camera`、`/rtabmap/rgbd_odometry`、`/rtabmap/rtabmap`、
  静态 TF。
- 彩色 ~23–30 Hz；RTAB-Map odometry quality 167–201，std dev ~2–4 mm；
  `odom -> base_link` TF 存在；建图 1 Hz。
- **尚未做闭环误差测量**（需人推着走 3 m × 3 m 闭环），所以只能写
  “里程计链路可用”，不能写“建图精度达标”。
- Stage 0 不需要舵机供电：头保持不动（或手拿相机），先验证 RGB-D。

### 锁头真机验证（2026-12-01）

- 总线恢复后实测：pan **23.1 → 0.46**、tilt **-36.2 → -62.5**（目标 0 / -63.6），
  `/nav` 同步 ramp 耗时约 **4.1 s**；期间 `/head` 返回 409，`/nav off` 后头部
  保持在锁定位姿。
- 因此 `cmd_vel_bridge` 的 `/nav` 请求单独用 `--nav-timeout`（默认 20 s），
  不能沿用 `/nav/velocity` 的 0.4 s 超时。

### Stage 1 抬轮实测（2026-12-01，轮子离地，已通过）

- 用 `Present_Position` 增量（独立于速度寄存器）换算轮速，`Present_Velocity`
  交叉核对。0.05 m/s 前进：左 +0.0488 / 右 −0.0488 m/s（镜像安装，两轮反向，
  误差 2.4%）；−0.05 m/s 后退方向对调、误差 2%；+0.171 rad/s 原地转两轮
  同向 +0.0343/+0.0340 m/s（理论 0.0354，误差 3%）；静止相位全部归零。
- 运动中 `/report` 返回体坐标 `x_vel=0.05 m/s`（不再写 raw 计数）；运动中
  `POST /estop` 后 `nav=false`、速度归零，bridge 下一次请求收到 409 后退出。
- **编码坑**：STS3215 `Present_Velocity`（地址 58）是 sign-magnitude
  （bit 15 方向，低 15 位幅值），不是二进制补码。直接读原始字时倒转显示为
  0x81F4=33268，初看像 −3.14 m/s 飞车；实测两轮一致，位置增量证明真实速度
  只有 ~500 steps/s。解码已收敛到 `motor_limits.decode_present_velocity()`，
  并有 7 条离线 harness 用例锁定（509 → 516 checks）。
- **待确认**：+θ 是物理左转还是右转，需要落地目视；若相反，bridge 加
  `--invert-angular`，不改驱动。

### Stage 2–3（Stage 3 全栈静态验证通过，闭环移动待真机）

1. ~~Stage 1：抬轮，确认方向、±20% 速度、急停/断桥停车~~ **完成**（断桥停车
   的租约路径仍待一次 kill -9 复测）；
2. Stage 2 脚手架：`scripts/nav/config/nav2_params.yaml` +
   `launch/nav2.launch.py` + `validate_nav2_config.py`（离线门禁，537 项）。
   冒烟中修掉 5 个真实配置坑：`bt_loop_duration` 必须整数毫秒、VoxelGrid
   `z_voxels ≤ 16`、膨胀半径必须 ≥ footprint 内切半径 0.36 m、collision
   monitor polygon 用 `footprint_topic`、**controller 必须在 launch 里把
   `cmd_vel` remap 到 `cmd_vel_nav` 否则绕过 collision_monitor**；
3. **Stage 3 全栈静态验证（2026-12-01，未发目标）已通过**：四层全部拉起后
   又抓到并修掉三个集成问题——RTAB-Map 默认 `namespace=rtabmap` 导致
   `/map`/TF 不在根命名空间（改 `namespace:=""`）、`behavior_plugins` 漏
   `wait` 导致 bt_navigator 无法加载恢复行为树（补上并加校验）、`_lock_head`
   单次斜坡在总线竞争（`Port is in use`）下会静默失败（追加有界读回保持
   闭环，容差 1.0°，离线假件锁定）。另修 `send_goal.py` 冷节点 TF 缓存
   预热、明确 bridge `--max-angular` 单位是度/秒（正确值 17.0）。最终六个
   生命周期节点在真实 odom TF 下全部 `active`、零 FATAL、两层 costmap 吃
   D455 点云、速度链闭合、bridge 全程发零速且两轮静止；
4. Stage 3 闭环移动（待真机）：先架空发 `NavigateToPose` 确认 +θ 转向符号，
   再落地 3 m × 3 m 闭环；实测含手臂 footprint 后替换占位值。

**通过标准**：3 m × 3 m 回到起点误差 < 0.3 m；`/cmd_vel` 0.1 m/s 时实际速度
±20% 内（0.05 m/s 档已达 ≤3%）；断网/节点崩溃后底盘 1 s 内停；急停后
bridge 收到 409 并退出（已验证）。

> 真机验证的诚实边界：Stage 0 链路、锁头、零速桥接、抬轮轮速/方向/急停，
> 以及 Nav2 节点的配置加载（冒烟）已验证，但底盘还没有在地面按视觉指令
> 走过、也从未下发过导航目标——不能写“能导航”。闭环精度、相机俯仰、
> 含手臂 footprint、+θ 物理转向仍需实测。

---

## 7. 硬件与成本（只有在要做上面阶段时才买）

| 项 | 用途 | 参考价 |
|---|---|---|
| 万用表 | 先诊断掉电（P0） | ¥50 |
| 12 V 电源/电池（按现有标签匹配） | 恢复供电 | 视规格 |
| Jetson Orin Nano Super | 机上跑策略/建图 | ~$260 |
| Anker SOLIX C300 DC | 脱离笔记本供电 | ~$160 |
| （可选）带编码器轮组 | 可信里程计 | 视型号 |

D435 不需要买：现有 D455 更好。

---

## 8. 明确不做

- 不宣称策略具备临床/护理能力；
- 不在有人靠近时让策略控制手臂；
- 不让 Nav2 绕过 `robot_api` 的安全包络；
- 不在舵机总线未恢复、限幅未验证前训练“能跑”的结论。

---

## 9. 下一步（按顺序）

1. 复核舵机供电（2026-12-01 已恢复一次，16/16、约 12 V）：确认 `/health/hardware` 正常。
2. 录 1 段 30 s 真实演示，`validate_episode()` 通过。
3. 实现阶段 B 转换脚本 + 1 个离线测试（合成 episode → 数据集）。
4. 训练一个最小 ACT，先只做开环评估。
5. ~~供电已恢复：导航锁头真机到位，抬轮跑 Stage 1（0.05 m/s，误差 ≤3%）~~
   **2026-12-01 已通过**。~~Stage 2 Nav2 参数/launch（voxel_layer +
   collision_monitor）~~ **脚手架与启动冒烟已完成**。下一步：全栈启动做
   Stage 3，先架空发 NavigateToPose 定转向符号，再落地 3 m × 3 m 闭环。
