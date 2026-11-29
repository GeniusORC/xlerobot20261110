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
| Nav2 / RTAB-Map | 🔴 未实现 | **没有可信的轮式里程计**；需要 ROS 2 + 视觉里程计 |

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

## 6. 阶段 E：Nav2 / RTAB-Map（最大阻塞）

现状：底盘**没有可信的轮式里程计**（`docs/setup.md` 明确写了没有可信编码器），
而 Nav2/SLAM 需要稳定的 `odom -> base_link`。

两条可行路径：

| 路径 | 需要 | 代价 |
|---|---|---|
| A. 视觉里程计 | D455 + RTAB-Map（RGB-D odometry） | 免费，但 CPU 占用高、弱纹理易漂 |
| B. 轮式编码器 | 换带编码器的轮组 / 加外部编码器 | 硬件成本 + 驱动改动 |

建议顺序：先做 **A 的离线建图**（手持/推着机器人走一圈），确认 D455 的
RGB-D odometry 在室内可用；再考虑上 Nav2。

接口设计（未实现）：

```
ROS 2 /cmd_vel  ->  bridge node  ->  POST :8090/velocity  (lease 0.6 s)
ROS 2 /odom     <-  RTAB-Map     <-  D455
```

安全：bridge 必须复用 `robot_api` 的限幅与看门狗，**不能**直接开串口；
Nav2 的速度上限要低于 `wheel_max_raw_speed` 对应的 0.29 m/s。

**通过标准**：在 3 m × 3 m 空地建图，回到起点误差 < 0.3 m；`/cmd_vel` 0.1 m/s
时底盘实际速度在 ±20 % 内；断网/节点崩溃后底盘 1 s 内停。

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

1. 恢复舵机供电（`docs/RUNBOOK_ONSITE.md` §0b），确认 `/health/hardware` 正常。
2. 录 1 段 30 s 真实演示，`validate_episode()` 通过。
3. 实现阶段 B 转换脚本 + 1 个离线测试（合成 episode → 数据集）。
4. 训练一个最小 ACT，先只做开环评估。
5. 视觉里程计离线验证通过后，再讨论 Nav2。
