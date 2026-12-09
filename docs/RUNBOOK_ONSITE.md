# 现场运行手册（回到机器人旁时照此执行）

更新：2026-11-29
适用范围：Route A（离线 / 本地安全演示）。**不包含**临床有效性研究。

本手册只做四件事：把服务安全拉起、排查舵机总线掉电、完成 3D 真机验证（P6）、
修好左腕相机。任何一步失败都不要继续下一步；先看 `data/logs/` 再决定。

---

## 0. 到达后先做离线预检（不动电机）

```bash
cd ~/Documents/xlerobot

# 编译 + 378 项离线 harness（约 1 分钟）
./scripts/check.sh

# 环境/硬件/密钥/绑定检查（不启动服务、不动机器人）
.venv/bin/python scripts/preflight.py
```

通过标准：`check.sh` 输出 `ALL PASS`；`preflight.py` 退出码 0。
`preflight.py` 的 `warn` 不阻塞——例如左腕相机节点缺失会在这里先暴露出来。

---

## 0b. 舵机总线无响应排查（P0：先做这个，再考虑买件）

症状：两个 CH340 适配器都在 `lsusb` 里（`1a86:55d3`），`/dev/ttyACM0/1` 能打开，
内核日志没有 USB 断开/过流，但**两个总线上的舵机全部不应答**（16 个：左右臂各 6 +
头部 2 + 轮子 2）。两个独立适配器同时坏掉的概率极低，所以先怀疑它们共用的供电。

```bash
# 只读诊断，不启动任何服务（robot_api 运行时会占用串口，先停掉）
./scripts/stop_demo.sh
.venv-robot/bin/python scripts/bus_health.py
```

判读：

| 输出 | 含义 | 下一步 |
|---|---|---|
| `OK: every expected servo answered` | 总线正常 | 继续第 1 节 |
| `answered 0/8` 两条总线 | 供电/急停/保险丝 | 按下面顺序查 |
| 一条总线正常、另一条 0 | 该总线的电源或菊花链 | 查该总线的供电与插头 |
| `[wrong_rail_5v]`（约 5.0 V） | 舵机接在 5 V 口上 | 换到 12 V 供电口 |
| `[low]` / `[critical]` | 电压跌落 | 充电/换电源，不要在充电时跑 |

### 先查（免费，按概率排序）
1. **急停按钮**：旋起复位。这是“一下子全死”的第一嫌疑。
2. **舵机电源开关 / 12 V 输出**：确认与笔记本供电是分开的。
3. **保险丝 / 电源分配板保护**：看是否跳闸。
4. **菊花链插头**：适配器到第一个舵机、以及两臂之间的连接器重插。
5. **适配器直插笔记本，不要经过 USB Hub**：Pro 明确提示 hub 后面的同型号适配器
   会“枚举成功但总线像死了一样”。当前 `lsusb -t` 显示两个适配器都在 hub 后面。
6. **不要在充电时运行**：Pro 记录充电会改变舵机供电，导致标定和电流异常。

### 万用表（唯一建议先买的工具，约 ¥50）
在舵机电源端（或分配板输出）量 `+`/`−`：

| 读数 | 结论 |
|---|---|
| ≈ 12 V（Pro 的 `Present_Voltage` 120–135） | 供电正常，查信号线/菊花链 |
| ≈ 5 V（Pro 的 50 左右） | 接错 5 V 口，换 12 V |
| 0 V | 急停/开关/保险丝/电池 |
| 空载 12 V、带载骤降 | 电源功率不足或电池老化 |

### 根治：Pro 式供电拆分（需要改线 + 驱动补丁）
现状（也是 Pro 记录的掉电根因）：`bus1 = 左臂 + 头`，`bus2 = 右臂 + 轮子`。
Pro 的做法是**两条臂单独一路 12 V，头和轮子另一路**，并实测共享臂+头总线在
5/5 次压力测试中掉电。

目标接法：`bus1 = 左臂 1–6 + 右臂 7–12`，`bus2 = 头 7–8 + 轮子 9–10`。
步骤：
1. 把头部两根线从 bus1 菊花链挪到 bus2（头仍是 7/8，与轮子 9/10 不冲突）。
2. 右臂 6 个舵机逐个单独连接、把 ID 从 1–6 改成 7–12
   （`POST /motor {"bus":2,"id":1,"set_id":7}`，一次只接一个）。
3. 把右臂菊花链从 bus2 挪到 bus1。
4. 驱动里右臂 ID 与总线归属需要同步改（`xlerobot_2wheels.py`，作为 `patches/0004-*.patch`）。
   **这一步尚未实现**：等总线恢复、能在真机上验证后再改，避免盲改。
5. 改完用 `scripts/bus_health.py --layout split` 确认 12 + 4 全部应答，并把
   `config.yaml` 的端口说明同步更新。

> 在完成拆分前，P1 的力矩/加速度限幅和电压看门狗只能**降低**掉电概率，不能根治。

### 恢复供电后的确认
```bash
FOLLOW=0 ./scripts/start_demo.sh
curl -s http://127.0.0.1:8090/health/hardware | python3 -m json.tool
.venv-robot/bin/python scripts/bus_health.py --limits
```
通过标准：
- `/health/hardware` 的 `limits.count = 16`，`errors = []`；
- `min_voltage_v` 约 12（不是 5）；`max_temp_c < 60`；
- `bus_health --limits` 读回 `torque=450 accel=40`（臂）/ `torque=650 accel=20`（头、轮）。
  若读回 `accel=254`，说明 `robot_api` 没连上（限幅是在连接时写入的）。

---


## 1. 启动服务栈

```bash
# FOLLOW=0：只让头部跟随，底盘不动（第一次启动建议）
FOLLOW=0 ./scripts/start_demo.sh
```

启动后逐项确认（`service_readiness.py` 也会打印）：

| 服务 | 检查 |
|---|---|
| robot_api 8090 | `curl -s http://127.0.0.1:8090/status` |
| camera_web 8080 | `curl -s http://127.0.0.1:8080/health` |
| health_web 8084 | 浏览器打开 http://127.0.0.1:8084 |
| voice_web 8082 | 浏览器打开 http://127.0.0.1:8082 |
| face_display 8086 | 机器人屏幕出现表情 |

若某项未就绪：

```bash
tail -n 50 data/logs/<服务名>.log
```

日志位置、字段含义和常用排查命令见 **§1b**。

紧急停止：按页面上的**急停**，或 `curl -X POST http://127.0.0.1:8090/estop`，
或直接 `./scripts/stop_demo.sh`。

---

## 1b. 日志位置与排查（出问题先看这里）

全部运行日志都在 **`data/logs/`**（相对项目根；`data/` 不进 git）。
`demo_manager` 给每行加时间戳，各服务格式一致，直接 `tail` / `grep` 即可。

| 文件 | 来源 | 关键内容 |
|---|---|---|
| `data/logs/robot_api.log` | robot_api `:8090` | 连接/限幅、follow 开关、限速/停车、急停、电压温度状态变化 |
| `data/logs/head_track.log` | head_track | 跟随生命周期、`person.found` / `person.lost` / `search.start` |
| `data/logs/camera_web.log` | camera_web `:8080` | 相机打开/租约、取图错误 |
| `data/logs/voice_auto_web.log` | voice_auto_web `:8082` | ASR/TTS、意图解析 |
| `data/logs/health_station_web.log` | health_station_web `:8084` | 采集会话、3D 管线 |
| `data/logs/face_display.log` | face_display `:8086` | 表情显示状态 |
| `data/logs/supervisor.log` | demo_manager | 服务启动/停止/重启 |
| `data/logs/watchdog.log` | demo_manager | 子进程退出码、重启决策、退避 |
| `data/logs/hardware.jsonl` | robot_api | 每 10 s（或状态变化时）的电压/温度时间线 |
| `data/run/head_track.pid` / `.mode` / `.telemetry.json` | track_manager | 运行中的 PID、跟随模式、5 Hz 遥测 |

每个服务日志按 10 MB × 3 轮转（`config.yaml` → `logs.max_bytes` /
`logs.backup_count`），旧的叫 `.log.1/.2/.3`。`hardware.jsonl` 超限转为
`hardware.jsonl.1`。

robot_api 的**结构化事件行**格式：

```
robot_api INFO  follow.on source=http
robot_api WARN  hardware.state from=ok to=low min_v=10.4 max_temp=41 reason="电压偏低 10.4 V"
robot_api INFO  velocity.clamped requested=0.300,25.0 applied=0.225,18.7 cap=3000
robot_api WARN  motion.stop reason=hardware detail="供电 5 V（应为 12 V）"
robot_api INFO  connect.ok attempt=1 motors=16 arm_motors=12 head_motors=2 wheel_motors=2
```

head_track 的对应行：

```
head_track INFO person.found gap=0.0 pan=+3.4 dist=1.2 detector=mediapipe
head_track WARN person.lost pan=-12.0 seen_for=8.2
head_track INFO search.start bearing=-12.0 idle=3.1
```

常用命令：

```bash
# 实时跟踪两个关键服务
tail -F data/logs/robot_api.log data/logs/head_track.log

# 只看结构化事件（跳过 Flask/Werkzeug 访问行）
grep -E " (INFO|WARN|ERROR) " data/logs/robot_api.log | tail -50

# 为什么停车？供电有没有掉？
grep -E "hardware.state|motion.stop|velocity.blocked|velocity.end" data/logs/robot_api.log
tail -20 data/logs/hardware.jsonl | jq -c .

# 跟随有没有跟丢、丢了多久
grep -E "person.found|person.lost" data/logs/head_track.log
```

> Werkzeug 的访问行（`GET /status 200`）**默认关闭**——以前它会把
> `robot_api.log` 刷成 10 MB 的轮询噪声。需要看请求级日志时，启动前设
> `ROBOT_API_ACCESS_LOG=1`。

排障顺序：先看 `hardware.jsonl` 判断是**供电**问题；再看
`robot_api.log` 里 `hardware.state` / `velocity.blocked` 判断是**看门狗**
主动停车；最后看 `head_track.log` 判断是**跟丢**还是**根本没检测到人**。

---

## 1c. Nav2 目标稳定性（2026-12-09）

在 lap4 快照地图上用 `localization:=true` 起栈，确认 `wheelbase_m=0.543`、
总线 16/16、护栏 0.60 m 在线、人在车旁后，使用**相对目标**连续发点：

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/nav/send_goal.py --forward-m 0.3
python3 scripts/nav/send_goal.py --forward-m 0.5
python3 scripts/nav/send_goal.py --forward-m 1.0
```

不要用旧的 `send_goal.py --x 0.3` 作为“再前进 0.3 m”：`--x` 是 map 绝对坐标，
重复发同一个点会让机器人走回旧目标。每发一个目标都要记录：
当前 map pose、脚本打印的 `resolved map goal`、/odom、轮计数、IMU、护栏状态、
Nav2 `result`。通过后标准：位移单调增加、不再回到旧点、航向漂移 < 约 2°、
护栏不 latch、`x_vel/theta_vel` 归零。

若 RPP 报 `detected collision ahead!` 并触发恢复旋转，先停止测试，检查静态地图
障碍是否过期、当前目标是否落在障碍膨胀区；不要在护栏 latch 后强推。当前
`nav2_params.yaml` 已禁用 `use_rotate_to_heading`，原地转必须用 `spin.py`。
证据与未通过项见 `docs/evidence/nav2_finish_20261208/summary.txt`。

---

## 2. P6：3D vs 2D 真机验证（核心待办）

目标：证明**同一次行走**里，稠密 3D 指标与既有 2D 指标一致，且地面拟合稳定。
这不是临床验证，只是工程一致性检查。

### 准备
- 机器人前方 2–3 m 空地，光线正常，人全身入镜。
- **头部和底盘保持静止**：不要开头部跟随，不要开底盘跟随
  （`FOLLOW=0`；健康站里的“采集时跟随”也先关闭）。
- 打开健康站：http://127.0.0.1:8084 。

### 采集
1. 站到画面中间，确认实时 2D 骨架完整。
2. 点“开始采集”，正常来回走 2–3 个来回，然后停下。
3. 等待报告生成（含 `metrics_3d`、`pose3d_*.png`、`cloud_*.ply`）。

### 通过标准（全部满足才算 P6 通过）
| 项 | 期望 |
|---|---|
| 3D 覆盖率 `coverage` | ≥ 0.6（越高越好；低于 0.5 时指数会拒绝给出） |
| 地面拟合 | 地面点占多数、平面不倾斜；点云里地板是平的 |
| 步长 3D/2D 比值 | 约 0.8–1.2（历史合成场景约 0.94） |
| 步速 3D/2D | 同一量级，差异不来自方向反了 |
| CoM 摆动 | 左右对称、无跳变；量级合理（厘米级） |
| 跌倒风险指数 | 与动作表现相符；页面明确写“趋势参考，非医学诊断” |

### 记录
把这次会话的会话 ID、`metrics_3d` 摘要、`pose3d_*.png` 路径写进提交说明或
`docs/PROJECT_STATUS.md` 的 P6 行。**不要**把这次结果说成“临床有效”。

### 常见失败
- 覆盖率低：人离得太远/太近、逆光、地面纹理太少 → 调整距离和光线重采。
- 地面倾斜：采集前机器人被移动过 → 重新开始一次采集（地面只拟合一次）。
- 3D/2D 比值偏离：先检查 `wheelbase`/方向补丁是否仍生效，再看地面拟合。

---

## 3. PEAR 规划器在线验证（拿到新 Gradio 地址后）

只做规划，**不下发机器人命令**。

```bash
# 1) 把新地址写入 config.yaml 的 pear.base_url
# 2) 先确认端点在线（应返回 200）
curl -s -o /dev/null -w "%{http_code}\n" <新地址>/gradio_api/info

# 3) 跑一条短任务，只发任务句，不发健康/身份数据
.venv/bin/python scripts/pear_plan.py "任务：前进1米，然后左转90度，再停下。请输出分步动作指令。"
```

通过标准：输出“可执行 3 / 待补数量 0 / 不支持 0”，且不出现任何机器人动作。
若返回 404：域名已失效，换新地址即可，代码无需改动。

> Phase B（确认后执行）**尚未实现**。实现前不得让 PEAR 直接控制底盘。

---

## 4. 左腕相机修复

已知：左腕 `VIDIOC_REQBUFS errno=19`，右腕正常。

```bash
# 看当前 by-path 节点
ls -l /dev/v4l/by-path/ | grep -E "1\.2|2\.2"
```

处理顺序：
1. 重新插紧左腕 USB（端口 1.2），必要时换一个 USB 口。
2. 重新运行 `.venv/bin/python scripts/preflight.py`，确认“左腕相机节点存在”。
3. 若换口，更新 `config.yaml` 的 `cameras.wrist_left_path`（端口是唯一稳定标识）。
4. 用 `camera_web`（8080）确认四路画面都出图。

---

## 4b. 演示数据录制（P5 前置：ACT/VLA 的第一步）

策略学习需要**同步的（头部图像、关节角、头部姿态、底盘速度）**片段。录制是只读的，
不会给机器人发任何命令；先离线自检格式：

```bash
# 不接机器人/相机，生成一段合成 episode 并校验
.venv/bin/python scripts/demo_record.py --synthetic --seconds 2 --out /tmp/demo

# 真机：人遥操作一遍，录 30 s（数据在 data/demos/，已被 .gitignore 忽略）
.venv/bin/python scripts/demo_record.py --task "把杯子拿起来" --seconds 30
```

输出结构：`meta.json`（任务、fps、帧数、关节顺序）、`steps.jsonl`、`frames/*.jpg`。
校验失败（缺帧、步数不一致）时退出码非 0——**先修数据，再谈训练**。
转换到 LeRobot 数据集格式与训练计划见 `docs/plan_nav2_vla.md`。

---

## 5. 收尾

```bash
./scripts/stop_demo.sh
```

然后：
- `git status` 确认没有把 `data/`、日志、密钥加入版本库。
- 若 P6 通过，更新 `docs/PROJECT_STATUS.md` 的状态表并提交。
- 若 PEAR 域名更新，只提交 `config.yaml` 的 `pear.base_url` 变更。

---

## 安全红线（任何时候都不破）

- 跌倒风险指数是**趋势参考，不是医学诊断**，对外材料统一口径。
- 服务只监听 `127.0.0.1`；不要把端口暴露到局域网/公网。
- 只向 PEAR 发送任务短句，不发送姓名、住址、健康数据。
- 手臂抓取、跟随模式、否定指令（“不要前进”）一律不自动执行。
- 升级 LeRobot 前先过地面里程与 10 分钟遥操作；在此之前保持 0.6.1。
