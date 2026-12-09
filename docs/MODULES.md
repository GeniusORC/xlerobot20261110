# 项目模块与路径清单（xlerobot）

> 生成：2026-12-08 · 基线 commit `b9ba808` · 本文件只列路径与一句话职责，不重复各文件内部实现。

## 0. 顶层文件

| 路径 | 职责 |
|---|---|
| `config.yaml` | 唯一配置源：robot（wheel_radius_m / wheelbase_m / motors / cameras / services / logs / arms）；`config_loader.py` 每次进程读取并缓存 |
| `README.md` | 项目总览、Route A/B 范围、启动方式 |
| `requirements-robot.txt` / `requirements-robot07.txt` / `requirements-voice.txt` | 不同运行时依赖组（0.6.1 生产 / 0.7 测试 / 语音） |
| `.gitignore` | 排除密钥、`.db` 活库、上传物等 |

## 1. `scripts/` — 核心代码（按功能分族）

### 1.1 公共服务与配置
| 路径 | 职责 |
|---|---|
| `config_loader.py` | 读取根目录 `config.yaml`，提供 `CFG` 与 `project_path()` / `service_url()` |
| `track_manager.py` | 服务/进程注册表与所有者租约（单实例约束、`/health/hardware` 事件） |
| `demo_manager.py` | 单主演示监管：启动/监督/旋转日志/有界重启；robot_api 的监护人 |
| `log_events.py` | 结构化事件日志（硬件时间线，JSONL） |
| `preflight.py` | 现场预检：配置/解释器/密钥/绑定/硬件 |
| `service_readiness.py` | 服务就绪探测 |
| `env.sh` | 环境变量注入（路径/PYTHONPATH） |
| `check.sh` | 离线门禁入口（调 `experiments/test_harness.py`） |

### 1.2 底盘与舵机
| 路径 | 职责 |
|---|---|
| `robot_api.py` | **底盘/头部/手臂安全包络唯一入口**：`/status` `/base/odom` `/nav` `/nav/velocity` `/motor/*`；wheelbase 命令换算、电压/温度看门狗、BUS_LOCK |
| `motor_limits.py` | 舵机力矩/加速度/轮速限幅 |
| `bus_health.py` | 总线角色/电压/温度诊断（16/16、~12 V） |
| `test_motor_bus.py` / `test_direction.py` / `test_odometry.py` / `test_wheel_speed.py` | 底盘/总线/方向/里程计/轮速真机与假总线测试 |
| `calibrate.sh` | 轮距/轮径标定脚本入口 |

### 1.3 导航（`scripts/nav/`）
| 路径 | 职责 |
|---|---|
| `cmd_vel_bridge.py` | `/cmd_vel`（ROS）↔ `/nav/velocity`（HTTP 短租约）桥 |
| `wheel_odom.py` | 轮式里程计发布 `/odom`（20 Hz，编码器积分，`--wheelbase`） |
| `wheel_odom_math.py` | 纯里程计数学（无 rclpy/HTTP，离线可测：解绕、符号约定） |
| `nav_math.py` | 命令/速度换算数学（`wheel_raw_speeds` / `clamp_body_velocity`） |
| `lap_map.py` | 守护式建图环线（`Odom.step` 增量积分 + `turn_to` + 护栏联动） |
| `spin.py` | **原地转（编码器反馈闭环，2026-12-08 起非时间制）**，只走 `/nav/velocity` |
| `scan360.py` | 360°/10° 密扫净空边界（量程 6.0 m） |
| `front_guard.py` | 净空守护/护栏（默认 0.60 m 拉停） |
| `imu_heading.py` | D455 陀螺独立航向校核（`-wy` 换算、bias 预估） |
| `send_goal.py` | Nav2 goal 发送（`--shutdown` 可选） |
| `probe_object.py` / `scan_rest.py` | 目标/净空探测 |
| `db_report.py` | RTAB-Map 活库回环闭合统计报告 |
| `estop_key.sh` / `stop_now.sh` | 软急停（依赖笔记本+人在场） |
| `launch/odom.launch.py` | 里程计/RTAB-Map 启动（`localization:=true` 模式、wheelbase 默认 0.543） |
| `launch/nav2.launch.py` | Nav2 六节点启动 |
| `config/nav2_params.yaml` | Nav2 参数（RPP `rotate_to_heading_min_angle`、yaw/xy 容差、costmap footprint） |
| `validate_nav2_config.py` | Nav2 配置离线校验 |

### 1.4 头部 / 感知 / 跟随
| 路径 | 职责 |
|---|---|
| `head_authority.py` | 头部运动所有权仲裁 |
| `head_track.py` / `test_head.py` | 头部跟踪 / 头部测试 |
| `person_track.py` | MediaPipe 全身跟随检测（CPU 基准 19 ms/帧） |
| `vision_context.py` | 视觉上下文 |
| `face_client.py` / `face_display.py` | 面部显示客户端 / 屏幕 |

### 1.5 语音 / 对话 / 网页
| 路径 | 职责 |
|---|---|
| `voice_loop.py` / `voice_web.py` / `voice_auto_web.py` | 语音对话/网页语音/自动语音 |
| `agent_brain.py` / `agent_settings.py` | 对话大脑 / 设置 |
| `chat_page.py` / `control_page.py` | 聊天页 / 控制页 |
| `camera_web.py` | 相机网页流（D455 独占：与 ROS driver 互斥） |
| `demo_record.py` | 演示数据录制（ACT 前置，episode 校验） |

### 1.6 健康站（3D 步态/跌倒风险，非医学诊断）
| 路径 | 职责 |
|---|---|
| `health_station_web.py` | 健康站 Web 入口 |
| `health/app.py` `views.py` `store.py` `capture.py` `state.py` `source.py` | Web/存储/采集/状态/数据源 |
| `health/gait.py` `pose.py` `motion.py` `threed.py` `pointcloud.py` `livecloud.py` | 步态/姿态/运动/3D/点云/实时云 |
| `test_health_depth.py` / `test_metric_camera_motion.py` | 健康站真机/指标测试 |

### 1.7 遥操作 / 手臂
| 路径 | 职责 |
|---|---|
| `teleop_base.py` / `teleop_joy.py` / `teleop_joycon_official.py` | 底盘/手柄遥操作 |
| `arm_teach.py` | 手臂示教 |

### 1.8 PEAR / 语音接入 / 安装
| 路径 | 职责 |
|---|---|
| `pear_bridge/`（`client.py` `plan_parser.py` `plan.py` `__main__.py`） | PEAR 规划器（Phase A 只规划，白名单+人工确认） |
| `pear_plan.py` | PEAR 计划入口 |
| `install_systemd.sh` / `systemd_start.sh` | systemd 安装 / 自启 |
| `start_demo.sh` / `stop_demo.sh` | 演示启停（SIGTERM 先停 base 再退出） |
| `identify_wrist_cameras.py` / `test_cameras.py` / `test_d455.py` / `test_lerobot_connect.py` | 相机/相机/激光雷达成像/D455/LeRobot 连接测试 |
| `apply_xlerobot_patches.sh` / `patches/` | LeRobot 0.6.1 补丁应用 |

## 2. `docs/` — 文档与证据

| 路径 | 职责 |
|---|---|
| `PROJECT_STATUS.md` | 状态/路线图/风险/决策记录（PM 视图，持续更新） |
| `RUNBOOK_ONSITE.md` | 现场运行手册（命令/通过标准/失败处理） |
| `setup.md` / `operation_plan.md` / `phase_1_2_summary.md` | 安装 / 运营计划 / 阶段小结 |
| `plan_3d_pointcloud.md` / `plan_deadman_estop.md` / `plan_nav2_vla.md` / `plan_pear_bridge.md` | 各专项设计 |
| `images/` | 架构图（`draw_xlerobot_arch.py` 生成 PNG/SVG） |
| `evidence/` | **测试证据归档（只读，不臆断）**：`lap25x065_abort_20261208/`、`lap25x065_full_20261208/`、`lap4x12_abort_20261208/`、`nav2_goal030_20261208/`、`*_db_report_*.txt`、`*_scan360_*.log`；每目录含 `README.md` 说明 |
| `MODULES.md` | 本清单 |

## 3. `experiments/` — 离线验证（无 ROS/无底盘）

| 路径 | 职责 |
|---|---|
| `test_harness.py` | 主回归（当前 601 项：599 + spin 反馈 2 项），`check.sh` 入口 |
| `run_all.sh` / `run_common.py` | 一键跑批 / 公共 runner |
| `run_gait_pipeline_check.py` / `run_latency_bench.py` / `run_llm_eval.py` / `run_reliability_report.py` | 步态管线/时延/LLM/可靠性 |
| `paper_tables.py` | 论文表格生成 |
| `llm_safety_corpus.json` | LLM 否定指令安全语料 |
| `README.md` | 离线验证说明 |

## 4. `data/` — 运行时数据（不入 git）

| 路径 | 职责 |
|---|---|
| `audio/` | TTS 回复（`reply_*.mp3/wav`，量大不逐条列） |
| `agent/settings.json` | agent 设置 |
| `chat/` `poses/` | 聊天记录 / 姿态数据 |
| `health/` | 健康站采集数据 |
| `experiments/<ts>/` | 演示录制 episode（`review_*` 为人工评审） |
| `logs/` | 结构化事件日志（JSONL） |
| `run/` | demo_manager 旋转输出 |
| `backups/` | 数据库/关键文件备份（含 `xlerobot_nav_polluted_20261208.db`） |

> RTAB-Map 活库在 `~/.ros/xlerobot_nav.db`（61 MB / 134 节点 / 50 闭合，2026-12-08 落盘）。

## 5. `XLeRobot/` — 上游 LeRobot 0.6.1（vendor，打补丁使用）

| 路径 | 职责 |
|---|---|
| `software/` | 主库（策略/数据/遥操作） |
| `hardware/` | 硬件控制 |
| `web_control/` `simulation/` `XLeVR/` `others/` | 网页控制 / 仿真 / VR / 其他 |
| `docs/` `README.md` `README_CN.md` | 上游文档（本项目以 0.6.1 为主，0.7 仅测试） |

## 6. 其他顶层目录

| 路径 | 职责 |
|---|---|
| `models/` `papers/` | 模型权重 / 论文资料 |
| `desktop/` | 桌面端素材 |
| `.venv/` `.venv-cad/` `.venv-robot/` `.venv-robot07/` | 虚拟环境（主 / CAD / robot 0.6.1 / 0.7 测试） |

## 7. 关键运行拓扑（快速定位用）

- 底盘安全包络：`robot_api.py`（127.0.0.1:8090）← 所有运动入口；**不直连串口**。
- 导航运动链：`send_goal.py` → Nav2 → `/cmd_vel` → `cmd_vel_bridge.py` → `/nav/velocity` → `robot_api.py`。
- 里程计：`robot_api /base/odom` → `wheel_odom.py` → `/odom` → RTAB-Map（只做 map/回环）。
- 建图环线：`scan360.py`（边界）→ `lap_map.py`（走线）+ `front_guard.py`（护栏 0.60 m）。
- 原地转：`spin.py`（反馈闭环，不经 Nav2 路径）。
- 离线门禁：`./scripts/check.sh` → `experiments/test_harness.py`（601 项）。
