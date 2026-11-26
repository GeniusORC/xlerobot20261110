# PEAR 在线 API → XLeRobot 0.4.0 控制接入方案

日期：2026-11-25（Phase A 实施 2026-11-26）
状态：**Phase A 已实现**（规划器/解析器/CLI + 36 项离线测试，仍不下发机器人命令）；Phase B 待确认

## 1. 两边实际能力（已实测/读码确认）

### 1.1 PEAR Gradio 服务
- 地址：`https://66eec158620867e250.gradio.live`（Gradio 临时域名，重启即变）
- 唯一公开端点：`POST /generate_action`
  - 入参：`instruction`（自然语言任务字符串）
  - 出参：**纯文本分步动作指令**，不是结构化 JSON，也不带末端位姿
- 调用协议（实测）：两步 SSE
  1. `POST /gradio_api/call/generate_action`，body `{"data":["..."]}` → `event_id`
  2. `GET /gradio_api/call/generate_action/<event_id>`，长轮询，最终一条 `data: ["..."]`
- 实测延迟：约 30–120 秒/次（27B 模型思维链），**只能做任务规划，不能进实时控制环**
- 实测返回样例（输入“前进1米，然后左转90度，再停下”）：
  ```
  当然可以，以下是分步动作指令：
  1. 前进1米。
  2. 左转90度。
  3. 停下。
  ```
- Gradio event_id 短时效，必须“取号→立刻等结果”，不能跨请求复用。

### 1.2 XLeRobot 0.4.0 本机控制面（robot_api，127.0.0.1:8090）
| 接口 | 作用 | 安全机制 |
|---|---|---|
| `POST /command` `{"intent": ...}` | 8 类语义意图：stop/come/report/forward/backward/turn_left/turn_right/look | 需硬件在线，否则 503 |
| `POST /move` `{"forward_m":0.3,"turn_deg":90}` | **带量**的定距移动/定角转向（±2 m / ±180°） | 同上 |
| `POST /follow` + `/velocity` | 连续跟人，速度租约 0.6 s | 不续租自动停；stop/estop 撤销 |
| `POST /head` | 头部 pan/tilt | 单业主租约 |
| `POST /estop` | 急停 | 最高优先 |
- 0.4.0 形态：**轮式底盘 + 双轴头部 + 双臂**；现有 API 的移动面只覆盖底盘/头部。
- 现有本地路由：`voice_web.map_intent` 关键词匹配（无数量解析）；`agent_brain` 是离线/自建 LLM 聊天与命令护栏。

## 2. 关键差距（决定能接什么、不能接什么）

1. **PEAR 训练目标是桌面双臂操作（Franka/ARX/YAM），输出是给 IK+机械臂控制器的“下一个目标位姿”文本；这个 Gradio 部署只暴露了文字步骤，没有位姿字段、没有视觉输入通道。**
2. XLeRobot 0.4.0 的 robot_api 没有“末端目标位姿 → 关节角”的 HTTP 接口；双臂动作目前只在 LeRobot 遥操作/策略栈里。
3. 因此本期能安全落地的是 **PEAR 当“任务规划器”，把自然语言拆成中文步骤，再白名单翻译成底盘/头部命令**；任何“抓/拿/放/夹”类手臂操作一律标记 *unsupported*，不做猜测执行。
4. 30–120 s 延迟决定了它只能用于**任务开始前的一次性规划**，执行期间的闭环仍走本地 map_intent / 跟人租约 / 急停。

## 3. 架构（离线安全优先，复用现有护栏）

```
用户任务（网页输入/语音转写）
   │
   ▼
pear_client.py ── HTTPS 两步 SSE ──▶ Gradio /generate_action
   │  （超时、404/5xx、域名失效 → 返回错误，绝不触发机器人）
   ▼  纯文本步骤
plan_parser.py ── 白名单正则 ──▶ 结构化步骤列表
   │  支持：前进/后退/左转/右转（带米/厘米/度）、停下、过来看我
   │  其余：{"action":"unsupported","raw":"..."}
   ▼
plan_runner.py ── 逐条 ──▶ robot_api
   • /move 执行带量步骤；/command 执行 stop/come/look
   • 每步之间确认 /status；任一步 4xx/503 → 整个计划暂停
   • 任何时刻 /estop、语音“停下”立即终止（租约机制不变）
   • 默认 dry-run：先只展示计划，人工点“执行”才下发
```

- 新增独立模块 `scripts/pear_bridge/`（client/parser/runner + 一个小 Flask 页面挂 8088，127.0.0.1），**不改动** robot_api / voice / health 任何在跑的服务。
- 不把 Gradio 域名写死进代码：放 `config.yaml` 新增节 `pear: {base_url, timeout_s}`，域名换了改配置即可。
- 不新增出站白名单之外的依赖（标准库 `requests` 已有）。

## 4. 分阶段交付（每阶段一个提交 + 离线测试）

### Phase A：只规划，不下发（建议先做，1–2 小时）
1. `pear_client.py`：两步 SSE 封装、超时/重试一次、错误中文化。
2. `plan_parser.py`：中文步骤 → 结构化；带量解析（“前进1米/三十厘米/左转90度”）；白名单外全部 unsupported。
3. CLI：`python -m pear_bridge.plan "把客厅地上的瓶子指给我看"` 打印 PEAR 原文 + 结构化 JSON，不碰机器人。
4. 离线测试进 `experiments/test_harness.py`：用录制的 PEAR 文本做解析夹具，不打网络。

### Phase B：带确认的安全执行（A 验收后）
5. `plan_runner.py`：dry-run → 人工确认 → 逐条调用 `/move`、`/command`；失败即暂停。
6. 网页（8088）：任务框、PEAR 原文、步骤表（每条标注可执行/unsupported）、执行/暂停/急停按钮。
7. 与现有急停/语音“停下”做互斥测试；机器人未连接时只允许 dry-run。

### Phase C：再评估（不在本期承诺）
- 若 PEAR 后续开放带位姿/图像的端点，再评估双臂 IK 链路；需要 LeRobot 0.7.0 硬件验证通过后才考虑。
- 若要语音直连，把 `voice_auto_web` 的长任务（非 map_intent 短指令）转发给本桥，短指令仍走本地零延迟路由。

## 5. 明确不做 / 风险声明
- 不把 PEAR 文本直接当 shell/机器人指令；只允许白名单动作。
- 不做任何抓取/操作类执行声明（0.4.0 无对应 HTTP 控制面，且 PEAR 未在本机硬件验证）。
- Gradio 临时域名与免费链路不保证可用性、无 SLA、数据会经过第三方：**禁止上传老人健康数据、家庭住址等隐私内容**，只发任务短句。
- 所有移动命令沿用 robot_api 的现有限幅（±2 m、±180°、速度租约、急停）。
- 不做临床/安全能力宣称；本桥是演示级任务规划集成。

## 6. 验收方式
- Phase A：CLI 对 5 条录制指令的结构化结果与夹具一致；断网/坏 URL 返回中文错误且退出码非 0；harness 全绿。
- Phase B：机器人未连接时执行按钮禁用；连接后在空地上用“前进 0.3 米 → 左转 90 度 → 停下”实测，语音“停下”可随时打断。

## 7. Phase A 使用方式（已可用）

```bash
# 调 PEAR 并解析（默认读 config.yaml 的 pear.base_url）
.venv/bin/python scripts/pear_plan.py "任务：前进1米，然后左转90度，再停下。请输出分步动作指令。"

# 只解析已保存的 PEAR 回复，不联网
.venv/bin/python scripts/pear_plan.py --file /tmp/pear_reply.txt

# 机器可读输出；--strict 在计划含 unsupported/待补数量时退出码 3
.venv/bin/python scripts/pear_plan.py --file /tmp/pear_reply.txt --json --strict
```

输出约定：
- `action=move`：`forward_m`（正=前进）、`turn_deg`（正=左转），对应 `POST /move`；
- `action=command`：`intent` ∈ stop/come/look/report，对应 `POST /command`；
- `status=needs_amount`：缺距离/角度，执行前必须人工补充；
- `status=unsupported`：手臂操作、跟随模式或未识别文本，附中文原因；
- `safe_to_execute` 只有在全部步骤可执行、数量齐全且未超 ±2 m / ±180° 时才为真。

Phase A 的 CLI **只打印计划，不调用 robot_api**。

## 8. 线上状态与运维注意（2026-11-26）

- 原 Gradio 地址 `https://66eec158620867e250.gradio.live` 已返回 404（临时域名随 demo 重启失效）。
  客户端会返回“PEAR 请求失败（HTTP 404）”并退出码 1，不会产生任何机器人动作。
- 恢复步骤：拿到新的 `*.gradio.live` 地址后，只改 `config.yaml` 的 `pear.base_url`，代码无需改动；
  可用 `curl -s -o /dev/null -w "%{http_code}" <新地址>/gradio_api/info` 先确认 200。
- 该链路是第三方免费服务：只发任务短句，不发健康数据、姓名、住址等隐私内容。
