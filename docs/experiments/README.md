# 实验档案索引

本目录保存**可长期引用的实验设计与结果**（入 git，体积小）。
对应的**原始数据**不入 git，存放在 `data/experiments/<名称>/`（`data/` 被 `.gitignore` 忽略），
通过 `MANIFEST.sha256` 校验和绑定。

| 实验 | 日期 | 设计 | 流程 | 数据字典 | 结果 | 原始数据 |
|---|---|---|---|---|---|---|
| Nav2 目标稳定性 | 2026-12-09 | [DESIGN](20261209_nav_goal_stability/DESIGN.md) | [PROCEDURE](20261209_nav_goal_stability/PROCEDURE.md) | [DATA_DICTIONARY](20261209_nav_goal_stability/DATA_DICTIONARY.md) | [RESULTS](20261209_nav_goal_stability/RESULTS.md) | `data/experiments/20261209_nav_goal_stability/`（272 MB / 107 文件） |

## 约定

1. **原始数据不入库**：日志、CSV、rosbag、RTAB-Map 库体积大，放在 `data/experiments/`。
   每个实验目录必须含 `MANIFEST.sha256`，并在本文档表格中登记。
2. **小体积结论入 git**：设计、流程、数据字典、结果表、关键 CSV（< 1 MB）放
   `docs/experiments/` 或 `docs/evidence/`。
3. **必须写负面结果**：失败、中止、被推翻的假设都要记录（论文的讨论部分需要）。
4. **必须写效度威胁**：无外部真值、IMU 偏置、样本量、环境非受控等（见各实验 DESIGN §6）。
5. **可复现性**：PROCEDURE 必须包含前置检查、确切命令、中止条件与收尾归档步骤。
6. **搬车与停栈**：搬车前必须停掉建图栈；否则地图污染、里程计↔真值失效。

## 已有现场证据（非本目录）

`docs/evidence/` 下按日期归档的现场证据（见 `docs/evidence/README.md`）：
`lap25x065_abort_20261208/`、`lap25x065_full_20261208/`、`lap4x12_abort_20261208/`、
`nav2_goal030_20261208/`、`nav2_finish_20261208/`。
