#!/usr/bin/env python3
"""CLI: ask PEAR for a plan (or parse a saved reply) and print the steps.

Phase A is planning only: this command never contacts robot_api.

Examples
--------
    .venv/bin/python scripts/pear_plan.py "把客厅地上的瓶子指给我看"
    .venv/bin/python scripts/pear_plan.py --file /tmp/pear_reply.txt
    .venv/bin/python scripts/pear_plan.py "前进1米，然后左转90度" --json
"""
from __future__ import annotations

import argparse
import json
import sys

from . import client, plan_parser


def render(plan):
    lines = []
    if plan.get("instruction"):
        lines.append("PEAR 原文：")
        lines.append(plan["instruction"])
        lines.append("")
    if not plan["steps"]:
        lines.append("没有解析到可执行步骤。")
        return "\n".join(lines)
    lines.append(f"可执行 {plan['executable']} / 待补数量 {plan['needs_amount']}"
                 f" / 不支持 {plan['unsupported']}")
    for step in plan["steps"]:
        lines.append(f"{step['index']}. {plan_parser.describe(step)}")
    lines.append("")
    if plan["safe_to_execute"]:
        lines.append("结论：全部步骤都在白名单内（Phase A 仍然不下发命令）。")
    else:
        lines.append("结论：存在待补数量或不支持步骤，整份计划不可直接执行。")
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="PEAR -> XLeRobot 规划器（Phase A：只解析，不控制机器人）")
    ap.add_argument("instruction", nargs="?",
                    help="任务指令；也可用 --file 读取已保存的 PEAR 回复")
    ap.add_argument("--file", help="从文件读取 PEAR 回复，只解析、不联网")
    ap.add_argument("--base-url", help="覆盖 config.yaml 的 pear.base_url")
    ap.add_argument("--request-timeout", type=float,
                    help="提交任务的超时秒数")
    ap.add_argument("--result-timeout", type=float,
                    help="等待 PEAR 推理结果的超时秒数（默认 180）")
    ap.add_argument("--json", action="store_true", help="输出结构化 JSON")
    ap.add_argument("--strict", action="store_true",
                    help="计划不可直接执行时返回退出码 3")
    args = ap.parse_args(argv)

    if args.file:
        with open(args.file, encoding="utf-8") as fh:
            text = fh.read()
    elif args.instruction:
        try:
            text = client.generate_action(
                args.instruction,
                base_url=args.base_url,
                request_timeout_s=args.request_timeout,
                result_timeout_s=args.result_timeout)
        except client.PearError as e:
            print(f"PEAR 调用失败：{e}", file=sys.stderr)
            return 1
    else:
        ap.error("需要任务指令或 --file")

    plan = plan_parser.parse_plan(text)
    if args.json:
        print(json.dumps(plan, ensure_ascii=False, indent=2))
    else:
        print(render(plan))
    if args.strict and not plan["safe_to_execute"]:
        return 3
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
