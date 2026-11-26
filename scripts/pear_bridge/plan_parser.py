#!/usr/bin/env python3
"""Turn PEAR's Chinese step text into a whitelist of XLeRobot actions.

PEAR returns free text such as::

    当然可以，以下是分步动作指令：
    1. 前进1米。
    2. 左转90度。
    3. 停下。

This module parses that into ``{"action": "move", "forward_m": 1.0, ...}``
steps.  Only actions the local ``robot_api`` can actually perform are marked
executable:

* ``move``      -- ``forward_m`` (positive forward) and ``turn_deg`` (positive
                   left), matching ``POST /move``;
* ``command``   -- one of stop / come / look / report, matching
                   ``POST /command``;
* everything else -- ``unsupported`` with a reason (arm manipulation has no
  HTTP control surface on XLeRobot 0.4.0, follow needs a separate tracker).

Anything without an explicit amount (``"前进"`` with no distance) becomes
``needs_amount`` so a runner can ask the operator instead of guessing.  A
negated instruction (``"不要前进"``, ``"请不要停下"``) is never inverted into
the opposite action: it is marked unsupported.
"""
from __future__ import annotations

import re
import unicodedata

MAX_FORWARD_M = 2.0
MAX_TURN_DEG = 180.0

_CN_DIGITS = {"零": 0, "一": 1, "二": 2, "两": 2, "三": 3, "四": 4,
              "五": 5, "六": 6, "七": 7, "八": 8, "九": 9}
_CN_UNITS = {"十": 10, "百": 100, "千": 1000}
_NUM = r"(?:\d+(?:\.\d+)?|[零一二两三四五六七八九十百千半]+)"
_NUM_CAPTURE = "(" + _NUM + ")"

_UNIT_M = {"米": 1.0, "m": 1.0, "厘米": 0.01, "cm": 0.01,
           "公分": 0.01, "毫米": 0.001, "mm": 0.001}

_ARM_WORDS = ("抓", "拿", "放", "夹", "推", "拉", "打开", "关闭", "关上",
              "拧", "倒", "擦", "画", "递给", "捡", "放入", "取出", "握住")
_STOP_WORDS = ("停下", "停止", "停住", "别动", "不要动")
_COME_WORDS = ("过来", "靠近", "到这里", "到我这里", "来一下")
_LOOK_WORDS = ("看我", "看着我", "面向我", "转过来", "看看我")
_REPORT_WORDS = ("报告", "汇报", "状态", "情况")
_FOLLOW_WORDS = ("跟着我", "跟在我后面", "跟随我", "跟我走")

_META_WORDS = ("当然", "以下是", "下面是", "希望", "随时", "请问", "好的",
               "没问题", "输出分步", "分步动作", "动作指令", "有帮助",
               "如果需要", "进一步的帮助")
_FILLER = {"谢谢", "感谢", "完毕", "完成", "结束", "你好"}

# A negated instruction must never be turned into the opposite action.  Exact
# stop phrases ("别动", "不要动") are still stops; anything else containing a
# negation is refused rather than guessed.
_STOP_EXACT_RE = re.compile(r"^(?:别动|不要动|停下|停下来|停止|停住)$")
_NEG_RE = re.compile(r"(不要|禁止|不能|不可以|无需|不用|别)")

_PREFIX_RE = re.compile(
    r"^\s*(?:[-*•·]|\(?\d+[.、)）]|第[零一二两三四五六七八九十百\d]+步)\s*")
_LEAD_RE = re.compile(
    r"^(?:首先|先|然后|接着|随后|最后|再|请|你可以|需要|帮我|任务[:：])\s*")
_SPLIT_RE = re.compile(
    r"[。；;！!\n]+|，|,|(?:然后|接着|随后|最后)|再(?=[前后左右走向往走停转拿放抓])")

_TURN_RE = re.compile(
    r"(向左|往左|左|向右|往右|右)\s*转\s*(?:向|到)?\s*" + _NUM_CAPTURE
    + r"?\s*(?:度|°|deg)?")
_MOVE_RE = re.compile(
    r"(前进|向前(?:走|移动)?|往前走|后退|退后|向后(?:退|移动)?|往后退?)"
    r"\s*(?:走|移动|大约|约|了)?\s*" + _NUM_CAPTURE
    + r"?\s*(米|m|厘米|cm|公分|毫米|mm)?", re.I)


def cn_number(token):
    """Parse ``"三十"``/``"2.5"``/``"半"`` into a float, else ``None``."""
    token = (token or "").strip()
    if not token:
        return None
    if token == "半":
        return 0.5
    if re.fullmatch(r"\d+(?:\.\d+)?", token):
        return float(token)
    total = 0
    current = 0
    for ch in token:
        if ch in _CN_DIGITS:
            current = _CN_DIGITS[ch]
        elif ch in _CN_UNITS:
            unit = _CN_UNITS[ch]
            total += (current or 1) * unit
            current = 0
        else:
            return None
    return float(total + current)


def _clean(fragment):
    text = unicodedata.normalize("NFKC", fragment or "")
    text = _PREFIX_RE.sub("", text)
    text = _LEAD_RE.sub("", text)
    return text.strip(" 　，,。.；;！!、:：()（）")


def _has_action(text):
    return any(word in text for word in
               (_STOP_WORDS + _ARM_WORDS + _COME_WORDS + _LOOK_WORDS
                + _REPORT_WORDS + _FOLLOW_WORDS)) or bool(
                    _TURN_RE.search(text) or _MOVE_RE.search(text))


def _is_meta(text):
    return (not _has_action(text)
            and any(word in text for word in _META_WORDS))


def _move_step(text):
    match = _TURN_RE.search(text)
    if match:
        amount = cn_number(match.group(2)) if match.group(2) else None
        right = "右" in match.group(1)
        step = {"action": "move", "forward_m": 0.0, "turn_deg": None,
                "within_limits": True}
        if amount is None:
            step.update(status="needs_amount",
                        note="未给出角度，执行前需人工补充")
            return step
        turn = -amount if right else amount
        step["turn_deg"] = round(turn, 3)
        if abs(turn) > MAX_TURN_DEG:
            step["within_limits"] = False
            step["note"] = f"超出 robot_api ±{MAX_TURN_DEG:.0f}° 限幅，执行时会被裁剪"
        step["status"] = "executable"
        return step

    match = _MOVE_RE.search(text)
    if match:
        amount = cn_number(match.group(2)) if match.group(2) else None
        backwards = ("后退" in match.group(1) or "退后" in match.group(1)
                     or "向后" in match.group(1)
                     or "往后退" in match.group(1))
        unit = (match.group(3) or "米").lower()
        step = {"action": "move", "forward_m": None, "turn_deg": 0.0,
                "within_limits": True}
        if amount is None:
            step.update(status="needs_amount",
                        note="未给出距离，执行前需人工补充")
            return step
        metres = amount * _UNIT_M.get(unit, 1.0)
        forward = -metres if backwards else metres
        step["forward_m"] = round(forward, 3)
        if abs(forward) > MAX_FORWARD_M:
            step["within_limits"] = False
            step["note"] = f"超出 robot_api ±{MAX_FORWARD_M:.0f} m 限幅，执行时会被裁剪"
        step["status"] = "executable"
        return step
    return None


def classify(fragment):
    """Classify one cleaned fragment into a step dict, or ``None`` to skip."""
    text = _clean(fragment)
    if not text or text in _FILLER or _is_meta(text):
        return None

    if _STOP_EXACT_RE.match(text):
        return {"action": "command", "intent": "stop", "status": "executable"}

    if _NEG_RE.search(text) and _has_action(text):
        return {"action": "unsupported", "status": "unsupported",
                "reason": "否定指令，已拒绝自动执行"}

    if any(word in text for word in _STOP_WORDS) and len(text) <= 8:
        return {"action": "command", "intent": "stop", "status": "executable"}

    if any(word in text for word in _ARM_WORDS):
        return {"action": "unsupported", "status": "unsupported",
                "reason": "XLeRobot 0.4.0 的 HTTP 控制面没有机械臂位姿接口"}

    move = _move_step(text)
    if move:
        return move

    if any(word in text for word in _COME_WORDS):
        return {"action": "command", "intent": "come", "status": "executable"}
    if any(word in text for word in _LOOK_WORDS):
        return {"action": "command", "intent": "look", "status": "executable"}
    if any(word in text for word in _REPORT_WORDS):
        return {"action": "command", "intent": "report", "status": "executable"}
    if any(word in text for word in _FOLLOW_WORDS):
        return {"action": "unsupported", "status": "unsupported",
                "reason": "跟随模式需要 head_track --follow，Phase A 未开放"}

    if len(text) < 4:
        return None
    return {"action": "unsupported", "status": "unsupported",
            "reason": "未识别的步骤，已拒绝自动执行"}


def parse_plan(text):
    """Parse one PEAR reply into a structured, non-executing plan."""
    fragments = [part for part in _SPLIT_RE.split(text or "") if part.strip()]
    steps = []
    for fragment in fragments:
        step = classify(fragment)
        if step is None:
            continue
        step["index"] = len(steps) + 1
        step["raw"] = _clean(fragment)
        steps.append(step)

    executable = sum(1 for s in steps if s["status"] == "executable")
    needs_amount = sum(1 for s in steps if s["status"] == "needs_amount")
    unsupported = sum(1 for s in steps if s["status"] == "unsupported")
    within_limits = all(s.get("within_limits", True) for s in steps)
    plan = {
        "instruction": (text or "").strip(),
        "steps": steps,
        "executable": executable,
        "needs_amount": needs_amount,
        "unsupported": unsupported,
        "within_limits": within_limits,
        "safe_to_execute": (bool(steps) and unsupported == 0
                            and needs_amount == 0 and within_limits),
    }
    if not steps:
        plan["note"] = "没有解析到可执行步骤"
    return plan


def describe(step):
    """One-line human description used by the CLI."""
    status = {"executable": "可执行", "needs_amount": "待补数量",
              "unsupported": "不支持"}.get(step.get("status"), "未知")
    if step.get("action") == "move":
        detail = f"前进 {step.get('forward_m')} m / 左转 {step.get('turn_deg')}°"
    elif step.get("action") == "command":
        detail = f"命令 {step.get('intent')}"
    else:
        detail = step.get("reason", "")
    suffix = f"（{step['note']}）" if step.get("note") else ""
    return f"[{status}] {step.get('raw', '')} → {detail}{suffix}"
