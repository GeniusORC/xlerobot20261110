#!/usr/bin/env python3
"""Minimal client for the PEAR Gradio ``/generate_action`` endpoint.

The deployed demo is a two-step Server-Sent-Events API:

1. ``POST {base}/gradio_api/call/generate_action`` with ``{"data": [text]}``
   returns ``{"event_id": "..."}``.
2. ``GET  {base}/gradio_api/call/generate_action/{event_id}`` streams
   ``event:``/``data:`` lines; the final non-null ``data`` line holds the text.

Gradio event ids are short-lived, so the POST and the GET must happen back to
back.  The base URL is a temporary ``*.gradio.live`` domain and belongs in
``config.yaml`` (``pear.base_url``), not in code.

This module performs network I/O only; it never talks to the robot.
"""
from __future__ import annotations

import json

import requests

from config_loader import CFG

DEFAULT_REQUEST_TIMEOUT_S = 30.0
DEFAULT_RESULT_TIMEOUT_S = 180.0
_CALL_PATH = "/gradio_api/call/generate_action"


class PearError(RuntimeError):
    """Any PEAR-side failure, with a user-readable Chinese message."""


class PearTimeout(PearError):
    """The planner did not finish inside the configured deadline."""


def default_base_url():
    return str((CFG.get("pear") or {}).get("base_url") or "").strip()


def _timeout(key, fallback):
    try:
        value = float((CFG.get("pear") or {}).get(key, fallback))
    except (TypeError, ValueError):
        return fallback
    return value if value > 0 else fallback


def validate_base_url(url):
    """Return the base URL without a trailing slash, or raise ``PearError``."""
    url = (url or "").strip()
    while url.endswith("/") and not url.endswith("://"):
        url = url[:-1]
    if not url:
        raise PearError("未配置 PEAR 地址：请填写 config.yaml 的 pear.base_url")
    if any(ch in url for ch in "\r\n\t "):
        raise PearError("PEAR 地址包含空白字符")
    if not (url.startswith("http://") or url.startswith("https://")):
        raise PearError("PEAR 地址必须是 http:// 或 https://")
    if url in ("http://", "https://"):
        raise PearError("PEAR 地址缺少主机名")
    return url


def _decode_data(raw):
    """Decode one SSE ``data:`` payload into text (or ``None``)."""
    try:
        value = json.loads(raw)
    except (TypeError, ValueError):
        return raw or None
    if isinstance(value, (list, tuple)):
        value = value[0] if value else None
    if value is None:
        return None
    return value if isinstance(value, str) else str(value)


def parse_sse(lines):
    """Consume decoded SSE lines and return the final assistant text.

    Heartbeats (``data: null``) are ignored; an ``event: error`` line raises
    ``PearError`` with the server's message.  Pure function so the offline
    harness can exercise it without a network.
    """
    event = ""
    for line in lines:
        if line is None:
            continue
        line = str(line).rstrip("\r")
        if not line:
            event = ""
            continue
        if line.startswith("event:"):
            event = line.split(":", 1)[1].strip()
            continue
        if not line.startswith("data:"):
            continue
        text = _decode_data(line.split(":", 1)[1].strip())
        if text is None:
            continue
        if event == "error":
            raise PearError(f"PEAR 返回错误：{text}")
        return text
    return None


def generate_action(instruction, base_url=None, request_timeout_s=None,
                    result_timeout_s=None, session=None):
    """Ask PEAR for a step-by-step action plan and return its raw text."""
    text = (instruction or "").strip()
    if not text:
        raise PearError("任务指令不能为空")
    base = validate_base_url(base_url or default_base_url())
    req_timeout = float(request_timeout_s or _timeout(
        "request_timeout_s", DEFAULT_REQUEST_TIMEOUT_S))
    res_timeout = float(result_timeout_s or _timeout(
        "result_timeout_s", DEFAULT_RESULT_TIMEOUT_S))

    own_session = session is None
    http = session or requests.Session()
    try:
        try:
            resp = http.post(f"{base}{_CALL_PATH}",
                             json={"data": [text]}, timeout=req_timeout)
        except requests.Timeout as e:
            raise PearTimeout("连接 PEAR 超时，请检查网络或稍后重试") from e
        except requests.RequestException as e:
            raise PearError(f"无法连接 PEAR：{type(e).__name__}") from e
        if resp.status_code >= 400:
            raise PearError(f"PEAR 请求失败（HTTP {resp.status_code}）")
        try:
            event_id = resp.json().get("event_id")
        except ValueError as e:
            raise PearError("PEAR 返回的不是 JSON（域名可能已失效）") from e
        if not event_id:
            raise PearError("PEAR 没有返回 event_id")

        try:
            with http.get(f"{base}{_CALL_PATH}/{event_id}", stream=True,
                          timeout=(10.0, res_timeout)) as stream:
                if stream.status_code >= 400:
                    raise PearError(
                        f"PEAR 结果读取失败（HTTP {stream.status_code}）；"
                        "event_id 可能已过期")
                result = parse_sse(stream.iter_lines(decode_unicode=True))
        except requests.Timeout as e:
            raise PearTimeout(
                f"PEAR 规划超过 {res_timeout:.0f} 秒仍未完成") from e
        except requests.RequestException as e:
            raise PearError(f"读取 PEAR 结果失败：{type(e).__name__}") from e
        if not result:
            raise PearError("PEAR 没有返回动作文本")
        return result
    finally:
        if own_session:
            http.close()
