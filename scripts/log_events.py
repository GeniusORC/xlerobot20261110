#!/usr/bin/env python3
"""Structured one-line events and a small JSONL history file.

Why this exists
---------------
The services run under ``demo_manager``, which prefixes whatever they print
with a timestamp and appends it to ``data/logs/<service>.log``.  Until now
``robot_api`` printed almost nothing of its own, while Flask's Werkzeug access
log wrote one line per request: ``robot_api.log`` had reached 10 MB of
``GET /status`` and not a single line about limits, supply voltage, follow
state or why motion stopped.

This module gives every service the same compact, greppable format:

    robot_api INFO follow.on standoff=0.5
    robot_api WARN hardware.state from=ok to=low min_v=10.4 max_temp=41
    head_track INFO person.lost gap=1.2 pan=+3.4

Values are formatted predictably (bools as ``true``/``false``, ``None`` as
``-``, floats trimmed), and anything containing a space is JSON-quoted so the
line stays parseable by ``awk`` or a regex.

:func:`record_jsonl` appends machine-readable samples with simple size
rotation.  ``robot_api`` uses it for ``data/logs/hardware.jsonl``: a 10 s (plus
on-change) timeline of supply voltage and servo temperature, which is the only
durable evidence of an intermittent brownout.

Everything except the two writers is pure and covered by the offline harness.
"""
from __future__ import annotations

import json
import os
import sys
from pathlib import Path

#: How often the hardware timeline records a sample even when nothing changed.
#: A state change always records immediately.
HISTORY_INTERVAL_S = 10.0


def _format_value(value) -> str:
    if value is None:
        return "-"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):
        text = f"{value:.3f}".rstrip("0").rstrip(".")
        return text if text not in ("", "-") else "0"
    text = str(value)
    if text == "" or any(ch in text for ch in ' "\n\t'):
        return json.dumps(text, ensure_ascii=False)
    return text


def format_event(component, event, level="INFO", **fields) -> str:
    """``component LEVEL event key=value ...`` in the order given."""
    parts = [str(component), str(level).upper(), str(event)]
    parts.extend(f"{key}={_format_value(value)}" for key, value in fields.items())
    return " ".join(parts)


def emit(component, event, level="INFO", **fields) -> str:
    """Print one event line to stdout (captured into the service log)."""
    line = format_event(component, event, level, **fields)
    print(line, flush=True)
    return line


def should_record_history(last_action, action, now, last_at,
                          interval_s: float = HISTORY_INTERVAL_S) -> bool:
    """Record on every state change, otherwise at most once per interval."""
    return action != last_action or (now - last_at) >= interval_s


def record_jsonl(path, row, max_bytes=None, backup_count=1) -> Path:
    """Append one JSON object, rotating ``path`` (and ``.1``..) by size.

    Kept deliberately tiny: no background threads, no open handle held, so a
    crashed service cannot leave a locked or half-written file.
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    line = json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n"
    if max_bytes and path.exists() and \
            path.stat().st_size + len(line.encode("utf-8")) > max_bytes:
        for index in range(max(1, int(backup_count)), 0, -1):
            src = path if index == 1 else path.with_name(f"{path.name}.{index - 1}")
            dst = path.with_name(f"{path.name}.{index}")
            if src.exists():
                os.replace(src, dst)
    with open(path, "a", encoding="utf-8") as handle:
        handle.write(line)
    return path


def _split_fields(text: str) -> list[str]:
    """Split on spaces that are outside JSON-quoted values."""
    tokens: list[str] = []
    buf: list[str] = []
    in_quote = False
    escaped = False
    for ch in text:
        if escaped:
            buf.append(ch)
            escaped = False
            continue
        if ch == "\\" and in_quote:
            buf.append(ch)
            escaped = True
            continue
        if ch == '"':
            in_quote = not in_quote
            buf.append(ch)
        elif ch == " " and not in_quote:
            if buf:
                tokens.append("".join(buf))
                buf = []
        else:
            buf.append(ch)
    if buf:
        tokens.append("".join(buf))
    return tokens


def parse_event(line: str) -> dict:
    """Best-effort inverse of :func:`format_event`, for tests and tooling."""
    parts = _split_fields(str(line))
    out = {"component": parts[0] if parts else "",
           "level": parts[1] if len(parts) > 1 else "",
           "event": parts[2] if len(parts) > 2 else "",
           "fields": {}}
    for token in parts[3:]:
        if "=" not in token:
            continue
        key, _, raw = token.partition("=")
        if raw.startswith('"'):
            try:
                value = json.loads(raw)
            except json.JSONDecodeError:
                value = raw.strip('"')
        elif raw == "-":
            value = None
        elif raw in ("true", "false"):
            value = raw == "true"
        else:
            value = raw
        out["fields"][key] = value
    return out


if __name__ == "__main__":  # tiny manual check: `python log_events.py`
    emit("demo", "sample", ok=True, voltage=12.1, note="hello world")
    print(format_event("demo", "none"), file=sys.stdout)
