#!/usr/bin/env python3
"""Offline pre-flight check for the XLeRobot companion stack.

Run this before a demo or after a reboot::

    .venv/bin/python scripts/preflight.py
    .venv/bin/python scripts/preflight.py --network   # also probe PEAR

It never starts a service and never moves the robot.  Hard failures (bad
config, missing interpreter, a tracked secret, a non-loopback bind) exit 1;
hardware that is simply not plugged in is a warning so the same command works
on a laptop.

Exit codes: 0 = ready (warnings allowed), 1 = blocking problem.
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))

FAILURES: list[str] = []
WARNINGS: list[str] = []

# Literal secrets only: these must never appear in a tracked file.  Code that
# merely reads ``os.environ["LLM_API_KEY"]`` does not match.
SECRET_RE = re.compile(r"(?:sk-[A-Za-z0-9]{20,}|AKIA[0-9A-Z]{16}"
                       r"|-----BEGIN [A-Z ]*PRIVATE KEY-----)")
BIND_RE = re.compile(r"""host\s*=\s*["']0\.0\.0\.0["']"""
                     r"""|["']0\.0\.0\.0["']\s*,?\s*\d{2,5}""")


def ok(msg: str) -> None:
    print(f"ok   {msg}")


def warn(msg: str) -> None:
    WARNINGS.append(msg)
    print(f"warn {msg}")


def fail(msg: str) -> None:
    FAILURES.append(msg)
    print(f"FAIL {msg}")


def _git(args: list[str]) -> list[str]:
    try:
        out = subprocess.run(["git", *args], cwd=ROOT, capture_output=True,
                             text=True, timeout=30, check=False)
    except (OSError, subprocess.SubprocessError):
        return []
    return out.stdout.splitlines() if out.returncode == 0 else []


def check_config() -> None:
    try:
        from config_loader import CFG
    except Exception as e:  # noqa: BLE001 - report any loader failure
        fail(f"config.yaml 无法加载：{type(e).__name__}: {e}")
        return
    ok(f"config.yaml 加载正常（wheelbase={CFG['robot']['wheelbase_m']} m）")
    pear = (CFG.get("pear") or {}).get("base_url") or ""
    if not pear:
        warn("config.yaml 未配置 pear.base_url（PEAR 规划器不可用）")
    elif "gradio.live" in pear:
        warn(f"PEAR 使用临时 Gradio 域名，可能已失效：{pear}")


def check_venvs() -> None:
    for name in (".venv", ".venv-robot"):
        exe = ROOT / name / "bin" / "python"
        if not exe.exists():
            fail(f"缺少解释器：{name}/bin/python（见 README 环境表）")
            continue
        try:
            out = subprocess.run([str(exe), "-c", "import sys;print(sys.version.split()[0])"],
                                 capture_output=True, text=True, timeout=30,
                                 check=False)
        except (OSError, subprocess.SubprocessError) as e:
            fail(f"{name} 无法执行：{type(e).__name__}")
            continue
        if out.returncode == 0:
            ok(f"{name} Python {out.stdout.strip()}")
        else:
            fail(f"{name} 启动失败：{out.stderr.strip()[:120]}")


def check_secrets() -> None:
    tracked = _git(["ls-files"])
    if not tracked:
        warn("不是 git 仓库或 git 不可用，跳过密钥扫描")
        return
    secret_re = SECRET_RE
    hits = []
    for rel in tracked:
        path = ROOT / rel
        if not path.is_file() or path.stat().st_size > 2_000_000:
            continue
        try:
            text = path.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        if secret_re.search(text):
            hits.append(rel)
    if hits:
        fail("疑似密钥进入 git：" + ", ".join(hits[:5]))
    else:
        ok("未在已跟踪文件中发现密钥")

    for rel in tracked:
        if rel.endswith(("llm.env", ".env")) or rel.endswith("/.env"):
            fail(f"环境密钥文件被跟踪：{rel}")
    if not any(r.endswith(("llm.env", ".env")) for r in tracked):
        ok("llm.env / .env 未被跟踪")


def check_binds() -> None:
    offenders = []
    for rel in _git(["ls-files", "*.py"]):
        path = ROOT / rel
        try:
            text = path.read_text(encoding="utf-8", errors="ignore")
        except OSError:
            continue
        if BIND_RE.search(text):
            offenders.append(rel)
    if offenders:
        fail("发现 0.0.0.0 绑定（服务应只监听 127.0.0.1）：" + ", ".join(offenders))
    else:
        ok("所有服务仅绑定回环地址（未发现 0.0.0.0）")


def check_hardware() -> None:
    # D455 by USB serial (informational).
    try:
        usb = subprocess.run(["lsusb"], capture_output=True, text=True,
                             timeout=15, check=False).stdout
    except (OSError, subprocess.SubprocessError):
        usb = ""
    if usb and "8086:0b5c" in usb:
        ok("检测到 Intel RealSense D455（USB 8086:0b5c）")
    elif usb:
        warn("未检测到 D455；健康站需要头部相机")
    else:
        warn("lsusb 不可用，跳过相机检测")

    for dev in ("/dev/xlerobot_serial_a", "/dev/xlerobot_serial_b"):
        if os.path.exists(dev):
            ok(f"串口存在：{dev}")
        else:
            warn(f"缺少串口 {dev}（未通电或 udev 未生效）")

    for key, label in (("wrist_left_path", "左腕相机"),
                       ("wrist_right_path", "右腕相机")):
        try:
            from config_loader import CFG
            rel = CFG["cameras"][key]
        except Exception:  # noqa: BLE001
            continue
        node = Path("/dev/v4l/by-path") / rel
        if node.exists():
            ok(f"{label}节点存在：{node}")
        else:
            warn(f"{label}节点不存在（{rel}）；左腕曾报 errno=19，需重插排线")


def check_logs() -> None:
    try:
        from config_loader import CFG, project_path
        logs = project_path(CFG["logs"]["dir"])
        logs.mkdir(parents=True, exist_ok=True)
        probe = logs / ".preflight_probe"
        probe.write_text("ok", encoding="utf-8")
        probe.unlink()
        ok(f"日志目录可写：{logs}")
    except Exception as e:  # noqa: BLE001
        fail(f"日志目录不可写：{type(e).__name__}: {e}")


def check_ports() -> None:
    try:
        from config_loader import CFG
    except Exception:  # noqa: BLE001
        return
    import socket
    names = ("robot_api", "camera_web", "voice_web", "health_web", "face_web")
    up = []
    for name in names:
        url = CFG["services"].get(name, "")
        m = re.search(r":(\d+)$", url)
        if not m:
            continue
        port = int(m.group(1))
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(0.4)
            if s.connect_ex(("127.0.0.1", port)) == 0:
                up.append(f"{name}:{port}")
    if up:
        ok("已在运行：" + ", ".join(up))
    else:
        ok("服务栈当前未运行（演示前执行 scripts/start_demo.sh）")


def check_network() -> None:
    try:
        import requests
        from config_loader import CFG
    except Exception:  # noqa: BLE001
        warn("requests/config 不可用，跳过网络探测")
        return
    base = str((CFG.get("pear") or {}).get("base_url") or "").rstrip("/")
    if not base:
        warn("未配置 pear.base_url，跳过网络探测")
        return
    try:
        r = requests.get(f"{base}/gradio_api/info", timeout=15)
    except requests.RequestException as e:
        warn(f"PEAR 不可达：{type(e).__name__}")
        return
    if r.status_code == 200:
        ok(f"PEAR 在线：{base}")
    else:
        warn(f"PEAR 返回 HTTP {r.status_code}（临时域名可能已失效）")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="XLeRobot 离线预检（不启动服务、不动机器人）")
    ap.add_argument("--network", action="store_true", help="额外探测 PEAR 是否在线")
    args = ap.parse_args(argv)

    print(f"== XLeRobot preflight ({ROOT}) ==")
    check_config()
    check_venvs()
    check_secrets()
    check_binds()
    check_hardware()
    check_logs()
    check_ports()
    if args.network:
        check_network()

    print()
    if FAILURES:
        print(f"结论：{len(FAILURES)} 项阻塞问题，{len(WARNINGS)} 项警告")
        return 1
    print(f"结论：可以启动（{len(WARNINGS)} 项警告，均不阻塞离线部分）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
