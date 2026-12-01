#!/usr/bin/env python3
"""Single-owner demo supervisor with rotating output and bounded restart delay."""
import argparse
import fcntl
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from config_loader import CFG, project_path
import track_manager

ROOT = Path(__file__).resolve().parent.parent
RUN = ROOT / "data" / "run"
STOP = threading.Event()
RELAUNCH = threading.Event()


def select_services(cmds, spec):
    """Restrict a supervisor command map to an allow-list.

    ``spec`` is a comma-separated list of service names (``XLEROBOT_SERVICES``)
    or empty for "everything".  Navigation needs ``robot_api`` without
    ``camera_web``, because the ROS RealSense driver must own the D455; running
    the whole demo stack would make the camera unavailable to RTAB-Map.
    """
    if not spec:
        return cmds
    wanted = [name.strip() for name in spec.split(",") if name.strip()]
    unknown = [name for name in wanted if name not in cmds]
    if unknown:
        raise ValueError(f"unknown service(s): {', '.join(unknown)}")
    return {name: cmds[name] for name in wanted}


def commands():
    robot = str(ROOT / ".venv-robot/bin/python")
    voice = str(ROOT / ".venv/bin/python")
    face = CFG.get("face") or {}
    face_cmd = [voice, "scripts/face_display.py",
                "--monitor", str(face.get("monitor", 1))]
    if not face.get("controls", True):
        face_cmd.append("--no-controls")
    cmds = {
        "camera_web": [robot, "scripts/camera_web.py", "--port", "8080"],
        "robot_api": [robot, "scripts/robot_api.py", "--port", "8090"],
        "health_station_web": [voice, "scripts/health_station_web.py", "--port", "8084"],
        "voice_auto_web": [voice, "scripts/voice_auto_web.py", "--port", "8082"],
        "face_display": face_cmd,
        "head_track": [voice, "scripts/head_track.py"],
    }
    if os.environ.get("FOLLOW", "0") == "1":
        cmds["head_track"].append("--follow")
    return select_services(cmds, os.environ.get("XLEROBOT_SERVICES"))


def logger(name):
    log = logging.getLogger(name)
    log.setLevel(logging.INFO)
    log.propagate = False
    directory = project_path(os.environ.get("LOG", CFG["logs"]["dir"]))
    directory.mkdir(parents=True, exist_ok=True)
    handler = RotatingFileHandler(directory / f"{name}.log",
                                  maxBytes=CFG["logs"]["max_bytes"],
                                  backupCount=CFG["logs"]["backup_count"])
    handler.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
    log.addHandler(handler)
    return log


def drain(proc, log):
    for line in iter(proc.stdout.readline, b""):
        log.info(line.decode("utf-8", errors="replace").rstrip())


def supervise():
    RUN.mkdir(parents=True, exist_ok=True)
    with open(RUN / "demo.lock", "w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return 0
        pidfile = RUN / "demo.pid"
        pidfile.write_text(str(os.getpid()))
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: STOP.set())
        # SIGHUP brings a deliberately closed face back without restarting
        # the rest of the stack.
        signal.signal(signal.SIGHUP, lambda *_: RELAUNCH.set())
        children, readers, retry_at, failures = {}, [], {}, {}
        log = logger("watchdog")
        cmds = commands()
        # Follow stays opt-in and is intentionally not restarted after failure.
        if os.environ.get("FOLLOW", "0") != "1" and "head_track" in cmds:
            cmds.pop("head_track")
        if not os.environ.get("DISPLAY"):
            cmds.pop("face_display")
        logs = {name: logger(name) for name in cmds}
        try:
            while not STOP.is_set():
                if RELAUNCH.is_set():
                    RELAUNCH.clear()
                    if "face_display" in cmds:
                        failures.pop("face_display", None)
                        retry_at["face_display"] = 0.0
                        log.info("relaunch requested for face_display")
                for name, command in cmds.items():
                    proc = children.get(name)
                    if proc and proc.poll() is not None:
                        log.warning("%s exited with code %s", name, proc.returncode)
                        del children[name]
                        # A clean exit from the face display means the operator
                        # clicked its close control; relaunching it would undo
                        # that.  A crash (non-zero) is still restarted.
                        operator_closed_face = name == "face_display" and proc.returncode == 0
                        if (name == "head_track" or operator_closed_face
                                or os.environ.get("WATCHDOG", "1") == "0"):
                            retry_at[name] = float("inf")
                            if operator_closed_face:
                                log.info("face_display closed by operator; not restarting")
                        else:
                            failures[name] = failures.get(name, 0) + 1
                            retry_at[name] = time.monotonic() + min(60, 5 * failures[name])
                    if (name not in children and (name != "head_track" or failures.get(name, 0) == 0)
                            and retry_at.get(name, 0) != float("inf")
                            and time.monotonic() >= retry_at.get(name, 0)):
                        env = dict(os.environ, PYTHONUNBUFFERED="1")
                        proc = subprocess.Popen(command, cwd=ROOT, env=env,
                                                stdin=subprocess.DEVNULL,
                                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                                start_new_session=True)
                        children[name] = proc
                        if name == "head_track":
                            # Let track_manager see and control this process,
                            # so the UI cannot spawn a duplicate tracker.
                            try:
                                track_manager.adopt(proc.pid, "follow")
                            except (OSError, ValueError) as e:
                                log.warning("could not register head_track: %s", e)
                        reader = threading.Thread(target=drain, args=(proc, logs[name]), daemon=True)
                        reader.start()
                        readers.append(reader)
                        log.info("started %s pid=%s", name, proc.pid)
                STOP.wait(0.5)
        finally:
            # Stop supervision before signalling any child; no child can respawn.
            for proc in children.values():
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGTERM)
            deadline = time.monotonic() + 8
            for proc in children.values():
                try:
                    proc.wait(timeout=max(0.01, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
            for reader in readers:
                reader.join(timeout=1)
            pidfile.unlink(missing_ok=True)
    return 0


def stop():
    pidfile = RUN / "demo.pid"
    try:
        pid = int(pidfile.read_text())
        # Guard against a stale PID being reused by an unrelated process.
        if b"demo_manager.py" not in Path(f"/proc/{pid}/cmdline").read_bytes():
            raise RuntimeError("supervisor PID does not belong to demo_manager")
        os.kill(pid, signal.SIGTERM)
        deadline = time.monotonic() + 12
        while pidfile.exists() and time.monotonic() < deadline:
            time.sleep(0.1)
        if pidfile.exists():
            raise RuntimeError("supervisor did not finish shutdown")
    except FileNotFoundError:
        return 0
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("run", "stop"))
    args = parser.parse_args()
    sys.exit(supervise() if args.action == "run" else stop())
