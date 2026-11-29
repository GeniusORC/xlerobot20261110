#!/usr/bin/env python3
"""Record demonstration episodes for a future ACT / VLA policy.

Why this exists
---------------
P5 in the roadmap is "learn a policy from demonstrations".  That has a hard
prerequisite the rest of the stack does not provide yet: **synchronised
episodes** of (head image, arm joints, head pose, base velocity) at a steady
rate.  Without a dataset there is nothing to train on, and the recording has to
happen while a human teleoperates -- a moment that is easy to miss.

This script records those episodes in a plain, dependency-light format so it
works on the robot today and can be converted to LeRobot's dataset format
later (see docs/plan_nav2_vla.md):

    data/demos/<stamp>-<task-slug>/
        meta.json          task, fps, counts, joint order, schema version
        steps.jsonl        one JSON object per step (t, frame, joints, ...)
        frames/000000.jpg  head-camera frame for that step

``--synthetic`` produces a self-contained episode with no robot, camera or
network, so the format and the writer are covered by the offline harness.

Usage::

    python scripts/demo_record.py --task "把杯子拿起来" --seconds 30
    python scripts/demo_record.py --synthetic --seconds 2 --out /tmp/demo

Recording is read-only: it never sends a command to the robot.
"""
from __future__ import annotations

import argparse
import json
import re
import time
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import requests

from config_loader import CFG, project_path, service_url

SCHEMA = "xlerobot-demo/1"
DEFAULT_FPS = 10.0
JOINT_ORDER_HINT = (
    "left_arm_shoulder_pan", "left_arm_shoulder_lift", "left_arm_elbow_flex",
    "left_arm_wrist_flex", "left_arm_wrist_roll", "left_arm_gripper",
    "right_arm_shoulder_pan", "right_arm_shoulder_lift", "right_arm_elbow_flex",
    "right_arm_wrist_flex", "right_arm_wrist_roll", "right_arm_gripper",
)


def slugify(text: str, limit: int = 40) -> str:
    """ASCII-safe directory component; Chinese task text keeps its length."""
    slug = re.sub(r"[^\w\u4e00-\u9fff-]+", "-", str(text).strip()).strip("-")
    slug = re.sub(r"-{2,}", "-", slug)
    return (slug or "episode")[:limit]


def _now_iso() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


class EpisodeWriter:
    """Write one episode directory; no robot or camera access."""

    def __init__(self, root, task: str, fps: float = DEFAULT_FPS,
                 source: str = "live", stamp: str | None = None):
        if fps <= 0:
            raise ValueError("fps must be positive")
        self.task = str(task)
        self.fps = float(fps)
        self.source = source
        stamp = stamp or datetime.now().strftime("%Y%m%d-%H%M%S")
        self.path = Path(root) / f"{stamp}-{slugify(task)}"
        self.frames_dir = self.path / "frames"
        self.frames_dir.mkdir(parents=True, exist_ok=False)
        self._steps = open(self.path / "steps.jsonl", "w", encoding="utf-8")
        self.steps = 0
        self.frames = 0
        self.joint_order: list[str] = []
        self.started = _now_iso()
        self._closed = False

    def write_step(self, frame=None, joints=None, head=None, base=None,
                   t=None) -> int:
        """Append one synchronised step.  Returns its index."""
        if self._closed:
            raise RuntimeError("episode already closed")
        index = self.steps
        frame_name = None
        if frame is not None:
            frame_name = f"{index:06d}.jpg"
            ok = cv2.imwrite(str(self.frames_dir / frame_name), frame,
                             [cv2.IMWRITE_JPEG_QUALITY, 90])
            if not ok:
                raise OSError(f"could not write {frame_name}")
            self.frames += 1
        joints = {str(k): float(v) for k, v in (joints or {}).items()}
        if joints and not self.joint_order:
            self.joint_order = list(joints)
        record = {
            "i": index,
            "t": round(float(t if t is not None else time.time()), 4),
            "frame": frame_name,
            "joints": joints,
            "head": head or {},
            "base": base or {},
        }
        self._steps.write(json.dumps(record, ensure_ascii=False) + "\n")
        self.steps += 1
        return index

    def close(self) -> dict:
        if self._closed:
            return self.meta()
        self._closed = True
        self._steps.close()
        meta = self.meta()
        (self.path / "meta.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=1), encoding="utf-8")
        return meta

    def meta(self) -> dict:
        return {
            "schema": SCHEMA,
            "task": self.task,
            "fps": self.fps,
            "source": self.source,
            "started": self.started,
            "ended": _now_iso() if self._closed else None,
            "steps": self.steps,
            "frames": self.frames,
            "joint_order": self.joint_order,
            "camera": "head",
        }

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
        return False


def validate_episode(path) -> dict:
    """Check an episode directory for the invariants a trainer needs."""
    path = Path(path)
    issues: list[str] = []
    meta_path = path / "meta.json"
    if not meta_path.exists():
        return {"ok": False, "issues": ["missing meta.json"]}
    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    steps_path = path / "steps.jsonl"
    if not steps_path.exists():
        return {"ok": False, "issues": ["missing steps.jsonl"]}
    rows = [json.loads(line) for line in
            steps_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    if len(rows) != meta.get("steps"):
        issues.append(f"steps.jsonl has {len(rows)}, meta says {meta.get('steps')}")
    frames = sorted((path / "frames").glob("*.jpg")) if (path / "frames").exists() else []
    if len(frames) != meta.get("frames"):
        issues.append(f"{len(frames)} frames on disk, meta says {meta.get('frames')}")
    for row in rows:
        if row.get("frame") and not (path / "frames" / row["frame"]).exists():
            issues.append(f"step {row.get('i')} points at a missing frame")
            break
    if rows and not rows[0].get("joints"):
        issues.append("first step has no joints")
    return {"ok": not issues, "issues": issues, "steps": len(rows),
            "frames": len(frames), "meta": meta}


# --- live capture -----------------------------------------------------------

def _get_json(url: str, timeout: float = 2.0):
    try:
        r = requests.get(url, timeout=timeout)
        r.raise_for_status()
        return r.json()
    except Exception:  # noqa: BLE001 - a missing service must not abort a take
        return None


def grab_head_frame(camera_url: str):
    try:
        r = requests.get(f"{camera_url}/snapshot/head", timeout=2.0)
        r.raise_for_status()
        return cv2.imdecode(np.frombuffer(r.content, dtype=np.uint8),
                            cv2.IMREAD_COLOR)
    except Exception:  # noqa: BLE001
        return None


def flatten_joints(payload) -> dict:
    """``/arm/state`` -> ``{arm/joint: value}``, skipping error entries."""
    out: dict[str, float] = {}
    for arm in ("left", "right"):
        block = (payload or {}).get(arm) or {}
        if not isinstance(block, dict) or "error" in block:
            continue
        for name, value in block.items():
            try:
                out[f"{arm}/{name}"] = float(value)
            except (TypeError, ValueError):
                continue
    return out


def synthetic_step(index: int) -> dict:
    """Deterministic stand-in for one step, used by ``--synthetic`` and tests."""
    phase = index / 10.0
    frame = np.zeros((240, 320, 3), dtype=np.uint8)
    frame[:, :, 1] = (index * 7) % 255
    cv2.circle(frame, (int(160 + 60 * np.sin(phase)), 120), 30, (40, 40, 220), -1)
    joints = {name: round(20.0 * np.sin(phase + i), 3)
              for i, name in enumerate(JOINT_ORDER_HINT)}
    return {
        "frame": frame,
        "joints": joints,
        "head": {"pan": round(10 * np.sin(phase), 2),
                 "tilt": round(-60 + 5 * np.cos(phase), 2)},
        "base": {"x_vel": round(0.05 * np.sin(phase), 3),
                 "theta_vel": round(5 * np.cos(phase), 2)},
    }


def record(task: str, seconds: float, out, fps: float, synthetic: bool) -> dict:
    camera_url = service_url("camera_web")
    robot_url = service_url("robot_api")
    root = project_path(out)
    root.mkdir(parents=True, exist_ok=True)
    period = 1.0 / fps
    deadline = time.time() + seconds
    with EpisodeWriter(root, task, fps=fps,
                       source="synthetic" if synthetic else "live") as writer:
        index = 0
        next_t = time.time()
        while time.time() < deadline:
            if synthetic:
                step = synthetic_step(index)
            else:
                status = _get_json(f"{robot_url}/status") or {}
                step = {
                    "frame": grab_head_frame(camera_url),
                    "joints": flatten_joints(_get_json(f"{robot_url}/arm/state")),
                    "head": _get_json(f"{robot_url}/head") or {},
                    "base": {"x_vel": status.get("x_vel"),
                             "theta_vel": status.get("theta_vel")},
                }
            writer.write_step(**step, t=time.time())
            index += 1
            next_t += period
            sleep = next_t - time.time()
            if sleep > 0:
                time.sleep(sleep)
    return validate_episode(writer.path)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--task", default="demonstration",
                    help="what the human is demonstrating")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--fps", type=float, default=DEFAULT_FPS)
    ap.add_argument("--out", default=str(Path(CFG["logs"]["dir"]).parent / "demos"),
                    help="episode root (default: data/demos)")
    ap.add_argument("--synthetic", action="store_true",
                    help="no robot/camera: generate a self-test episode")
    args = ap.parse_args(argv)

    if args.seconds <= 0:
        ap.error("--seconds must be positive")
    result = record(args.task, args.seconds, args.out, args.fps, args.synthetic)
    print(json.dumps(result, ensure_ascii=False, indent=1))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
