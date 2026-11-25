#!/usr/bin/env python3
"""SQLite persistence and the rule-based (non-clinical) report generator.

Sessions are stored in data/health/health.db with a small forward migration for
the D455 depth columns, and older file-only runs are migrated on startup. The
report thresholds are screening observations and trends, explicitly not a
medical diagnosis.
"""
import glob
import json
import os
import sqlite3
from datetime import datetime

from . import gait, state
from .state import DB_PATH, HEALTH_DIR


def session_quality(metrics):
    """Derive a non-clinical data-quality badge from one session's metrics.

    The badge reports how trustworthy the *measurement* is (not the person's
    health): it combines the fraction of nominal frames that yielded a full
    body, how much of the walk had usable depth, and whether enough steps were
    observed. Thresholds mirror the "数据不足" branch of :func:`make_report`.

    Returns ``{"level": "good"|"fair"|"poor", "label": str, "reasons": [...],
    "frame_ratio": float, "depth_ratio": float|None}`` and never raises.
    """
    m = metrics or {}
    reasons = []
    try:
        frame_ratio = float(m.get("frame_ratio", 0.0) or 0.0)
    except (TypeError, ValueError):
        frame_ratio = 0.0
    frames = int(m.get("frames", 0) or 0)
    depth_frames = int(m.get("depth_frames", 0) or 0)
    depth_ratio = round(depth_frames / frames, 2) if frames else None
    steps = int(m.get("step_count", 0) or 0)

    if frame_ratio < 0.35:
        reasons.append(f"有效帧仅 {round(frame_ratio * 100)}%，人体未持续完整入镜")
    elif frame_ratio < 0.6:
        reasons.append(f"有效帧 {round(frame_ratio * 100)}%，部分时间身体出框")
    if depth_ratio is not None and depth_ratio < 0.5:
        reasons.append(f"深度覆盖 {round(depth_ratio * 100)}%，米制步长可能缺失")
    if steps < 2:
        reasons.append("未形成连续步行（步数 < 2）")

    if frame_ratio < 0.35 or steps < 2:
        level, label = "poor", "差 · 建议重测"
    elif frame_ratio < 0.6 or (depth_ratio is not None and depth_ratio < 0.5):
        level, label = "fair", "一般 · 可用作趋势"
    else:
        level, label = "good", "良好"
    if not reasons:
        reasons.append("有效帧与深度覆盖充足，可用于趋势观察")
    return {"level": level, "label": label, "reasons": reasons,
            "frame_ratio": round(frame_ratio, 2),
            "depth_ratio": depth_ratio}


def load_latest_result():
    """Load the newest database session; migrate the newest file if needed."""
    try:
        with sqlite3.connect(DB_PATH) as db:
            db.row_factory = sqlite3.Row
            row = db.execute("SELECT * FROM sessions ORDER BY id DESC LIMIT 1").fetchone()
        if row is not None:
            state.STATE["latest"] = row_to_latest(row)
            return
    except Exception as e:
        print("DB load failed:", e, flush=True)

    files = sorted(glob.glob(os.path.join(HEALTH_DIR, "metrics_*.json")))
    if not files:
        return
    json_path = files[-1]
    ts = os.path.basename(json_path)[len("metrics_"):-len(".json")]
    try:
        with open(json_path, encoding="utf-8") as f:
            metrics = json.load(f)
    except Exception:
        return
    report, tips, risk = make_report(metrics)
    pose = f"pose_{ts}.png"
    gait = f"gait_{ts}.png"
    pose = pose if os.path.exists(os.path.join(HEALTH_DIR, pose)) else None
    gait = gait if os.path.exists(os.path.join(HEALTH_DIR, gait)) else None
    sid = save_session(ts, metrics, report, tips, risk, pose, gait,
                       os.path.basename(json_path))
    state.STATE["latest"] = {
        "session_id": sid,
        "ts": ts,
        "metrics": metrics,
        "metrics_3d": metrics.get("metrics_3d"),
        "fall_risk": metrics.get("fall_risk"),
        "fallback_2d": metrics.get("fallback_2d"),
        "quality": session_quality(metrics),
        "report": report,
        "tips": tips,
        "risk": risk,
        "pose": pose,
        "gait": gait,
        "json": os.path.basename(json_path),
        "cloud": metrics.get("cloud_path"),
        "pose3d": metrics.get("pose3d_path"),
    }



def init_db():
    with sqlite3.connect(DB_PATH) as db:
        db.execute("""
        CREATE TABLE IF NOT EXISTS sessions (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            ts TEXT UNIQUE,
            duration REAL,
            frames INTEGER,
            step_count INTEGER,
            cadence REAL,
            symmetry REAL,
            distance_m REAL,
            step_length_m REAL,
            depth INTEGER,
            risk TEXT,
            metrics TEXT,
            report TEXT,
            tips TEXT,
            pose TEXT,
            gait TEXT,
            json TEXT,
            created_at TEXT
        )
        """)
        # Migrate older databases that predate the D455 depth metrics.
        cols = {row[1] for row in db.execute("PRAGMA table_info(sessions)")}
        for name, typ in (("distance_m", "REAL"),
                          ("step_length_m", "REAL"),
                          ("depth", "INTEGER")):
            if name not in cols:
                db.execute(f"ALTER TABLE sessions ADD COLUMN {name} {typ}")
        db.commit()



def _fall_risk_text(metrics):
    """Non-clinical 3D fall-risk paragraph, or ``""`` for old 2D sessions."""
    if not metrics:
        return ""
    result = metrics.get("fall_risk")
    metrics_3d = metrics.get("metrics_3d")
    if result is None and metrics_3d:
        try:
            from . import threed
            result = threed.fall_risk_index(metrics_3d)
        except Exception:
            result = None
    if result is None:
        return ""
    try:
        from . import threed
        return threed.format_fall_risk(result)
    except Exception:
        return ""


def make_report(m):
    """Rule-based report and health tips. Not a medical diagnosis."""
    steps = int(m.get("step_count", 0) or 0)
    dur = float(m.get("duration_s", 0) or 0)
    cad = float(m.get("cadence_spm", 0) or 0)
    sym = float(m.get("knee_symmetry_pct", 0) or 0)
    kr = (float(m.get("knee_left_range_deg", 0) or 0) +
          float(m.get("knee_right_range_deg", 0) or 0)) / 2
    tm = float(m.get("trunk_mean_deg", 0) or 0)
    ts = float(m.get("trunk_std_deg", 0) or 0)
    sway = float(m.get("sway_norm", 0) or 0)
    step_norm = float(m.get("step_length_norm", 0) or 0)
    dist = m.get("distance_m")
    dist = float(dist) if isinstance(dist, (int, float)) else None
    step_m = m.get("step_length_m")
    step_m = float(step_m) if isinstance(step_m, (int, float)) else None
    depth_used = bool(m.get("depth_used"))
    ratio = float(m.get("frame_ratio", 1.0) or 1.0)

    if ratio < 0.35 or steps < 2 or dur < 2.5:
        report = (
            "本次采集没有形成连续步行，可能是站立、转身、人体未完整入镜，"
            "或头部取景没有覆盖全身。"
            "这组数据不能用于步态风险判断，建议让老人自然走 5–10 步后重新采集。"
        )
        if ratio < 0.35:
            report += (f"\n（有效帧仅 {ratio * 100:.0f}%，请确认头、髋、膝、踝"
                       "始终在画面内。）")
        if dist is not None:
            report += f"\n深度测得站位距离约 {dist:.1f} 米。"
        tips = [
            "请站在距机器人 2–3 米处，保证头、髋、膝、踝都在画面内。",
            "采集时自然连续走 5–10 步，不要只站着或转身。",
            "如老人行动不便，请家人在旁保护，必要时使用助行器。",
        ]
        return report, tips, "数据不足"

    findings = []
    if cad < 60:
        findings.append("步频偏慢")
    elif cad > 120:
        findings.append("步频偏快")
    if sym > 15:
        findings.append("左右膝活动存在明显不对称")
    if kr < 10:
        findings.append("膝关节活动范围偏小")
    elif kr > 55:
        findings.append("膝关节活动幅度偏大")
    if abs(tm) > 10:
        findings.append("躯干前倾/侧倾较明显")
    if ts > 5:
        findings.append("躯干左右摆动较大")
    if sway > 0.08:
        findings.append("重心左右摆动偏大")
    # Prefer the metric step length when depth is available.
    if step_m is not None:
        if step_m < 0.35:
            findings.append("步幅偏小")
        elif step_m > 0.95:
            findings.append("步幅偏大")
    elif step_norm < 0.8:
        findings.append("步幅偏小")

    if not findings:
        risk = "低"
        summary = "步态节律和左右对称性基本正常，未发现明显异常。"
    elif len(findings) <= 2:
        risk = "中"
        summary = "发现 " + "、".join(findings) + "，建议关注并定期复测。"
    else:
        risk = "高"
        summary = "发现 " + "、".join(findings) + "，建议尽快由家人陪同评估。"

    report = (
        f"本次有效采集 {dur:.1f} 秒、{steps} 步，步频约 {cad:.0f} 步/分；"
        f"左右膝平均活动范围约 {kr:.1f}°，膝对称性偏差 {sym:.1f}%。\n"
    )
    if depth_used and dist is not None:
        report += f"站位距离约 {dist:.1f} 米。\n"
    if step_m is not None:
        report += f"估算步长约 {step_m:.2f} 米（D455 深度换算，供趋势参考）。\n"
    if m.get("metrics_3d"):
        report += (
            f"观察结果：{summary}\n"
            "说明：这是基于 RGB 2D 姿态 + D455 深度点云（ground-relative 3D）"
            "的筛查结果，不是医学诊断。"
        )
    else:
        report += (
            f"观察结果：{summary}\n"
            "说明：这是基于 RGB 2D 姿态 + 深度估算的筛查结果，不是医学诊断。"
        )
    if depth_used and dist is not None and not (1.2 <= dist <= 4.5):
        report += (
            f"\n注意：本次站位距离 {dist:.1f} 米，超出建议的 2–3 米，"
            "步长与角度可能偏差，建议调整位置后复测。"
        )
    fall_text = _fall_risk_text(m)
    if fall_text:
        report += "\n\n" + fall_text
    tips = []
    if cad < 60:
        tips.append("每天分次慢走 10–20 分钟，先热身，量力而行。")
    if sym > 15 or abs(tm) > 10 or sway > 0.08:
        tips.append("可做扶墙单腿站立、重心转移等平衡练习，旁边一定要有人保护。")
    if kr < 10:
        tips.append("做温和的膝关节屈伸和股四头肌拉伸，避免久坐后突然起身。")
    if (step_m is not None and step_m < 0.35) or (step_m is None and step_norm < 0.8):
        tips.append("步幅不要刻意迈大，先求稳，再逐步增加步幅。")
    tips.append("如出现膝髋疼痛、头晕、胸闷或走路突然不稳，请及时就医。")
    tips.append("建议每周在相同位置复测一次，观察趋势而不是单次结果。")
    return report, tips, risk



def save_session(ts, metrics, report, tips, risk, pose, gait, json_name):
    with sqlite3.connect(DB_PATH) as db:
        cur = db.execute(
            """INSERT OR REPLACE INTO sessions
               (ts, duration, frames, step_count, cadence, symmetry, risk,
                metrics, report, tips, pose, gait, json, created_at,
                distance_m, step_length_m, depth)
               VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)""",
            (ts, metrics.get("duration_s"), metrics.get("frames"),
             metrics.get("step_count"), metrics.get("cadence_spm"),
             metrics.get("knee_symmetry_pct"), risk,
             json.dumps(metrics, ensure_ascii=False),
             report, json.dumps(tips, ensure_ascii=False),
             pose, gait, json_name, datetime.now().isoformat(timespec="seconds"),
             metrics.get("distance_m"), metrics.get("step_length_m"),
             1 if metrics.get("depth_used") else 0),
        )
        db.commit()
        return cur.lastrowid



def row_to_latest(row):
    d = dict(row)
    metrics = json.loads(d["metrics"])
    metrics_3d = metrics.get("metrics_3d")
    return {
        "session_id": d["id"],
        "ts": d["ts"],
        "metrics": metrics,
        "metrics_3d": metrics_3d,
        "fall_risk": metrics.get("fall_risk"),
        "fallback_2d": metrics.get("fallback_2d"),
        "quality": session_quality(metrics),
        "report": d["report"],
        "tips": json.loads(d["tips"]),
        "risk": d["risk"],
        "pose": d["pose"],
        "gait": d["gait"],
        "json": d["json"],
        "cloud": metrics.get("cloud_path"),
        "pose3d": metrics.get("pose3d_path"),
    }



def recent_sessions(limit=200):
    """Return up to ``limit`` sessions, newest first, as plain dicts.

    Used by the trend chart and CSV export. Column-level fields come straight
    from the table; the full metrics JSON is parsed for the depth/quality
    fields that have no dedicated column.
    """
    init_db()
    with sqlite3.connect(DB_PATH) as db:
        db.row_factory = sqlite3.Row
        rows = db.execute(
            "SELECT * FROM sessions ORDER BY id DESC LIMIT ?", (int(limit),)
        ).fetchall()
    out = []
    for r in rows:
        d = dict(r)
        try:
            metrics = json.loads(d.get("metrics") or "{}")
        except ValueError:
            metrics = {}
        m3 = metrics.get("metrics_3d")
        m3 = m3 if isinstance(m3, dict) else {}
        fr = metrics.get("fall_risk")
        fr = fr if isinstance(fr, dict) else {}
        out.append({
            "session_id": d["id"],
            "ts": d["ts"],
            "risk": d["risk"],
            "cadence_spm": d.get("cadence"),
            "symmetry_pct": d.get("symmetry"),
            "distance_m": d.get("distance_m"),
            "step_length_m": d.get("step_length_m"),
            "step_count": d.get("step_count"),
            "duration_s": d.get("duration"),
            "frames": d.get("frames"),
            "depth": bool(d.get("depth")),
            "frame_ratio": metrics.get("frame_ratio"),
            "depth_frames": metrics.get("depth_frames"),
            "quality": session_quality(metrics),
            # Additive dense-3D fields (None for legacy 2D-only sessions).
            "gait_speed_mps": m3.get("gait_speed_mps"),
            "com_sway_ml_m": m3.get("com_sway_ml_m"),
            "fall_risk_index": fr.get("index"),
            "fall_risk_level": fr.get("level"),
            "has_3d": bool(m3 and not m3.get("fallback_2d", True)),
            "backend": m3.get("backend"),
        })
    return out


# Columns exported to CSV, in order. Keys match recent_sessions(); nested
# quality fields are flattened.
CSV_COLUMNS = ["ts", "risk", "quality", "frame_ratio", "depth", "step_count",
               "duration_s", "cadence_spm", "symmetry_pct", "distance_m",
               "step_length_m", "frames", "depth_frames", "session_id",
               "gait_speed_mps", "com_sway_ml_m", "fall_risk_index",
               "fall_risk_level", "has_3d", "backend"]


def sessions_csv(limit=200):
    """Render recent sessions (oldest first) as a CSV byte string."""
    import csv
    import io
    rows = list(reversed(recent_sessions(limit)))
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(CSV_COLUMNS)
    for r in rows:
        q = r.get("quality") or {}
        writer.writerow([
            r.get("ts"), r.get("risk"), q.get("label"),
            r.get("frame_ratio"), int(bool(r.get("depth"))),
            r.get("step_count"), r.get("duration_s"), r.get("cadence_spm"),
            r.get("symmetry_pct"), r.get("distance_m"),
            r.get("step_length_m"), r.get("frames"), r.get("depth_frames"),
            r.get("session_id"), r.get("gait_speed_mps"),
            r.get("com_sway_ml_m"), r.get("fall_risk_index"),
            r.get("fall_risk_level"), int(bool(r.get("has_3d"))),
            r.get("backend"),
        ])
    return buf.getvalue()
