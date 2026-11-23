#!/usr/bin/env python3
"""Always-on voice + robot web agent.

No push-to-talk: a server-side microphone loop uses Silero VAD, then SenseVoice,
routes commands or chat, and speaks the reply through the laptop speakers.

  source scripts/env.sh voice
  python scripts/voice_auto_web.py --port 8082

Robot API: scripts/robot_api.py (8090)
Cameras:   scripts/camera_web.py (8080)
"""
import argparse
import difflib
import os
import re
import sqlite3
import subprocess
import tempfile
import threading
import time
import traceback
import json
import shlex
from pathlib import Path
from collections import deque
from datetime import datetime

import numpy as np
import requests
from config_loader import CFG, service_url
import soundfile as sf
import torch
from flask import Flask, jsonify, request

import face_client as face
import voice_web as vw
from control_page import HTML as CONTROL_HTML
from chat_page import render as render_chat_page
import agent_brain
import agent_settings
from config_loader import CFG, project_path, service_url

TRACE_LOCK = threading.Lock()
LAST_TRACE = {}

CAPTURE_DEV = os.environ.get("CAPTURE_DEV", "default")
PLAYBACK_DEV = os.environ.get("PLAYBACK_DEV", "default")
SAMPLE_RATE = 16000
FRAME = 512  # 32 ms

app = Flask(__name__)

CHAT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data", "chat")
os.makedirs(CHAT_DIR, exist_ok=True)
CHAT_DB = os.path.join(CHAT_DIR, "chat.db")
MSG_LOCK = threading.Lock()
LISTEN_ENABLED = threading.Event()
LISTEN_ENABLED.set()
LISTEN_PAUSED = threading.Event()
VAD_LOCK = threading.Lock()
ASR_LOCK = threading.Lock()
SHUTDOWN = False
ARECORD = None
LAST_SPOKEN = ""
LAST_SPOKEN_AT = 0.0
RECENT_SPOKEN = []  # (text, timestamp)

# Playback handle so the listener can cut the robot off mid-sentence.
PLAYBACK = {"proc": None, "barged": False}
BARGE = {"hits": 0}

# Anything that looks like a robot command must never be filtered as echo.
COMMAND_WORDS = ("停", "前进", "后退", "左转", "右转", "过来", "报告",
                 "看我", "靠近", "走", "别动", "开始", "结束")


def init_chat_db():
    with sqlite3.connect(CHAT_DB) as db:
        db.execute("PRAGMA journal_mode=WAL")
        db.execute("""CREATE TABLE IF NOT EXISTS messages (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            role TEXT NOT NULL,
            text TEXT NOT NULL,
            engine TEXT,
            intent TEXT,
            created_at TEXT NOT NULL
        )""")
        db.execute("CREATE INDEX IF NOT EXISTS idx_messages_id ON messages(id)")
        db.commit()


def add_message(role, text, engine=None, intent=None):
    with MSG_LOCK, sqlite3.connect(CHAT_DB) as db:
        cur = db.execute(
            "INSERT INTO messages(role,text,engine,intent,created_at) VALUES(?,?,?,?,?)",
            (role, text, engine, intent, datetime.now().isoformat(timespec="seconds")),
        )
        db.commit()
        return {"id": cur.lastrowid, "role": role, "text": text,
                "engine": engine, "intent": intent}


def get_messages(after=0, limit=200):
    with sqlite3.connect(CHAT_DB) as db:
        rows = db.execute(
            "SELECT id,role,text,engine,intent,created_at FROM messages "
            "WHERE id>? ORDER BY id ASC LIMIT ?", (after, limit)
        ).fetchall()
    return [{"id": r[0], "role": r[1], "text": r[2], "engine": r[3],
             "intent": r[4], "created_at": r[5]} for r in rows]


def message_count():
    with sqlite3.connect(CHAT_DB) as db:
        return db.execute("SELECT COUNT(*) FROM messages").fetchone()[0]


def play_audio(name):
    if not name:
        return
    path = os.path.join(vw.AUDIO_DIR, name)
    if not os.path.exists(path):
        return
    LISTEN_PAUSED.set()
    proc = None
    try:
        # Popen instead of run() so a barge-in can terminate playback.
        proc = subprocess.Popen(["aplay", "-q", "-D", PLAYBACK_DEV, path])
        PLAYBACK["proc"] = proc
        while proc.poll() is None:
            time.sleep(0.02)
    except Exception as e:
        print("aplay failed:", e, flush=True)
    finally:
        PLAYBACK["proc"] = None
        # Keep a short guard for the room tail, but skip it after a barge-in:
        # the user is already talking and must not lose the first syllable.
        if not PLAYBACK["barged"]:
            time.sleep(0.4)
        PLAYBACK["barged"] = False
        LISTEN_PAUSED.clear()


def _norm(t):
    t = re.sub(r"[\s。！？，、,.!?；;：:]+", "", t or "")
    return (t.replace("你", "您")
             .replace("得", "的")
             .replace("那", "哪"))


def _remember_spoken(text):
    now = time.time()
    RECENT_SPOKEN.append((text, now))
    del RECENT_SPOKEN[:-10]


def is_echo(text):
    """Ignore the robot's own TTS being picked up by the microphone.

    The old version used a 15 s window and a 0.70 similarity ratio, so a real
    answer that echoed the robot's wording was silently dropped ("已停止" ->
    user says "停止").  Now: 4 s window, 0.88 ratio, similar length, and a
    command is never treated as echo.
    """
    a = _norm(text)
    if any(k in a for k in COMMAND_WORDS):
        return False
    if len(a) < 3:
        # Punctuation, breath noise, single syllables.
        return True
    now = time.time()
    for spoken, ts in reversed(RECENT_SPOKEN):
        if now - ts > 4.0:
            continue
        b = _norm(spoken)
        if not b:
            continue
        if len(a) >= 4 and a in b:
            return True
        if abs(len(a) - len(b)) > max(2, int(0.4 * len(b))):
            continue
        if difflib.SequenceMatcher(None, a, b).ratio() > 0.88:
            return True
    return False


def process_text(text):
    text = (text or "").strip()
    if not text:
        return None
    started = time.monotonic()
    out = vw.route_text(text)
    with TRACE_LOCK:
        LAST_TRACE.clear()
        LAST_TRACE.update(text=text, engine=out.get("engine"), action=out.get("intent"),
                          result=out.get("robot", out.get("reply")),
                          elapsed_ms=round((time.monotonic() - started) * 1000),
                          created_at=datetime.now().isoformat(timespec="seconds"))
    add_message("user", text)
    reply = out.get("reply", "")
    if reply:
        global LAST_SPOKEN, LAST_SPOKEN_AT
        LAST_SPOKEN = reply
        LAST_SPOKEN_AT = time.time()
        _remember_spoken(reply)
        add_message("bot", reply, engine=out.get("engine"), intent=out.get("intent"))
        play_audio(out.get("audio"))
    return out


def listen_loop():
    global ARECORD, SHUTDOWN
    pre = deque(maxlen=10)
    speech = []
    speaking = False
    silence = 0
    print("auto listener thread starting", flush=True)
    while not SHUTDOWN:
        if ARECORD is None or ARECORD.poll() is not None:
            try:
                ARECORD = subprocess.Popen(
                    ["arecord", "-q", "-D", CAPTURE_DEV, "-f", "S16_LE",
                     "-r", str(SAMPLE_RATE), "-c", "1", "-t", "raw"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                )
                print(f"arecord started on {CAPTURE_DEV}", flush=True)
            except Exception as e:
                print("arecord start failed:", e, flush=True)
                add_message("sys", f"麦克风启动失败: {e}")
                time.sleep(1)
                continue
        try:
            data = ARECORD.stdout.read(FRAME * 2)
        except Exception:
            time.sleep(0.2)
            continue
        if not data or len(data) < FRAME * 2:
            continue
        x = np.frombuffer(data, dtype=np.int16).astype(np.float32) / 32768.0

        if LISTEN_PAUSED.is_set() or not LISTEN_ENABLED.is_set():
            if not LISTEN_ENABLED.is_set():
                # User switched listening off entirely.
                with VAD_LOCK:
                    vw.VAD.reset_states()
                pre.clear()
                speech = []
                speaking = False
                silence = 0
                continue
            # Paused only because the robot is speaking: keep the mic open so
            # the user can cut in.  PipeWire echo cancellation has already
            # removed our own TTS from this signal (~34 dB down).
            pre.append(x)
            with VAD_LOCK:
                prob = vw.VAD(torch.from_numpy(x), SAMPLE_RATE).item()
            BARGE["hits"] = BARGE["hits"] + 1 if prob > 0.60 else 0
            if BARGE["hits"] >= 4:
                proc = PLAYBACK["proc"]
                if proc is not None and proc.poll() is None:
                    try:
                        proc.terminate()
                    except Exception:
                        pass
                    print("barge-in: stopped playback", flush=True)
                    face.emotion("listening", hold=8)
                PLAYBACK["proc"] = None
                PLAYBACK["barged"] = True
                BARGE["hits"] = 0
                LISTEN_PAUSED.clear()
                speaking = True
                speech = list(pre)
                silence = 0
            continue

        with VAD_LOCK:
            prob = vw.VAD(torch.from_numpy(x), SAMPLE_RATE).item()

        if not speaking:
            pre.append(x)
            if prob > 0.5:
                speaking = True
                speech = list(pre)
                silence = 0
                print("speech start", flush=True)
                face.emotion("listening", hold=8)
        else:
            speech.append(x)
            if prob < 0.35:
                silence += 1
            else:
                silence = 0
            if silence >= 19 or len(speech) > 375:
                audio = np.concatenate(speech)
                speaking = False
                speech = []
                pre.clear()
                with VAD_LOCK:
                    vw.VAD.reset_states()
                if len(audio) >= int(0.35 * SAMPLE_RATE):
                    tmp = tempfile.mkdtemp(prefix="auto_voice_")
                    try:
                        with ASR_LOCK:
                            text = vw.transcribe(vw.ASR, audio, tmp)
                        print("ASR:", text, flush=True)
                        text = text.strip()
                        if len(_norm(text)) < 2:
                            add_message("sys", "已忽略噪声/气声")
                        elif is_echo(text):
                            add_message("sys", "已忽略机器人自己的语音")
                        else:
                            face.emotion("thinking", hold=12)
                            process_text(text)
                    except Exception as e:
                        print("ASR failed:", type(e).__name__, e, flush=True)
                        add_message("sys", f"识别失败: {e}")
                silence = 0


@app.get("/")
def index():
    return render_chat_page(vw.CAM_LABELS)


@app.get("/api/messages")
def api_messages():
    after = int(request.args.get("after", 0))
    return jsonify({"messages": get_messages(after), "listening": LISTEN_ENABLED.is_set(),
                    "paused": LISTEN_PAUSED.is_set()})


@app.post("/api/chat")
def api_chat():
    data = request.get_json(force=True, silent=True) or {}
    text = str(data.get("text", "")).strip()
    if not text:
        return jsonify({"error": "empty text"}), 400
    return jsonify(process_text(text) or {})


@app.post("/api/command")
def api_command():
    data = request.get_json(force=True, silent=True) or {}
    intent = str(data.get("intent", "")).strip().lower()
    if intent not in ("stop", "come", "report", "forward", "backward", "turn_left", "turn_right", "look"):
        return jsonify({"error": "unknown intent"}), 400
    out = vw.handle_intent(intent)
    add_message("user", f"[按钮] {intent}")
    if out.get("reply"):
        _remember_spoken(out["reply"])
        add_message("bot", out["reply"], engine="local", intent=intent)
        play_audio(out.get("audio"))
    return jsonify(out)


@app.post("/api/listen")
def api_listen():
    data = request.get_json(force=True, silent=True) or {}
    enabled = bool(data.get("enabled", True))
    if enabled:
        LISTEN_ENABLED.set()
    else:
        LISTEN_ENABLED.clear()
    return jsonify({"listening": enabled})


@app.get("/api/track")
def api_track_status():
    """Face/head tracker state (process managed by track_manager)."""
    return jsonify(vw.track_manager.status())


@app.post("/api/track")
def api_track_set():
    """Start/stop face head-tracking.

    Body: {"on": true, "mode": "head"|"follow", "standoff": 1.0}.
    "head" only pans/tilts the head; "follow" also lets the base trail the
    person. This runs head_track.py at runtime; a voice "停下" still revokes
    base follow inside robot_api and stops the tracker via route_text.
    """
    data = request.get_json(force=True, silent=True) or {}
    on = bool(data.get("on", True))
    if not on:
        ok, payload = vw.track_manager.stop()
        return jsonify({"ok": ok, **payload}), (200 if ok else 502)
    mode = str(data.get("mode", "head")).strip().lower()
    if mode not in vw.track_manager.MODES:
        return jsonify({"ok": False,
                        "error": f"mode must be one of {vw.track_manager.MODES}"}), 400
    ok, payload = vw.track_manager.start(mode, standoff=data.get("standoff"))
    if not ok:
        return jsonify({"ok": False, **payload}), 503
    return jsonify({"ok": True, **payload})


@app.get("/api/status")
def api_status():
    st = vw.robot_status()
    st["listening"] = LISTEN_ENABLED.is_set()
    st["paused"] = LISTEN_PAUSED.is_set()
    st["llm"] = agent_brain.llm_status()
    with TRACE_LOCK:
        st["trace"] = dict(LAST_TRACE)
    return jsonify(st)


@app.get("/api/health")
def api_health():
    """Check health of all 5 services for the control panel status bar."""
    out = {}
    services = [
        ("robot_api", service_url("robot_api") + "/status"),
        ("camera_web", service_url("camera_web") + "/health"),
        ("health_web", service_url("health_web") + "/"),
        ("face_web", service_url("face_web") + "/state"),
    ]
    for name, url in services:
        try:
            r = requests.get(url, timeout=1.5)
            out[name] = {"ok": r.ok, "code": r.status_code}
            if name == "robot_api" and r.ok:
                out[name]["ok"] = r.json().get("connected") is True
        except Exception as e:
            out[name] = {"ok": False, "error": str(e)[:80]}
    out["voice_web"] = {"ok": vw.ASR is not None and vw.VAD is not None}
    return jsonify(out)


@app.get("/control")
def control():
    return CONTROL_HTML


@app.route("/api/robot/<path:sub>", methods=["GET", "POST"])
def api_robot(sub):
    """Thin proxy to robot_api (8090).

    The control page is served from 8082, so calling 8090 directly would be a
    cross-origin request.  Proxying keeps one origin for the browser and keeps
    robot_api bound to 127.0.0.1.
    """
    body = request.get_json(force=True, silent=True) if request.method == "POST" else None
    try:
        r = requests.request(request.method, f"{vw.ROBOT_API}/{sub}",
                             json=body, params=request.args, timeout=20)
    except Exception as e:
        return jsonify({"error": f"{type(e).__name__}: {e}"}), 502
    return (r.content, r.status_code, {"Content-Type": "application/json"})


@app.get("/api/logs/<name>")
def api_logs(name):
    """Return the last N lines of a log file for the control panel log viewer."""
    aliases = {"voice_auto": "voice_auto_web", "health_station": "health_station_web"}
    name = aliases.get(name, name)
    allowed = {"robot_api", "camera_web", "voice_auto_web", "health_station_web", "face_display", "head_track", "watchdog"}
    if name not in allowed:
        return jsonify({"error": "unknown log"}), 400

    log_dir = project_path(os.environ.get("LOG", CFG["logs"]["dir"]))
    path = os.path.join(log_dir, f"{name}.log")
    try:
        n = int(request.args.get("lines", 50))
        if not 1 <= n <= 200:
            return jsonify({"error": "lines must be 1..200"}), 400
        if not os.path.exists(path):
            return jsonify({"lines": [], "exists": False})
        with open(path, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 65536))
            lines = f.read().decode("utf-8", errors="replace").splitlines(keepends=True)
        return jsonify({"lines": lines[-n:], "exists": True})
    except ValueError:
        return jsonify({"error": "lines must be 1..200"}), 400
    except Exception as e:
        return jsonify({"error": type(e).__name__, "exists": True}), 500


@app.route("/api/llm/config", methods=["GET", "POST"])
def api_llm_config():
    if request.method == "GET":
        return jsonify(agent_brain.llm_status())
    data = request.get_json(silent=True) or {}
    base = str(data.get("base_url", "")).rstrip("/")
    model = str(data.get("model", "")).strip()
    from urllib.parse import urlparse
    parsed = urlparse(base)
    if parsed.scheme not in ("http", "https") or not parsed.netloc or not model or any(c in base + model for c in "\r\n"):
        return jsonify({"error": "valid HTTP URL and model required"}), 400
    values = {"LLM_BASE_URL": base, "LLM_MODEL": model}
    api_key = data.get("api_key")
    values["LLM_API_KEY"] = (str(api_key) if api_key is not None
                              else os.environ.get("LLM_API_KEY", ""))
    path = Path.home() / ".config/xlerobot/llm.env"
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with agent_brain.LLM_LOCK:
        with open(tmp, "w", encoding="utf-8", opener=lambda p, flags: os.open(p, flags, 0o600)) as f:
            for key, value in values.items():
                f.write(f"export {key}={shlex.quote(value)}\n")
        os.chmod(tmp, 0o600)
        tmp.replace(path)
        os.environ.update(values)
        agent_brain.LLM_STATE.update(ok=None, checked_at=None, error=None)
    return jsonify({"ok": True})


@app.route("/api/agent/settings", methods=["GET", "POST", "DELETE"])
def api_agent_settings():
    if request.method == "GET":
        payload = agent_settings.describe()
        payload["locked_rules"] = agent_brain.locked_rules(payload["values"]["name"])
        payload["stored"] = agent_settings.PATH.exists()
        return jsonify(payload)
    if request.method == "DELETE":
        return jsonify({"ok": True, "values": agent_settings.reset()})
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify({"error": "需要 JSON 对象"}), 400
    try:
        values = agent_settings.save(data)
    except ValueError as e:
        return jsonify({"error": str(e)}), 400
    return jsonify({"ok": True, "values": values})


def main():
    global SHUTDOWN, CAPTURE_DEV, PLAYBACK_DEV
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8082)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--capture-dev", default=CAPTURE_DEV)
    ap.add_argument("--playback-dev", default=PLAYBACK_DEV)
    ap.add_argument("--no-listen", action="store_true")
    args = ap.parse_args()
    CAPTURE_DEV = args.capture_dev
    PLAYBACK_DEV = args.playback_dev
    vw.ROBOT_API = service_url("robot_api")

    vw.load_models()
    init_chat_db()
    if message_count() == 0:
        name = agent_settings.load()["name"]
        add_message("bot", f"您好，我是{name}，您的居家陪伴机器人。今天感觉怎么样？")
    print(f"auto voice web on http://{args.host}:{args.port}", flush=True)
    print("LLM configured:", bool(os.environ.get("LLM_BASE_URL") and os.environ.get("LLM_MODEL")), flush=True)
    if not args.no_listen:
        threading.Thread(target=listen_loop, daemon=True).start()
    try:
        app.run(host=args.host, port=args.port, threaded=True)
    finally:
        SHUTDOWN = True
        if ARECORD is not None:
            try:
                ARECORD.terminate()
            except Exception:
                pass


if __name__ == "__main__":
    main()
