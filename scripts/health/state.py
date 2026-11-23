#!/usr/bin/env python3
"""Shared runtime state and service-wide constants for the health station.

Centralising the mutable globals (capture state, lazy singletons, process-wide
events/locks) removes the import cycles that a package split would otherwise
create: motion, capture and the Flask app all read/write this one module rather
than importing each other. The values mirror the former module-level globals of
health_station_web.py so behaviour is unchanged.
"""
import os
import threading

from config_loader import CFG, service_url

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
HEALTH_DIR = os.path.join(ROOT, "data", "health")
os.makedirs(HEALTH_DIR, exist_ok=True)
DB_PATH = os.path.join(HEALTH_DIR, "health.db")
MODEL = os.path.join(ROOT, "models", "pose_landmarker_lite.task")
ROBOT_API = service_url("robot_api")
DEFAULT_SOURCE = service_url("camera_web") + "/snapshot/head"

# Auto-framing drives toward this distance (metres) unless overridden.
TARGET_DISTANCE = 2.6

STATE = {
    "running": False,
    "progress": 0.0,
    "error": None,
    "latest": None,
    "source": DEFAULT_SOURCE,
    "duration": 10.0,
    "track": False,          # head follows the person (preview + capture)
    "aiming": False,         # auto-framing loop running
    "track_message": "",
    "distance_m": None,
    "follow": False,         # base follows the person during capture
    "follow_distance": 1.0,  # requested distance in metres
    "follow_target": None,   # effective distance after the full-body clamp
    "follow_message": "",
}

LOCK = threading.Lock()
TRACK_LOCK = threading.Lock()
STOP = threading.Event()

# Lazily-created singletons (MediaPipe landmarker, camera source, head/base
# clients). Owned here so every submodule sees the same instances.
LANDMARKER = None
AIM_LANDMARKER = None
TRACK_SRC = None
TRACKER = None
FOLLOWER = None
