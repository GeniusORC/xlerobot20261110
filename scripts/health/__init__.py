#!/usr/bin/env python3
"""Fixed health station package.

Split out of the former 1800-line health_station_web.py monolith into focused
modules while preserving the same public names:

* :mod:`health.gait`    - pure pose/depth geometry and gait analysis (offline-tested)
* :mod:`health.source`  - camera/frame sources (HTTP snapshot or librealsense)
* :mod:`health.motion`  - HeadClient / BaseFollower and standoff helpers
* :mod:`health.pose`    - MediaPipe detection, auto-framing, idle tracking loop
* :mod:`health.capture` - the timed capture loop
* :mod:`health.store`   - SQLite persistence and the rule-based report
* :mod:`health.views`   - capture/history HTML
* :mod:`health.app`     - Flask routes and process entry point
* :mod:`health.state`   - shared runtime state and constants

The compatibility shim ``scripts/health_station_web.py`` re-exports these names
so existing hardware tests and subprocess launch paths keep working unchanged.
"""
from . import app, capture, gait, motion, pose, source, state, store, views
from .gait import (add_depth, analyze, angle, depth_patch, draw_overlay,
                   extract, metric_depth_metrics, plot_gait, point)
from .motion import BaseFollower, HeadClient, min_full_body_distance
from .source import Source, derive_depth_url
from .state import (DB_PATH, DEFAULT_SOURCE, HEALTH_DIR, MODEL, ROBOT_API,
                    ROOT, STATE)
from .store import init_db, make_report, row_to_latest, save_session

__all__ = [
    "app", "capture", "gait", "motion", "pose", "source", "state", "store",
    "views", "add_depth", "analyze", "angle", "depth_patch", "draw_overlay",
    "extract", "metric_depth_metrics", "plot_gait", "point", "BaseFollower",
    "HeadClient", "min_full_body_distance", "Source", "derive_depth_url",
    "DB_PATH", "DEFAULT_SOURCE", "HEALTH_DIR", "MODEL", "ROBOT_API", "ROOT",
    "STATE", "init_db", "make_report", "row_to_latest", "save_session",
]
