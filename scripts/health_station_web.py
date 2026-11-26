#!/usr/bin/env python3
"""Compatibility shim for the fixed health station.

The implementation now lives in the :mod:`health` package (split out of this
former 1800-line monolith). This file keeps every existing import and launch
path working:

* ``python scripts/health_station_web.py --port 8084`` (demo_manager) starts the
  same Flask service via :mod:`health.app`.
* ``import health_station_web as hs`` (hardware tests, teleop helpers) still
  exposes the same functions, classes, globals and the two HTML strings.

Nothing here should hold logic; add code to the appropriate ``health/*`` module.
"""
# This module is a compatibility shim: the imports below are intentional
# re-exports for older ``health_station_web`` import paths.
# ruff: noqa: F401
import sys
from pathlib import Path

# Allow ``python scripts/health_station_web.py`` to import the sibling package
# whether or not scripts/ is already on sys.path (subprocess vs. imported use).
sys.path.insert(0, str(Path(__file__).resolve().parent))

from health import *  # noqa: F401,F403  (re-export the public package surface)
from health import capture, gait, motion, pose, source, state, store, views
from health.app import main, stop_robot
from health.state import (AIM_LANDMARKER, FOLLOWER, LANDMARKER, LOCK,
                          STOP, TARGET_DISTANCE, TRACKER, TRACK_LOCK, TRACK_SRC)
from health.views import HISTORY_HTML, HTML

# Re-export the module-level callables that older code imported by name and that
# are not part of the package __all__ (thread/loop + singleton helpers).
from health.pose import (aim_robot, body_center, detect_person, idle_track_loop,
                         make_image_landmarker, make_landmarker, set_track,
                         torso_distance)
from health.motion import get_follower, get_tracker
from health.source import get_track_source
from health.capture import run_capture
from health.store import load_latest_result
from health.gait import _fill_nan, _unproject

# Flask routes are registered on health.app.app; expose it under the historic
# name ``app`` expected by tooling that did ``health_station_web.app``.
from health.app import app


if __name__ == "__main__":
    main()
