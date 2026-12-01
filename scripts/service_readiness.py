#!/usr/bin/env python3
"""Wait for service readiness, returning failure for a degraded startup."""
import os
import sys
import time

import requests
from config_loader import service_url

# Supervisor service name -> (config services key, health endpoint).
SERVICE_CHECKS = {
    "robot_api": ("robot_api", "/status"),
    "camera_web": ("camera_web", "/health"),
    "voice_auto_web": ("voice_web", "/"),
    "health_station_web": ("health_web", "/"),
    "face_display": ("face_web", "/state"),
}


def selected_checks(spec):
    """Return config-key -> endpoint for the services selected by ``spec``.

    Empty/None means the full stack.  ``XLEROBOT_SERVICES`` is how
    ``start_demo.sh --nav`` starts only ``robot_api``; without this filter the
    readiness wait would sit for 60 s waiting for services that were never
    started.
    """
    checks = SERVICE_CHECKS
    if spec:
        wanted = {name.strip() for name in spec.split(",") if name.strip()}
        unknown = wanted - set(checks)
        if unknown:
            raise ValueError(f"unknown service(s): {', '.join(sorted(unknown))}")
        checks = {name: value for name, value in checks.items()
                  if name in wanted}
    return {config_key: endpoint for config_key, endpoint in checks.values()}


def ready(name, endpoint):
    try:
        response = requests.get(service_url(name) + endpoint, timeout=1)
        response.raise_for_status()
        if name == "camera_web" and response.json().get("ok") is not True:
            return False
        return True
    except (requests.RequestException, ValueError):
        return False


def main():
    try:
        pending = selected_checks(os.environ.get("XLEROBOT_SERVICES"))
    except ValueError as exc:
        print(f"invalid XLEROBOT_SERVICES: {exc}", file=sys.stderr)
        return 2
    deadline = time.monotonic() + 60
    while pending and time.monotonic() < deadline:
        for name, endpoint in list(pending.items()):
            if ready(name, endpoint):
                print(f"{name}: ready ({service_url(name)})", flush=True)
                del pending[name]
        if pending:
            time.sleep(0.5)
    if pending:
        print("Startup degraded: " + ", ".join(pending) + "; inspect data/logs/", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
