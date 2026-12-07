#!/usr/bin/env bash
# Stop the base right now, from any terminal.
#
#   scripts/nav/stop_now.sh          # stop + leave navigation
#   scripts/nav/stop_now.sh --estop  # hard stop, latches until /reset
#
# This is a software stop.  It is NOT a substitute for a physical e-stop:
# on this robot the physical stop is the power switch / battery connector on
# the base.  Run this only when the robot is in sight.
set -u
BASE="${XLEROBOT_BASE:-http://127.0.0.1:8090}"

curl -s -m 2 -X POST "$BASE/nav/velocity" \
     -H 'Content-Type: application/json' -d '{"x":0,"theta":0}' >/dev/null 2>&1
curl -s -m 2 -X POST "$BASE/velocity" \
     -H 'Content-Type: application/json' -d '{"x":0,"theta":0}' >/dev/null 2>&1

if [ "${1:-}" = "--estop" ]; then
  curl -s -m 3 -X POST "$BASE/estop" >/dev/null 2>&1
  echo "ESTOP sent (latched). Recover with POST $BASE/reset"
else
  curl -s -m 6 -X POST "$BASE/nav" \
       -H 'Content-Type: application/json' -d '{"on":false}' >/dev/null 2>&1
  curl -s -m 2 -X POST "$BASE/follow" \
       -H 'Content-Type: application/json' -d '{"on":false}' >/dev/null 2>&1
  echo "stop sent; navigation off"
fi

curl -s -m 3 "$BASE/status" | python3 -c '
import json,sys
try:
    d=json.load(sys.stdin)
except Exception:
    print("status: unreadable (API down?)"); raise SystemExit(0)
print("nav=%s follow=%s x_vel=%s theta=%s" % (
    d.get("nav"), d.get("follow"), d.get("x_vel"), d.get("theta_vel")))
'
