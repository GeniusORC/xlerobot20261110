#!/usr/bin/env bash
# Keyboard emergency-stop hook: bound to F12 on this desktop.
# Sends the latching /estop and pops a notification so it is obvious it fired.
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
"$HERE/stop_now.sh" --estop >/tmp/xlerobot_estop.log 2>&1

if command -v notify-send >/dev/null 2>&1; then
  notify-send -u critical -t 5000 "XLeRobot 急停已触发" \
    "底盘已停止并锁住。恢复：curl -X POST http://127.0.0.1:8090/reset"
fi
