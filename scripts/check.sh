#!/usr/bin/env bash
# Offline quality gate for the elder-care stack.
#
#   ./scripts/check.sh
#
# Compiles every Python file under scripts/ and experiments/, then runs the
# hermetic harness (no robot, camera, network or LLM endpoint).  This is the
# gate to run before every commit and after pulling on a new machine.
set -euo pipefail
cd "$(dirname "$0")/.."

PY="${PYTHON:-.venv/bin/python}"
if [ ! -x "$PY" ]; then
  echo "missing interpreter: $PY (set PYTHON=...)" >&2
  exit 2
fi

echo "== compile =="
"$PY" - <<'PY'
import compileall
import sys

ok = True
for folder in ("scripts", "experiments"):
    ok = compileall.compile_dir(folder, quiet=1, force=True) and ok
sys.exit(0 if ok else 1)
PY

echo "== offline harness =="
"$PY" experiments/test_harness.py
