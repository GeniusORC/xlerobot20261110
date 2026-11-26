#!/usr/bin/env python3
"""Compatibility shim: ``python scripts/pear_plan.py ...``.

The implementation lives in :mod:`pear_bridge`; this keeps the repo's usual
``scripts/<name>.py`` launch style working from the project root.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from pear_bridge.plan import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
