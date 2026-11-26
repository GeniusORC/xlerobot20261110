#!/usr/bin/env python3
"""Allow ``python -m pear_bridge`` (run from ``scripts/``)."""
from .plan import main

if __name__ == "__main__":
    raise SystemExit(main())
