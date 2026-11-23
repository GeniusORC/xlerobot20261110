#!/usr/bin/env python3
"""Single-owner arbitration for the robot head.

Three independent controllers can ask ``robot_api`` to move the pan/tilt head:

* the face tracker process (``head_track.py``, owner ``"face"``),
* the fixed health station's idle/aim/capture loops (owner ``"health"``),
* manual teleoperation (``teleop_joy.py``, owner ``"teleop"``).

Before this module existed they had no mutual exclusion, so two loops could
POST ``/head`` at the same time and fight over the same two servos. This
module is the single source of truth: at most one owner holds a *renewable
lease* at any time, and a request from anyone else is refused. It is a pure
Python class (no Flask, no hardware, no imports beyond the standard library)
so the exact arbitration rules are unit-testable offline.

Lease semantics
---------------
* ``request(owner, now)`` grants a fresh lease when the head is free or the
  requester already holds it, and renews it on every accepted command.
* A different owner is refused while a live lease exists.
* If the holder stops renewing (process stall/crash), the lease expires after
  ``lease_s`` seconds and the head becomes free again automatically.
* ``release(owner)`` frees the head immediately, but only for the current
  holder -- another owner cannot forcibly revoke someone else's lease.
* ``force_release()`` is reserved for explicit user/estop actions.
"""
from __future__ import annotations

import threading
import time

# Stable owner identifiers. Callers must send one of these as the ``owner``
# field of a /head request; arbitrary strings are rejected.
OWNER_FACE = "face"
OWNER_HEALTH = "health"
OWNER_TELEOP = "teleop"
KNOWN_OWNERS = frozenset({OWNER_FACE, OWNER_HEALTH, OWNER_TELEOP})

# A head controller typically sends a step every 0.15-0.20 s. The lease must
# outlive a couple of missed frames but still hand over promptly when a loop
# stops, so 1.0 s is roughly five command periods.
DEFAULT_LEASE_S = 1.0


class HeadAuthority:
    """Thread-safe single-owner lease for the head servos."""

    def __init__(self, lease_s: float = DEFAULT_LEASE_S, clock=time.monotonic):
        self._lock = threading.Lock()
        self._lease_s = float(lease_s)
        self._clock = clock
        self._owner: str | None = None
        self._expires: float = 0.0

    # -- pure decision (package-private, exercised directly by tests) ------
    def _decide(self, owner, now):
        """Return (allowed, current_owner) without mutating state.

        Expiry is evaluated against ``now`` so tests are deterministic.
        """
        current = self._owner
        if current is not None and now >= self._expires:
            current = None
        if current is None or current == owner:
            return True, current
        return False, current

    def request(self, owner, now=None):
        """Try to acquire/renew the lease for ``owner``.

        Returns ``(allowed: bool, holder: str | None)``. On success the lease
        is (re)issued; on failure ``holder`` names the owner that currently
        owns the head.
        """
        if owner not in KNOWN_OWNERS:
            with self._lock:
                return False, self._snapshot_owner(now)
        if now is None:
            now = self._clock()
        with self._lock:
            allowed, current = self._decide(owner, now)
            if not allowed:
                return False, current
            self._owner = owner
            self._expires = now + self._lease_s
            return True, owner

    def release(self, owner, now=None):
        """Free the head if ``owner`` is the current (live) holder."""
        if now is None:
            now = self._clock()
        with self._lock:
            current = self._snapshot_owner(now)
            if current == owner:
                self._owner = None
                self._expires = 0.0
                return True
            return False

    def force_release(self):
        """Unconditionally free the head (estop / explicit user override)."""
        with self._lock:
            previous = self._owner
            self._owner = None
            self._expires = 0.0
            return previous

    def _snapshot_owner(self, now=None):
        """Current live owner, applying expiry. Does not mutate state."""
        if now is None:
            now = self._clock()
        if self._owner is not None and now >= self._expires:
            return None
        return self._owner

    def status(self, now=None):
        """Read-only snapshot for /head status responses."""
        with self._lock:
            owner = self._snapshot_owner(now)
            return {
                "head_owner": owner,
                "head_lease_s": (max(0.0, self._expires - (now or self._clock()))
                                 if owner is not None else 0.0),
            }
