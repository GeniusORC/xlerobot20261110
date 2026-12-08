#!/usr/bin/env python3
"""Pure differential-drive odometry from the two base encoder counts.

Kept free of ``rclpy`` and HTTP so the sign convention and the wrap-around
behaviour are covered by the offline harness.

Why wheel odometry
------------------
On 2026-12-06 the D455 RGB-D odometry reported only a few millimetres while
the wheels turned enough for ~0.3 m.  Translation was effectively missing
from ``odom``, so Nav2 could not close the loop.  The two wheel encoders are
directly readable through ``robot_api`` and do not depend on scene texture.

Sign convention
---------------
This module mirrors ``XLerobot2Wheels._body_to_wheel_raw`` /
``_wheel_raw_to_body`` exactly, so a positive ``x`` command and positive
odometry ``x`` refer to the same physical direction:

* ``x > 0``  -> left raw increases, right raw decreases
* ``theta > 0`` (CCW) -> both raw counts increase

That is why the left count is ``+`` for forward but the *right* count is
``-``; the left motor is mounted mirrored.  The formulas below are the exact
inverse of the command path, so the controller can never see odometry that
runs opposite to the command it just sent.

Counts are the STS3215 ``Present_Position`` register: 0..4095 per revolution,
so a delta has to be unwrapped into ``[-2048, 2047]``.
"""
from __future__ import annotations

import math

STEPS_PER_REV = 4096


def wrap_count(delta, steps: int = STEPS_PER_REV) -> int:
    """Unwrap one encoder delta into ``[-steps/2, steps/2)``.

    ``Present_Position`` wraps at 4096, so ``4095 -> 0`` must count as ``+1``
    and ``0 -> 4095`` as ``-1``.  Anything beyond half a revolution between
    two samples is treated as the short way round; the 20 Hz observer never
    sees more than a fraction of a turn.
    """
    steps = int(steps)
    d = int(delta) % steps
    if d >= steps // 2:
        d -= steps
    return d


def delta_allowance(dt_s, counts_per_s, steps: int = STEPS_PER_REV,
                    min_counts: int = 64) -> int:
    """Counts a sample gap of ``dt_s`` can plausibly hide, capped at half a turn.

    ``counts_per_s`` is the wheel's physical ceiling (``robot_api`` caps a
    wheel at 3000 raw units/s, so 3200 leaves a margin).  The floor covers a
    20 Hz tick, where ``3000 * 0.05`` is already 150 counts.  Beyond half a
    turn the 12-bit ``Present_Position`` is ambiguous anyway, so a longer
    stall must not make the node accept an arbitrary jump.
    """
    allow = max(int(min_counts), int(float(counts_per_s) * max(0.0, float(dt_s))))
    return min(allow, max(1, int(steps) // 2))


def unwrap_delta(raw_delta, max_step, steps: int = STEPS_PER_REV):
    """Resolve ``raw = current - previous`` into the true move, or ``None``.

    Three cases, in order:

    * ``|raw| <= max_step``: a normal sample-to-sample move, returned as is.
    * The rest of a near-full turn: a 0/4096 wrap.  Return the short way
      round, e.g. ``4080 -> 5`` is ``raw=-4075`` -> ``+21``.
    * Anything else: too large for the elapsed time and not a wrap (servo
      bus restart, or a corrupted read) -> ``None`` so the caller re-seeds.

    The pre-2026-12-08 node only tested ``|raw| > 2048`` and therefore dropped
    every legitimate wrap: 18 ``re-seeding`` lines in one lap, each losing the
    counts in flight (``docs/evidence/lap25x065_abort_20261208/``).
    """
    steps = int(steps)
    raw = int(raw_delta)
    max_step = int(max_step)
    if abs(raw) <= max_step:
        return raw
    short = raw - steps if raw > 0 else raw + steps
    if abs(short) <= max_step:
        return short
    return None


def wheel_deltas_m(d_left_raw, d_right_raw, wheel_radius_m: float,
                   steps: int = STEPS_PER_REV):
    """Convert one pair of raw encoder deltas into body ``(ds, dtheta)``.

    ``ds`` is along the robot's +x axis in metres, ``dtheta`` is CCW radians.
    """
    m_per_count = 2.0 * math.pi * float(wheel_radius_m) / int(steps)
    ds = (d_left_raw - d_right_raw) * m_per_count / 2.0
    dtheta = (d_left_raw + d_right_raw) * m_per_count
    return ds, dtheta


def integrate_pose(x, y, theta, d_left_raw, d_right_raw,
                   wheel_radius_m: float, wheelbase_m: float,
                   steps: int = STEPS_PER_REV):
    """Integrate one encoder delta pair into a new planar pose.

    Returns ``(x, y, theta, ds, dtheta)``.  The heading is integrated at the
    segment midpoint, which is second-order accurate and plenty for a base
    that moves at <= 0.25 m/s.
    """
    d_left_raw = wrap_count(d_left_raw, steps)
    d_right_raw = wrap_count(d_right_raw, steps)
    m_per_count = 2.0 * math.pi * float(wheel_radius_m) / int(steps)
    ds = (d_left_raw - d_right_raw) * m_per_count / 2.0
    dtheta = (d_left_raw + d_right_raw) * m_per_count / float(wheelbase_m)
    mid = float(theta) + 0.5 * dtheta
    return (float(x) + ds * math.cos(mid),
            float(y) + ds * math.sin(mid),
            float(theta) + dtheta,
            ds,
            dtheta)
