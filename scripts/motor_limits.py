#!/usr/bin/env python3
"""Role-based servo limits and power/thermal guards.

Why this exists
---------------
Upstream XLeRobot applies no torque, acceleration or speed limits: every
STS3215 comes up at its factory maximum and ``configure()`` even writes
``Acceleration = 254`` (the fastest ramp) to one bus.  XLeRobot-Pro shows what
that costs on this exact hardware: all twelve arm servos drawing peak current
at once browns out a shared supply and the whole bus stops answering, which is
the failure this robot kept hitting.

Pro's published settings (from their firmware-limits module; *not* reproduced
on this build) are:

    role    Torque_Limit   Acceleration
    arm     450            40
    head    650            20
    wheel   650            20

``Torque_Limit`` is 0-1000 = 0.1 % of the servo's peak torque, so 450 means
45 %.  ``Acceleration`` is register 41 (0-254, higher = snappier).

Speed is capped in *software* rather than with ``Maximum_Velocity_Limit``:
that register's unit depends on the firmware revision, whereas the command
path in ``XLerobot2Wheels`` uses LeRobot's own conversion (4096 steps/rev), so
:func:`clamp_body_velocity` can be reasoned about exactly.

Everything here is pure except :func:`apply_limits`, which takes a connected
LeRobot robot object.  That keeps the tables, the voltage/thermal decision and
the speed clamp testable offline.
"""
from __future__ import annotations

import math

try:  # config is optional so the harness can import this module standalone
    from config_loader import CFG
except Exception:  # pragma: no cover - only on a broken install
    CFG = {}

#: Torque_Limit / Acceleration per role.  Overridable from config.yaml under
#: ``motors.limits`` (see docs/setup.md).
ROLE_LIMITS = {
    "arm": {"Torque_Limit": 450, "Acceleration": 40},
    "head": {"Torque_Limit": 650, "Acceleration": 20},
    "wheel": {"Torque_Limit": 650, "Acceleration": 20},
}

#: LeRobot converts deg/s to raw speed with 4096 steps per revolution.
STEPS_PER_REV = 4096.0
DEG_PER_REV = 360.0

#: STS3215 stores speed feedback as sign-magnitude: bit 15 is the direction,
#: the low 15 bits are the magnitude in steps/s.
SIGN_BIT = 15


def decode_present_velocity(word: int) -> int:
    """Decode a raw ``Present_Velocity`` word into signed steps/s.

    A direct packet-handler read returns the unsigned 16-bit word, so reverse
    motion comes back as e.g. 0x80C8 (200 steps/s backwards).  LeRobot's own
    tables.py declares the same sign bit for this register.
    """
    word = int(word)
    magnitude = word & ((1 << SIGN_BIT) - 1)
    return -magnitude if word & (1 << SIGN_BIT) else magnitude


def wheel_steps_to_m_s(steps_per_s: float, wheel_radius: float) -> float:
    """Convert wheel speed feedback (steps/s) into body linear speed (m/s)."""
    return (float(steps_per_s) / STEPS_PER_REV
            * 2.0 * math.pi * float(wheel_radius))

#: Wheel command cap in raw speed units.  3000 ≈ 264 deg/s ≈ 0.29 m/s on the
#: 0.0635 m wheels, matching Pro's ``WHEEL_MAX_RAW_SPEED``.
DEFAULT_WHEEL_MAX_RAW = 3000

#: Present_Voltage is reported in 0.1 V units; these are volts.
VOLTAGE_OK_V = 11.0
VOLTAGE_STOP_V = 9.0
VOLTAGE_5V_BAND = (4.0, 6.0)

#: Present_Temperature is whole degrees Celsius.  Pro's ceiling is 65 °C.
TEMP_WARN_C = 60
TEMP_STOP_C = 65

#: Severity order used to report the worst sample on a bus.
_VOLTAGE_SEVERITY = {"unknown": 0, "ok": 0, "low": 1, "critical": 2,
                     "wrong_rail_5v": 3}
_THERMAL_SEVERITY = {"unknown": 0, "ok": 0, "warn": 1, "stop": 2}


def _worst(states, severity) -> str:
    if not states:
        return "unknown"
    return max(states, key=lambda state: severity.get(state, 0))


def role_of(motor_name) -> str | None:
    """Classify a LeRobot motor name into ``arm``/``head``/``wheel``."""
    name = str(motor_name).lower()
    if name.startswith("head"):
        return "head"
    if name.startswith("base") or "wheel" in name:
        return "wheel"
    if "arm" in name:
        return "arm"
    return None


def limits_for(motor_name) -> dict:
    """Limits to write for one motor, honouring ``motors.limits`` overrides."""
    role = role_of(motor_name)
    if role is None:
        return {}
    base = dict(ROLE_LIMITS[role])
    override = (CFG.get("motors", {}) or {}).get("limits", {}) or {}
    for key, value in (override.get(role, {}) or {}).items():
        reg = {"torque": "Torque_Limit",
               "acceleration": "Acceleration"}.get(str(key).lower(), key)
        if reg in base:
            base[reg] = int(value)
    return base


def wheel_max_raw() -> int:
    """Configured software wheel-speed cap in raw units."""
    raw = (CFG.get("motors", {}) or {}).get("wheel_max_raw_speed",
                                            DEFAULT_WHEEL_MAX_RAW)
    return int(raw)


def apply_limits(robot, log=None) -> dict:
    """Write the role limits to every motor on a connected robot.

    Never raises: a single motor failing to accept a register must not stop
    the robot from coming up.  The result lists what was written and what
    failed so the caller can surface it in ``/status``.
    """
    applied: dict[str, dict[str, int]] = {}
    errors: list[str] = []
    for bus in (getattr(robot, "bus1", None), getattr(robot, "bus2", None)):
        if bus is None:
            continue
        for name in list(getattr(bus, "motors", {})):
            limits = limits_for(name)
            if not limits:
                continue
            for reg, value in limits.items():
                try:
                    bus.write(reg, name, int(value), normalize=False)
                    applied.setdefault(name, {})[reg] = int(value)
                except Exception as exc:  # noqa: BLE001 - report, never abort
                    errors.append(f"{name}.{reg}: {type(exc).__name__}: {exc}")
    if log is not None:
        log(f"motor limits: {len(applied)} motors, {len(errors)} errors")
        for err in errors:
            log(f"  {err}")
    return {"applied": applied, "errors": errors, "count": len(applied)}


def classify_voltage(volts) -> str:
    """Classify a supply voltage reading.

    ``wrong_rail_5v`` is the specific Pro failure where a servo is fed from a
    5 V USB rail instead of 12 V: the bus looks alive but cannot move.
    """
    if volts is None:
        return "unknown"
    try:
        v = float(volts)
    except (TypeError, ValueError):
        return "unknown"
    if v <= 0:
        return "unknown"
    if VOLTAGE_5V_BAND[0] <= v <= VOLTAGE_5V_BAND[1]:
        return "wrong_rail_5v"
    if v < VOLTAGE_STOP_V:
        return "critical"
    if v < VOLTAGE_OK_V:
        return "low"
    return "ok"


def thermal_state(temp_c) -> str:
    """Classify a servo temperature reading."""
    if temp_c is None:
        return "unknown"
    try:
        t = float(temp_c)
    except (TypeError, ValueError):
        return "unknown"
    if t >= TEMP_STOP_C:
        return "stop"
    if t >= TEMP_WARN_C:
        return "warn"
    return "ok"


class ThermalDebounce:
    """Confirm an over-temperature cut over consecutive samples.

    2026-12-08: one ``Present_Temperature`` poll returned 80 °C and the next
    returned 41 °C while the base was parked; ``guard`` cut motion on that
    single spike and aborted a mapping lap (55.7 MB of evidence in
    ``docs/evidence/lap25x065_abort_20261208/``).  Requiring ``need``
    consecutive polls with at least one servo at/above ``TEMP_STOP_C`` before
    a stop costs at most one extra 2 s poll on a real overheat and rejects a
    single corrupted read.

    ``update`` is pure state (no clock, no I/O) so the rule is covered by the
    offline harness.  A poll with no usable temperature freezes the counter:
    a dead bus is not evidence that the servo cooled down.
    """

    def __init__(self, need: int = 2):
        if int(need) < 1:
            raise ValueError("thermal debounce needs at least one sample")
        self.need = int(need)
        self.count = 0
        self.temp = None
        self.name = None

    def reset(self) -> None:
        self.count = 0
        self.temp = None
        self.name = None

    def status(self) -> dict:
        return {
            "confirmed": self.count >= self.need,
            "pending": 0 < self.count < self.need,
            "count": min(self.count, self.need),
            "need": self.need,
            "name": self.name,
            "temp": (round(self.temp, 1) if self.temp is not None else None),
        }

    def update(self, temps_by_name) -> dict:
        usable = []
        for name, value in (temps_by_name or {}).items():
            if value is None:
                continue
            try:
                usable.append((float(value), str(name)))
            except (TypeError, ValueError):
                continue
        if not usable:
            return self.status()
        hot = [x for x in usable if x[0] >= TEMP_STOP_C]
        if not hot:
            self.reset()
            return self.status()
        self.count += 1
        self.temp, self.name = max(hot)
        return self.status()


def apply_thermal_debounce(decision, thermal) -> dict:
    """Fold a debounce verdict into a ``guard`` decision (in place).

    An unconfirmed thermal stop becomes ``slow`` (warning, motion still
    allowed) and names the hot servo; a confirmed one stays ``stop`` but now
    says which servo it was.  Electrical stops are never downgraded.
    """
    if decision.get("thermal_state") != "stop":
        return decision
    if thermal.get("pending"):
        if decision.get("voltage_state") in ("wrong_rail_5v", "critical"):
            return decision
        decision["action"] = "slow"
        decision["thermal_state"] = "warn"
        decision["reasons"] = [r for r in decision["reasons"]
                               if not r.startswith("舵机过热")]
        decision["reasons"].append(
            "舵机温度偏高 %.0f °C（%s，确认中 %d/%d）"
            % (thermal["temp"], thermal["name"],
               thermal["count"], thermal["need"]))
    elif thermal.get("confirmed") and thermal.get("name"):
        decision["reasons"] = [r for r in decision["reasons"]
                               if not r.startswith("舵机过热")]
        decision["reasons"].append(
            "舵机过热 %.0f °C（%s）" % (thermal["temp"], thermal["name"]))
    return decision


def guard(voltages, temps) -> dict:
    """Decide whether motion is safe from voltage and temperature samples.

    Returns ``action``: ``ok`` (no change), ``slow`` (reduce speed, keep
    following) or ``stop`` (cut the base and revoke follow).  ``reasons`` is a
    short human-readable list for the UI and the logs.  The reported
    ``voltage_state``/``thermal_state`` is the *worst* sample, not the first:
    one servo on a 5 V rail is a fault even if fifteen read 12 V.
    """
    volts = [float(v) for v in voltages if v is not None]
    temps = [float(t) for t in temps if t is not None]
    reasons: list[str] = []
    action = "ok"

    v_state = [classify_voltage(v) for v in volts]
    t_state = [thermal_state(t) for t in temps]
    worst_v = _worst(v_state, _VOLTAGE_SEVERITY)
    worst_t = _worst(t_state, _THERMAL_SEVERITY)

    if worst_v == "wrong_rail_5v":
        action = "stop"
        reasons.append("供电 5 V（应为 12 V）")
    elif worst_v == "critical":
        action = "stop"
        reasons.append(f"电压过低 {min(volts):.1f} V")
    elif worst_v == "low":
        action = "slow"
        reasons.append(f"电压偏低 {min(volts):.1f} V")

    if worst_t == "stop":
        action = "stop"
        reasons.append(f"舵机过热 {max(temps):.0f} °C")
    elif worst_t == "warn" and action == "ok":
        action = "slow"
        reasons.append(f"舵机温度偏高 {max(temps):.0f} °C")

    return {
        "action": action,
        "reasons": reasons,
        "min_voltage_v": (round(min(volts), 1) if volts else None),
        "max_temp_c": (round(max(temps), 1) if temps else None),
        "voltage_state": worst_v,
        "thermal_state": worst_t,
        "samples": {"voltage": len(volts), "temperature": len(temps)},
    }


def wheel_raw_speeds(x, theta_deg, wheel_radius, wheelbase) -> tuple[float, float]:
    """Raw speed each wheel would be commanded for a body velocity.

    Mirrors ``XLerobot2Wheels._body_to_wheel_raw`` (differential drive) up to
    the sign, which does not matter for a magnitude cap:

        v_left  = (x - omega * L/2) / r
        v_right = (x + omega * L/2) / r
        raw     = rad/s -> deg/s -> * 4096/360
    """
    if wheel_radius <= 0 or wheelbase <= 0:
        raise ValueError("wheel_radius and wheelbase must be positive")
    omega = math.radians(float(theta_deg))
    left = abs((float(x) - omega * float(wheelbase) / 2.0) / float(wheel_radius))
    right = abs((float(x) + omega * float(wheelbase) / 2.0) / float(wheel_radius))
    scale = math.degrees(1.0) * STEPS_PER_REV / DEG_PER_REV
    return left * scale, right * scale


def clamp_body_velocity(x, theta_deg, wheel_radius, wheelbase,
                        max_raw=None) -> tuple[float, float]:
    """Scale ``(x, theta)`` down together until both wheels are under the cap.

    Scaling both components by the same factor keeps the path shape (a turn
    stays a turn) instead of clipping one axis and driving crooked.
    """
    cap = float(wheel_max_raw() if max_raw is None else max_raw)
    if cap <= 0:
        raise ValueError("max_raw must be positive")
    left, right = wheel_raw_speeds(x, theta_deg, wheel_radius, wheelbase)
    peak = max(left, right)
    if peak <= cap or peak == 0:
        return float(x), float(theta_deg)
    scale = cap / peak
    return float(x) * scale, float(theta_deg) * scale
