#!/usr/bin/env python3
"""Servo-bus diagnostics: which roles answer, at what voltage, at what limits.

Both bus adapters are the same CH340 chip (``1a86:55d3``), so Linux names them
``ttyACM0``/``ttyACM1`` in enumeration order and the order changes between
boots and after a replug.  ``/dev/xlerobot_serial_a|b`` are serial-keyed, but
they still do not say *which roles* are on the other end.  This script asks
the servos instead, and reports the three things that actually diagnose a
dead bus:

* **roles present** -- which of ``left_arm``/``right_arm``/``head``/``wheels``
  answer, so a half-dead bus is obvious (all 18 silent at once is power, not
  one servo);
* **supply voltage** -- ``Present_Voltage`` per servo; ~12 V healthy, ~5 V
  means the servo is on the wrong rail (the failure XLeRobot-Pro documents);
* **temperature and limits** -- hot servos and whether the Pro torque /
  acceleration values are actually in the firmware.

Usage::

    python scripts/bus_health.py                  # scan both configured ports
    python scripts/bus_health.py --json           # machine-readable
    python scripts/bus_health.py --limits         # read back torque/accel
    python scripts/bus_health.py --layout split   # after the Pro-style rewire
    python scripts/bus_health.py --udev           # suggest role-named rules

Exit codes: 0 = every expected servo answered, 1 = something is missing,
2 = no port could be opened (adapters unplugged or held by robot_api).
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import time

from config_loader import CFG
from motor_limits import classify_voltage, thermal_state

BAUD = 1_000_000

#: Two wiring layouts this build supports.
#:
#: ``shared`` is the current build: bus1 = left arm + head, bus2 = right arm +
#: wheels.  XLeRobot-Pro measured that an arm sharing a bus with the head
#: browns out under load, so ``split`` is the target: both arms on one feed,
#: head + wheels on the other.  The split layout needs the right arm re-IDed
#: 1-6 -> 7-12 and the head connectors moved to bus2; see docs/RUNBOOK_ONSITE.md.
LAYOUTS = {
    "shared": {
        1: {"left_arm": (1, 6), "head": (7, 8)},
        2: {"right_arm": (1, 6), "wheels": (9, 10)},
    },
    "split": {
        1: {"left_arm": (1, 6), "right_arm": (7, 12)},
        2: {"head": (7, 8), "wheels": (9, 10)},
    },
}

#: Register addresses (Feetech STS3215).
REG = {
    "Torque_Limit": (48, 2),
    "Acceleration": (41, 1),
    "Present_Voltage": (62, 1),
    "Present_Temperature": (63, 1),
}


def expected_ids(layout: str, bus_n: int) -> set[int]:
    ids: set[int] = set()
    for lo, hi in LAYOUTS[layout][bus_n].values():
        ids.update(range(lo, hi + 1))
    return ids


def roles_for_ids(ids, layout: str, bus_n: int) -> list[dict]:
    """Map answering motor IDs onto role names for one bus."""
    present = {int(i) for i in ids}
    out = []
    for role, (lo, hi) in LAYOUTS[layout][bus_n].items():
        for mid in range(lo, hi + 1):
            if mid in present:
                out.append({"role": role, "id": mid})
    return out


def detect_layout(found_by_bus: dict[int, set[int]]) -> tuple[str, dict]:
    """Pick the layout that explains the answering IDs best.

    Scores each candidate by ``matched - 2 * unexpected`` so a bus that
    answers *more* motors than a layout expects cannot win on matches alone.
    """
    scores = {}
    for name in LAYOUTS:
        score = 0
        for bus_n, ids in found_by_bus.items():
            exp = expected_ids(name, bus_n)
            got = {int(i) for i in ids}
            score += len(exp & got) - 2 * len(got - exp)
        scores[name] = score
    best = max(scores, key=scores.get)
    return (best if scores[best] > 0 else "unknown"), scores


def summarise(found_by_bus: dict[int, set[int]], layout: str) -> dict:
    """Per-bus role coverage and a single verdict for the whole robot."""
    buses = {}
    missing_total = 0
    for bus_n in sorted(found_by_bus):
        got = {int(i) for i in found_by_bus[bus_n]}
        exp = expected_ids(layout, bus_n)
        roles = roles_for_ids(got, layout, bus_n)
        missing = sorted(exp - got)
        unexpected = sorted(got - exp)
        missing_total += len(missing)
        buses[bus_n] = {
            "roles": roles,
            "present_roles": sorted({r["role"] for r in roles}),
            "missing_ids": missing,
            "unexpected_ids": unexpected,
            "answered": len(got),
            "expected": len(exp),
            "ok": not missing and not unexpected,
        }
    return {
        "layout": layout,
        "buses": buses,
        "missing_total": missing_total,
        "ok": missing_total == 0,
    }


def _open(port):
    from scservo_sdk import COMM_SUCCESS, PacketHandler, PortHandler

    ph = PortHandler(port)
    pk = PacketHandler(0)
    if not ph.openPort():
        return None
    ph.setBaudRate(BAUD)
    time.sleep(0.1)
    return ph, pk, COMM_SUCCESS


def scan_port(port: str, ids=range(1, 13)) -> set[int]:
    """Broadcast-free ping of each ID; returns the set that answered."""
    opened = _open(port)
    if opened is None:
        raise OSError(f"cannot open {port}")
    ph, pk, comm_success = opened
    found: set[int] = set()
    try:
        for mid in ids:
            try:
                _model, comm, _err = pk.ping(ph, int(mid))
            except Exception:  # noqa: BLE001 - a silent ID is a normal result
                comm = None
            if comm == comm_success:
                found.add(int(mid))
            time.sleep(0.01)
    finally:
        ph.closePort()
    return found


def read_status(port: str, ids, limits: bool = False) -> dict[int, dict]:
    """Read voltage/temperature (and optionally the limits) for each ID."""
    opened = _open(port)
    if opened is None:
        raise OSError(f"cannot open {port}")
    ph, pk, comm_success = opened
    out: dict[int, dict] = {}
    regs = dict(REG)
    if not limits:
        regs.pop("Torque_Limit")
        regs.pop("Acceleration")
    try:
        for mid in ids:
            row: dict = {}
            for name, (addr, length) in regs.items():
                try:
                    if length == 1:
                        value, comm, _err = pk.read1ByteTxRx(ph, int(mid), addr)
                    else:
                        value, comm, _err = pk.read2ByteTxRx(ph, int(mid), addr)
                except Exception:  # noqa: BLE001
                    continue
                if comm == comm_success:
                    row[name] = int(value)
            if not row:
                continue
            volts = (row.get("Present_Voltage") * 0.1
                     if "Present_Voltage" in row else None)
            row["voltage_v"] = (round(volts, 1) if volts is not None else None)
            row["voltage_state"] = classify_voltage(volts)
            row["thermal_state"] = thermal_state(row.get("Present_Temperature"))
            out[int(mid)] = row
    finally:
        ph.closePort()
    return out


def usb_serial(port: str) -> str | None:
    """The adapter's USB serial, for building a stable udev rule."""
    try:
        out = subprocess.run(["udevadm", "info", "--query=property",
                              f"--name={port}"],
                             capture_output=True, text=True, timeout=5,
                             check=False).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    match = re.search(r"^ID_SERIAL_SHORT=(.+)$", out, re.MULTILINE)
    return match.group(1).strip() if match else None


def udev_rules(port_roles: dict[str, list[str]]) -> str:
    """Role-named symlinks keyed on each adapter's serial."""
    lines = ["# Generated by scripts/bus_health.py --udev",
             "# sudo install -m 644 this-file /etc/udev/rules.d/99-xlerobot-roles.rules",
             "# sudo udevadm control --reload-rules && sudo udevadm trigger"]
    for port, roles in port_roles.items():
        serial = usb_serial(port)
        if not serial:
            lines.append(f"# {port}: no USB serial found; rule not generated")
            continue
        if not roles:
            lines.append(f"# {port} (serial {serial}): no servo answered; "
                         "rule not generated")
            continue
        name = "xle_" + "_".join(sorted(roles))
        lines.append(
            f'SUBSYSTEM=="tty", ATTRS{{serial}}=="{serial}", '
            f'SYMLINK+="{name}"')
    return "\n".join(lines) + "\n"


def _ports(args) -> list[str]:
    if args.port:
        return list(args.port)
    return [CFG["motors"]["port_bus1"], CFG["motors"]["port_bus2"]]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", action="append",
                    help="port to scan (repeatable; default: both from config)")
    ap.add_argument("--layout", choices=[*LAYOUTS, "auto"], default="auto")
    ap.add_argument("--limits", action="store_true",
                    help="also read back Torque_Limit / Acceleration")
    ap.add_argument("--json", action="store_true", help="machine-readable output")
    ap.add_argument("--udev", action="store_true",
                    help="print role-named udev rules for the scanned ports")
    ap.add_argument("--ids", default="1-12",
                    help="ID range to ping (default 1-12)")
    args = ap.parse_args(argv)

    lo, _, hi = args.ids.partition("-")
    ids = range(int(lo), int(hi or lo) + 1)
    ports = _ports(args)

    found_by_bus: dict[int, set[int]] = {}
    status: dict[str, dict[int, dict]] = {}
    opened = 0
    for bus_n, port in enumerate(ports, start=1):
        try:
            found = scan_port(port, ids)
            opened += 1
        except OSError as exc:
            print(f"{port}: {exc}", file=sys.stderr)
            found = set()
        found_by_bus[bus_n] = found
        if found:
            status[port] = read_status(port, sorted(found), args.limits)

    if opened == 0:
        print("no bus adapter could be opened "
              "(unplugged, or robot_api is holding it)", file=sys.stderr)
        return 2

    if args.layout == "auto":
        layout, scores = detect_layout(found_by_bus)
    else:
        layout, scores = args.layout, {}
    report = summarise(found_by_bus, layout if layout in LAYOUTS else "shared")

    if args.json:
        print(json.dumps({"report": report, "scores": scores,
                          "status": status}, ensure_ascii=False, indent=1))
    else:
        print(f"layout: {report['layout']}"
              + (f" (assumed; detected {layout})" if layout not in LAYOUTS else "")
              + (f"  scores={scores}" if scores else ""))
        for bus_n, info in report["buses"].items():
            port = ports[bus_n - 1]
            print(f"\nbus {bus_n}  {port}")
            print(f"  answered {info['answered']}/{info['expected']}"
                  f"  roles: {', '.join(info['present_roles']) or '-'}")
            if info["missing_ids"]:
                print(f"  MISSING ids: {info['missing_ids']}")
            if info["unexpected_ids"]:
                print(f"  unexpected ids: {info['unexpected_ids']}")
            rows = status.get(port, {})
            for mid in sorted(rows):
                row = rows[mid]
                volts = row.get("voltage_v")
                temp = row.get("Present_Temperature")
                flag = "" if row["voltage_state"] == "ok" else \
                    f"  [{row['voltage_state']}]"
                extra = ""
                if args.limits:
                    extra = (f"  torque={row.get('Torque_Limit')}"
                             f" accel={row.get('Acceleration')}")
                print(f"    id {mid:>2}  {volts if volts is not None else '-':>5} V"
                      f"  {temp if temp is not None else '-':>3} °C"
                      f"{extra}{flag}")
        verdict = "OK: every expected servo answered" if report["ok"] else \
            f"INCOMPLETE: {report['missing_total']} expected servo(s) silent"
        print(f"\n{verdict}")

    if args.udev:
        port_roles = {}
        for bus_n, info in report["buses"].items():
            port_roles[ports[bus_n - 1]] = info["present_roles"]
        print()
        print(udev_rules(port_roles))

    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
