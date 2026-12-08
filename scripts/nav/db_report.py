#!/usr/bin/env python3
"""Loop-closure report for an RTAB-Map SQLite database (schema v3:
tables Node/Data/Link with from_id/to_id/type, Link.type 1 =
kGlobalClosure, Node.pose and Link.transform are 3x4 float matrices).

For every global closure it prints the translation part of the closure
transform and the displacement between the two keyframe poses: under
0.5 m the robot stayed in place (stationary re-visit closure, e.g. from
re-scanning the same spot), anything larger proves the robot really
moved and came back.

    python3 scripts/nav/db_report.py ~/.ros/xlerobot_nav.db
"""
from __future__ import annotations

import os
import sqlite3
import struct
import sys

DEFAULT_DB = os.path.expanduser("~/.ros/xlerobot_nav.db")


def pose_distance(p1: bytes, p2: bytes) -> float:
    (x1, y1, z1) = struct.unpack_from("<3f", p1, 0)
    (x2, y2, z2) = struct.unpack_from("<3f", p2, 0)
    return ((x1 - x2) ** 2 + (y1 - y2) ** 2 + (z1 - z2) ** 2) ** 0.5


def main() -> int:
    db = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_DB
    try:
        con = sqlite3.connect("file:%s?mode=ro" % db, uri=True)
    except sqlite3.Error as exc:
        print("cannot open %s: %s" % (db, exc))
        return 2

    counts = {}
    for (name,) in con.execute(
            "SELECT name FROM sqlite_master WHERE type='table'"):
        try:
            counts[name] = con.execute(
                "SELECT COUNT(*) FROM \"%s\"" % name).fetchone()[0]
        except sqlite3.Error:
            pass

    admin_version = con.execute(
        "SELECT version FROM Admin").fetchone()
    n_nodes = counts.get("Node", 0)
    print("db: %s" % db)
    if admin_version:
        print("admin version: %s" % admin_version[0])
    print("tables: " + (", ".join("%s=%d" % kv for kv in sorted(
        counts.items())) or "-"))

    rows = con.execute(
        "SELECT l.from_id, l.to_id, l.transform, n1.pose, n2.pose, "
        "n1.stamp FROM Link l "
        "JOIN Node n1 ON n1.id = l.from_id "
        "JOIN Node n2 ON n2.id = l.to_id "
        "WHERE l.type = 1 ORDER BY n1.stamp").fetchall()
    con.close()

    stationary = 0
    displaced = 0
    print("\nglobal loop closures: %d (keyframes: %d)" % (len(rows), n_nodes))
    for fid, tid, trblob, p1, p2, stamp in rows:
        if trblob and len(trblob) >= 48:
            tx, ty, tz = struct.unpack_from("<3f", trblob, 0)
            tlen = (tx * tx + ty * ty + tz * tz) ** 0.5
        else:
            tx = ty = tz = 0.0
            tlen = float("nan")
        d = pose_distance(p1, p2)
        if d < 0.5:
            stationary += 1
            kind = "in-place "
        else:
            displaced += 1
            kind = "displaced"
        print("  %6.2f s  kf %5d -> %5d  pose_dist=%.3f m  "
              "closure_t=(%+.2f,%+.2f,%+.2f) |t|=%.3f m  %s"
              % (stamp or 0.0, fid, tid, d, tx, ty, tz, tlen, kind))
    print("\nsummary: %d loop(s) = %d in-place + %d displaced"
          % (len(rows), stationary, displaced))
    return 0


if __name__ == "__main__":
    sys.exit(main())
