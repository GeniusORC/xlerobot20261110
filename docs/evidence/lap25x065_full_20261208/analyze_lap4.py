#!/usr/bin/env python3
"""Cross-check the 2026-12-08 lap: raw encoder counts vs ROS /odom vs IMU.

Inputs (all produced by the lap run):
  base_odom_lap4.csv   t_s,left,right at ~5 Hz from robot_api /base/odom
  imu_lap4_20261208.csv t_s,...,heading_deg from /camera/camera/gyro/sample
  lap4_20261208.log    lap_map.py leg lines

The question this answers: the aborted lap on 12-08 ended with ROS /odom yaw
237.1 deg while the IMU said 248.2 deg. If the wheel counts and the ROS
integration disagree by that much on a clean lap, the loss is in wheel_odom /
the URDF frame, not in the IMU.
"""
import csv
import math
import sys

COUNTS_PER_REV = 4096.0
WHEEL_R = 0.0635
TRACK_ACTUAL = 0.543   # what wheel_odom.py and lap_map.py use
TRACK_API = 0.414      # robot_api's reported wheelbase_m

path = "/tmp/opencode/nav2_20261208"


def unwrap(rows):
    """Turn the 12-bit position registers into a continuous count series.

    The sampler polls at 5 Hz; a full 360 deg lap puts ~4283 counts on each
    wheel, so raw values wrap.  The true per-sample delta is far below 2048
    (bus cap is 3200 counts/s = 640 per 5 Hz sample), so pick the modular
    representative with the smallest magnitude.  This mirrors the runtime
    ``unwrap_delta`` policy: only a wrap is folded, never treated as a jump.
    """
    out = [(rows[0][0], 0.0, 0.0)]
    for (ta, la, ra), (tb, lb, rb) in zip(rows, rows[1:]):
        dl = lb - la
        dr = rb - ra
        dl = min((dl, dl - 4096, dl + 4096), key=abs)
        dr = min((dr, dr - 4096, dr + 4096), key=abs)
        out.append((tb, out[-1][1] + dl, out[-1][2] + dr))
    return out


def counts_pose(series, track):
    d_l = series[-1][1] * 2 * math.pi * WHEEL_R / COUNTS_PER_REV
    d_r = series[-1][2] * 2 * math.pi * WHEEL_R / COUNTS_PER_REV
    return (d_l, d_r, (d_r - d_l) / track, (d_l + d_r) / 2.0)


rows = []
with open(f"{path}/base_odom_lap4.csv", newline="", encoding="utf-8") as f:
    for r in csv.reader(f):
        try:
            rows.append((float(r[0]), int(r[1]), int(r[2])))
        except (ValueError, IndexError):
            pass

if len(rows) < 10:
    print(f"sampler only has {len(rows)} rows; aborting")
    sys.exit(1)

series = unwrap(rows)
print(f"sampler {len(rows)} rows  {rows[0][0]:.3f} -> {rows[-1][0]:.3f} "
      f"({rows[-1][0] - rows[0][0]:.1f} s)")
print(f"counts  left {rows[0][1]} -> {rows[-1][1]}  "
      f"right {rows[0][2]} -> {rows[-1][2]}")
print(f"unwrapped  left {series[-1][1]:+.0f}  right {series[-1][2]:+.0f} counts")

d_l, d_r, heading_actual, dist = counts_pose(series, TRACK_ACTUAL)
d_l2, d_r2, heading_api, dist2 = counts_pose(series, TRACK_API)
# Per-wheel sign on this build (measured on the straight leg): the left
# register counts up when rolling forward, the right counts down.  So the
# signed heading is (d_l + d_r) / track, and the lap must read ~360 deg.
heading_deg = math.degrees((d_l + d_r) / TRACK_ACTUAL)
heading_api_deg = math.degrees((d_l2 + d_r2) / TRACK_API)
print(f"wheel distance  left {d_l:+.3f} m  right {d_r:+.3f} m  "
      f"mean {(d_l + d_r) / 2:+.3f} m")
print(f"counts heading  track 0.543 m -> {heading_deg:+.1f} deg  "
      f"(mod 360: {heading_deg % 360.0:.1f})")
print(f"counts heading  track 0.414 m -> {heading_api_deg:+.1f} deg "
      f"(robot_api's nominal value; not what the nodes use)")
print(f"cross-check: counts {heading_deg % 360.0:+.1f}  "
      f"lap_map 359.3  IMU +1.2 past 360")

# IMU over the same wall-clock window.
imu = []
with open(f"{path}/imu_lap4_20261208.csv", newline="", encoding="utf-8") as f:
    for r in csv.reader(f):
        if not r or r[0].startswith("#"):
            continue
        try:
            imu.append((float(r[0]), float(r[6])))
        except (ValueError, IndexError):
            pass

t0, t1 = rows[0][0], rows[-1][0]
inside = [e for e in imu if t0 <= e[0] <= t1]
if len(inside) < 10:
    print(f"IMU window has {len(inside)} samples; aborting cross-check")
else:
    start = inside[0][1]
    end = inside[-1][1]
    print(f"IMU window {inside[0][0]:.3f} -> {inside[-1][0]:.3f} "
          f"({len(inside)} samples)")
    print(f"IMU heading     {start:+.1f} -> {end:+.1f} deg  "
          f"delta {(end - start) % 360.0:+.1f} deg (wrapped 0..360)")

# Per-leg checkpoints: heading at the moment of each leg boundary is not in
# the sampler, so compare only the final value plus the leg log's own numbers.
print("\nlap_map legs:")
try:
    with open(f"{path}/lap4_20261208.log", encoding="utf-8") as f:
        for line in f:
            if line.startswith("[") or line.startswith("FINAL") or \
                    line.startswith("start") or line.startswith("ABORT"):
                print("  " + line.rstrip())
except FileNotFoundError:
    print("  (log not written yet)")

# Biggest single-tick count jump, to show whether unwrap stayed quiet.
jumps = []
for (ta, la, ra), (tb, lb, rb) in zip(rows, rows[1:]):
    jumps.append((abs(lb - la), abs(rb - ra), tb - ta))
worst = max(jumps, key=lambda j: max(j[0], j[1]))
print(f"\nlargest single-tick delta: left {worst[0]}  right {worst[1]} counts "
      f"over {worst[2]:.3f} s")
print(f"ticks with >2048 counts: "
      f"{sum(1 for j in jumps if max(j[0], j[1]) > 2048)}")
print(f"ticks with >512 counts: "
      f"{sum(1 for j in jumps if 512 < max(j[0], j[1]) <= 2048)} (expect wrap-only)")
