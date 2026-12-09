#!/usr/bin/env python3
"""Offline validator for the Stage 2 Nav2 parameter file.

Nav2 itself only exists on the robot, so this module checks the things that can
be reviewed without a ROS install: YAML validity, required lifecycle nodes,
the /cmd_vel safety chain, the speed envelope against ``config.yaml``, the D455
point-cloud voxel band, and the explicit "no AMCL" decision.  The harness runs
it on every commit (see ``test_nav2_params`` in experiments/test_harness.py).

Usage::

    python3 scripts/nav/validate_nav2_config.py [path/to/nav2_params.yaml]
"""
from __future__ import annotations

import ast
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_PARAMS = ROOT / "scripts" / "nav" / "config" / "nav2_params.yaml"

# Nodes the lifecycle manager must bring up.  map_server is intentionally
# absent: RTAB-Map publishes /map and there is no localisation-only mode yet.
REQUIRED_NODES = {
    "controller_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "collision_monitor",
}

# Topic chain that keeps every motion command inside the robot_api envelope.
EXPECTED_CHAIN = {
    "controller_out": "/cmd_vel_nav",
    "monitor_in": "cmd_vel_nav",
    "monitor_out": "cmd_vel",
    "bridge_subscribe": "/cmd_vel",
}

CLOUD_TOPIC = "/camera/camera/depth/color/points"


def _ros_params(node, doc):
    """Return a node's ros__parameters, tolerating the nested costmap style."""
    block = doc[node]
    if "ros__parameters" in block:
        return block["ros__parameters"]
    # local_costmap/global_costmap use node -> node -> ros__parameters.
    inner = block.get(node)
    if isinstance(inner, dict) and "ros__parameters" in inner:
        return inner["ros__parameters"]
    raise KeyError(f"{node} has no ros__parameters block")


def validate(path: Path, cfg: dict) -> list[str]:
    """Return a list of human-readable problems; empty list means valid."""
    doc = yaml.safe_load(path.read_text())
    return validate_doc(doc, cfg)


def validate_doc(doc, cfg: dict) -> list[str]:
    """Pure dict-based checks so the harness can feed tampered copies."""
    problems: list[str] = []
    if not isinstance(doc, dict):
        return ["parameter file does not parse to a mapping"]

    if "amcl" in doc:
        problems.append("amcl must not run: RTAB-Map owns map->odom->base_link")

    lifecycle = _ros_params("lifecycle_manager", doc)
    managed = set(lifecycle.get("node_names", []))
    missing = REQUIRED_NODES - managed
    if missing:
        problems.append(f"lifecycle manager missing nodes: {sorted(missing)}")
    if not lifecycle.get("autostart"):
        problems.append("lifecycle manager autostart must be true")

    # Speed envelope against config.yaml's navigation section.
    nav_cfg = cfg.get("navigation", {})
    max_linear = float(nav_cfg.get("max_linear_m_s", 0.25))
    max_angular_deg = float(nav_cfg.get("max_angular_deg_s", 20.0))
    controller = _ros_params("controller_server", doc)
    rpp = controller.get("FollowPath", {})
    desired = float(rpp.get("desired_linear_vel", 0.0))
    if not 0 < desired <= max_linear:
        problems.append(
            f"desired_linear_vel {desired} outside (0, {max_linear}]")
    rotate_vel = float(rpp.get("rotate_to_heading_angular_vel", 0.0))
    if not 0 < rotate_vel <= max_angular_deg * 3.141592653589793 / 180.0 + 1e-9:
        problems.append(
            f"rotate_to_heading_angular_vel {rotate_vel} exceeds the "
            f"{max_angular_deg} deg/s envelope")
    if rpp.get("allow_reversing"):
        problems.append("allow_reversing must stay false for the indoor demo")
    # A short straight goal must not invoke RPP's rotate-to-heading: field
    # runs on 2026-12-08/09 showed an 8-12 deg unrequested physical turn.
    # Deliberate in-place turns go through scripts/nav/spin.py instead.
    if rpp.get("use_rotate_to_heading"):
        problems.append(
            "use_rotate_to_heading must be false for short-goal stability; "
            "use spin.py for deliberate in-place turns")

    # Collision monitor topic chain.
    monitor = _ros_params("collision_monitor", doc)
    if monitor.get("cmd_vel_in_topic") != EXPECTED_CHAIN["monitor_in"]:
        problems.append(
            f"collision_monitor cmd_vel_in_topic must be "
            f"{EXPECTED_CHAIN['monitor_in']}")
    if monitor.get("cmd_vel_out_topic") != EXPECTED_CHAIN["monitor_out"]:
        problems.append(
            f"collision_monitor cmd_vel_out_topic must be "
            f"{EXPECTED_CHAIN['monitor_out']}")
    if monitor.get("base_frame_id") != "base_link":
        problems.append("collision_monitor base_frame_id must be base_link")
    sources = monitor.get("observation_sources", [])
    if "d455_cloud" not in sources:
        problems.append("collision_monitor must watch d455_cloud")
    else:
        cloud = monitor.get("d455_cloud", {})
        if cloud.get("topic") != CLOUD_TOPIC:
            problems.append(f"monitor cloud topic must be {CLOUD_TOPIC}")
        if float(cloud.get("min_height", -1)) < 0.1:
            problems.append("cloud min_height must be >= 0.1 m (ignore floor)")
        if float(cloud.get("max_height", 99)) > 1.5:
            problems.append("cloud max_height must be <= 1.5 m (ignore head)")

    # Polygon source: nav2_collision_monitor 1.3.x reads footprint_topic; the
    # older polygon_sub_topic/polygon_topic names fail at configure time.
    for name in monitor.get("polygons", []):
        polygon = monitor.get(name, {})
        if polygon.get("type") == "polygon" and not polygon.get("footprint_topic"):
            problems.append(
                f"collision_monitor polygon {name} needs footprint_topic")

    # Both costmaps: voxel/obstacle layers from the same cloud, same height
    # band, and a footprint that is wider than the bare wheelbase geometry
    # (~0.41-0.42 m).  The 0.40 m footprint is measured including the arms.
    for costmap in ("local_costmap", "global_costmap"):
        params = _ros_params(costmap, doc)
        footprint_text = params.get("footprint")
        if not footprint_text:
            problems.append(f"{costmap} needs an explicit whole-robot footprint")
        else:
            try:
                polygon = ast.literal_eval(footprint_text)
                xs = [abs(p[0]) for p in polygon]
                ys = [abs(p[1]) for p in polygon]
                if max(xs) < 0.20 or max(ys) < 0.20:
                    problems.append(
                        f"{costmap} footprint smaller than the measured "
                        "0.40 x 0.40 m envelope (2026-12-08, arms parked)")
            except (ValueError, SyntaxError, IndexError):
                problems.append(f"{costmap} footprint is not a valid polygon")

        plugins = params.get("plugins", [])
        layer_name = "voxel_layer" if costmap == "local_costmap" else "obstacle_layer"
        if layer_name not in plugins:
            problems.append(f"{costmap} must contain {layer_name}")
            continue
        layer = params[layer_name]
        if costmap == "local_costmap":
            # VoxelGrid hard-caps at 16 z cells; more makes the layer fail to
            # configure.  Check the covered band still reaches max height.
            z_voxels = int(layer.get("z_voxels", 0))
            z_res = float(layer.get("z_resolution", 0.0))
            if z_voxels > 16:
                problems.append(
                    f"{costmap} z_voxels {z_voxels} exceeds the 16-cell VoxelGrid limit")
            if z_voxels * z_res < 1.2:
                problems.append(
                    f"{costmap} voxel band {z_voxels * z_res:.2f} m is too short")
        obs_sources = layer.get("observation_sources", "")
        if "d455_cloud" not in obs_sources:
            problems.append(f"{costmap} {layer_name} must use d455_cloud")
            continue
        cloud = layer.get("d455_cloud", {})
        if cloud.get("data_type") != "PointCloud2":
            problems.append(f"{costmap} cloud data_type must be PointCloud2")
        if float(layer.get("min_obstacle_height", -1)) < 0.1:
            problems.append(f"{costmap} min_obstacle_height must be >= 0.1")
        if float(layer.get("max_obstacle_height", 99)) > 1.5:
            problems.append(f"{costmap} max_obstacle_height must be <= 1.5")

        # Inflation must clear the footprint's inscribed radius, otherwise the
        # controller can plan paths that clip obstacles.
        inflation = params.get("inflation_layer", {})
        if footprint_text and inflation:
            try:
                polygon = ast.literal_eval(footprint_text)
                inscribed = min(
                    min(abs(p[0]) for p in polygon),
                    min(abs(p[1]) for p in polygon))
                if float(inflation.get("inflation_radius", 0.0)) < inscribed:
                    problems.append(
                        f"{costmap} inflation_radius must be >= inscribed "
                        f"radius {inscribed:.2f} m")
            except (ValueError, SyntaxError, IndexError):
                pass

    # The recovery BT invokes the behavior_server "wait" action; without the
    # plugin the action server is absent and bt_navigator fails to load the BT.
    behavior = _ros_params("behavior_server", doc)
    behavior_plugins = behavior.get("behavior_plugins", [])
    if "wait" not in behavior_plugins:
        problems.append(
            "behavior_server must load the 'wait' plugin used by the recovery BT")
    elif behavior.get("wait", {}).get("plugin") != "nav2_behaviors::Wait":
        problems.append("behavior_server wait plugin must be nav2_behaviors::Wait")

    bt = _ros_params("bt_navigator", doc)
    # In Nav2 1.3.x bt_loop_duration is an integer number of milliseconds; a
    # float aborts bt_navigator during configuration.
    if not isinstance(bt.get("bt_loop_duration"), int):
        problems.append(
            "bt_navigator bt_loop_duration must be an integer (milliseconds)")

    # No third velocity stage: smoother_server is a PATH smoother here, not a
    # velocity_smoother node.
    if "velocity_smoother" in doc:
        problems.append(
            "do not add velocity_smoother: collision_monitor + robot_api "
            "already bound the stop path")

    return problems


def main(argv=None) -> int:
    argv = argv or sys.argv[1:]
    path = Path(argv[0]) if argv else DEFAULT_PARAMS
    if not path.exists():
        print(f"missing parameter file: {path}", file=sys.stderr)
        return 2

    sys.path.insert(0, str(ROOT / "scripts"))
    from config_loader import CFG

    problems = validate(path, CFG)
    if problems:
        for problem in problems:
            print(f"FAIL {problem}")
        return 1
    print(f"ok nav2 config: {path.name} passed all offline checks")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
