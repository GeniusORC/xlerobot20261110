"""Stage 2: Nav2 planning/control stack on top of the Stage 0 odometry launch.

This brings up ONLY the Nav2 side.  The D455, the static camera TF and
RTAB-Map (map -> odom -> base_link) come from ``odom.launch.py`` and must be
started first, exactly as in Stage 0/1.  There is deliberately no AMCL here:
RTAB-Map owns localisation.

Topic chain (no node opens the servo serial buses)::

    Nav2 controller -> /cmd_vel_nav -> collision_monitor -> /cmd_vel
        -> cmd_vel_bridge.py -> robot_api /nav/velocity (HTTP, 127.0.0.1)

Usage::

    source /opt/ros/jazzy/setup.bash

    # terminal 1 (already validated in Stages 0-1)
    ros2 launch scripts/nav/launch/odom.launch.py

    # terminal 2: robot_api in nav mode, then the HTTP bridge
    ./scripts/start_demo.sh --nav
    python3 scripts/nav/cmd_vel_bridge.py --max-linear 0.20

    # terminal 3: this file
    ros2 launch scripts/nav/launch/nav2.launch.py

STATUS: scaffolding only.  Nothing here has run on the robot yet; the
footprint and voxel band are conservative placeholders pending Stage 2
hardware tuning.  No motion happens until a goal is sent and the bridge runs.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

# scripts/nav/launch/nav2.launch.py -> scripts/nav/config/nav2_params.yaml
_DEFAULT_PARAMS = str(
    Path(__file__).resolve().parent.parent / "config" / "nav2_params.yaml")


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    log_level = LaunchConfiguration("log_level")

    # The lifecycle manager autostarts its nodes, so a missing/empty map would
    # stall bring-up.  Rewrite use_sim_time once and let every node inherit it.
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={"use_sim_time": "false"},
        convert_types=True,
    )

    nav2_nodes = [
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params],
            # The controller publishes on its default topic name 'cmd_vel'.
            # Remap it to cmd_vel_nav so the collision monitor is the only
            # thing that reaches the bridge's /cmd_vel subscription. Without
            # this remap the controller would bypass the monitor entirely.
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params],
            # Recovery motions must pass the same collision monitor as paths.
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params,
                        {"default_nav_to_pose_bt_xml":
                         FindPackageShare("nav2_bt_navigator").find(
                             "nav2_bt_navigator")
                         + "/behavior_trees/"
                           "navigate_to_pose_w_replanning_and_recovery.xml",
                         "default_nav_through_poses_bt_xml":
                         FindPackageShare("nav2_bt_navigator").find(
                             "nav2_bt_navigator")
                         + "/behavior_trees/"
                           "navigate_through_poses_w_replanning_and_recovery.xml"}],
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params],
        ),
        Node(
            package="nav2_collision_monitor",
            executable="collision_monitor",
            name="collision_monitor",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager",
            output="screen",
            arguments=["--ros-args", "--log-level", log_level],
            parameters=[configured_params],
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=_DEFAULT_PARAMS,
            description="full path to the XLeRobot Nav2 parameter file"),
        DeclareLaunchArgument(
            "log_level", default_value="info"),
        *nav2_nodes,
    ])
