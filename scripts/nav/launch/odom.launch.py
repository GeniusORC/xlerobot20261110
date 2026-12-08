"""Stage 0: D455 + odometry + RTAB-Map SLAM (no Nav2, no motion).

Bring-up:
  * RealSense D455 (aligned depth, point cloud, IMU)
  * static base_link -> camera_link (translation + configurable pitch)
  * odometry + RTAB-Map SLAM, headless

``odom_source`` selects the odometry that publishes ``odom->base_link``:

* ``wheel`` (default): integrate the two base encoders through
  ``robot_api /base/odom``.  This is the source that actually follows the
  base; on 2026-12-06 the D455 RGB-D odometry reported only millimetres while
  the wheels turned ~0.3 m.
* ``rgbd``: the previous RTAB-Map RGB-D odometry, kept for comparison.

Nothing here commands the base.

Usage::

    source /opt/ros/jazzy/setup.bash
    ros2 launch scripts/nav/launch/odom.launch.py

    # compare against the visual odometry
    ros2 launch scripts/nav/launch/odom.launch.py odom_source:=rgbd

Required hardware: D455 free (stop camera_web / the demo stack first) and
robot_api connected (it owns the servo buses and serves /base/odom).
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (EnvironmentVariable, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# scripts/nav/launch/odom.launch.py -> scripts/nav/wheel_odom.py
_WHEEL_ODOM = str(Path(__file__).resolve().parent.parent / "wheel_odom.py")

# static_transform_publisher takes --roll/--pitch/--yaw in *radians*, but the
# launch arguments are named in degrees because that is what a person measures.
# Convert here so a measured "-15.0" is not silently applied as -15 radians.
_DEG_TO_RAD = "3.141592653589793 / 180.0"


def _radians(arg_name):
    return PythonExpression(
        ["float('", LaunchConfiguration(arg_name), "') * ", _DEG_TO_RAD])


def generate_launch_description():
    base_frame = LaunchConfiguration("base_frame")
    database = LaunchConfiguration("database_path")
    is_wheel = PythonExpression(
        ["'", LaunchConfiguration("odom_source"), "' == 'wheel'"])
    is_rgbd = PythonExpression(
        ["'", LaunchConfiguration("odom_source"), "' == 'rgbd'"])

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("realsense2_camera"),
                                  "launch", "rs_launch.py"])),
        launch_arguments={
            "camera_namespace": "camera",
            "depth_module.depth_profile": "640x480x30",
            "rgb_camera.color_profile": "640x480x30",
            "align_depth.enable": "true",
            "pointcloud.enable": "true",
            "enable_sync": "true",
            "enable_gyro": "true",
            "enable_accel": "true",
            "unite_imu_method": "linear_interpolation",
            "publish_tf": "true",
            "initial_reset": "false",
        }.items(),
    )

    # Camera is on the (locked) head at 1.05 m.  The yaw/pitch defaults are 0
    # until measured on hardware; for Stage 0 the loop-closure error does not
    # depend on this rigid transform, only the displayed base pose does.
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_link_to_camera_link",
        arguments=[
            "--x", LaunchConfiguration("camera_x_m"),
            "--y", LaunchConfiguration("camera_y_m"),
            "--z", LaunchConfiguration("camera_z_m"),
            "--yaw", _radians("camera_yaw_deg"),
            "--pitch", _radians("camera_pitch_deg"),
            "--roll", _radians("camera_roll_deg"),
            "--frame-id", base_frame,
            "--child-frame-id", "camera_link",
        ],
        output="screen",
    )

    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("rtabmap_launch"),
                                  "launch", "rtabmap.launch.py"])),
        launch_arguments={
            "rgb_topic": "/camera/camera/color/image_raw",
            "depth_topic": "/camera/camera/aligned_depth_to_color/image_raw",
            "camera_info_topic": "/camera/camera/color/camera_info",
            "frame_id": base_frame,
            "odom_topic": "odom",
            # The upstream launch defaults to namespace "rtabmap", which would
            # publish the map on /rtabmap/map and the map->odom TF under that
            # namespace.  Nav2's StaticLayer and global costmap subscribe to the
            # root topics /map and /odom, so run RTAB-Map at the root namespace
            # to make the two stacks meet without extra relay nodes.
            "namespace": "",
            "approx_sync": "true",
            # The stock launch starts its own rgbd_odometry, but it can only
            # forward RTAB-Map's native parameters as one argv token, which
            # RTAB-Map cannot parse.  Disable it here and launch the odometry
            # node below with the parameters as separate tokens.
            "visual_odometry": "false",
            "localization": LaunchConfiguration("localization"),
            # base_link sits only ~4 cm above the floor, so RTAB-Map's default
            # Grid/MaxGroundHeight=0.0 labels the floor itself as an obstacle
            # whenever depth noise crosses zero -- the grid then fills into a
            # 13 x 10 m black blob (seen 2026-12-07).  Treat anything below
            # 10 cm as ground and cap the obstacle height and ray range.
            # Keeping unlinked nodes writes a fresh "weight=-9" frame every
            # second while the robot is stationary (466 MB in one 1.4 m lap on
            # 2026-12-07) and feeds noise-only loop-closure candidates.  Only
            # keep the keyframes that actually join the graph.
            "args": "--Grid/MaxGroundHeight 0.10 "
                    "--Grid/MaxObstacleHeight 1.60 "
                    "--Grid/RangeMax 4.0 "
                    "--Mem/NotLinkedNodesKept false",
            # Visualisation is opt-in so the default bring-up stays headless
            # (the robot usually runs without a display).  On-site, add
            # rtabmap_viz:=true and/or rviz:=true to watch the map and pose.
            "rtabmap_viz": LaunchConfiguration("rtabmap_viz"),
            "rviz": LaunchConfiguration("rviz"),
            "database_path": database,
        }.items(),
    )

    # RTAB-Map odometry keeps the last good guess when a registration fails
    # and, with Odom/ResetCountdown=0 (the upstream default), never resets.
    # One bad frame -- somebody walking through the view, or a blank wall --
    # is then fatal: the guess runs away to hundreds of metres,
    # odom->base_link stops being published and the whole Nav2 TF tree splits
    # in two (map/odom vs base_link).  That surfaces as costmap "message
    # filter" drops and planner extrapolation errors.  Reset after one
    # consecutive failure so the stack recovers by itself, and keep a few
    # more GFTT corners for the low-texture walls here.
    rgbd_odometry = Node(
        package="rtabmap_odom",
        executable="rgbd_odometry",
        name="rgbd_odometry",
        output="screen",
        emulate_tty=True,
        condition=IfCondition(is_rgbd),
        parameters=[{
            "frame_id": base_frame,
            "odom_frame_id": "odom",
            "publish_tf": True,
            "approx_sync": True,
            "wait_for_transform": 0.2,
            "always_process_most_recent_frame": True,
            "qos": 0,
        }],
        remappings=[
            ("rgb/image", "/camera/camera/color/image_raw"),
            ("depth/image", "/camera/camera/aligned_depth_to_color/image_raw"),
            ("rgb/camera_info", "/camera/camera/color/camera_info"),
            ("odom", "odom"),
        ],
        arguments=[
            "--Odom/ResetCountdown", "1",
            "--Vis/MaxFeatures", "1500",
            "--Vis/MinInliers", "15",
        ],
    )

    # Encoder odometry.  Read-only observer: it polls robot_api over loopback
    # and never opens a bus or commands motion.
    wheel_odom = ExecuteProcess(
        cmd=["python3", _WHEEL_ODOM, "--rate", "20",
             "--wheelbase", LaunchConfiguration("wheelbase_m")],
        output="screen",
        condition=IfCondition(is_wheel),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "base_frame", default_value="base_link",
            description="frame RTAB-Map estimates; use camera_link for a "
                        "camera-only check"),
        DeclareLaunchArgument(
            "camera_x_m", default_value="0.0"),
        DeclareLaunchArgument(
            "camera_y_m", default_value="0.0"),
        DeclareLaunchArgument(
            "camera_z_m", default_value="1.09",
            description="measured D455 optical centre height (2026-12-07: "
                        "1.090 m; 1.05 left map->base_link 4.9 cm high)"),
        DeclareLaunchArgument(
            "camera_pitch_deg", default_value="0.0",
            description="measured camera pitch with the head locked"),
        DeclareLaunchArgument(
            "camera_yaw_deg", default_value="0.0"),
        DeclareLaunchArgument(
            "camera_roll_deg", default_value="0.0"),
        DeclareLaunchArgument(
            "odom_source", default_value="wheel",
            description="'wheel' (robot_api encoder odometry) or 'rgbd' "
                        "(RTAB-Map D455 visual odometry, for comparison)"),
        DeclareLaunchArgument(
            "wheelbase_m", default_value="0.543",
            description="effective track used by wheel odometry; measured "
                        "2026-12-07 by depth registration: a closed-loop "
                        "45 deg turn moved the body 34.9 deg, so the API "
                        "geometry 0.414 over-reports yaw by 29 %"),
        DeclareLaunchArgument(
            "database_path",
            default_value=PathJoinSubstitution(
                [EnvironmentVariable("HOME"), ".ros", "xlerobot_nav.db"]),
            description="RTAB-Map database (map + loop closures)"),
        DeclareLaunchArgument(
            "localization", default_value="false",
            description="RTAB-Map localization mode (load the map, do NOT add "
                        "keyframes); required when Nav2 navigates on a saved "
                        "map.  Default false = incremental mapping."),
        DeclareLaunchArgument(
            "rtabmap_viz", default_value="false",
            description="open the RTAB-Map 3D viewer (on-site debugging)"),
        DeclareLaunchArgument(
            "rviz", default_value="false",
            description="open the RTAB-Map RViz view (on-site debugging)"),
        realsense,
        static_tf,
        rgbd_odometry,
        wheel_odom,
        rtabmap,
    ])
