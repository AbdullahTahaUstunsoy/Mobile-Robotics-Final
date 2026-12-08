"""Navigation mode: world + robot + saved map + localization + EKF + Nav2 + RViz, in one launch.

    ros2 launch greenhouse_navigation navigation.launch.py

Then send goals with "Nav2 Goal" / "2D Goal Pose" in RViz.

What runs:
    sim.launch.py           Gazebo, robot at the charging dock, bridge (Gazebo odom TF off)
    ekf.launch.py           wheel odometry + IMU -> /odometry/filtered and odom -> base_footprint
    localization.launch.py  map_server + AMCL -> map -> odom, started at the dock pose
    Nav2 servers            planner, controller, behaviors, BT navigator, waypoint follower,
                            velocity smoother, collision monitor (parameters: config/nav2.yaml)

The Nav2 servers are started here instead of through nav2_bringup/navigation_launch.py: that file
also starts route, docking and following servers, which need their own setup and are not used.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile

# Lifecycle nodes, in the order the lifecycle manager brings them up
NAV2_NODES = [
    "controller_server",
    "planner_server",
    "behavior_server",
    "velocity_smoother",
    "collision_monitor",
    "bt_navigator",
    "waypoint_follower",
]


def generate_launch_description():
    bringup_share = get_package_share_directory("greenhouse_bringup")
    navigation_share = get_package_share_directory("greenhouse_navigation")
    launch_dir = os.path.join(navigation_share, "launch")

    # allow_substs resolves $(find-pkg-share ...) inside the YAML (bt_search_directories)
    nav2_params = ParameterFile(LaunchConfiguration("params_file"), allow_substs=True)
    common = {"use_sim_time": True}

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "sim.launch.py")),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "rviz": LaunchConfiguration("rviz"),
            "rviz_config": os.path.join(navigation_share, "rviz", "navigation.rviz"),
            # The EKF publishes odom -> base_footprint instead
            "bridge_odom_tf": "false",
        }.items(),
    )

    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "ekf.launch.py")),
        launch_arguments={"publish_tf": "true"}.items(),
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "localization.launch.py")),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "set_initial_pose": "true",
            # The robot spawns at the dock, where mapping started: (0, 0, 0) in the map frame
            "initial_x": "0.0",
            "initial_y": "0.0",
            "initial_yaw": "0.0",
        }.items(),
    )

    # Controller and behaviors publish on cmd_vel_nav; the velocity smoother and the collision
    # monitor turn that into /cmd_vel (see the pipeline at the top of config/nav2.yaml).
    nav_cmd_vel = [("cmd_vel", "cmd_vel_nav")]

    def nav2_node(package, executable, remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=executable,
            output="screen",
            parameters=[nav2_params, common],
            remappings=list(remappings),
        )

    # /scan -> /scan_filtered without the camera mast (config/scan_filter.yaml); Nav2 uses the
    # filtered scan, AMCL keeps /scan (its laser_min_range already skips the mast).
    scan_filter = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        output="screen",
        parameters=[os.path.join(navigation_share, "config", "scan_filter.yaml")],
        remappings=[("scan", "/scan"), ("scan_filtered", "/scan_filtered")],
    )

    nav2 = [
        scan_filter,
        nav2_node("nav2_controller", "controller_server", nav_cmd_vel),
        nav2_node("nav2_planner", "planner_server"),
        nav2_node("nav2_behaviors", "behavior_server", nav_cmd_vel),
        # Reads cmd_vel_nav, publishes cmd_vel_smoothed
        nav2_node("nav2_velocity_smoother", "velocity_smoother", nav_cmd_vel),
        nav2_node("nav2_collision_monitor", "collision_monitor"),
        nav2_node("nav2_bt_navigator", "bt_navigator"),
        nav2_node("nav2_waypoint_follower", "waypoint_follower"),
        # Delayed: started together with Gazebo, it configured the servers while /clock was still
        # jumping from 0 to sim time, and the lifecycle service calls failed at random. Nav2 also
        # needs map -> odom from AMCL, which is up a few seconds after launch.
        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package="nav2_lifecycle_manager",
                    executable="lifecycle_manager",
                    name="lifecycle_manager_navigation",
                    output="screen",
                    parameters=[common, {"autostart": True, "node_names": NAV2_NODES}],
                )
            ],
        ),
    ]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(navigation_share, "maps", "greenhouse.yaml"),
                description="Saved map YAML file",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(navigation_share, "config", "nav2.yaml"),
                description="Nav2 parameter file",
            ),
            DeclareLaunchArgument(
                "headless", default_value="false", description="Run Gazebo server only (no GUI)"
            ),
            DeclareLaunchArgument("rviz", default_value="true", description="Open RViz"),
            sim,
            ekf,
            localization,
            *nav2,
        ]
    )
