"""Start map server and AMCL localization.

Optional: set_initial_pose:=true with initial_x/initial_y/initial_yaw (map frame) starts AMCL at
that pose instead of waiting for "2D Pose Estimate" in RViz. navigation.launch.py uses this, since
the robot always spawns at the charging dock, which is (0, 0, 0) in the saved map.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = get_package_share_directory("greenhouse_navigation")
    params_file = os.path.join(package_share, "config", "amcl.yaml")
    map_file = LaunchConfiguration("map")

    initial_pose = {
        "set_initial_pose": ParameterValue(
            LaunchConfiguration("set_initial_pose"), value_type=bool
        ),
        "initial_pose.x": ParameterValue(LaunchConfiguration("initial_x"), value_type=float),
        "initial_pose.y": ParameterValue(LaunchConfiguration("initial_y"), value_type=float),
        "initial_pose.yaw": ParameterValue(LaunchConfiguration("initial_yaw"), value_type=float),
    }

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                description="Path to the saved map YAML file",
            ),
            DeclareLaunchArgument(
                "set_initial_pose",
                default_value="false",
                choices=["true", "false"],
                description="Start AMCL at initial_x/initial_y/initial_yaw",
            ),
            DeclareLaunchArgument("initial_x", default_value="0.0"),
            DeclareLaunchArgument("initial_y", default_value="0.0"),
            DeclareLaunchArgument("initial_yaw", default_value="0.0"),
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[params_file, {"yaml_filename": map_file}],
            ),
            # /scan -> /scan_filtered without the camera mast and the crate
            # (config/scan_filter.yaml); AMCL and Nav2 (navigation.launch.py) both use it.
            Node(
                package="laser_filters",
                executable="scan_to_scan_filter_chain",
                output="screen",
                parameters=[os.path.join(package_share, "config", "scan_filter.yaml")],
                remappings=[("scan", "/scan"), ("scan_filtered", "/scan_filtered")],
            ),
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                parameters=[params_file, initial_pose],
            ),
            # Delayed like the Nav2 one in navigation.launch.py: started together with everything else,
            # the reply of map_server was sometimes lost and AMCL was never configured (no map frame).
            TimerAction(
                period=4.0,
                actions=[
                    Node(
                        package="nav2_lifecycle_manager",
                        executable="lifecycle_manager",
                        name="lifecycle_manager_localization",
                        output="screen",
                        parameters=[
                            {
                                "use_sim_time": True,
                                "autostart": True,
                                "node_names": ["map_server", "amcl"],
                            }
                        ],
                    ),
                ],
            ),
        ]
    )
