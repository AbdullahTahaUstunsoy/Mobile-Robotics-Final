"""Mapping mode: world + robot + SLAM + RViz.

Drive the robot in a second terminal:
    ros2 run greenhouse_behavior wasd_teleop
Save the map from the repository root:
    ros2 run nav2_map_server map_saver_cli -f src/greenhouse_navigation/maps/greenhouse \
        --ros-args -p use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("greenhouse_bringup")
    navigation_share = get_package_share_directory("greenhouse_navigation")
    slam_share = get_package_share_directory("slam_toolbox")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "sim.launch.py")),
        launch_arguments={
            "rviz_config": os.path.join(navigation_share, "rviz", "mapping.rviz"),
        }.items(),
    )

    # slam_toolbox's own launch file handles its lifecycle (configure/activate) for us
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, "launch", "online_async_launch.py")
        ),
        launch_arguments={
            "slam_params_file": os.path.join(navigation_share, "config", "slam.yaml"),
            "use_sim_time": "true",
        }.items(),
    )

    # /scan -> /scan_filtered without the camera mast and the crate (config/scan_filter.yaml)
    scan_filter = Node(
        package="laser_filters",
        executable="scan_to_scan_filter_chain",
        output="screen",
        parameters=[os.path.join(navigation_share, "config", "scan_filter.yaml")],
        remappings=[("scan", "/scan"), ("scan_filtered", "/scan_filtered")],
    )

    return LaunchDescription([sim, scan_filter, slam])
