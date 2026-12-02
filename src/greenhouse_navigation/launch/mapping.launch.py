"""Mapping mode: world + robot + SLAM + RViz.

SKELETON: for now this only starts the simulation and RViz.
TODO: add slam_toolbox (config/slam.yaml) so /map is built while driving with teleop; save the map to maps/.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    bringup_share = get_package_share_directory("greenhouse_bringup")
    navigation_share = get_package_share_directory("greenhouse_navigation")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "sim.launch.py")),
        launch_arguments={
            "rviz_config": os.path.join(navigation_share, "rviz", "mapping.rviz"),
        }.items(),
    )

    return LaunchDescription([sim])
