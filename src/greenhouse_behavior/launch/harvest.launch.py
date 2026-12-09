"""Launch the simulated harvest node with its station list."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("greenhouse_behavior"), "config", "harvest.yaml"
    )
    return LaunchDescription(
        [
            Node(
                package="greenhouse_behavior",
                executable="harvest",
                name="harvest_node",
                parameters=[config],
                output="screen",
            )
        ]
    )
