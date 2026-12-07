"""Launch the virtual battery and charging system."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="greenhouse_behavior",
                executable="battery",
                name="battery_node",
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        ]
    )
