"""Launch the apple detector (camera -> /apple_detected, debug image and markers for RViz)."""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="greenhouse_behavior",
                executable="apple_detector",
                name="apple_detector",
                parameters=[{"use_sim_time": True}],
                output="screen",
            )
        ]
    )
