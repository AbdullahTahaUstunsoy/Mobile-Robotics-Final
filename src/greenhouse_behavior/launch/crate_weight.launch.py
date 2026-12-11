"""Crate weight node: /crate/wrench -> /crate/weight and /crate/full.

ros2 launch greenhouse_behavior crate_weight.launch.py              # force/torque sensor
ros2 launch greenhouse_behavior crate_weight.launch.py source:=count  # backup: apple count
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "source", default_value="sensor", description="sensor or count (backup plan)"
            ),
            Node(
                package="greenhouse_behavior",
                executable="crate_weight",
                name="crate_weight",
                parameters=[{"use_sim_time": True, "source": LaunchConfiguration("source")}],
                output="screen",
            ),
        ]
    )
