"""Harvest with the camera: apple detector + crate weight + harvest node.

Run after navigation.launch.py (do not start apple_detector or crate_weight again):
    ros2 launch greenhouse_behavior harvest.launch.py                  # silent
    ros2 launch greenhouse_behavior harvest.launch.py play_sound:=true  # pop / chime (paplay)
Then drive the robot along a harvest lane and call:
    ros2 service call /harvest/start std_srvs/srv/Trigger
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def behavior_node(executable, name, params):
    return Node(
        package="greenhouse_behavior",
        executable=executable,
        name=name,
        parameters=[{"use_sim_time": True, **params}],
        output="screen",
    )


def generate_launch_description():
    play_sound = ParameterValue(LaunchConfiguration("play_sound"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "play_sound", default_value="false", description="pop/chime sounds (paplay)"
            ),
            behavior_node("apple_detector", "apple_detector", {}),
            behavior_node("crate_weight", "crate_weight", {}),
            behavior_node("harvest", "harvest", {"play_sound": play_sound}),
        ]
    )
