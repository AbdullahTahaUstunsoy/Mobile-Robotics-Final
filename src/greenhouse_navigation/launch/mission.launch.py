"""The whole scenario in one launch: navigation + battery + harvest + mission node.

    ros2 launch greenhouse_navigation mission.launch.py                          # tour starts itself
    ros2 launch greenhouse_navigation mission.launch.py autostart_mission:=false
    ros2 launch greenhouse_navigation mission.launch.py lanes:=hall_a0_west,hall_a0_east

It is in this package and not in greenhouse_behavior because greenhouse_navigation already depends
on greenhouse_behavior (EKF covariance node).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(package, launch_file, *arguments):
    path = os.path.join(get_package_share_directory(package), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments={name: LaunchConfiguration(name) for name in arguments}.items(),
    )


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "autostart_mission",
                default_value="true",
                description="Start the tour when Nav2 is ready (false: call /mission/start)",
            ),
            DeclareLaunchArgument(
                "lanes",
                default_value="",
                description="Harvest lanes: names with commas, 'all', or '' for config/mission.yaml",
            ),
            DeclareLaunchArgument(
                "log_dir", default_value="", description="CSV folder ('' = ~/.ros/mission_logs)"
            ),
            DeclareLaunchArgument(
                "headless", default_value="false", description="Run Gazebo server only (no GUI)"
            ),
            DeclareLaunchArgument("rviz", default_value="true", description="Open RViz"),
            DeclareLaunchArgument(
                "play_sound", default_value="false", description="Harvest sounds (paplay)"
            ),
            include("greenhouse_navigation", "navigation.launch.py", "headless", "rviz"),
            include("greenhouse_behavior", "battery.launch.py"),
            include("greenhouse_behavior", "harvest.launch.py", "play_sound"),
            Node(
                package="greenhouse_behavior",
                executable="mission",
                name="mission",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "autostart": ParameterValue(
                            LaunchConfiguration("autostart_mission"), value_type=bool
                        ),
                        "lanes": ParameterValue(LaunchConfiguration("lanes"), value_type=str),
                        "log_dir": ParameterValue(LaunchConfiguration("log_dir"), value_type=str),
                    }
                ],
            ),
        ]
    )
