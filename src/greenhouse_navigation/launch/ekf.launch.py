"""Start sensor covariance processing and EKF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    package_share = get_package_share_directory(
        "greenhouse_navigation"
    )

    covariance_node = Node(
        package="greenhouse_behavior",
        executable="sensor_covariance",
        name="sensor_covariance_node",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    ekf_node = LifecycleNode(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        namespace="",
        parameters=[
            os.path.join(package_share, "config", "ekf.yaml"),
            {"publish_tf": ParameterValue(
                LaunchConfiguration("publish_tf"), value_type=bool
            )}
        ],
        output="screen",
    )

    configure = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(ekf_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=ekf_node,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(ekf_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "publish_tf", default_value="false",
            choices=["true", "false"]
        ),
        covariance_node,
        activate,
        ekf_node,
        configure,
    ])
