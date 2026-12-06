import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mission_config = DeclareLaunchArgument(
        "mission_config",
        default_value=os.path.join(
            get_package_share_directory("auv_mission_planner"),
            "mission_config.yaml",
        ),
        description="Mission planner YAML configuration",
    )

    planner = Node(
        package="auv_mission_planner",
        executable="bt_mission_planner",
        name="bt_mission_planner",
        output="screen",
        parameters=[{"mission_config_path": LaunchConfiguration("mission_config")}],
    )

    guidance_config = os.path.join(
        get_package_share_directory("auv_guidance"),
        "config",
        "guidance_params.yaml",
    )

    guidance = Node(
        package="auv_guidance",
        executable="guidance_servo_server",
        name="guidance_servo_server",
        output="screen",
        parameters=[guidance_config],
    )

    control = Node(
        package="auv_control",
        executable="control_server",
        name="motion_control_server",
        output="screen",
    )

    payload = Node(
        package="auv_actuation",
        executable="payload_action_server",
        name="payload_action_server",
        output="screen",
    )

    return LaunchDescription([mission_config, control, guidance, payload, planner])
