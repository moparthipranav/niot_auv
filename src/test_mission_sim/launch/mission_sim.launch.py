"""Launch the standalone mission, kinematic vehicle, and trajectory checker."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    mission_config_path = Path(
        get_package_share_directory("test_mission"), "config", "mission.yaml"
    )
    with mission_config_path.open(encoding="utf-8") as config_file:
        mission_config = yaml.safe_load(config_file)["/mission_sequencer_node"]["ros__parameters"]
    calibration = {
        key: mission_config[key]
        for key in (
            "surge_speed_mps", "heave_speed_mps", "yaw_rate_dps",
            "surge_cmd", "heave_cmd", "yaw_cmd",
        )
    }
    mission_config_file = PathJoinSubstitution([
        FindPackageShare("test_mission"), "config", "mission.yaml"
    ])
    sim_scale = LaunchConfiguration("time_scale")

    return LaunchDescription([
        DeclareLaunchArgument("time_scale", default_value="1.0"),
        DeclareLaunchArgument("plot_path", default_value="mission_sim_results.png"),
        Node(
            package="test_mission_sim",
            executable="sim_vehicle_node",
            name="sim_vehicle_node",
            output="screen",
            parameters=[calibration, {"time_scale": sim_scale}],
        ),
        Node(
            package="test_mission",
            executable="mission_sequencer_node",
            name="mission_sequencer_node",
            output="screen",
            parameters=[
                mission_config_file,
                {
                    "dry_run": False,
                    "command_topic": "/cmd_vel",
                    "depth_topic": "/depth",
                    "time_scale": sim_scale,
                },
            ],
        ),
        Node(
            package="test_mission_sim",
            executable="mission_checker",
            name="mission_checker",
            output="screen",
            parameters=[{"plot_path": LaunchConfiguration("plot_path")}],
        ),
    ])
