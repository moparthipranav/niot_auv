"""Launch the standalone mission node with safe dry-run defaults."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    config = PathJoinSubstitution([
        FindPackageShare("test_mission"), "config", "mission.yaml"
    ])
    return LaunchDescription([
        DeclareLaunchArgument(
            "dry_run",
            default_value="true",
            description="Publish diagnostics only unless explicitly set false",
        ),
        Node(
            package="test_mission",
            executable="mission_sequencer_node",
            name="mission_sequencer_node",
            output="screen",
            parameters=[
                config,
                {
                    "dry_run": LaunchConfiguration("dry_run"),
                    "time_scale": 1.0,
                },
            ],
        ),
    ])
