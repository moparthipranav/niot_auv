import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("auv_mission_planner")

    pi5_ip = DeclareLaunchArgument("pi5_ip", default_value="192.168.10.2")
    skip_transit = DeclareLaunchArgument(
        "skip_transit",
        default_value="false",
        description="Set true if testing directly over the bin without waypoint transit",
    )

    task_test = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "auv_task_test.launch.py")),
        launch_arguments={
            "objective_id": "marker_bin_drop",
            "skip_transit": LaunchConfiguration("skip_transit"),
            "pi5_ip": LaunchConfiguration("pi5_ip"),
            "launch_vision": "true",
            "launch_bin_detection": "true",
        }.items(),
    )

    return LaunchDescription([pi5_ip, skip_transit, task_test])
