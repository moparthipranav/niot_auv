"""Full mission: the shared base (bridge, guidance, payload, cameras, YOLO) plus the planner."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# name: default. Everything except mission_config is passed straight to auv_base.launch.py.
ARGUMENTS = {
    "serial_port": "/dev/ttyTHS1",
    "serial_baud": "460800",
    "front_camera": "/dev/auv_front_camera",
    "down_camera": "/dev/auv_down_camera",
    # YOLO runs on the second Jetson; set inference_host to its address
    "use_remote_yolo": "true",
    "inference_host": "127.0.0.1",
    "inference_port": "8765",
    "bin_class": "0",
    "target_marker_class": "1",
    "launch_yolo": "false",
    "yolo_model_path": "best.pt",
    "yolo_conf": "0.45",
    "yolo_device": "0",
    "launch_vision": "true",
}


def generate_launch_description():
    pkg_share = get_package_share_directory("auv_mission_planner")

    mission_config = DeclareLaunchArgument(
        "mission_config",
        default_value=os.path.join(pkg_share, "mission_config.yaml"),
        description="Mission planner YAML configuration",
    )
    guidance_config = DeclareLaunchArgument(
        "guidance_config",
        default_value=os.path.join(
            get_package_share_directory("auv_guidance"), "config", "guidance_params.yaml"
        ),
        description="Guidance parameter YAML",
    )
    wait_for_start = DeclareLaunchArgument(
        "wait_for_start",
        default_value="false",
        description="true: thrusters stay neutral until 'start' arrives on /mission/command",
    )
    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "auv_base.launch.py")),
        launch_arguments={
            name: LaunchConfiguration(name)
            for name in ("mission_config", "guidance_config", *ARGUMENTS)
        }.items(),
    )
    planner = Node(
        package="auv_mission_planner",
        executable="bt_mission_planner",
        name="bt_mission_planner",
        output="screen",
        parameters=[{
            "mission_config_path": LaunchConfiguration("mission_config"),
            "wait_for_start": LaunchConfiguration("wait_for_start"),
        }],
    )

    return LaunchDescription(
        [
            mission_config,
            guidance_config,
            wait_for_start,
            *(DeclareLaunchArgument(name, default_value=value) for name, value in ARGUMENTS.items()),
            base,
            planner,
        ]
    )
