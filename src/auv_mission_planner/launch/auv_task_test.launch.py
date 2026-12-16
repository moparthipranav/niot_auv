import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("auv_mission_planner")

    mission_config = DeclareLaunchArgument(
        "mission_config",
        default_value=os.path.join(pkg_share, "mission_config.yaml"),
    )
    objective_id = DeclareLaunchArgument(
        "objective_id",
        default_value="",
        description="Single objective id from mission_config.yaml (empty = full mission)",
    )
    skip_transit = DeclareLaunchArgument(
        "skip_transit",
        default_value="false",
        description="Skip TransitToPose and start directly with Acquire/Servo/Payload",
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
    serial_port = DeclareLaunchArgument("serial_port", default_value="/dev/ttyTHS1")
    serial_baud = DeclareLaunchArgument("serial_baud", default_value="460800")
    yolo_model_path = DeclareLaunchArgument("yolo_model_path", default_value="best.pt")
    use_remote_yolo = DeclareLaunchArgument("use_remote_yolo", default_value="true")
    inference_host = DeclareLaunchArgument("inference_host", default_value="127.0.0.1")
    inference_port = DeclareLaunchArgument("inference_port", default_value="8765")
    bin_class = DeclareLaunchArgument("bin_class", default_value="0")
    target_marker_class = DeclareLaunchArgument("target_marker_class", default_value="1")
    front_camera = DeclareLaunchArgument("front_camera", default_value="/dev/auv_front_camera")
    down_camera = DeclareLaunchArgument("down_camera", default_value="/dev/auv_down_camera")
    launch_vision = DeclareLaunchArgument("launch_vision", default_value="true")
    launch_yolo = DeclareLaunchArgument("launch_yolo", default_value="false")
    launch_bin_detection = DeclareLaunchArgument("launch_bin_detection", default_value="false")

    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "auv_base.launch.py")),
        launch_arguments={
            "mission_config": LaunchConfiguration("mission_config"),
            "guidance_config": LaunchConfiguration("guidance_config"),
            "serial_port": LaunchConfiguration("serial_port"),
            "serial_baud": LaunchConfiguration("serial_baud"),
            "yolo_model_path": LaunchConfiguration("yolo_model_path"),
            "use_remote_yolo": LaunchConfiguration("use_remote_yolo"),
            "inference_host": LaunchConfiguration("inference_host"),
            "inference_port": LaunchConfiguration("inference_port"),
            "bin_class": LaunchConfiguration("bin_class"),
            "target_marker_class": LaunchConfiguration("target_marker_class"),
            "objective_id": LaunchConfiguration("objective_id"),
            "front_camera": LaunchConfiguration("front_camera"),
            "down_camera": LaunchConfiguration("down_camera"),
            "launch_vision": LaunchConfiguration("launch_vision"),
            "launch_yolo": LaunchConfiguration("launch_yolo"),
            "launch_bin_detection": LaunchConfiguration("launch_bin_detection"),
        }.items(),
    )

    planner = Node(
        package="auv_mission_planner",
        executable="bt_mission_planner",
        name="bt_mission_planner",
        output="screen",
        parameters=[
            {
                "mission_config_path": LaunchConfiguration("mission_config"),
                "objective_id": LaunchConfiguration("objective_id"),
                "skip_transit": LaunchConfiguration("skip_transit"),
                "wait_for_start": LaunchConfiguration("wait_for_start"),
            }
        ],
    )

    return LaunchDescription(
        [
            mission_config,
            guidance_config,
            wait_for_start,
            objective_id,
            skip_transit,
            serial_port,
            serial_baud,
            yolo_model_path,
            use_remote_yolo,
            inference_host,
            inference_port,
            bin_class,
            target_marker_class,
            front_camera,
            down_camera,
            launch_vision,
            launch_yolo,
            launch_bin_detection,
            base,
            planner,
        ]
    )
