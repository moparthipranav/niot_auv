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
    pi_ip = DeclareLaunchArgument("pi_ip", default_value="192.168.10.2")
    yolo_model_path = DeclareLaunchArgument("yolo_model_path", default_value="best.pt")
    use_remote_yolo = DeclareLaunchArgument("use_remote_yolo", default_value="false")
    inference_host = DeclareLaunchArgument("inference_host", default_value="127.0.0.1")
    inference_port = DeclareLaunchArgument("inference_port", default_value="8765")
    bin_class = DeclareLaunchArgument("bin_class", default_value="0")
    target_marker_class = DeclareLaunchArgument("target_marker_class", default_value="1")
    video_source = DeclareLaunchArgument(
        "video_source",
        default_value="0",
        description="Camera index, device path, or video file for the camera this task uses",
    )
    launch_vision = DeclareLaunchArgument("launch_vision", default_value="true")
    launch_yolo = DeclareLaunchArgument("launch_yolo", default_value="true")
    launch_bin_detection = DeclareLaunchArgument("launch_bin_detection", default_value="false")

    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "auv_base.launch.py")),
        launch_arguments={
            "mission_config": LaunchConfiguration("mission_config"),
            "pi_ip": LaunchConfiguration("pi_ip"),
            "yolo_model_path": LaunchConfiguration("yolo_model_path"),
            "use_remote_yolo": LaunchConfiguration("use_remote_yolo"),
            "inference_host": LaunchConfiguration("inference_host"),
            "inference_port": LaunchConfiguration("inference_port"),
            "bin_class": LaunchConfiguration("bin_class"),
            "target_marker_class": LaunchConfiguration("target_marker_class"),
            "video_source": LaunchConfiguration("video_source"),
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
            }
        ],
    )

    return LaunchDescription(
        [
            mission_config,
            objective_id,
            skip_transit,
            pi_ip,
            yolo_model_path,
            use_remote_yolo,
            inference_host,
            inference_port,
            bin_class,
            target_marker_class,
            video_source,
            launch_vision,
            launch_yolo,
            launch_bin_detection,
            base,
            planner,
        ]
    )
