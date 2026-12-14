import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _check_down_camera(context):
    """Stop the launch before any node starts if the downward camera is missing."""
    source = LaunchConfiguration("down_camera").perform(context)
    path = f"/dev/video{source}" if source.isdecimal() else source
    if not os.path.exists(path):
        raise RuntimeError(
            f"Downward camera '{path}' not found. List cameras with "
            "'ls -l /dev/v4l/by-id/' and pass down_camera:=<device path>, or create "
            "the /dev/auv_down_camera udev symlink."
        )
    return []


def generate_launch_description():
    pkg_share = get_package_share_directory("auv_mission_planner")

    pi_ip = DeclareLaunchArgument("pi_ip", default_value="192.168.10.2")
    yolo_model_path = DeclareLaunchArgument("yolo_model_path", default_value="best.pt")
    down_camera = DeclareLaunchArgument(
        "down_camera",
        default_value="/dev/auv_down_camera",
        description="Downward camera: device path (preferred), index, or video file",
    )
    # YOLO runs on the second Jetson; set inference_host to its address
    launch_yolo = DeclareLaunchArgument("launch_yolo", default_value="false")
    use_remote_yolo = DeclareLaunchArgument("use_remote_yolo", default_value="true")
    inference_host = DeclareLaunchArgument("inference_host", default_value="127.0.0.1")
    inference_port = DeclareLaunchArgument("inference_port", default_value="8765")
    bin_class = DeclareLaunchArgument("bin_class", default_value="0")
    target_marker_class = DeclareLaunchArgument("target_marker_class", default_value="1")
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
            "pi_ip": LaunchConfiguration("pi_ip"),
            "yolo_model_path": LaunchConfiguration("yolo_model_path"),
            "launch_vision": "true",
            "video_source": LaunchConfiguration("down_camera"),
            "launch_yolo": LaunchConfiguration("launch_yolo"),
            "use_remote_yolo": LaunchConfiguration("use_remote_yolo"),
            "inference_host": LaunchConfiguration("inference_host"),
            "inference_port": LaunchConfiguration("inference_port"),
            "bin_class": LaunchConfiguration("bin_class"),
            "target_marker_class": LaunchConfiguration("target_marker_class"),
            "launch_bin_detection": "false",
        }.items(),
    )

    return LaunchDescription(
        [
            pi_ip,
            yolo_model_path,
            down_camera,
            launch_yolo,
            use_remote_yolo,
            inference_host,
            inference_port,
            bin_class,
            target_marker_class,
            skip_transit,
            OpaqueFunction(function=_check_down_camera),
            task_test,
        ]
    )
