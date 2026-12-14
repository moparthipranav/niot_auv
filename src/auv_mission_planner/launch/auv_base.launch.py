import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mission_config = DeclareLaunchArgument(
        "mission_config",
        default_value=os.path.join(
            get_package_share_directory("auv_mission_planner"),
            "mission_config.yaml",
        ),
    )
    pi_ip = DeclareLaunchArgument("pi_ip", default_value="192.168.10.2")
    odom_udp_port = DeclareLaunchArgument("odom_udp_port", default_value="5005")
    pi_cmd_port = DeclareLaunchArgument("pi_cmd_port", default_value="5006")

    yolo_model_path = DeclareLaunchArgument("yolo_model_path", default_value="best.pt")
    yolo_conf = DeclareLaunchArgument("yolo_conf", default_value="0.45")
    yolo_device = DeclareLaunchArgument("yolo_device", default_value="0")
    use_remote_yolo = DeclareLaunchArgument("use_remote_yolo", default_value="false")
    inference_host = DeclareLaunchArgument("inference_host", default_value="127.0.0.1")
    inference_port = DeclareLaunchArgument("inference_port", default_value="8765")
    bin_class = DeclareLaunchArgument("bin_class", default_value="0")
    target_marker_class = DeclareLaunchArgument("target_marker_class", default_value="1")

    video_source = DeclareLaunchArgument(
        "video_source",
        default_value="0",
        description="Camera index, device path, or video file published on /camera/image_raw",
    )

    launch_bridge = DeclareLaunchArgument("launch_bridge", default_value="true")
    launch_guidance = DeclareLaunchArgument("launch_guidance", default_value="true")
    launch_payload = DeclareLaunchArgument("launch_payload", default_value="true")
    launch_vision = DeclareLaunchArgument("launch_vision", default_value="true")
    launch_yolo = DeclareLaunchArgument("launch_yolo", default_value="true")
    launch_bin_detection = DeclareLaunchArgument("launch_bin_detection", default_value="false")

    pi_bridge = Node(
        package="auv_navigation",
        executable="jetson_pi_bridge",
        name="jetson_pi_bridge",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_bridge")),
        parameters=[
            {
                "pi_ip": LaunchConfiguration("pi_ip"),
                "odom_udp_port": LaunchConfiguration("odom_udp_port"),
                "pi_cmd_port": LaunchConfiguration("pi_cmd_port"),
            }
        ],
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
        condition=IfCondition(LaunchConfiguration("launch_guidance")),
        parameters=[guidance_config],
    )

    payload = Node(
        package="auv_actuation",
        executable="payload_action_server",
        name="payload_action_server",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_payload")),
    )

    camera = Node(
        package="auv_vision",
        executable="camera_publisher",
        name="camera_publisher",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_vision")),
        # Keep indices such as "0" as strings; the node declares a string parameter
        parameters=[{"video_source": ParameterValue(LaunchConfiguration("video_source"), value_type=str)}],
    )

    detector = Node(
        package="auv_vision",
        executable="yolo_vision",
        name="yolo_vision_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_yolo")),
        parameters=[
            {
                "model_path": LaunchConfiguration("yolo_model_path"),
                "conf_threshold": LaunchConfiguration("yolo_conf"),
                "device": LaunchConfiguration("yolo_device"),
            }
        ],
    )

    remote_detector = Node(
        package="auv_vision",
        executable="object_detector",
        name="object_detector",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_remote_yolo")),
        parameters=[
            {
                "inference_host": LaunchConfiguration("inference_host"),
                "inference_port": LaunchConfiguration("inference_port"),
                "bin_class": LaunchConfiguration("bin_class"),
                "target_marker_class": LaunchConfiguration("target_marker_class"),
            }
        ],
    )

    bin_det = Node(
        package="auv_vision",
        executable="bin_detection",
        name="bin_detection_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_bin_detection")),
    )

    return LaunchDescription(
        [
            mission_config,
            pi_ip,
            odom_udp_port,
            pi_cmd_port,
            yolo_model_path,
            yolo_conf,
            yolo_device,
            use_remote_yolo,
            inference_host,
            inference_port,
            bin_class,
            target_marker_class,
            video_source,
            launch_bridge,
            launch_guidance,
            launch_payload,
            launch_vision,
            launch_yolo,
            launch_bin_detection,
            pi_bridge,
            guidance,
            payload,
            camera,
            detector,
            remote_detector,
            bin_det,
        ]
    )
