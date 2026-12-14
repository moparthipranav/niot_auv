import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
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
    launch_vision = DeclareLaunchArgument("launch_vision", default_value="true")
    launch_yolo = DeclareLaunchArgument("launch_yolo", default_value="true")

    pi_bridge = Node(
        package="auv_navigation",
        executable="jetson_pi_bridge",
        name="jetson_pi_bridge",
        output="screen",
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
        parameters=[guidance_config],
    )

    payload = Node(
        package="auv_actuation",
        executable="payload_action_server",
        name="payload_action_server",
        output="screen",
    )

    camera = Node(
        package="auv_vision",
        executable="camera_publisher",
        name="camera_publisher",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_vision")),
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

    planner = Node(
        package="auv_mission_planner",
        executable="bt_mission_planner",
        name="bt_mission_planner",
        output="screen",
        parameters=[{"mission_config_path": LaunchConfiguration("mission_config")}],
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
            launch_vision,
            launch_yolo,
            pi_bridge,
            guidance,
            payload,
            camera,
            detector,
            remote_detector,
            planner,
        ]
    )
