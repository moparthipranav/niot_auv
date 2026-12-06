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
        description="Mission planner & guidance YAML configuration",
    )
    pi5_ip = DeclareLaunchArgument(
        "pi5_ip",
        default_value="192.168.10.2",
        description="Raspberry Pi 5 IP address for PWM UDP forwarding",
    )
    sensor_udp_port = DeclareLaunchArgument(
        "sensor_udp_port",
        default_value="5005",
        description="Local UDP port receiving INS/DVL/Bar30 from Pi 5",
    )
    pi5_pwm_port = DeclareLaunchArgument(
        "pi5_pwm_port",
        default_value="5006",
        description="Remote Pi 5 UDP port receiving thruster PWMs",
    )
    launch_vision = DeclareLaunchArgument(
        "launch_vision",
        default_value="true",
        description="Launch camera_publisher and object_detector nodes",
    )

    sensors_bridge = Node(
        package="auv_navigation",
        executable="auv_sensors",
        name="auv_sensors_bridge",
        output="screen",
        parameters=[
            {
                "pi5_ip": LaunchConfiguration("pi5_ip"),
                "sensor_udp_port": LaunchConfiguration("sensor_udp_port"),
                "pi5_pwm_port": LaunchConfiguration("pi5_pwm_port"),
                "forward_thruster_pwm": True,
            }
        ],
    )

    odom_fusion = Node(
        package="auv_navigation",
        executable="odometry_fusion",
        name="odometry_fusion",
        output="screen",
    )

    control = Node(
        package="auv_control",
        executable="control_server",
        name="motion_control_server",
        output="screen",
        parameters=[{"enable_hardware_pwm": False}],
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
        executable="classical_vision",
        name="classical_vision_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_vision")),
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
            pi5_ip,
            sensor_udp_port,
            pi5_pwm_port,
            launch_vision,
            sensors_bridge,
            odom_fusion,
            control,
            guidance,
            payload,
            camera,
            detector,
            planner,
        ]
    )
