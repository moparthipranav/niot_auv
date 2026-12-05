"""Run the bin-drop task using the setpoint-based mission architecture."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    target_marker = LaunchConfiguration("target_marker")
    gui = LaunchConfiguration("gui")

    share = get_package_share_directory("auv_sim")
    world = os.path.join(share, "worlds", "dropper_test.sdf")
    mission_config = os.path.join(share, "config", "bin_drop_mission.yaml")
    guidance_config = os.path.join(share, "config", "bin_drop_guidance.yaml")

    gazebo_headless = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-s", world],
        output="screen",
        condition=UnlessCondition(gui),
    )
    gazebo_gui = ExecuteProcess(
        cmd=["gz", "sim", "-r", world],
        output="screen",
        condition=IfCondition(gui),
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/model/auv/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/model/auv/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/dropper/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/actuators/gripper_open@std_msgs/msg/Bool]gz.msgs.Boolean",
        ],
        remappings=[
            ("/model/auv/odometry", "/odometry/filtered"),
        ],
        output="screen",
    )
    detector = Node(
        package="auv_sim",
        executable="bin_drop_target_detector.py",
        parameters=[
            {
                "use_sim_time": True,
                "image_topic": "/dropper/camera/image",
                "target_marker": target_marker,
            }
        ],
        output="screen",
    )
    adapter = Node(
        package="auv_sim",
        executable="bin_drop_sim_adapter.py",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    control = Node(
        package="auv_control",
        executable="control_server",
        parameters=[
            {
                "use_sim_time": True,
                "arm_wait_s": 1.0,
                "enable_hardware_pwm": False,
                "use_trim": False,
                "thruster_limits_min": [1350, 1350, 1350, 1350, 1350, 1350, 1500],
                "thruster_limits_max": [1650, 1650, 1650, 1650, 1650, 1650, 1500],
            }
        ],
        output="screen",
    )
    guidance = Node(
        package="auv_guidance",
        executable="guidance_servo_server",
        parameters=[guidance_config, {"use_sim_time": True}],
        output="screen",
    )
    payload = Node(
        package="auv_actuation",
        executable="payload_action_server",
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    planner = Node(
        package="auv_mission_planner",
        executable="bt_mission_planner",
        parameters=[
            {
                "use_sim_time": True,
                "mission_config_path": mission_config,
            }
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("target_marker", default_value="X"),
            DeclareLaunchArgument(
                "gui",
                default_value="false",
                description="Run Gazebo with its graphical interface",
            ),
            gazebo_headless,
            gazebo_gui,
            bridge,
            TimerAction(
                period=3.0,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            "gz",
                            "topic",
                            "-t",
                            "/dropper/payload/attach",
                            "-m",
                            "gz.msgs.Empty",
                            "-p",
                            "",
                        ],
                        output="screen",
                    ),
                    detector,
                    adapter,
                    control,
                    guidance,
                    payload,
                    planner,
                ],
            ),
            TimerAction(
                period=5.0,
                actions=[
                    ExecuteProcess(
                        cmd=[
                            "ros2",
                            "topic",
                            "pub",
                            "-r",
                            "1",
                            "/payload/enable",
                            "std_msgs/msg/Bool",
                            "{data: true}",
                        ],
                        output="log",
                    ),
                ],
            ),
        ]
    )
