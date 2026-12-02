"""Run the torpedo behaviour tree against a Gazebo heart-cutout target."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def publish_once(topic, message_type, message):
    return ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub', '--once',
            topic, message_type, message,
        ],
        output='screen',
    )


def generate_launch_description():
    world = os.path.join(
        get_package_share_directory('auv_sim'),
        'worlds',
        'torpedo_heart_test.sdf',
    )

    return LaunchDescription([
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/model/auv/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/model/torpedo_projectile/cmd_vel'
                '@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/torpedo/detach@std_msgs/msg/Empty]gz.msgs.Empty',
            ],
            remappings=[('/camera/image', '/camera/image_raw')],
            output='screen',
        ),
        Node(
            package='auv_vision',
            executable='torpedo_detection',
            parameters=[{
                'image_topic': '/camera/image_raw',
                'target_width_m': 1.8,
                'horizontal_fov': 1.8,
            }],
            output='screen',
        ),
        Node(
            package='auv_sim',
            executable='torpedo_sim_driver.py',
            output='screen',
        ),
        Node(
            package='auv_mission_planner',
            executable='reactive_control_layer',
            parameters=[{
                'enabled': True,
                'serial_port': '',
            }],
            remappings=[
                ('/control/selected_cmd_vel', '/model/auv/cmd_vel'),
            ],
            output='screen',
        ),
        Node(
            package='auv_mission_planner',
            executable='torpedo_mission_node',
            output='screen',
        ),
        TimerAction(
            period=4.0,
            actions=[
                publish_once(
                    '/control/select_source',
                    'std_msgs/msg/String',
                    "{data: 'torpedo'}",
                ),
                publish_once(
                    '/control/enable',
                    'std_msgs/msg/Bool',
                    '{data: true}',
                ),
            ],
        ),
        TimerAction(
            period=5.0,
            actions=[
                publish_once(
                    '/mission/active_task',
                    'std_msgs/msg/String',
                    "{data: 'torpedo'}",
                ),
            ],
        ),
    ])
