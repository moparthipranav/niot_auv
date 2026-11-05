"""Launch Gazebo Harmonic pool, command bridge, and the standalone mission."""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    mission_package = get_package_share_directory('test_mission')
    sim_package = get_package_share_directory('test_mission_sim')
    mission_config_path = Path(mission_package, 'config', 'mission.yaml')
    with mission_config_path.open(encoding='utf-8') as config_file:
        mission_parameters = yaml.safe_load(config_file)[
            '/mission_sequencer_node'
        ]['ros__parameters']
    calibration = {
        name: mission_parameters[name]
        for name in (
            'surge_speed_mps',
            'heave_speed_mps',
            'yaw_rate_dps',
            'surge_cmd',
            'heave_cmd',
            'yaw_cmd',
        )
    }

    world = str(Path(sim_package, 'worlds', 'test_mission_pool.sdf'))
    gui = LaunchConfiguration('gui')
    time_scale = LaunchConfiguration('time_scale')
    mission_config = PathJoinSubstitution([
        FindPackageShare('test_mission'), 'config', 'mission.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Start the Gazebo graphical client; false runs server-only',
        ),
        DeclareLaunchArgument(
            'time_scale',
            default_value='1.0',
            description='Mission and vehicle speed multiplier for faster simulation',
        ),
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world],
            output='screen',
            condition=IfCondition(gui),
        ),
        ExecuteProcess(
            cmd=['gz', 'sim', '-s', '-r', world],
            output='screen',
            condition=UnlessCondition(gui),
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gazebo_twist_bridge',
            arguments=[
                '/model/test_auv/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/model/test_auv/pose@geometry_msgs/msg/Pose[gz.msgs.Pose',
            ],
            output='screen',
        ),
        Node(
            package='test_mission_sim',
            executable='gazebo_command_adapter',
            name='gazebo_command_adapter',
            parameters=[calibration, {'time_scale': time_scale}],
            output='screen',
        ),
        Node(
            package='test_mission',
            executable='mission_sequencer_node',
            name='mission_sequencer_node',
            parameters=[
                mission_config,
                {
                    'dry_run': False,
                    'manage_control_layer': False,
                    'command_topic': '/cmd_vel',
                    'depth_topic': '/gazebo/depth',
                    'time_scale': time_scale,
                },
            ],
            output='screen',
        ),
        Node(
            package='test_mission_sim',
            executable='mission_checker',
            name='mission_checker',
            parameters=[
                {
                    'command_topic': '/cmd_vel',
                    'pose_topic': '/gazebo/pose',
                    'depth_topic': '/gazebo/depth',
                    'mission_state_topic': '/mission_sequencer_node/state',
                    'plot_path': 'mission_gazebo_results.png',
                }
            ],
            output='screen',
        ),
    ])
