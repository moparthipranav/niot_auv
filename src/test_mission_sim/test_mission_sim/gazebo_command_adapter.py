"""Convert normalized mission commands into Gazebo model velocity commands."""

from __future__ import annotations

import math
from typing import Optional, Sequence

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import Float32

from test_mission_sim.vehicle_model import (
    normalized_to_gazebo_velocity,
)


class GazeboCommandAdapter(Node):
    """Scale normalized AUV axes to calibrated Gazebo linear/angular velocities."""

    def __init__(self) -> None:
        super().__init__('gazebo_command_adapter')
        defaults = {
            'command_topic': '/cmd_vel',
            'gazebo_command_topic': '/model/test_auv/cmd_vel',
            'gazebo_pose_topic': '/model/test_auv/pose',
            'pose_topic': '/gazebo/pose',
            'depth_topic': '/gazebo/depth',
            'surge_speed_mps': 0.15,
            'heave_speed_mps': 0.05,
            'yaw_rate_dps': 4.5,
            'surge_cmd': 0.2,
            'heave_cmd': 0.2,
            'yaw_cmd': 0.2,
            'time_scale': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        def parameter(name: str):
            return self.get_parameter(name).value

        self.surge_speed = float(parameter('surge_speed_mps'))
        self.heave_speed = float(parameter('heave_speed_mps'))
        self.yaw_rate = float(parameter('yaw_rate_dps'))
        self.surge_cmd = float(parameter('surge_cmd'))
        self.heave_cmd = float(parameter('heave_cmd'))
        self.yaw_cmd = float(parameter('yaw_cmd'))
        self.time_scale = float(parameter('time_scale'))
        positive_values = (
            self.surge_speed,
            self.heave_speed,
            self.yaw_rate,
            self.surge_cmd,
            self.heave_cmd,
            self.yaw_cmd,
            self.time_scale,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive_values):
            raise ValueError('speed, command, and time_scale parameters must be positive')
        if any(value > 1.0 for value in (
            self.surge_cmd, self.heave_cmd, self.yaw_cmd
        )):
            raise ValueError('normalized calibration commands must not exceed 1.0')

        self.publisher = self.create_publisher(
            Twist, str(parameter('gazebo_command_topic')), 10
        )
        self.pose_publisher = self.create_publisher(
            PoseStamped, str(parameter('pose_topic')), 10
        )
        self.depth_publisher = self.create_publisher(
            Float32, str(parameter('depth_topic')), 10
        )
        self._pose_received = False
        self._pose_warning_logged = False
        self.create_subscription(
            Twist, str(parameter('command_topic')), self._command_callback, 10
        )
        self.create_subscription(
            Pose, str(parameter('gazebo_pose_topic')), self._pose_callback, 10
        )
        self.get_logger().info(
            'Gazebo command conversion active: normalized Twist -> calibrated m/s '
            f'and rad/s (time_scale={self.time_scale:.2f})'
        )

    def _pose_callback(self, pose: Pose) -> None:
        self._pose_received = True

        pose_stamped = PoseStamped()
        pose_stamped.header.stamp = self.get_clock().now().to_msg()
        pose_stamped.header.frame_id = 'map'
        pose_stamped.pose = pose
        self.pose_publisher.publish(pose_stamped)
        self.depth_publisher.publish(Float32(data=max(0.0, -pose.position.z)))

    def _command_callback(self, command: Twist) -> None:
        axes = (
            float(command.linear.x),
            float(command.linear.y),
            float(command.linear.z),
            float(command.angular.z),
        )
        if not all(math.isfinite(value) for value in axes):
            self.get_logger().error('Rejecting non-finite normalized command')
            self.publisher.publish(Twist())
            return
        if any(value < -1.0 or value > 1.0 for value in axes):
            self.get_logger().error('Rejecting normalized command outside [-1, 1]')
            self.publisher.publish(Twist())
            return
        if not self._pose_received:
            if not self._pose_warning_logged:
                self.get_logger().warning(
                    'Gazebo pose has not arrived; publishing zero until it is available'
                )
                self._pose_warning_logged = True
            self.publisher.publish(Twist())
            return

        try:
            linear_x, linear_y, linear_z, angular_z = normalized_to_gazebo_velocity(
                axes,
                surge_speed_mps=self.surge_speed,
                heave_speed_mps=self.heave_speed,
                yaw_rate_dps=self.yaw_rate,
                surge_cmd=self.surge_cmd,
                heave_cmd=self.heave_cmd,
                yaw_cmd=self.yaw_cmd,
                time_scale=self.time_scale,
            )
        except ValueError as error:
            self.get_logger().error(f'Rejecting normalized command: {error}')
            self.publisher.publish(Twist())
            return
        # Gazebo VelocityControl consumes the linear command in the model frame.
        scaled = Twist()
        scaled.linear.x = linear_x
        scaled.linear.y = linear_y
        scaled.linear.z = linear_z
        scaled.angular.z = angular_z
        self.publisher.publish(scaled)


def main(args: Optional[Sequence[str]] = None) -> None:
    rclpy.init(args=args)
    node = GazeboCommandAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
