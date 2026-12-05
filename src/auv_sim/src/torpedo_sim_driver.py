#!/usr/bin/env python3
"""Provide a test target and propel one simulated torpedo on the fire trigger."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Empty


class TorpedoSimulationDriver(Node):
    def __init__(self):
        super().__init__('torpedo_simulation_driver')
        self.projectile_cmd_pub = self.create_publisher(
            Twist, '/model/torpedo_projectile/cmd_vel', 10
        )
        self.detach_pub = self.create_publisher(Empty, '/torpedo/detach', 10)
        self.create_subscription(
            Bool, '/actuators/torpedo_fire', self.fire_callback, 10
        )
        self.create_timer(0.05, self.update_projectile)
        self.fire_high = False
        self.fired_once = False
        self.launch_started_at = None

    def fire_callback(self, message):
        if not message.data:
            self.fire_high = False
            return
        if self.fire_high:
            return

        self.fire_high = True
        if self.fired_once:
            return

        self.fired_once = True
        self.detach_pub.publish(Empty())
        self.launch_started_at = time.monotonic() + 0.1
        self.get_logger().info(
            'Fire trigger received; detaching the mounted torpedo and '
            'launching through the heart aperture at 2.0 m/s.'
        )

    def update_projectile(self):
        if self.launch_started_at is None:
            return

        elapsed = time.monotonic() - self.launch_started_at
        if elapsed < 0:
            return
        if elapsed < 1.4:
            command = Twist()
            command.linear.x = 2.0
            self.projectile_cmd_pub.publish(command)
            return

        self.projectile_cmd_pub.publish(Twist())
        self.launch_started_at = None
        self.get_logger().info('Projectile drive pulse complete.')


def main(args=None):
    rclpy.init(args=args)
    node = TorpedoSimulationDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
