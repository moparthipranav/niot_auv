#!/usr/bin/env python3
"""Simulation-only adapters for the setpoint-based bin-drop stack."""

from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, String


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(lower, min(value, upper))


class BinDropSimulationAdapter(Node):
    def __init__(self) -> None:
        super().__init__("bin_drop_sim_adapter")

        self.declare_parameter("surge_gain_mps", 0.5)
        self.declare_parameter("heave_gain_mps", 0.35)
        self.declare_parameter("yaw_gain_rps", 0.6)

        self._surge_gain = float(self.get_parameter("surge_gain_mps").value)
        self._heave_gain = float(self.get_parameter("heave_gain_mps").value)
        self._yaw_gain = float(self.get_parameter("yaw_gain_rps").value)

        self._cmd_pub = self.create_publisher(Twist, "/model/auv/cmd_vel", 10)
        self._gripper_pub = self.create_publisher(
            Bool, "/actuators/gripper_open", 10
        )
        self._torpedo_fire_pub = self.create_publisher(
            Bool, "/actuators/torpedo_fire", 10
        )

        self.create_subscription(
            Float64MultiArray, "/thrusters/command", self._thruster_cb, 10
        )
        self.create_subscription(
            String, "/m64/command", self._payload_command_cb, 10
        )

    def _thruster_cb(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != 7:
            self.get_logger().error(
                f"Expected 7 simulated thruster commands, received {len(msg.data)}"
            )
            return

        t1, t2, t3, t4, t5, t6, _ = msg.data
        cmd = Twist()
        cmd.linear.x = _clamp((t1 + t2) * self._surge_gain, -0.5, 0.5)
        cmd.linear.z = _clamp(
            (t3 + t4 + t5 + t6) * 0.25 * self._heave_gain, -0.35, 0.35
        )
        cmd.angular.z = _clamp((t2 - t1) * self._yaw_gain, -0.6, 0.6)
        self._cmd_pub.publish(cmd)

    def _payload_command_cb(self, msg: String) -> None:
        if msg.data == "FIRE_TORPEDO":
            fire = Bool()
            fire.data = True
            self._torpedo_fire_pub.publish(fire)
            self.get_logger().info("Simulated FIRE_TORPEDO command sent to Gazebo.")
            return

        if msg.data != "DROP_MARKER":
            self.get_logger().error(
                f"Unsupported competition simulation payload command: {msg.data}"
            )
            return

        gripper = Bool()
        gripper.data = True
        self._gripper_pub.publish(gripper)
        self.get_logger().info("Simulated DROP_MARKER command sent to Gazebo.")


def main(args=None) -> None:
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = BinDropSimulationAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
