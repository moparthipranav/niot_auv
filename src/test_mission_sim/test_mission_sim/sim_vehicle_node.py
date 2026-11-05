"""Publish simulated pose/depth from normalized Twist commands."""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Float32

from test_mission_sim.vehicle_model import KinematicVehicle


class SimVehicleNode(Node):
    """50 Hz kinematic simulator; depth is positive down and pose Z is negative."""

    def __init__(self) -> None:
        super().__init__("sim_vehicle_node")
        defaults = {
            "command_topic": "/cmd_vel",
            "rate_hz": 50.0,
            "time_scale": 1.0,
            "surge_speed_mps": 0.15,
            "heave_speed_mps": 0.05,
            "yaw_rate_dps": 4.5,
            "surge_cmd": 0.2,
            "heave_cmd": 0.2,
            "yaw_cmd": 0.2,
            "max_depth_m": 3.0,
            "lag_time_constant_s": 0.0,
            "linear_noise_std_mps": 0.0,
            "yaw_noise_std_dps": 0.0,
            "surge_drift_mps": 0.0,
            "sway_drift_mps": 0.0,
            "heave_drift_mps": 0.0,
            "yaw_drift_dps": 0.0,
            "random_seed": 0,
            "max_path_poses": 5000,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        def parameter(name: str):
            return self.get_parameter(name).value

        self.rate_hz = float(parameter("rate_hz"))
        self.time_scale = float(parameter("time_scale"))
        if (
            not math.isfinite(self.rate_hz)
            or not math.isfinite(self.time_scale)
            or self.rate_hz <= 0.0
            or self.time_scale <= 0.0
        ):
            raise ValueError("rate_hz and time_scale must be positive")
        self.max_path_poses = int(parameter("max_path_poses"))
        if self.max_path_poses < 2:
            raise ValueError("max_path_poses must be at least 2")
        self.vehicle = KinematicVehicle(
            surge_speed_mps=float(parameter("surge_speed_mps")),
            heave_speed_mps=float(parameter("heave_speed_mps")),
            yaw_rate_dps=float(parameter("yaw_rate_dps")),
            surge_cmd=float(parameter("surge_cmd")),
            heave_cmd=float(parameter("heave_cmd")),
            yaw_cmd=float(parameter("yaw_cmd")),
            max_depth_m=float(parameter("max_depth_m")),
            lag_time_constant_s=float(parameter("lag_time_constant_s")),
            linear_noise_std_mps=float(parameter("linear_noise_std_mps")),
            yaw_noise_std_dps=float(parameter("yaw_noise_std_dps")),
            surge_drift_mps=float(parameter("surge_drift_mps")),
            sway_drift_mps=float(parameter("sway_drift_mps")),
            heave_drift_mps=float(parameter("heave_drift_mps")),
            yaw_drift_dps=float(parameter("yaw_drift_dps")),
            random_seed=int(parameter("random_seed")),
        )
        self.pose_pub = self.create_publisher(PoseStamped, "/sim/pose", 10)
        self.depth_pub = self.create_publisher(Float32, "/depth", 10)
        self.path_pub = self.create_publisher(Path, "/sim/path", 10)
        self.create_subscription(
            Twist, str(parameter("command_topic")), self._command_callback, 10
        )
        self.path = Path()
        self.path.header.frame_id = "map"
        self._last_update = time.monotonic()
        self._last_path_at = 0.0
        self.timer = self.create_timer(1.0 / self.rate_hz, self._tick)

    def _command_callback(self, message: Twist) -> None:
        values = (
            float(message.linear.x),
            float(message.linear.y),
            float(message.linear.z),
            float(message.angular.z),
        )
        if not all(math.isfinite(value) for value in values):
            self.get_logger().error("Ignoring non-finite Twist command")
            return
        self.vehicle.set_command(values)

    def _tick(self) -> None:
        now = time.monotonic()
        dt = max(0.0, min(0.2, now - self._last_update)) * self.time_scale
        self._last_update = now
        state = self.vehicle.step(dt)
        stamp = self.get_clock().now().to_msg()

        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "map"
        pose.pose.position.x = state.x_m
        pose.pose.position.y = state.y_m
        pose.pose.position.z = -state.depth_m
        pose.pose.orientation = self._quaternion(state.yaw_rad)
        self.pose_pub.publish(pose)
        self.depth_pub.publish(Float32(data=float(state.depth_m)))

        if now - self._last_path_at >= 0.1:
            self.path.header.stamp = stamp
            self.path.poses.append(pose)
            if len(self.path.poses) > self.max_path_poses:
                self.path.poses = self.path.poses[-self.max_path_poses:]
            self.path_pub.publish(self.path)
            self._last_path_at = now

    @staticmethod
    def _quaternion(yaw: float) -> Quaternion:
        return Quaternion(z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = SimVehicleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
