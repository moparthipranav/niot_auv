"""Lightweight 30 Hz underwater odometry fusion node.

Fuses /imu/data, /dvl/twist (+ /dvl/valid), and /bar30/depth into
/odometry/filtered (nav_msgs/Odometry) for control, guidance, and BT planner.
"""
import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Quaternion, TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger


def yaw_from_quaternion(q: Quaternion) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class OdometryFusionNode(Node):
    """Fuse INS + DVL + Bar30 into /odometry/filtered."""

    def __init__(self) -> None:
        super().__init__("odometry_fusion")

        self.declare_parameter("publish_rate_hz", 30.0)
        self.declare_parameter("sensor_timeout_sec", 0.5)
        self.declare_parameter("dvl_timeout_sec", 0.5)
        self.declare_parameter("start_x_m", 0.0)
        self.declare_parameter("start_y_m", 0.0)
        self.declare_parameter("depth_rate_alpha", 0.3)
        self.declare_parameter("dvl_dropout_decay", 0.85)

        self._sensor_timeout = float(self.get_parameter("sensor_timeout_sec").value)
        self._dvl_timeout = float(self.get_parameter("dvl_timeout_sec").value)
        self._x = float(self.get_parameter("start_x_m").value)
        self._y = float(self.get_parameter("start_y_m").value)
        self._depth_alpha = float(self.get_parameter("depth_rate_alpha").value)
        self._dvl_decay = float(self.get_parameter("dvl_dropout_decay").value)

        self._imu: Optional[Imu] = None
        self._imu_mono: Optional[float] = None
        self._dvl: Optional[TwistWithCovarianceStamped] = None
        self._dvl_mono: Optional[float] = None
        self._dvl_valid: bool = False
        self._depth_m: Optional[float] = None
        self._depth_mono: Optional[float] = None

        self._prev_depth: Optional[float] = None
        self._prev_depth_mono: Optional[float] = None
        self._vz_filtered: float = 0.0
        self._vx_est: float = 0.0
        self._vy_est: float = 0.0
        self._last_tick_mono: float = time.monotonic()

        self.create_subscription(Imu, "/imu/data", self._imu_cb, 10)
        self.create_subscription(TwistWithCovarianceStamped, "/dvl/twist", self._dvl_cb, 10)
        self.create_subscription(Bool, "/dvl/valid", self._dvl_valid_cb, 10)
        self.create_subscription(Float64, "/bar30/depth", self._depth_cb, 10)

        self._odom_pub = self.create_publisher(Odometry, "/odometry/filtered", 10)
        self.create_service(Trigger, "/nav/reset_origin", self._reset_origin_cb)

        rate = max(float(self.get_parameter("publish_rate_hz").value), 1.0)
        self.create_timer(1.0 / rate, self._publish_odom)

    def _imu_cb(self, msg: Imu) -> None:
        self._imu = msg
        self._imu_mono = time.monotonic()

    def _dvl_cb(self, msg: TwistWithCovarianceStamped) -> None:
        self._dvl = msg
        self._dvl_mono = time.monotonic()

    def _dvl_valid_cb(self, msg: Bool) -> None:
        self._dvl_valid = bool(msg.data)

    def _depth_cb(self, msg: Float64) -> None:
        now = time.monotonic()
        z = float(msg.data)
        if self._prev_depth is not None and self._prev_depth_mono is not None:
            dt = now - self._prev_depth_mono
            if dt > 1e-3:
                raw_vz = (z - self._prev_depth) / dt
                self._vz_filtered = (
                    self._depth_alpha * raw_vz + (1.0 - self._depth_alpha) * self._vz_filtered
                )
        self._prev_depth = z
        self._prev_depth_mono = now
        self._depth_m = z
        self._depth_mono = now

    def _reset_origin_cb(self, request, response):
        self._x = float(self.get_parameter("start_x_m").value)
        self._y = float(self.get_parameter("start_y_m").value)
        response.success = True
        response.message = f"Origin reset to ({self._x:.2f}, {self._y:.2f})"
        return response

    def _publish_odom(self) -> None:
        now = time.monotonic()
        dt = max(1e-3, now - self._last_tick_mono)
        self._last_tick_mono = now

        imu_fresh = (
            self._imu is not None
            and self._imu_mono is not None
            and (now - self._imu_mono) <= self._sensor_timeout
        )
        depth_fresh = (
            self._depth_m is not None
            and self._depth_mono is not None
            and (now - self._depth_mono) <= self._sensor_timeout
        )
        if not imu_fresh or not depth_fresh:
            return

        dvl_fresh = (
            self._dvl is not None
            and self._dvl_mono is not None
            and (now - self._dvl_mono) <= self._dvl_timeout
            and self._dvl_valid
        )
        if dvl_fresh:
            self._vx_est = float(self._dvl.twist.twist.linear.x)
            self._vy_est = float(self._dvl.twist.twist.linear.y)
        else:
            self._vx_est *= self._dvl_decay
            self._vy_est *= self._dvl_decay

        yaw = yaw_from_quaternion(self._imu.orientation)
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        self._x += (self._vx_est * cos_y - self._vy_est * sin_y) * dt
        self._y += (self._vx_est * sin_y + self._vy_est * cos_y) * dt

        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = "map"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.position.z = float(self._depth_m)
        odom.pose.pose.orientation = self._imu.orientation

        odom.twist.twist.linear.x = self._vx_est
        odom.twist.twist.linear.y = self._vy_est
        odom.twist.twist.linear.z = self._vz_filtered
        odom.twist.twist.angular = self._imu.angular_velocity

        self._odom_pub.publish(odom)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdometryFusionNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
