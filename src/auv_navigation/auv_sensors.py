"""ROS 2 UDP bridge receiving INS, DVL, and Bar30 from Raspberry Pi 5
and forwarding /thrusters/pwm commands back to Pi 5.
"""
import json
import math
import socket
import threading
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Quaternion, TwistWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, Int32MultiArray


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> Quaternion:
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    q = Quaternion()
    q.w = cr * cp * cy + sr * sp * sy
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    return q


class AuvSensorsBridge(Node):
    """Receive Pi 5 UDP sensor packets and publish ROS 2 sensor topics."""

    def __init__(self) -> None:
        super().__init__("auv_sensors_bridge")

        self.declare_parameter("listen_ip", "0.0.0.0")
        self.declare_parameter("sensor_udp_port", 5005)
        self.declare_parameter("pi5_ip", "192.168.10.2")
        self.declare_parameter("pi5_pwm_port", 5006)
        self.declare_parameter("max_sensor_age_ms", 500.0)
        self.declare_parameter("negate_ins_yaw", False)
        self.declare_parameter("forward_thruster_pwm", True)

        self._listen_ip = str(self.get_parameter("listen_ip").value)
        self._sensor_port = int(self.get_parameter("sensor_udp_port").value)
        self._pi5_ip = str(self.get_parameter("pi5_ip").value)
        self._pi5_pwm_port = int(self.get_parameter("pi5_pwm_port").value)
        self._max_age_ms = float(self.get_parameter("max_sensor_age_ms").value)
        self._negate_yaw = bool(self.get_parameter("negate_ins_yaw").value)
        self._forward_pwm = bool(self.get_parameter("forward_thruster_pwm").value)

        self._imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self._dvl_pub = self.create_publisher(TwistWithCovarianceStamped, "/dvl/twist", 10)
        self._dvl_valid_pub = self.create_publisher(Bool, "/dvl/valid", 10)
        self._dvl_alt_pub = self.create_publisher(Float64, "/dvl/altitude", 10)
        self._depth_pub = self.create_publisher(Float64, "/bar30/depth", 10)

        self._pwm_tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if self._forward_pwm:
            self.create_subscription(Int32MultiArray, "/thrusters/pwm", self._pwm_cb, 10)

        self._stop = threading.Event()
        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind((self._listen_ip, self._sensor_port))
        self._rx_sock.settimeout(0.2)

        self._rx_thread = threading.Thread(target=self._udp_rx_loop, daemon=True)
        self._rx_thread.start()
        self.get_logger().info(
            f"Listening for Pi 5 sensors on {self._listen_ip}:{self._sensor_port}; "
            f"forwarding PWMs to {self._pi5_ip}:{self._pi5_pwm_port}"
        )

    def _is_fresh(self, ages: dict, key: str) -> bool:
        age = ages.get(key)
        return age is not None and float(age) <= self._max_age_ms

    def _pwm_cb(self, msg: Int32MultiArray) -> None:
        if not msg.data:
            return
        payload = json.dumps({"pwms": [int(v) for v in msg.data]}).encode("utf-8")
        try:
            self._pwm_tx_sock.sendto(payload, (self._pi5_ip, self._pi5_pwm_port))
        except OSError as exc:
            self.get_logger().warn(f"Failed to send PWM UDP packet: {exc}")

    def _udp_rx_loop(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            try:
                raw, _ = self._rx_sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                pkt = json.loads(raw.decode("utf-8"))
            except (ValueError, UnicodeDecodeError):
                continue

            now_stamp = self.get_clock().now().to_msg()
            ages = pkt.get("ages_ms", {})

            self._handle_imu(pkt, ages, now_stamp)
            self._handle_dvl(pkt, ages, now_stamp)
            self._handle_bar30(pkt, ages)

    def _handle_imu(self, pkt: dict, ages: dict, stamp) -> None:
        att = pkt.get("ins_att")
        if att is None or len(att) < 3 or not self._is_fresh(ages, "ins_att"):
            return

        pitch_deg, roll_deg, yaw_deg = float(att[0]), float(att[1]), float(att[2])
        roll = math.radians(roll_deg)
        pitch = math.radians(pitch_deg)
        yaw = math.radians(-yaw_deg if self._negate_yaw else yaw_deg)

        imu_msg = Imu()
        imu_msg.header.stamp = stamp
        imu_msg.header.frame_id = "imu_link"
        imu_msg.orientation = quaternion_from_rpy(roll, pitch, yaw)

        imu = pkt.get("ins_imu")
        if imu is not None and len(imu) >= 6 and self._is_fresh(ages, "ins_imu"):
            gx_dps, gy_dps, gz_dps = float(imu[0]), float(imu[1]), float(imu[2])
            ax, ay, az = float(imu[3]), float(imu[4]), float(imu[5])
            imu_msg.angular_velocity.x = math.radians(gx_dps)
            imu_msg.angular_velocity.y = math.radians(gy_dps)
            imu_msg.angular_velocity.z = math.radians(-gz_dps if self._negate_yaw else gz_dps)
            imu_msg.linear_acceleration.x = ax
            imu_msg.linear_acceleration.y = ay
            imu_msg.linear_acceleration.z = az

        self._imu_pub.publish(imu_msg)

    def _handle_dvl(self, pkt: dict, ages: dict, stamp) -> None:
        dvl = pkt.get("dvl")
        if dvl is None or len(dvl) < 6 or not self._is_fresh(ages, "dvl"):
            self._dvl_valid_pub.publish(Bool(data=False))
            return

        vx, vy, vz = float(dvl[0]), float(dvl[1]), float(dvl[2])
        valid = str(dvl[3]).strip().lower() == "y"
        alt, fom = float(dvl[4]), float(dvl[5])

        self._dvl_valid_pub.publish(Bool(data=valid))
        self._dvl_alt_pub.publish(Float64(data=alt))

        twist_msg = TwistWithCovarianceStamped()
        twist_msg.header.stamp = stamp
        twist_msg.header.frame_id = "base_link"
        twist_msg.twist.twist.linear.x = vx
        twist_msg.twist.twist.linear.y = vy
        twist_msg.twist.twist.linear.z = vz
        var = max(fom, 0.05) ** 2 if valid else 1e3
        twist_msg.twist.covariance[0] = var
        twist_msg.twist.covariance[7] = var
        twist_msg.twist.covariance[14] = var
        self._dvl_pub.publish(twist_msg)

    def _handle_bar30(self, pkt: dict, ages: dict) -> None:
        bar = pkt.get("bar30")
        if bar is None or len(bar) < 1 or not self._is_fresh(ages, "bar30"):
            return
        self._depth_pub.publish(Float64(data=float(bar[0])))

    def shutdown(self) -> None:
        self._stop.set()
        try:
            self._rx_sock.close()
        except OSError:
            pass
        try:
            self._pwm_tx_sock.close()
        except OSError:
            pass
        self._rx_thread.join(timeout=1.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AuvSensorsBridge()
    try:
        rclpy.spin(node)
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
