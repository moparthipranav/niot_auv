"""ROS 2 UART bridge receiving INS, DVL, and Bar30 from Raspberry Pi 5
and forwarding /thrusters/pwm commands back to Pi 5.
"""
import math
import threading
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Quaternion, TwistWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, Int32MultiArray
from serial_json import MAX_PACKET_BYTES, decode_packet, encode_packet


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
    """Receive Pi 5 UART sensor packets and publish ROS 2 sensor topics."""

    def __init__(self) -> None:
        super().__init__("auv_sensors_bridge")

        self.declare_parameter("serial_port", "/dev/ttyTHS1")
        self.declare_parameter("serial_baud", 460800)
        self.declare_parameter("max_sensor_age_ms", 500.0)
        self.declare_parameter("negate_ins_yaw", False)
        self.declare_parameter("forward_thruster_pwm", True)

        self._serial_port = str(self.get_parameter("serial_port").value)
        self._serial_baud = int(self.get_parameter("serial_baud").value)
        self._max_age_ms = float(self.get_parameter("max_sensor_age_ms").value)
        self._negate_yaw = bool(self.get_parameter("negate_ins_yaw").value)
        self._forward_pwm = bool(self.get_parameter("forward_thruster_pwm").value)

        self._imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self._dvl_pub = self.create_publisher(TwistWithCovarianceStamped, "/dvl/twist", 10)
        self._dvl_valid_pub = self.create_publisher(Bool, "/dvl/valid", 10)
        self._dvl_alt_pub = self.create_publisher(Float64, "/dvl/altitude", 10)
        self._depth_pub = self.create_publisher(Float64, "/bar30/depth", 10)

        import serial

        self._serial = serial.Serial(
            self._serial_port, self._serial_baud, timeout=0.1, write_timeout=0.5
        )
        self._serial_write_lock = threading.Lock()
        if self._forward_pwm:
            self.create_subscription(Int32MultiArray, "/thrusters/pwm", self._pwm_cb, 10)

        self._stop = threading.Event()
        self._rx_thread = threading.Thread(target=self._serial_rx_loop, daemon=True)
        self._rx_thread.start()
        self.get_logger().info(
            f"Pi 5 UART bridge active: {self._serial_port} at {self._serial_baud} baud"
        )

    def _is_fresh(self, ages: dict, key: str) -> bool:
        age = ages.get(key)
        return age is not None and float(age) <= self._max_age_ms

    def _pwm_cb(self, msg: Int32MultiArray) -> None:
        if not msg.data:
            return
        try:
            with self._serial_write_lock:
                self._serial.write(encode_packet({"pwms": [int(v) for v in msg.data]}))
        except (OSError, ValueError) as exc:
            self.get_logger().warn(f"Failed to send PWM UART packet: {exc}")

    def _serial_rx_loop(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            try:
                raw = self._serial.read_until(b"\n", MAX_PACKET_BYTES + 1)
            except OSError:
                break

            pkt = decode_packet(raw)
            if pkt is None:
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
            self._serial.close()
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
