"""Jetson <-> Raspberry Pi 4 UDP bridge.

- Subscribes to /guidance/setpoint and /control/enable and forwards them to Pi 4 (UDP :5006)
- Receives Pi 4 odometry, ControlStatus, and PWMs (UDP :5005) and publishes
  /odometry/filtered, /control/status, /navigation/dvl_locked, /navigation/altitude, and /thrusters/pwm on Jetson.
"""
import json
import math
import socket
import threading

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32, Int32MultiArray

from auv_interfaces.msg import ControlStatus, MotionSetpoint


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


class JetsonPiBridge(Node):
    def __init__(self) -> None:
        super().__init__("jetson_pi_bridge")

        self.declare_parameter("listen_ip", "0.0.0.0")
        self.declare_parameter("odom_udp_port", 5005)
        self.declare_parameter("pi_ip", "192.168.10.2")
        self.declare_parameter("pi_cmd_port", 5006)

        self._listen_ip = str(self.get_parameter("listen_ip").value)
        self._odom_port = int(self.get_parameter("odom_udp_port").value)
        self._pi_ip = str(self.get_parameter("pi_ip").value)
        self._pi_cmd_port = int(self.get_parameter("pi_cmd_port").value)

        self._odom_pub = self.create_publisher(Odometry, "/odometry/filtered", 10)
        self._status_pub = self.create_publisher(ControlStatus, "/control/status", 10)
        self._pwm_pub = self.create_publisher(Int32MultiArray, "/thrusters/pwm", 10)
        self._dvl_pub = self.create_publisher(Bool, "/navigation/dvl_locked", 10)
        self._altitude_pub = self.create_publisher(Float32, "/navigation/altitude", 10)
        self._warned_no_dvl_field = False

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.create_subscription(MotionSetpoint, "/guidance/setpoint", self._setpoint_cb, 10)
        self.create_subscription(Bool, "/control/enable", self._enable_cb, 10)
        self.create_subscription(Int32, "/gripper/pwm", self._gripper_cb, 10)

        self._stop = threading.Event()
        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind((self._listen_ip, self._odom_port))
        self._rx_sock.settimeout(0.2)

        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()
        self.get_logger().info(
            f"Jetson-Pi bridge active: rx={self._listen_ip}:{self._odom_port}, "
            f"tx={self._pi_ip}:{self._pi_cmd_port}"
        )

    def _send_udp(self, payload: dict) -> None:
        try:
            self._tx_sock.sendto(json.dumps(payload).encode("utf-8"), (self._pi_ip, self._pi_cmd_port))
        except OSError as exc:
            self.get_logger().warn(f"UDP send to Pi failed: {exc}")

    def _setpoint_cb(self, msg: MotionSetpoint) -> None:
        self._send_udp({
            "type": "setpoint",
            "valid": bool(msg.valid),
            "mode": str(msg.mode),
            "vx_des": float(msg.vx_des),
            "vy_des": float(msg.vy_des),
            "z_des": float(msg.z_des),
            "yaw_des": float(msg.yaw_des),
            "yaw_rate_des": float(msg.yaw_rate_des),
        })

    def _enable_cb(self, msg: Bool) -> None:
        self._send_udp({
            "type": "enable",
            "enabled": bool(msg.data),
        })

    def _gripper_cb(self, msg: Int32) -> None:
        self._send_udp({
            "type": "gripper",
            "pwm": int(msg.data),
        })

    def _rx_loop(self) -> None:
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

            stamp = self.get_clock().now().to_msg()

            odom_data = pkt.get("odom")
            if isinstance(odom_data, dict):
                odom = Odometry()
                odom.header.stamp = stamp
                odom.header.frame_id = "map"
                odom.child_frame_id = "base_link"
                odom.pose.pose.position.x = float(odom_data.get("x", 0.0))
                odom.pose.pose.position.y = float(odom_data.get("y", 0.0))
                odom.pose.pose.position.z = float(odom_data.get("z", 0.0))
                odom.pose.pose.orientation = quaternion_from_rpy(
                    float(odom_data.get("roll", 0.0)),
                    float(odom_data.get("pitch", 0.0)),
                    float(odom_data.get("yaw", 0.0)),
                )
                odom.twist.twist.linear.x = float(odom_data.get("vx", 0.0))
                odom.twist.twist.linear.y = float(odom_data.get("vy", 0.0))
                odom.twist.twist.linear.z = float(odom_data.get("vz", 0.0))
                odom.twist.twist.angular.x = float(odom_data.get("gx", 0.0))
                odom.twist.twist.angular.y = float(odom_data.get("gy", 0.0))
                odom.twist.twist.angular.z = float(odom_data.get("gz", 0.0))
                self._odom_pub.publish(odom)

            if "dvl_locked" in pkt:
                self._dvl_pub.publish(Bool(data=bool(pkt["dvl_locked"])))
            elif not self._warned_no_dvl_field:
                self._warned_no_dvl_field = True
                self.get_logger().warn(
                    "Pi telemetry has no dvl_locked field: DVL-loss protection is OFF. "
                    "Update pi4_control_daemon.py on the Pi."
                )

            if pkt.get("altitude") is not None:
                self._altitude_pub.publish(Float32(data=float(pkt["altitude"])))

            cs = pkt.get("control_status")
            if isinstance(cs, dict):
                status = ControlStatus()
                status.header.stamp = stamp
                status.enabled = bool(cs.get("enabled", False))
                status.fault = bool(cs.get("fault", False))
                status.active_mode = str(cs.get("active_mode", ""))
                status.thruster_saturated = bool(cs.get("thruster_saturated", False))
                status.status_msg = str(cs.get("status_msg", ""))
                self._status_pub.publish(status)

            pwms = pkt.get("pwms")
            if isinstance(pwms, list):
                pwm_msg = Int32MultiArray()
                pwm_msg.data = [int(p) for p in pwms]
                self._pwm_pub.publish(pwm_msg)

    def shutdown(self) -> None:
        self._stop.set()
        try:
            self._rx_sock.close()
        except OSError:
            pass
        try:
            self._tx_sock.close()
        except OSError:
            pass
        self._rx_thread.join(timeout=1.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JetsonPiBridge()
    try:
        rclpy.spin(node)
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
