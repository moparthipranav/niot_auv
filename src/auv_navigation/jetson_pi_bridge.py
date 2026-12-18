"""Jetson <-> Raspberry Pi 4 UART bridge.

- Subscribes to /guidance/setpoint and /control/enable and forwards them to Pi 4 over UART.
- Receives Pi 4 odometry, ControlStatus, and PWMs over UART and publishes
  /odometry/filtered, /control/status, /navigation/dvl_locked, /navigation/altitude, and /thrusters/pwm on Jetson.
"""
import math
import signal
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float32, Int32, Int32MultiArray

from auv_interfaces.msg import ControlStatus, MotionSetpoint
from serial_json import MAX_PACKET_BYTES, decode_packet, encode_packet

REOPEN_PERIOD_S = 1.0  # retry interval after the UART fails
TELEMETRY_TIMEOUT_S = 2.0  # warn when the Pi has been silent this long
WARN_THROTTLE_S = 2.0
GRIPPER_CLOSED_PWM = 1300  # dropper closed; the payload server's gripper_neutral_pwm and the Pi's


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

        self.declare_parameter("serial_port", "/dev/ttyTHS1")
        self.declare_parameter("serial_baud", 460800)

        self._serial_port = str(self.get_parameter("serial_port").value)
        self._serial_baud = int(self.get_parameter("serial_baud").value)

        self._odom_pub = self.create_publisher(Odometry, "/odometry/filtered", 10)
        self._status_pub = self.create_publisher(ControlStatus, "/control/status", 10)
        self._pwm_pub = self.create_publisher(Int32MultiArray, "/thrusters/pwm", 10)
        self._dvl_pub = self.create_publisher(Bool, "/navigation/dvl_locked", 10)
        self._altitude_pub = self.create_publisher(Float32, "/navigation/altitude", 10)
        self._warned_no_dvl_field = False

        self._serial = self._open_serial()
        self._serial_write_lock = threading.Lock()
        self._last_packet_mono = None
        self._last_odom_mono = None
        self._started_mono = time.monotonic()
        self.create_timer(1.0, self._check_telemetry)
        self.create_subscription(MotionSetpoint, "/guidance/setpoint", self._setpoint_cb, 10)
        self.create_subscription(Bool, "/control/enable", self._enable_cb, 10)
        self.create_subscription(Int32, "/gripper/pwm", self._gripper_cb, 10)
        # Make the AUV's present position (0, 0), facing +x. The Pi ignores it while enabled.
        self.create_subscription(Empty, "/navigation/reset_origin", self._reset_origin_cb, 10)

        self._stop = threading.Event()
        self._rx_thread = threading.Thread(target=self._serial_rx_loop, daemon=True)
        self._rx_thread.start()
        self.get_logger().info(
            f"Jetson-Pi UART bridge active: {self._serial_port} at {self._serial_baud} baud"
        )

    def _open_serial(self):
        import serial

        return serial.Serial(
            self._serial_port, self._serial_baud, timeout=0.1, write_timeout=0.5
        )

    def _send_packet(self, payload: dict) -> None:
        try:
            with self._serial_write_lock:
                self._serial.write(encode_packet(payload))
        except (OSError, ValueError) as exc:  # serial.SerialException is an OSError
            self.get_logger().warn(
                f"UART send to Pi failed: {exc}", throttle_duration_sec=WARN_THROTTLE_S
            )

    def _check_telemetry(self) -> None:
        """Say why /odometry/filtered is silent, instead of leaving it to guesswork."""
        now = time.monotonic()
        if self._last_packet_mono is None:
            if now - self._started_mono >= TELEMETRY_TIMEOUT_S:
                self.get_logger().warn(
                    f"No telemetry received from the Pi on {self._serial_port} yet: check "
                    "the Pi daemon is running, Pi TX -> Jetson RX wiring, ground and baud",
                    throttle_duration_sec=10.0,
                )
        elif now - self._last_packet_mono >= TELEMETRY_TIMEOUT_S:
            self.get_logger().warn(
                f"No telemetry from the Pi for {now - self._last_packet_mono:.1f} s",
                throttle_duration_sec=WARN_THROTTLE_S,
            )
        elif self._last_odom_mono is None or now - self._last_odom_mono >= TELEMETRY_TIMEOUT_S:
            self.get_logger().warn(
                "Pi telemetry arrives but has no odometry: see the Pi's [TX->JETSON] line "
                "for the missing sensor",
                throttle_duration_sec=WARN_THROTTLE_S,
            )

    def _reopen_serial(self) -> bool:
        """Close the failed port and retry until it opens again or the node stops."""
        with self._serial_write_lock:
            try:
                self._serial.close()
            except Exception:
                pass
        while not self._stop.wait(REOPEN_PERIOD_S):
            try:
                new_serial = self._open_serial()
            except (OSError, ValueError) as exc:
                self.get_logger().warn(
                    f"Reopening {self._serial_port} failed: {exc}",
                    throttle_duration_sec=WARN_THROTTLE_S,
                )
                continue
            with self._serial_write_lock:
                self._serial = new_serial
            self.get_logger().info(f"UART {self._serial_port} reopened")
            return True
        return False

    def _setpoint_cb(self, msg: MotionSetpoint) -> None:
        self._send_packet({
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
        self._send_packet({
            "type": "enable",
            "enabled": bool(msg.data),
        })

    def _reset_origin_cb(self, _msg: Empty) -> None:
        self.get_logger().info("Asking the Pi to zero the position here")
        self._send_packet({"type": "reset_origin"})

    def _gripper_cb(self, msg: Int32) -> None:
        self._send_packet({
            "type": "gripper",
            "pwm": int(msg.data),
        })

    def _serial_rx_loop(self) -> None:
        while not self._stop.is_set() and rclpy.ok():
            try:
                raw = self._serial.read_until(b"\n", MAX_PACKET_BYTES + 1)
            except (OSError, TypeError, AttributeError) as exc:
                # TypeError/AttributeError: pyserial reading a port closed under it
                if self._stop.is_set():
                    break
                self.get_logger().error(
                    f"UART read from Pi failed: {exc}; reopening {self._serial_port}"
                )
                if not self._reopen_serial():
                    break
                continue

            pkt = decode_packet(raw)
            if pkt is None:
                continue

            stamp = self.get_clock().now().to_msg()
            self._last_packet_mono = time.monotonic()

            odom_data = pkt.get("odom")
            if isinstance(odom_data, dict):
                self._last_odom_mono = self._last_packet_mono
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
        # Leave the Pi safe before the link goes quiet: control off and the gripper closed.
        # Otherwise a run stopped mid-drop leaves the gripper open (1900 us) while the Pi
        # stays enabled, and the thrusters run on the last command until the setpoint timeout.
        # A second Ctrl+C must not cut this short.
        main = threading.current_thread() is threading.main_thread()
        previous = signal.signal(signal.SIGINT, signal.SIG_IGN) if main else None
        try:
            self._send_packet({"type": "gripper", "pwm": GRIPPER_CLOSED_PWM})
            self._send_packet({"type": "enable", "enabled": False})
            self._stop.set()
            try:
                self._serial.close()
            except Exception:
                pass
            self._rx_thread.join(timeout=1.0)
        finally:
            if main:
                signal.signal(signal.SIGINT, previous)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JetsonPiBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Stop / Ctrl+C: a normal exit
    finally:
        node.shutdown()  # tells the Pi to close the gripper and disable
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
