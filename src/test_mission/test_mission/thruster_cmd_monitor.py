"""Report normalized outputs and ESC PWM estimates for a configurable mixer."""

from __future__ import annotations

import math
import time
from typing import Sequence

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import String


DEFAULT_MIXING_MATRIX = [
    1.0, 1.0, 0.0, -1.0,
    1.0, -1.0, 0.0, 1.0,
    1.0, -1.0, 0.0, -1.0,
    1.0, 1.0, 0.0, 1.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
]
DEFAULT_THRUSTER_NAMES = [
    "front_left", "front_right", "rear_left",
    "rear_right", "vertical_front", "vertical_rear",
]


class ThrusterCommandMonitor(Node):
    """Observe command Twist messages and estimate each ESC's PWM output."""

    def __init__(self) -> None:
        super().__init__("thruster_cmd_monitor")
        self.declare_parameter("command_topic", "/control/selected_cmd_vel")
        self.declare_parameter("state_topic", "/mission_sequencer_node/state")
        self.declare_parameter("minimum_rate_hz", 10.0)
        self.declare_parameter("neutral_pwm_us", 1500)
        self.declare_parameter("minimum_pwm_us", 1100)
        self.declare_parameter("maximum_pwm_us", 1900)
        self.declare_parameter("mixing_matrix", DEFAULT_MIXING_MATRIX)
        self.declare_parameter("thruster_names", DEFAULT_THRUSTER_NAMES)

        self.command_topic = str(self.get_parameter("command_topic").value)
        self.minimum_rate_hz = float(self.get_parameter("minimum_rate_hz").value)
        self.neutral_pwm = int(self.get_parameter("neutral_pwm_us").value)
        self.minimum_pwm = int(self.get_parameter("minimum_pwm_us").value)
        self.maximum_pwm = int(self.get_parameter("maximum_pwm_us").value)
        matrix = [float(value) for value in self.get_parameter("mixing_matrix").value]
        self.thruster_names = list(self.get_parameter("thruster_names").value)
        if len(matrix) != len(self.thruster_names) * 4:
            raise ValueError("mixing_matrix must contain four coefficients per thruster")
        if not self.minimum_pwm < self.neutral_pwm < self.maximum_pwm:
            raise ValueError("PWM limits must satisfy minimum < neutral < maximum")
        if self.minimum_rate_hz <= 0.0 or not math.isfinite(self.minimum_rate_hz):
            raise ValueError("minimum_rate_hz must be finite and positive")
        self.mixing_matrix = [
            matrix[offset:offset + 4]
            for offset in range(0, len(matrix), 4)
        ]
        if not all(math.isfinite(value) for row in self.mixing_matrix for value in row):
            raise ValueError("mixing_matrix coefficients must be finite")
        if len(set(self.thruster_names)) != len(self.thruster_names):
            raise ValueError("thruster_names must be unique")
        self._last_message_at: float | None = None
        self._mission_ended = False
        self._last_rate_warning_at = 0.0
        self.create_subscription(Twist, self.command_topic, self._command_callback, 10)
        self.create_subscription(
            String, str(self.get_parameter("state_topic").value), self._state_callback, 10
        )
        self.create_timer(0.5, self._watchdog)
        self.get_logger().info(
            f"Monitoring {self.command_topic}; {len(self.thruster_names)}-thruster "
            "X-layout estimate (verify coefficients before connecting ESCs)."
        )

    def _command_callback(self, message: Twist) -> None:
        now = time.monotonic()
        if self._last_message_at is not None:
            interval = now - self._last_message_at
            rate = 1.0 / interval if interval > 0 else math.inf
            if rate < self.minimum_rate_hz:
                self.get_logger().warning(
                    f"Command rate {rate:.1f}Hz is below {self.minimum_rate_hz:.1f}Hz "
                    "(watchdog risk)"
                )
        self._last_message_at = now

        axes = (
            float(message.linear.x),
            float(message.linear.y),
            float(message.linear.z),
            float(message.angular.z),
        )
        if not all(math.isfinite(value) for value in axes):
            self.get_logger().error(f"NaN/Inf in incoming command: {axes}")
            return
        if any(value < -1.0 or value > 1.0 for value in axes):
            self.get_logger().error(f"Command outside [-1, 1]: {axes}")

        normalized = [
            sum(coefficient * value for coefficient, value in zip(row, axes))
            for row in self.mixing_matrix
        ]
        for name, value in zip(self.thruster_names, normalized):
            if not math.isfinite(value):
                self.get_logger().error(f"{name}: NaN/Inf from mixing matrix")
                continue
            if value < -1.0 or value > 1.0:
                self.get_logger().error(
                    f"{name}: mixed value {value:+.3f} is outside [-1, 1]"
                )
            raw_pwm = self.neutral_pwm + value * min(
                self.maximum_pwm - self.neutral_pwm,
                self.neutral_pwm - self.minimum_pwm,
            )
            pwm = max(self.minimum_pwm, min(self.maximum_pwm, round(raw_pwm)))
            self.get_logger().info(f"{name}: normalized={value:+.3f}, PWM={pwm}us")

        if self._mission_ended and any(abs(value) > 1e-6 for value in axes):
            self.get_logger().error(
                f"Non-zero command received after mission end: {axes}"
            )

    def _state_callback(self, message: String) -> None:
        if message.data in {
            "COMPLETED", "ABORTED_STOPPED", "ABORTED_SURFACED"
        }:
            self._mission_ended = True

    def _watchdog(self) -> None:
        now = time.monotonic()
        if self._last_message_at is None:
            age = math.inf
        else:
            age = now - self._last_message_at
        if age > 1.0 / self.minimum_rate_hz and now - self._last_rate_warning_at > 1.0:
            rendered_age = "no messages" if not math.isfinite(age) else f"last command {age:.2f}s ago"
            self.get_logger().warning(
                f"Command stream below {self.minimum_rate_hz:.1f}Hz: {rendered_age}"
            )
            self._last_rate_warning_at = now


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node = ThrusterCommandMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
