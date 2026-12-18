# auv_actuation/payload_action_server.py
import time
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Int32, Int32MultiArray

from auv_interfaces.action import ExecutePayload
from auv_interfaces.msg import ControlStatus


class PayloadActionServer(Node):
    def __init__(self) -> None:
        super().__init__("payload_action_server")

        self.declare_parameter("stabilize_duration_sec", 0.8)
        self.declare_parameter("actuate_pulse_sec", 0.6)
        self.declare_parameter("verify_duration_sec", 0.5)
        self.declare_parameter("gripper_neutral_pwm", 1300)  # dropper closed; also in the bridge and the Pi
        self.declare_parameter("gripper_drop_pwm", 1900)
        self.declare_parameter("gripper_fire_pwm", 1100)
        self.declare_parameter("require_control_enabled", True)

        self._stabilize_sec = float(self.get_parameter("stabilize_duration_sec").value)
        self._pulse_sec = float(self.get_parameter("actuate_pulse_sec").value)
        self._verify_sec = float(self.get_parameter("verify_duration_sec").value)
        self._neutral_pwm = int(self.get_parameter("gripper_neutral_pwm").value)
        self._drop_pwm = int(self.get_parameter("gripper_drop_pwm").value)
        self._fire_pwm = int(self.get_parameter("gripper_fire_pwm").value)
        self._require_ctrl_enabled = bool(self.get_parameter("require_control_enabled").value)

        self._cb_group = ReentrantCallbackGroup()
        self._control_enabled = False
        self._control_fault = False
        self._payload_armed = False
        self._marker_drops_done = 0
        self._torpedo_shots_done = 0

        self.create_subscription(ControlStatus, "/control/status", self._ctrl_status_cb, 10, callback_group=self._cb_group)
        self.create_subscription(Bool, "/payload/enable", self._payload_enable_cb, 10, callback_group=self._cb_group)
        self._reported_gripper_pwm: Optional[int] = None
        self.create_subscription(
            Int32MultiArray, "/thrusters/pwm", self._pwm_echo_cb, 10, callback_group=self._cb_group
        )
        self._gripper_pwm_pub = self.create_publisher(Int32, "/gripper/pwm", 10)

        self._action_server = ActionServer(
            self,
            ExecutePayload,
            "/payload/execute",
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )

    def _ctrl_status_cb(self, msg: ControlStatus) -> None:
        self._control_enabled = bool(msg.enabled)
        self._control_fault = bool(msg.fault)

    def _pwm_echo_cb(self, msg: Int32MultiArray) -> None:
        if len(msg.data) >= 7:  # 6 thrusters + gripper, as reported by the Pi
            self._reported_gripper_pwm = int(msg.data[6])

    def _payload_enable_cb(self, msg: Bool) -> None:
        self._payload_armed = bool(msg.data)

    def _goal_cb(self, goal_request: ExecutePayload.Goal) -> GoalResponse:
        if goal_request.action_type not in ("DROP_MARKER", "FIRE_TORPEDO"):
            self.get_logger().warn(f"Rejected unsupported payload action: {goal_request.action_type}")
            return GoalResponse.REJECT
        if goal_request.action_type == "DROP_MARKER" and self._marker_drops_done >= 1:
            self.get_logger().warn("Rejected DROP_MARKER: marker already dropped this run.")
            return GoalResponse.REJECT
        if goal_request.action_type == "FIRE_TORPEDO" and self._torpedo_shots_done >= 2:
            self.get_logger().warn("Rejected FIRE_TORPEDO: max 2 torpedo shots already fired.")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle) -> CancelResponse:
        self.get_logger().info("Canceling active ExecutePayload goal")
        return CancelResponse.ACCEPT

    def _publish_gripper_pwm(self, pwm_us: int) -> None:
        msg = Int32()
        msg.data = int(pwm_us)
        self._gripper_pwm_pub.publish(msg)

    def _execute_cb(self, goal_handle) -> ExecutePayload.Result:
        goal = goal_handle.request
        action_type = goal.action_type
        hold_timeout = float(goal.hold_timeout_sec) if goal.hold_timeout_sec > 0.0 else 5.0
        open_sec = float(getattr(goal, "open_sec", 0.0))
        pulse_sec = open_sec if open_sec > 0.0 else self._pulse_sec

        self.get_logger().info(f"Executing payload action {action_type} (open {pulse_sec:.1f} s).")
        target_pwm = self._drop_pwm if action_type == "DROP_MARKER" else self._fire_pwm
        start_mono = time.monotonic()
        actuate_sent = False
        actuate_sent_mono: Optional[float] = None
        verify_start_mono: Optional[float] = None
        confirmed = False

        rate = self.create_rate(20.0)

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    res = ExecutePayload.Result()
                    res.success = False
                    res.status_msg = "CANCELED"
                    return res

                now = time.monotonic()
                elapsed = now - start_mono

                if not actuate_sent and elapsed > hold_timeout:  # waiting to actuate; once open, finish
                    self.get_logger().error(
                        f"Payload action {action_type} timed out after {elapsed:.1f}s "
                        f"(control_enabled={self._control_enabled}, "
                        f"payload_armed={self._payload_armed})."
                    )
                    res = ExecutePayload.Result()
                    res.success = False
                    res.status_msg = "TIMEOUT"
                    goal_handle.abort()
                    return res

                if self._control_fault:
                    self.get_logger().error(
                        f"Payload action {action_type} stopped by control fault."
                    )
                    res = ExecutePayload.Result()
                    res.success = False
                    res.status_msg = "CONTROL_FAULT"
                    goal_handle.abort()
                    return res

                if self._require_ctrl_enabled and not self._control_enabled:
                    fb = ExecutePayload.Feedback()
                    fb.phase = "WAITING_CONTROL_ENABLE"
                    fb.elapsed_sec = float(elapsed)
                    goal_handle.publish_feedback(fb)
                    rate.sleep()
                    continue

                if not self._payload_armed:
                    fb = ExecutePayload.Feedback()
                    fb.phase = "WAITING_PAYLOAD_ARM"
                    fb.elapsed_sec = float(elapsed)
                    goal_handle.publish_feedback(fb)
                    rate.sleep()
                    continue

                if elapsed < self._stabilize_sec:
                    fb = ExecutePayload.Feedback()
                    fb.phase = "STABILIZING"
                    fb.elapsed_sec = float(elapsed)
                    goal_handle.publish_feedback(fb)
                elif not actuate_sent:
                    self._reported_gripper_pwm = None
                    self._publish_gripper_pwm(target_pwm)
                    self.get_logger().info(f"Published gripper PWM {target_pwm} us for {action_type}.")
                    actuate_sent = True
                    actuate_sent_mono = now
                    fb = ExecutePayload.Feedback()
                    fb.phase = "ACTUATING"
                    fb.elapsed_sec = float(elapsed)
                    goal_handle.publish_feedback(fb)
                elif actuate_sent_mono is not None and (now - actuate_sent_mono) < pulse_sec:
                    self._publish_gripper_pwm(target_pwm)  # repeat: UDP packets can be lost
                    if not confirmed and self._reported_gripper_pwm == target_pwm:
                        confirmed = True
                        if action_type == "DROP_MARKER":
                            self._marker_drops_done += 1
                        else:
                            self._torpedo_shots_done += 1
                    fb = ExecutePayload.Feedback()
                    fb.phase = "ACTUATING"
                    fb.elapsed_sec = float(elapsed)
                    goal_handle.publish_feedback(fb)
                else:
                    if verify_start_mono is None:
                        self._publish_gripper_pwm(self._neutral_pwm)
                        verify_start_mono = now
                    fb = ExecutePayload.Feedback()
                    fb.phase = "VERIFYING"
                    fb.elapsed_sec = float(elapsed)
                    goal_handle.publish_feedback(fb)

                    if (now - verify_start_mono) >= self._verify_sec:
                        if not confirmed:
                            res = ExecutePayload.Result()
                            res.success = False
                            res.status_msg = "NOT_CONFIRMED_BY_PI"
                            goal_handle.abort()
                            return res
                        res = ExecutePayload.Result()
                        res.success = True
                        res.status_msg = f"COMPLETED_{action_type}"
                        self.get_logger().info(
                            f"Payload action {action_type} completed."
                        )
                        goal_handle.succeed()
                        return res

                rate.sleep()

        finally:
            self._publish_gripper_pwm(self._neutral_pwm)
            self.destroy_rate(rate)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PayloadActionServer()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Stop / Ctrl+C: a normal exit
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()