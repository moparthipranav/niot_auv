"""ROS checker that measures the full simulated mission and saves plots."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Optional, Sequence

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger

from test_mission_sim.mission_analysis import check_results, save_plots


class MissionCheckerNode(Node):
    """Trigger the mission, measure step results, and report PASS/FAIL."""

    def __init__(self) -> None:
        super().__init__("mission_checker")
        self.declare_parameter("command_topic", "/cmd_vel")
        self.declare_parameter("pose_topic", "/sim/pose")
        self.declare_parameter("depth_topic", "/depth")
        self.declare_parameter("mission_state_topic", "/mission_sequencer_node/state")
        self.declare_parameter("start_service", "/mission_sequencer_node/start")
        self.declare_parameter("checker_start_delay_s", 1.0)
        self.declare_parameter("checker_timeout_s", 240.0)
        self.declare_parameter("post_mission_observation_s", 0.5)
        self.declare_parameter("plot_path", "mission_sim_results.png")
        self.command_topic = str(self.get_parameter("command_topic").value)
        self.plot_path = str(self.get_parameter("plot_path").value)
        self.timeout_s = float(self.get_parameter("checker_timeout_s").value)
        self.post_mission_observation_s = float(
            self.get_parameter("post_mission_observation_s").value
        )
        self._start_time = time.monotonic()
        self._service_after = self._start_time + float(
            self.get_parameter("checker_start_delay_s").value
        )
        self._mission_started = False
        self._mission_ended = False
        self._mission_ended_at: Optional[float] = None
        self._start_future = None
        self._last_state = ""
        self._current_step = ""
        self._step_start_xy: Optional[tuple[float, float]] = None
        self.current_pose: Optional[PoseStamped] = None
        self.maximum_depth = 0.0
        self.final_depth = math.inf
        self.forward_legs: dict[str, float] = {}
        self.headings: list[float] = []
        self.trajectory: list[tuple[float, float, float, float]] = []
        self.commands: list[tuple[float, tuple[float, float, float, float]]] = []
        self.post_mission_commands: list[tuple[float, float, float, float]] = []
        self.result: Optional[bool] = None
        self.done_event = threading.Event()
        self.start_client = self.create_client(
            Trigger, str(self.get_parameter("start_service").value)
        )
        self.create_subscription(
            PoseStamped, str(self.get_parameter("pose_topic").value),
            self._pose_callback, 20
        )
        self.create_subscription(
            Float32, str(self.get_parameter("depth_topic").value),
            self._depth_callback, 20
        )
        self.create_subscription(Twist, self.command_topic, self._command_callback, 50)
        self.create_subscription(
            String, str(self.get_parameter("mission_state_topic").value),
            self._state_callback, 20
        )
        self.timer = self.create_timer(0.05, self._check_timeout_and_start)

    def _check_timeout_and_start(self) -> None:
        now = time.monotonic()
        if not self._mission_started and now >= self._service_after:
            if self.start_client.service_is_ready():
                self._mission_started = True
                self._start_future = self.start_client.call_async(Trigger.Request())
                self._start_future.add_done_callback(self._start_response)
        if (
            self._mission_ended_at is not None
            and self.result is None
            and now - self._mission_ended_at >= self.post_mission_observation_s
        ):
            self._report()
        if now - self._start_time > self.timeout_s and not self._mission_ended:
            self._finish_with_failure("timed out waiting for mission completion")

    def _start_response(self, future: Any) -> None:
        try:
            response = future.result()
        except Exception as error:
            self._finish_with_failure(f"start service failed: {error}")
            return
        if not response.success:
            self._finish_with_failure(f"start rejected: {response.message}")
        else:
            self.get_logger().info("Mission start trigger sent by checker")

    def _pose_callback(self, message: PoseStamped) -> None:
        self.current_pose = message
        elapsed = time.monotonic() - self._start_time
        position = message.pose.position
        depth = max(0.0, -float(position.z))
        self.trajectory.append((elapsed, float(position.x), float(position.y), depth))

    def _depth_callback(self, message: Float32) -> None:
        depth = float(message.data)
        if math.isfinite(depth):
            self.final_depth = depth
            self.maximum_depth = max(self.maximum_depth, depth)

    def _command_callback(self, message: Twist) -> None:
        values = (
            float(message.linear.x),
            float(message.linear.y),
            float(message.linear.z),
            float(message.angular.z),
        )
        elapsed = time.monotonic() - self._start_time
        self.commands.append((elapsed, values))
        if self._mission_ended:
            self.post_mission_commands.append(values)

    def _state_callback(self, message: String) -> None:
        state = message.data
        if state == self._last_state:
            return
        self._last_state = state
        if state.startswith("STEP:"):
            next_step = state.partition(":")[2]
            if self._current_step:
                self._record_step_end()
            self._current_step = next_step
            if self.current_pose is not None:
                point = self.current_pose.pose.position
                self._step_start_xy = (float(point.x), float(point.y))
        elif state in {"COMPLETED", "ABORTED_STOPPED", "ABORTED_SURFACED"}:
            if self._current_step:
                self._record_step_end()
            self._mission_ended = True
            self._mission_ended_at = time.monotonic()

    def _record_step_end(self) -> None:
        if self.current_pose is None:
            return
        point = self.current_pose.pose.position
        end_xy = (float(point.x), float(point.y))
        if self._current_step.startswith("forward_") and self._step_start_xy is not None:
            start_x, start_y = self._step_start_xy
            self.forward_legs[self._current_step] = math.hypot(
                end_xy[0] - start_x, end_xy[1] - start_y
            )
        if self._current_step.startswith("turn_"):
            orientation = self.current_pose.pose.orientation
            sin_yaw = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
            cos_yaw = 1.0 - 2.0 * (
                orientation.y * orientation.y + orientation.z * orientation.z
            )
            self.headings.append(math.degrees(math.atan2(sin_yaw, cos_yaw)))

    def _report(self) -> None:
        failures = check_results(
            max_depth_m=self.maximum_depth,
            forward_legs_m=self.forward_legs,
            headings_deg=self.headings,
            final_depth_m=self.final_depth,
            commands=self.commands,
            post_mission_commands=self.post_mission_commands,
            trajectory=self.trajectory,
        )
        saved_path = save_plots(self.trajectory, self.commands, self.plot_path)
        self.get_logger().info(
            "Measured report: max_depth="
            f"{self.maximum_depth:.2f}m, legs={self.forward_legs}, "
            f"turn_headings_deg={[round(value, 1) for value in self.headings]}, "
            f"surface_depth={self.final_depth:.2f}m"
        )
        if failures:
            self.result = False
            self.get_logger().error("FAIL: " + "; ".join(failures))
        else:
            self.result = True
            self.get_logger().info(
                "PASS: depth, forward distances, heading sequence, surface, "
                "command bounds, and publish rate verified"
            )
        self.get_logger().info(f"Plots saved to {saved_path}")
        self.done_event.set()
        self.timer.cancel()

    def _finish_with_failure(self, reason: str) -> None:
        if self.result is None:
            self.result = False
            self.get_logger().error(f"FAIL: {reason}")
            self.done_event.set()
            self.timer.cancel()


def main(args: Optional[Sequence[str]] = None) -> None:
    rclpy.init(args=args)
    node = MissionCheckerNode()
    try:
        while rclpy.ok() and not node.done_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        result = node.result
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if result is False:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
