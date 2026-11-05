"""Time-based open-loop mission executor for bench and pool tests."""

from __future__ import annotations

import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from test_mission.mission_model import (
    DEFAULT_STEPS_JSON,
    Calibration,
    MissionStep,
    build_mission_steps,
    timeline,
    validate_hardware_time_scale,
)


class MissionSequencerNode(Node):
    """Execute configured Twist steps on a monotonic wall-time schedule."""

    ZERO = (0.0, 0.0, 0.0, 0.0)

    def __init__(self, parameter_overrides: Optional[list[Parameter]] = None) -> None:
        super().__init__(
            "mission_sequencer_node",
            parameter_overrides=parameter_overrides,
        )
        self._declare_parameters()
        self._read_parameters()

        self.command_pub = self.create_publisher(Twist, self.output_topic, 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)
        self.progress_pub = self.create_publisher(String, "~/progress", 10)
        self.enable_pub = self.create_publisher(Bool, "/control/enable", 10)
        self.select_source_pub = self.create_publisher(String, "/control/select_source", 10)
        self.create_subscription(Float32, self.depth_topic, self._depth_callback, 10)
        self.create_service(Trigger, "~/start", self._start_callback)
        self.create_service(Trigger, "~/abort", self._abort_callback)

        self._phase = "IDLE"
        self._step_index = -1
        self._deadline = 0.0
        self._phase_started = 0.0
        self._mission_started: Optional[float] = None
        self._started_once = False
        self._aborting = False
        self._abort_reason = ""
        self._depth_m: Optional[float] = None
        self._output = self.ZERO
        self._last_tick = time.monotonic()
        self._emergency_surface: Optional[MissionStep] = None
        self._step_started_at = 0.0

        self._log_timeline()
        self.timer = self.create_timer(1.0 / self.rate_hz, self._tick)

    def _declare_parameters(self) -> None:
        self.declare_parameter("command_topic", "/control/request")
        self.declare_parameter("dry_run_topic", "/cmd_vel_dry")
        self.declare_parameter("depth_topic", "/sensors/depth")
        self.declare_parameter("dry_run", True)
        self.declare_parameter("manage_control_layer", True)
        self.declare_parameter("rate_hz", 20.0)
        self.declare_parameter("start_delay_s", 5.0)
        self.declare_parameter("settle_s", 1.0)
        self.declare_parameter("slew_rate_per_s", 1.0)
        self.declare_parameter("max_depth_m", 1.5)
        self.declare_parameter("max_total_runtime_s", 240.0)
        self.declare_parameter("abort_surfaces", True)
        self.declare_parameter("surface_distance_m", 1.0)
        self.declare_parameter("surge_speed_mps", 0.15)
        self.declare_parameter("heave_speed_mps", 0.05)
        self.declare_parameter("yaw_rate_dps", 4.5)
        self.declare_parameter("surge_cmd", 0.2)
        self.declare_parameter("heave_cmd", 0.2)
        self.declare_parameter("yaw_cmd", 0.2)
        self.declare_parameter("time_scale", 1.0)
        self.declare_parameter("steps_json", DEFAULT_STEPS_JSON)

    def _read_parameters(self) -> None:
        def value(name: str):
            return self.get_parameter(name).value

        self.dry_run = bool(value("dry_run"))
        self.manage_control_layer = bool(value("manage_control_layer"))
        self.output_topic = str(value("dry_run_topic") if self.dry_run else value("command_topic"))
        self.depth_topic = str(value("depth_topic"))
        self.rate_hz = float(value("rate_hz"))
        self.start_delay_s = float(value("start_delay_s"))
        self.settle_s = float(value("settle_s"))
        self.slew_rate = float(value("slew_rate_per_s"))
        self.max_depth_m = float(value("max_depth_m"))
        self.max_runtime_s = float(value("max_total_runtime_s"))
        self.abort_surfaces = bool(value("abort_surfaces"))
        self.surface_distance_m = float(value("surface_distance_m"))
        self.time_scale = float(value("time_scale"))
        validate_hardware_time_scale(
            dry_run=self.dry_run,
            manage_control_layer=self.manage_control_layer,
            time_scale=self.time_scale,
        )
        self.calibration = Calibration(
            surge_speed_mps=float(value("surge_speed_mps")),
            heave_speed_mps=float(value("heave_speed_mps")),
            yaw_rate_dps=float(value("yaw_rate_dps")),
            surge_cmd=float(value("surge_cmd")),
            heave_cmd=float(value("heave_cmd")),
            yaw_cmd=float(value("yaw_cmd")),
        )
        positive = {
            "rate_hz": self.rate_hz,
            "slew_rate_per_s": self.slew_rate,
            "max_depth_m": self.max_depth_m,
            "max_total_runtime_s": self.max_runtime_s,
            "surface_distance_m": self.surface_distance_m,
            "time_scale": self.time_scale,
            "surge_speed_mps": self.calibration.surge_speed_mps,
            "heave_speed_mps": self.calibration.heave_speed_mps,
            "yaw_rate_dps": self.calibration.yaw_rate_dps,
        }
        for name, number in positive.items():
            if not math.isfinite(number) or number <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        for name, number in (
            ("start_delay_s", self.start_delay_s),
            ("settle_s", self.settle_s),
        ):
            if not math.isfinite(number) or number < 0.0:
                raise ValueError(f"{name} must be finite and non-negative")
        for name, number in (
            ("surge_cmd", self.calibration.surge_cmd),
            ("heave_cmd", self.calibration.heave_cmd),
            ("yaw_cmd", self.calibration.yaw_cmd),
        ):
            if not math.isfinite(number) or not 0.0 < number <= 1.0:
                raise ValueError(f"{name} must be in (0, 1]")
        self.steps = build_mission_steps(str(value("steps_json")), self.calibration)
        if not self.steps:
            raise ValueError("the mission must contain at least one step")

    def _log_timeline(self) -> None:
        rows = timeline(self.steps, self.calibration)
        self.get_logger().info(
            "Planned timeline (duration excludes start delay; settle is between steps):"
        )
        self.get_logger().info(
            "index | step | type | duration_s | surge sway heave yaw | cumulative_m | heading_deg"
        )
        for index, (step, distance, heading) in enumerate(rows, start=1):
            command = " ".join(f"{axis}={amount:+.3f}" for axis, amount in zip(
                ("surge", "sway", "heave", "yaw"), step.command
            ))
            self.get_logger().info(
                f"{index:02d}/{len(rows):02d} | {step.name} | {step.step_type} | "
                f"{step.duration_s:.2f} | {command} | {distance:.2f} | {heading:.1f}"
            )
        planned = sum(step.duration_s for step in self.steps)
        planned += self.settle_s * max(0, len(self.steps) - 1)
        self.get_logger().info(
            f"Planned motion + settling: {planned:.2f}s; start delay: "
            f"{self.start_delay_s:.2f}s; command output: {self.output_topic}"
        )

    def _start_callback(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self._phase != "IDLE":
            response.success = False
            response.message = f"Cannot start while mission state is {self._phase}"
            return response

        now = time.monotonic()
        self._started_once = True
        self._aborting = False
        self._step_index = -1
        self._output = self.ZERO
        self._phase = "START_DELAY"
        self._phase_started = now
        self._deadline = now + self.start_delay_s / self.time_scale
        if not self.dry_run and self.manage_control_layer:
            self.select_source_pub.publish(String(data="manual"))
            self.enable_pub.publish(Bool(data=True))
        self._publish_command(self.ZERO)
        self.get_logger().info(
            f"Start accepted; waiting {self.start_delay_s:.2f}s before first step"
        )
        response.success = True
        response.message = "Mission start accepted"
        return response

    def _abort_callback(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        if self._phase in {"IDLE", "COMPLETED", "ABORTED_STOPPED", "ABORTED_SURFACED"}:
            response.success = False
            response.message = f"Cannot abort while mission state is {self._phase}"
            return response
        self._begin_abort("abort service", time.monotonic())
        response.success = True
        response.message = "Abort accepted"
        return response

    def _depth_callback(self, message: Float32) -> None:
        depth = float(message.data)
        if not math.isfinite(depth):
            self.get_logger().warning("Ignoring non-finite depth reading")
            return
        self._depth_m = depth
        if (
            self._phase in {"START_DELAY", "STEP", "SETTLE"}
            and depth > self.max_depth_m
        ):
            self._begin_abort(
                f"depth limit exceeded ({depth:.2f}m > {self.max_depth_m:.2f}m)",
                time.monotonic(),
            )

    def _begin_abort(self, reason: str, now: float) -> None:
        if self._aborting or self._phase in {
            "COMPLETED", "ABORTED_STOPPED", "ABORTED_SURFACED", "IDLE"
        }:
            return
        self._aborting = True
        self._abort_reason = reason
        self._output = self.ZERO
        self._publish_command(self.ZERO)
        self.get_logger().warning(f"Abort: {reason}; publishing immediate neutral")
        if not self.abort_surfaces:
            self._finish("ABORTED_STOPPED", disable_control=True)
            return
        depth = self._depth_m if self._depth_m is not None and self._depth_m > 0 else (
            self.surface_distance_m
        )
        duration = depth / self.calibration.heave_speed_mps
        duration += self.calibration.heave_cmd / self.slew_rate
        self._emergency_surface = MissionStep(
            name="abort_surface",
            step_type="heave",
            command=(0.0, 0.0, self.calibration.heave_cmd, 0.0),
            duration_s=duration,
            distance_m=depth,
        )
        self._phase = "EMERGENCY_SURFACE"
        self._phase_started = now
        self._deadline = now + duration / self.time_scale
        self.get_logger().warning(
            f"Emergency surface: depth estimate={depth:.2f}m, "
            f"duration={duration:.2f}s, command heave=+{self.calibration.heave_cmd:.2f}"
        )

    def _start_step(self, index: int, now: float) -> None:
        self._step_index = index
        step = self.steps[index]
        self._phase = "STEP"
        self._phase_started = now
        self._step_started_at = now
        self._deadline = now + step.duration_s / self.time_scale
        if self._mission_started is None:
            self._mission_started = now
        self.get_logger().info(
            f"START {index + 1}/{len(self.steps)} {step.name}: "
            f"type={step.step_type} duration={step.duration_s:.2f}s "
            f"command={self._format_command(step.command)}"
        )

    def _end_step(self, now: float) -> None:
        step = self.steps[self._step_index]
        elapsed = (now - self._step_started_at) * self.time_scale
        self.get_logger().info(
            f"END {step.name}: elapsed={elapsed:.2f}s "
            f"command={self._format_command(step.command)}"
        )
        if self._step_index + 1 < len(self.steps):
            self._phase = "SETTLE"
            self._phase_started = now
            self._deadline = now + self.settle_s / self.time_scale
        else:
            self._finish("COMPLETED", disable_control=True)

    def _finish(self, final_state: str, *, disable_control: bool) -> None:
        self._output = self.ZERO
        self._publish_zero_burst()
        if disable_control and not self.dry_run and self.manage_control_layer:
            self.enable_pub.publish(Bool(data=False))
            self.select_source_pub.publish(String(data=""))
        self._phase = final_state
        self.get_logger().info(
            f"Mission ended in {final_state}"
            + (f" ({self._abort_reason})" if self._aborting else "")
        )

    def _tick(self) -> None:
        now = time.monotonic()
        dt = max(0.0, now - self._last_tick) * self.time_scale
        self._last_tick = now

        if (
            self._mission_started is not None
            and self._phase in {"STEP", "SETTLE"}
            and (now - self._mission_started) * self.time_scale > self.max_runtime_s
        ):
            self._begin_abort("maximum mission runtime exceeded", now)

        target = self.ZERO
        if self._phase == "START_DELAY":
            if now >= self._deadline:
                self._start_step(0, now)
        elif self._phase == "STEP":
            if now >= self._deadline:
                self._end_step(now)
            elif 0 <= self._step_index < len(self.steps):
                target = self.steps[self._step_index].command
        elif self._phase == "SETTLE":
            if now >= self._deadline:
                self._start_step(self._step_index + 1, now)
                target = self.steps[self._step_index].command
        elif self._phase == "EMERGENCY_SURFACE":
            if now >= self._deadline:
                self._finish("ABORTED_SURFACED", disable_control=True)
            elif self._emergency_surface is not None:
                target = self._emergency_surface.command

        if self._started_once:
            if self._phase in {
                "COMPLETED", "ABORTED_STOPPED", "ABORTED_SURFACED"
            }:
                self._output = self.ZERO
            else:
                self._output = self._slew(self._output, target, dt)
            self._publish_command(self._output)
        self.state_pub.publish(String(data=self._phase_state()))
        self.progress_pub.publish(String(
            data=f"{max(0, self._step_index + 1)}/{len(self.steps)}"
        ))

    def _phase_state(self) -> str:
        if self._phase == "STEP" and 0 <= self._step_index < len(self.steps):
            return f"STEP:{self.steps[self._step_index].name}"
        if self._phase == "SETTLE" and 0 <= self._step_index < len(self.steps):
            return f"SETTLE:{self.steps[self._step_index].name}"
        return self._phase

    def _slew(
        self,
        current: tuple[float, float, float, float],
        target: tuple[float, float, float, float],
        dt: float,
    ) -> tuple[float, float, float, float]:
        limit = self.slew_rate * dt
        return tuple(
            max(-1.0, min(1.0, old + max(-limit, min(limit, new - old))))
            for old, new in zip(current, target)
        )

    @staticmethod
    def _format_command(command: tuple[float, float, float, float]) -> str:
        return (
            f"surge={command[0]:+.3f} sway={command[1]:+.3f} "
            f"heave={command[2]:+.3f} yaw={command[3]:+.3f}"
        )

    def _publish_command(self, command: tuple[float, float, float, float]) -> None:
        message = Twist()
        message.linear.x, message.linear.y, message.linear.z = command[:3]
        message.angular.z = command[3]
        self.command_pub.publish(message)

    def _publish_zero_burst(self) -> None:
        for _ in range(5):
            self._publish_command(self.ZERO)

    def destroy_node(self) -> None:
        self._output = self.ZERO
        self._publish_zero_burst()
        if not self.dry_run and self.manage_control_layer:
            self.enable_pub.publish(Bool(data=False))
            self.select_source_pub.publish(String(data=""))
        super().destroy_node()


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = MissionSequencerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warning("Shutdown requested; sending neutral commands")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
