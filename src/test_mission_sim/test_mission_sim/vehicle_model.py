"""ROS-independent four-degree-of-freedom kinematic vehicle model."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass


def normalized_to_gazebo_velocity(
    command: tuple[float, float, float, float],
    *,
    surge_speed_mps: float,
    heave_speed_mps: float,
    yaw_rate_dps: float,
    surge_cmd: float,
    heave_cmd: float,
    yaw_cmd: float,
    time_scale: float = 1.0,
) -> tuple[float, float, float, float]:
    """Map normalized surge/sway/heave/yaw to Gazebo world/body Twist units."""
    if len(command) != 4 or not all(math.isfinite(value) for value in command):
        raise ValueError('command must contain four finite axis values')
    if any(value < -1.0 or value > 1.0 for value in command):
        raise ValueError('normalized commands must be inside [-1, 1]')
    calibration = (
        surge_speed_mps, heave_speed_mps, yaw_rate_dps,
        surge_cmd, heave_cmd, yaw_cmd, time_scale,
    )
    if not all(math.isfinite(value) and value > 0.0 for value in calibration):
        raise ValueError('calibration speeds, command levels, and time scale must be positive')
    if any(value > 1.0 for value in (surge_cmd, heave_cmd, yaw_cmd)):
        raise ValueError('normalized calibration commands must not exceed 1.0')
    surge, sway, heave, yaw = command
    return (
        surge * surge_speed_mps / surge_cmd * time_scale,
        sway * surge_speed_mps / surge_cmd * time_scale,
        heave * heave_speed_mps / heave_cmd * time_scale,
        math.radians(yaw * yaw_rate_dps / yaw_cmd) * time_scale,
    )


@dataclass
class VehicleState:
    x_m: float = 0.0
    y_m: float = 0.0
    depth_m: float = 0.0
    yaw_rad: float = 0.0
    surge_mps: float = 0.0
    sway_mps: float = 0.0
    heave_mps: float = 0.0
    yaw_rate_rps: float = 0.0


class KinematicVehicle:
    """Map normalized Twist axes to calibrated body velocities and integrate pose."""

    def __init__(
        self,
        *,
        surge_speed_mps: float = 0.15,
        heave_speed_mps: float = 0.05,
        yaw_rate_dps: float = 4.5,
        surge_cmd: float = 0.2,
        heave_cmd: float = 0.2,
        yaw_cmd: float = 0.2,
        max_depth_m: float = 3.0,
        lag_time_constant_s: float = 0.0,
        linear_noise_std_mps: float = 0.0,
        yaw_noise_std_dps: float = 0.0,
        surge_drift_mps: float = 0.0,
        sway_drift_mps: float = 0.0,
        heave_drift_mps: float = 0.0,
        yaw_drift_dps: float = 0.0,
        random_seed: int = 0,
    ) -> None:
        self.surge_speed_mps = surge_speed_mps
        self.heave_speed_mps = heave_speed_mps
        self.yaw_rate_dps = yaw_rate_dps
        self.surge_cmd = surge_cmd
        self.heave_cmd = heave_cmd
        self.yaw_cmd = yaw_cmd
        self.max_depth_m = max_depth_m
        self.lag_time_constant_s = lag_time_constant_s
        self.linear_noise_std_mps = linear_noise_std_mps
        self.yaw_noise_std_dps = yaw_noise_std_dps
        self.drift = (
            surge_drift_mps, sway_drift_mps, heave_drift_mps, yaw_drift_dps
        )
        positive_values = (
            surge_speed_mps, heave_speed_mps, yaw_rate_dps,
            surge_cmd, heave_cmd, yaw_cmd, max_depth_m,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive_values):
            raise ValueError("calibration speeds, command levels, and max depth must be positive")
        if any(value > 1.0 for value in (surge_cmd, heave_cmd, yaw_cmd)):
            raise ValueError("normalized calibration commands must not exceed 1.0")
        optional_values = (
            lag_time_constant_s, linear_noise_std_mps, yaw_noise_std_dps,
            *self.drift,
        )
        if not all(math.isfinite(value) for value in optional_values):
            raise ValueError("lag, noise, and drift parameters must be finite")
        if min(lag_time_constant_s, linear_noise_std_mps, yaw_noise_std_dps) < 0.0:
            raise ValueError("lag and noise parameters must be non-negative")
        self.state = VehicleState()
        self.command = (0.0, 0.0, 0.0, 0.0)
        self._random = random.Random(random_seed)

    def set_command(self, command: tuple[float, float, float, float]) -> None:
        if len(command) != 4 or not all(math.isfinite(value) for value in command):
            raise ValueError("command must contain four finite axis values")
        self.command = tuple(max(-1.0, min(1.0, value)) for value in command)

    def step(self, dt_s: float) -> VehicleState:
        if dt_s <= 0.0:
            return self.state
        u, v, heave, yaw = self.command
        target = (
            u * self.surge_speed_mps / self.surge_cmd,
            v * self.surge_speed_mps / self.surge_cmd,
            -heave * self.heave_speed_mps / self.heave_cmd,
            math.radians(yaw * self.yaw_rate_dps / self.yaw_cmd),
        )
        if self.lag_time_constant_s > 0.0:
            alpha = 1.0 - math.exp(-dt_s / self.lag_time_constant_s)
        else:
            alpha = 1.0
        current = (
            self.state.surge_mps,
            self.state.sway_mps,
            self.state.heave_mps,
            self.state.yaw_rate_rps,
        )
        updated = tuple(
            old + alpha * (new - old) for old, new in zip(current, target)
        )
        noise = self.linear_noise_std_mps
        yaw_noise = math.radians(self.yaw_noise_std_dps)
        surge = updated[0] + self.drift[0] + self._random.gauss(0.0, noise)
        sway = updated[1] + self.drift[1] + self._random.gauss(0.0, noise)
        heave_velocity = updated[2] + self.drift[2] + self._random.gauss(0.0, noise)
        yaw_rate = updated[3] + math.radians(self.drift[3]) + self._random.gauss(
            0.0, yaw_noise
        )

        yaw_mid = self.state.yaw_rad + yaw_rate * dt_s * 0.5
        self.state.x_m += (surge * math.cos(yaw_mid) - sway * math.sin(yaw_mid)) * dt_s
        self.state.y_m += (surge * math.sin(yaw_mid) + sway * math.cos(yaw_mid)) * dt_s
        self.state.depth_m = max(
            0.0, min(self.max_depth_m, self.state.depth_m + heave_velocity * dt_s)
        )
        self.state.yaw_rad += yaw_rate * dt_s
        self.state.surge_mps = updated[0]
        self.state.sway_mps = updated[1]
        self.state.heave_mps = updated[2]
        self.state.yaw_rate_rps = updated[3]
        return self.state
