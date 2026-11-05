"""ROS-independent mission data and duration calculations."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Mapping, Sequence


DEFAULT_STEPS_JSON = json.dumps([
    {"name": "dive_to_1m", "type": "heave", "command": [0, 0, -1, 0],
     "scale": "heave_cmd", "distance_m": 1.0, "duration_s": 20.0},
    {"name": "forward_1", "type": "surge", "command": [1, 0, 0, 0],
     "scale": "surge_cmd", "distance_m": 3.0, "duration_s": 20.0},
    {"name": "turn_right_1", "type": "yaw", "command": [0, 0, 0, -1],
     "scale": "yaw_cmd", "angle_deg": 90.0, "duration_s": 20.0},
    {"name": "forward_2", "type": "surge", "command": [1, 0, 0, 0],
     "scale": "surge_cmd", "distance_m": 3.0, "duration_s": 20.0},
    {"name": "turn_right_2", "type": "yaw", "command": [0, 0, 0, -1],
     "scale": "yaw_cmd", "angle_deg": 90.0, "duration_s": 20.0},
    {"name": "forward_3", "type": "surge", "command": [1, 0, 0, 0],
     "scale": "surge_cmd", "distance_m": 3.0, "duration_s": 20.0},
    {"name": "turn_left", "type": "yaw", "command": [0, 0, 0, 1],
     "scale": "yaw_cmd", "angle_deg": 90.0, "duration_s": 20.0},
    {"name": "forward_4", "type": "surge", "command": [1, 0, 0, 0],
     "scale": "surge_cmd", "distance_m": 3.0, "duration_s": 20.0},
    {"name": "surface", "type": "heave", "command": [0, 0, 1, 0],
     "scale": "heave_cmd", "distance_m": 1.0, "duration_s": 20.0},
], indent=2)

AXES = ("surge", "sway", "heave", "yaw")
STEP_TYPES = {"heave", "surge", "yaw", "hold", "stop"}


@dataclass(frozen=True)
class Calibration:
    surge_speed_mps: float = 0.15
    heave_speed_mps: float = 0.05
    yaw_rate_dps: float = 4.5
    surge_cmd: float = 0.2
    heave_cmd: float = 0.2
    yaw_cmd: float = 0.2


@dataclass(frozen=True)
class MissionStep:
    name: str
    step_type: str
    command: tuple[float, float, float, float]
    duration_s: float
    distance_m: float = 0.0
    angle_deg: float = 0.0


def validate_hardware_time_scale(
    *,
    dry_run: bool,
    manage_control_layer: bool,
    time_scale: float,
) -> None:
    """Prevent accelerated timer execution when this node controls real hardware."""
    if not math.isfinite(time_scale) or time_scale <= 0.0:
        raise ValueError("time_scale must be finite and positive")
    if not dry_run and manage_control_layer and time_scale != 1.0:
        raise ValueError(
            "time_scale must remain 1.0 when the real control layer is enabled"
        )


def calculate_duration(
    step_type: str,
    calibration: Calibration,
    *,
    distance_m: float = 0.0,
    angle_deg: float = 0.0,
    duration_s: float = 0.0,
) -> float:
    """Return an explicit step duration or derive one from its distance/angle."""
    for label, value in (
        ("distance_m", distance_m), ("angle_deg", angle_deg), ("duration_s", duration_s)
    ):
        if not math.isfinite(value):
            raise ValueError(f"{label} must be finite")
    if duration_s < 0.0:
        raise ValueError("duration_s must be non-negative")
    if duration_s > 0.0:
        return duration_s
    if step_type in {"heave", "surge"} and distance_m > 0.0:
        speed = calibration.heave_speed_mps if step_type == "heave" else calibration.surge_speed_mps
        if speed <= 0.0:
            raise ValueError(f"{step_type} calibration speed must be positive")
        return distance_m / speed
    if step_type == "yaw" and angle_deg > 0.0:
        if calibration.yaw_rate_dps <= 0.0:
            raise ValueError("yaw_rate_dps must be positive")
        return angle_deg / calibration.yaw_rate_dps
    if step_type == "stop":
        return 0.0
    raise ValueError(
        f"{step_type} step needs a positive duration_s"
        + (" or distance_m" if step_type in {"heave", "surge"} else "")
        + (" or angle_deg" if step_type == "yaw" else "")
    )


def build_mission_steps(
    steps_json: str,
    calibration: Calibration,
) -> list[MissionStep]:
    """Parse data-driven step definitions and resolve their durations/commands."""
    try:
        definitions = json.loads(steps_json)
    except json.JSONDecodeError as error:
        raise ValueError(f"steps_json is not valid JSON: {error}") from error
    if not isinstance(definitions, list) or not definitions:
        raise ValueError("steps_json must contain a non-empty list")

    scale_values = {
        "surge_cmd": calibration.surge_cmd,
        "heave_cmd": calibration.heave_cmd,
        "yaw_cmd": calibration.yaw_cmd,
    }
    if any(not math.isfinite(value) or value <= 0.0 for value in scale_values.values()):
        raise ValueError("command calibration values must be finite and positive")
    steps: list[MissionStep] = []
    names: set[str] = set()
    for index, definition in enumerate(definitions):
        if not isinstance(definition, Mapping):
            raise ValueError(f"step {index} must be an object")
        name = str(definition.get("name", "")).strip()
        step_type = str(definition.get("type", "")).strip().lower()
        if not name or name in names:
            raise ValueError(f"step {index} must have a unique non-empty name")
        if step_type not in STEP_TYPES:
            raise ValueError(f"step {name!r} has unsupported type {step_type!r}")
        names.add(name)

        if "command" not in definition:
            raise ValueError(f"step {name!r} must include a command vector")
        raw_command = definition["command"]
        if not isinstance(raw_command, Sequence) or isinstance(raw_command, (str, bytes)):
            raise ValueError(f"step {name!r} command must be a four-value list")
        if len(raw_command) != len(AXES):
            raise ValueError(f"step {name!r} command must contain surge, sway, heave, yaw")
        scale_key = definition.get("scale")
        if scale_key is not None and not isinstance(scale_key, str):
            raise ValueError(f"step {name!r} command scale must be a string")
        if scale_key is not None and scale_key not in scale_values:
            raise ValueError(f"step {name!r} uses unknown command scale {scale_key!r}")
        scale = scale_values[scale_key] if scale_key else 1.0
        command_values = []
        for value in raw_command:
            numeric = float(value) * scale
            if not math.isfinite(numeric):
                raise ValueError(f"step {name!r} command values must be finite")
            command_values.append(max(-1.0, min(1.0, numeric)))

        distance_m = float(definition.get("distance_m", 0.0))
        angle_deg = float(definition.get("angle_deg", 0.0))
        explicit_duration = float(definition.get("duration_s", 0.0))
        duration = calculate_duration(
            step_type,
            calibration,
            distance_m=distance_m,
            angle_deg=angle_deg,
            duration_s=explicit_duration,
        )
        if step_type == "stop":
            command_values = [0.0, 0.0, 0.0, 0.0]
        if duration == 0.0 and step_type != "stop":
            raise ValueError(f"step {name!r} duration must be positive")
        steps.append(MissionStep(
            name=name,
            step_type=step_type,
            command=tuple(command_values),
            duration_s=duration,
            distance_m=distance_m,
            angle_deg=angle_deg,
        ))
    return steps


def timeline(
    steps: Sequence[MissionStep],
    calibration: Calibration,
) -> list[tuple[MissionStep, float, float]]:
    """Return each step with expected cumulative horizontal distance and heading."""
    distance = 0.0
    heading = 0.0
    result = []
    for step in steps:
        if step.step_type == "surge":
            distance += (
                step.duration_s * abs(step.command[0])
                * calibration.surge_speed_mps / calibration.surge_cmd
            )
        if step.step_type == "yaw":
            heading += (
                step.duration_s * abs(step.command[3])
                * calibration.yaw_rate_dps / calibration.yaw_cmd
                * (1 if step.command[3] >= 0.0 else -1)
            )
        result.append((step, distance, heading))
    return result
