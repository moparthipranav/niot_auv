"""Run the mission against a deterministic simulator without requiring ROS."""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Optional, Sequence

import yaml

from test_mission.mission_model import (
    Calibration,
    MissionStep,
    build_mission_steps,
)
from test_mission_sim.mission_analysis import check_results, save_plots
from test_mission_sim.vehicle_model import KinematicVehicle


DT_S = 0.02
SLEW_RATE_PER_S = 1.0


class SimulationRun:
    """Execute a configured mission plan and collect checker measurements."""

    def __init__(
        self,
        steps: Sequence[MissionStep],
        *,
        calibration: Calibration,
        settle_s: float,
        start_delay_s: float,
        max_depth_m: float,
        safety_limit_m: float,
        abort_at_forward_step: bool = False,
    ) -> None:
        self.steps = steps
        self.settle_s = settle_s
        self.start_delay_s = start_delay_s
        self.safety_limit_m = safety_limit_m
        self.abort_at_forward_step = abort_at_forward_step
        self.vehicle = KinematicVehicle(
            surge_speed_mps=calibration.surge_speed_mps,
            heave_speed_mps=calibration.heave_speed_mps,
            yaw_rate_dps=calibration.yaw_rate_dps,
            surge_cmd=calibration.surge_cmd,
            heave_cmd=calibration.heave_cmd,
            yaw_cmd=calibration.yaw_cmd,
            max_depth_m=max_depth_m,
        )
        self.time_s = 0.0
        self.command = (0.0, 0.0, 0.0, 0.0)
        self.max_depth = 0.0
        self.trajectory: list[tuple[float, float, float, float]] = []
        self.commands: list[tuple[float, tuple[float, float, float, float]]] = []
        self.post_mission_commands: list[tuple[float, float, float, float]] = []
        self.forward_legs: dict[str, float] = {}
        self.headings: list[float] = []
        self.aborted = False
        self.abort_zero_observed = False

    def run(self) -> None:
        self._run_interval(self.start_delay_s, (0.0, 0.0, 0.0, 0.0))
        for index, step in enumerate(self.steps):
            start_x, start_y = self.vehicle.state.x_m, self.vehicle.state.y_m
            elapsed = 0.0
            abort_this_step = False
            while elapsed < step.duration_s:
                dt = min(DT_S, step.duration_s - elapsed)
                self._advance(step.command, dt)
                elapsed += dt
                if self.vehicle.state.depth_m > self.safety_limit_m:
                    self._emergency_surface()
                    abort_this_step = True
                    break
                if (
                    self.abort_at_forward_step
                    and step.step_type == "surge"
                    and elapsed >= 0.5
                ):
                    self._emergency_surface()
                    abort_this_step = True
                    break
            if abort_this_step:
                break

            if step.step_type == "surge":
                self._run_interval(self.settle_s, (0.0, 0.0, 0.0, 0.0))
                self.forward_legs[step.name] = math.hypot(
                    self.vehicle.state.x_m - start_x,
                    self.vehicle.state.y_m - start_y,
                )
            elif step.step_type == "yaw":
                self._run_interval(self.settle_s, (0.0, 0.0, 0.0, 0.0))
                self.headings.append(
                    (math.degrees(self.vehicle.state.yaw_rad) + 180.0) % 360.0 - 180.0
                )
            elif index + 1 < len(self.steps):
                self._run_interval(self.settle_s, (0.0, 0.0, 0.0, 0.0))

            if self.vehicle.state.depth_m > self.safety_limit_m:
                self._emergency_surface()
                break

        self.command = (0.0, 0.0, 0.0, 0.0)
        for _ in range(5):
            self._record_command(self.command)
        self.post_mission_commands.extend([self.command] * 5)

    def _run_interval(
        self,
        duration_s: float,
        target: tuple[float, float, float, float],
    ) -> None:
        elapsed = 0.0
        while elapsed < duration_s:
            dt = min(DT_S, duration_s - elapsed)
            self._advance(target, dt)
            elapsed += dt

    def _advance(
        self,
        target: tuple[float, float, float, float],
        dt_s: float,
    ) -> None:
        max_change = SLEW_RATE_PER_S * dt_s
        self.command = tuple(
            current + max(-max_change, min(max_change, desired - current))
            for current, desired in zip(self.command, target)
        )
        self.vehicle.set_command(self.command)
        state = self.vehicle.step(dt_s)
        self.time_s += dt_s
        self.max_depth = max(self.max_depth, state.depth_m)
        self.trajectory.append((self.time_s, state.x_m, state.y_m, state.depth_m))
        self._record_command(self.command)

    def _record_command(self, command: tuple[float, float, float, float]) -> None:
        self.commands.append((self.time_s, command))

    def _emergency_surface(self) -> None:
        if self.aborted:
            return
        self.aborted = True
        self.command = (0.0, 0.0, 0.0, 0.0)
        self._record_command(self.command)
        self.abort_zero_observed = True
        depth = max(self.vehicle.state.depth_m, 0.0)
        surface_duration = depth / self.vehicle.heave_speed_mps
        surface_duration += self.vehicle.heave_cmd / SLEW_RATE_PER_S
        self._run_interval(surface_duration, (0.0, 0.0, self.vehicle.heave_cmd, 0.0))
        self.command = (0.0, 0.0, 0.0, 0.0)


def load_plan() -> tuple[list[MissionStep], Calibration, dict]:
    source_root = Path(__file__).resolve().parents[2]
    config_path = source_root / "test_mission" / "config" / "mission.yaml"
    if not config_path.exists():
        from ament_index_python.packages import get_package_share_directory

        config_path = (
            Path(get_package_share_directory("test_mission")) / "config" / "mission.yaml"
        )
    with config_path.open(encoding="utf-8") as config_file:
        parameters = yaml.safe_load(config_file)["/mission_sequencer_node"]["ros__parameters"]
    calibration = Calibration(
        surge_speed_mps=float(parameters["surge_speed_mps"]),
        heave_speed_mps=float(parameters["heave_speed_mps"]),
        yaw_rate_dps=float(parameters["yaw_rate_dps"]),
        surge_cmd=float(parameters["surge_cmd"]),
        heave_cmd=float(parameters["heave_cmd"]),
        yaw_cmd=float(parameters["yaw_cmd"]),
    )
    steps = build_mission_steps(str(parameters["steps_json"]), calibration)
    return steps, calibration, parameters


def run_simulation(
    *,
    scenario: str = "success",
    output_path: str | Path = "mission_sim_results.png",
    safety_limit_m: Optional[float] = None,
) -> tuple[SimulationRun, list[str]]:
    steps, calibration, parameters = load_plan()
    if scenario == "depth_limit":
        safety_limit = safety_limit_m if safety_limit_m is not None else 0.45
        abort_mid_step = False
    elif scenario == "abort_mid_step":
        safety_limit = float(parameters["max_depth_m"])
        abort_mid_step = True
    elif scenario == "success":
        safety_limit = float(parameters["max_depth_m"])
        abort_mid_step = False
    else:
        raise ValueError(f"unknown simulation scenario {scenario!r}")

    run = SimulationRun(
        steps,
        calibration=calibration,
        settle_s=float(parameters["settle_s"]),
        start_delay_s=float(parameters["start_delay_s"]),
        max_depth_m=3.0,
        safety_limit_m=safety_limit,
        abort_at_forward_step=abort_mid_step,
    )
    run.run()
    expected_success = scenario == "success"
    if expected_success:
        failures = check_results(
            max_depth_m=run.max_depth,
            forward_legs_m=run.forward_legs,
            headings_deg=run.headings,
            final_depth_m=run.vehicle.state.depth_m,
            commands=run.commands,
            post_mission_commands=run.post_mission_commands,
            trajectory=run.trajectory,
        )
    else:
        failures = []
        if not run.aborted:
            failures.append("expected an abort, but the mission completed")
        if not run.abort_zero_observed:
            failures.append("abort did not immediately publish neutral")
        if run.vehicle.state.depth_m > 0.1:
            failures.append(
                f"abort did not surface the vehicle (depth={run.vehicle.state.depth_m:.2f}m)"
            )
    save_plots(run.trajectory, run.commands, output_path)
    return run, failures


def main(args: Optional[Sequence[str]] = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scenario",
        choices=("success", "depth_limit", "abort_mid_step"),
        default="success",
    )
    parser.add_argument("--plot", default="mission_sim_results.png")
    parser.add_argument("--safety-limit-m", type=float)
    options = parser.parse_args(args)
    run, failures = run_simulation(
        scenario=options.scenario,
        output_path=options.plot,
        safety_limit_m=options.safety_limit_m,
    )
    print(f"Scenario: {options.scenario}; simulated mission time: {run.time_s:.2f}s")
    print(f"Maximum depth: {run.max_depth:.2f}m")
    print(f"Forward legs: {json.dumps(run.forward_legs, sort_keys=True)}")
    print(f"Turn headings: {[round(value, 1) for value in run.headings]}")
    print(f"Final depth: {run.vehicle.state.depth_m:.2f}m")
    print("PASS" if not failures else "FAIL: " + "; ".join(failures))
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
