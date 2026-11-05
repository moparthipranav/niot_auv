"""Shared result checks and headless plots for ROS and standalone simulations."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Mapping, Sequence

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


EXPECTED_TURNS_DEG = (-90.0, 180.0, -90.0)
EXPECTED_PATH_XY = (
    (0.0, 0.0), (3.0, 0.0), (3.0, -3.0),
    (0.0, -3.0), (0.0, -6.0),
)


def check_results(
    *,
    max_depth_m: float,
    forward_legs_m: Mapping[str, float],
    headings_deg: Sequence[float],
    final_depth_m: float,
    commands: Sequence[tuple[float, Sequence[float]]],
    post_mission_commands: Sequence[Sequence[float]],
    trajectory: Sequence[tuple[float, float, float, float]],
) -> list[str]:
    """Return all checker failures for the requested default mission."""
    failures: list[str] = []
    if not 0.8 <= max_depth_m <= 1.2:
        failures.append(f"maximum depth {max_depth_m:.2f}m is outside 1.0±0.2m")

    ordered_legs = [
        ("forward_1", 2.5, 3.5),
        ("forward_2", 2.5, 3.5),
        ("forward_3", 2.5, 3.5),
        ("forward_4", 2.5, 3.5),
    ]
    for name, lower, upper in ordered_legs:
        measured = forward_legs_m.get(name)
        if measured is None:
            failures.append(f"missing measurement for {name}")
        elif not lower <= measured <= upper:
            failures.append(
                f"{name} distance {measured:.2f}m outside [{lower:.1f}, {upper:.1f}]m"
            )

    if len(headings_deg) != len(EXPECTED_TURNS_DEG):
        failures.append(
            f"expected {len(EXPECTED_TURNS_DEG)} turn headings; got {len(headings_deg)}"
        )
    else:
        for index, (measured, expected) in enumerate(zip(
            headings_deg, EXPECTED_TURNS_DEG
        ), start=1):
            error = (measured - expected + 180.0) % 360.0 - 180.0
            if abs(error) > 10.0:
                failures.append(
                    f"turn heading {index} is {measured:.1f}deg; "
                    f"expected {expected:.1f}±10deg"
                )

    if not math.isfinite(final_depth_m) or final_depth_m > 0.1:
        failures.append(f"final depth {final_depth_m:.2f}m is not at the surface")

    for timestamp, values in commands:
        if len(values) != 4 or not all(math.isfinite(value) for value in values):
            failures.append(f"invalid command at t={timestamp:.3f}s: {values}")
            break
        if any(value < -1.0 or value > 1.0 for value in values):
            failures.append(f"command outside [-1,1] at t={timestamp:.3f}s: {values}")
            break
    for values in post_mission_commands:
        if any(abs(value) > 1e-6 for value in values):
            failures.append(f"non-zero command after mission end: {values}")
            break
    if commands and any(abs(value) > 1e-6 for value in commands[-1][1]):
        failures.append(f"last command was not neutral: {commands[-1][1]}")
    elif not commands:
        failures.append("no command messages were recorded")

    timestamps = [timestamp for timestamp, _values in commands]
    if len(timestamps) < 2:
        failures.append("fewer than two command messages were recorded")
    else:
        total_time = timestamps[-1] - timestamps[0]
        average_rate = (len(timestamps) - 1) / total_time if total_time > 0 else 0.0
        max_gap = max(
            current - previous for previous, current in zip(timestamps, timestamps[1:])
        )
        if average_rate < 10.0 or max_gap > 0.1:
            failures.append(
                f"command rate is insufficient (average={average_rate:.1f}Hz, "
                f"maximum gap={max_gap:.3f}s)"
            )
    if not trajectory:
        failures.append("no trajectory samples recorded")
    return failures


def save_plots(
    trajectory: Sequence[tuple[float, float, float, float]],
    commands: Sequence[tuple[float, Sequence[float]]],
    output_path: str | Path,
) -> Path:
    """Save top-down, depth, and command plots with the expected path overlay."""
    output = Path(output_path).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    figure, axes = plt.subplots(1, 3, figsize=(16, 5))

    if trajectory:
        time_s, x_m, y_m, depth_m = zip(*trajectory)
        axes[0].plot(x_m, y_m, label="simulated")
        expected_x, expected_y = zip(*EXPECTED_PATH_XY)
        axes[0].plot(expected_x, expected_y, "--", label="expected")
        axes[1].plot(time_s, depth_m, label="depth")
    axes[0].set(title="Top-down path", xlabel="x (m)", ylabel="y (m)")
    axes[0].axis("equal")
    axes[0].legend()
    axes[1].set(title="Depth vs time", xlabel="time (s)", ylabel="depth down (m)")
    axes[1].invert_yaxis()
    axes[1].legend()

    if commands:
        command_times = [item[0] for item in commands]
        for axis_index, label in ((0, "surge"), (2, "heave"), (3, "yaw")):
            axes[2].step(
                command_times,
                [item[1][axis_index] for item in commands],
                where="post",
                label=label,
            )
    axes[2].set(
        title="Commanded axes", xlabel="time (s)", ylabel="normalized command"
    )
    axes[2].set_ylim(-1.05, 1.05)
    axes[2].legend()
    figure.tight_layout()
    figure.savefig(output, dpi=150)
    plt.close(figure)
    return output
