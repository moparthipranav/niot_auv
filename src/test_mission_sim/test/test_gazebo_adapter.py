import math

import pytest

from test_mission_sim.vehicle_model import (
    normalized_to_gazebo_velocity,
)


def test_normalized_command_scales_to_calibrated_gazebo_velocity():
    velocity = normalized_to_gazebo_velocity(
        (0.4, -0.2, -0.4, 0.3),
        surge_speed_mps=0.5,
        heave_speed_mps=0.3,
        yaw_rate_dps=30.0,
        surge_cmd=0.4,
        heave_cmd=0.4,
        yaw_cmd=0.3,
        time_scale=2.0,
    )
    assert velocity == pytest.approx((1.0, -0.5, -0.6, math.radians(60.0)))


def test_adapter_rejects_invalid_commands_and_calibration():
    kwargs = {
        'surge_speed_mps': 0.5,
        'heave_speed_mps': 0.3,
        'yaw_rate_dps': 30.0,
        'surge_cmd': 0.4,
        'heave_cmd': 0.4,
        'yaw_cmd': 0.3,
    }
    with pytest.raises(ValueError, match='inside'):
        normalized_to_gazebo_velocity((2.0, 0.0, 0.0, 0.0), **kwargs)
    with pytest.raises(ValueError, match='positive'):
        normalized_to_gazebo_velocity(
            (0.0, 0.0, 0.0, 0.0),
            **{**kwargs, 'surge_speed_mps': 0.0},
        )


def test_surge_stays_on_gazebo_model_forward_axis_without_sway():
    velocity = normalized_to_gazebo_velocity(
        (0.2, 0.0, 0.0, 0.0),
        surge_speed_mps=0.15,
        heave_speed_mps=0.05,
        yaw_rate_dps=4.5,
        surge_cmd=0.2,
        heave_cmd=0.2,
        yaw_cmd=0.2,
    )
    assert velocity == pytest.approx((0.15, 0.0, 0.0, 0.0))
