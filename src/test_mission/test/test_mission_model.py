import pytest

from test_mission.mission_model import (
    DEFAULT_STEPS_JSON,
    Calibration,
    build_mission_steps,
    calculate_duration,
    validate_hardware_time_scale,
)


def test_distance_angle_duration_calculations():
    calibration = Calibration()
    assert calculate_duration("surge", calibration, distance_m=3.0) == pytest.approx(20.0)
    assert calculate_duration("heave", calibration, distance_m=1.0) == pytest.approx(20.0)
    assert calculate_duration("yaw", calibration, angle_deg=90.0) == pytest.approx(20.0)
    assert calculate_duration(
        "surge", calibration, distance_m=3.5, duration_s=2.25
    ) == pytest.approx(2.25)


def test_default_step_list_order_commands_and_durations():
    steps = build_mission_steps(DEFAULT_STEPS_JSON, Calibration())
    assert [step.name for step in steps] == [
        "dive_to_1m", "forward_1", "turn_right_1", "forward_2",
        "turn_right_2", "forward_3", "turn_left", "forward_4", "surface",
    ]
    assert steps[0].command == (0.0, 0.0, -0.2, 0.0)
    assert steps[2].command == (0.0, 0.0, 0.0, -0.2)
    forward_steps = [step for step in steps if step.name.startswith("forward_")]
    assert len(forward_steps) == 4
    assert all(step.command == (0.2, 0.0, 0.0, 0.0) for step in forward_steps)
    assert all(step.duration_s == pytest.approx(20.0) for step in steps)
    assert sum(step.duration_s for step in steps) == pytest.approx(180.0)


def test_explicit_step_duration_and_command_clamping():
    steps = build_mission_steps(
        '[{"name":"override","type":"surge","command":[2,0,0,0],'
        '"duration_s":2.5,"distance_m":20}]',
        Calibration(),
    )
    assert steps[0].duration_s == 2.5
    assert steps[0].command == (1.0, 0.0, 0.0, 0.0)


def test_rejects_invalid_step_data():
    with pytest.raises(ValueError, match="unique"):
        build_mission_steps(
            '[{"name":"same","type":"stop","command":[0,0,0,0]},'
            '{"name":"same","type":"stop","command":[0,0,0,0]}]',
            Calibration(),
        )
    with pytest.raises(ValueError, match="contain surge"):
        build_mission_steps(
            '[{"name":"bad","type":"surge","command":[1,0],"distance_m":1}]',
            Calibration(),
        )


def test_hardware_mode_rejects_accelerated_time_scale():
    with pytest.raises(ValueError, match="must remain 1.0"):
        validate_hardware_time_scale(
            dry_run=False,
            manage_control_layer=True,
            time_scale=2.0,
        )
    validate_hardware_time_scale(
        dry_run=False,
        manage_control_layer=False,
        time_scale=2.0,
    )
    validate_hardware_time_scale(
        dry_run=True,
        manage_control_layer=True,
        time_scale=2.0,
    )
