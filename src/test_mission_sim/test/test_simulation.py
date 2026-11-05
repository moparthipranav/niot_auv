from test_mission_sim.run_sim_test import run_simulation


def test_complete_mission_passes_simulation_checker(tmp_path):
    run, failures = run_simulation(
        scenario="success",
        output_path=tmp_path / "mission.png",
    )
    assert failures == []
    assert run.vehicle.state.depth_m <= 0.1
    assert (tmp_path / "mission.png").is_file()


def test_depth_limit_aborts_and_surfaces(tmp_path):
    run, failures = run_simulation(
        scenario="depth_limit",
        safety_limit_m=0.45,
        output_path=tmp_path / "depth_abort.png",
    )
    assert failures == []
    assert run.aborted
    assert run.abort_zero_observed
    assert run.vehicle.state.depth_m <= 0.1


def test_abort_service_mid_step_surfaces(tmp_path):
    run, failures = run_simulation(
        scenario="abort_mid_step",
        output_path=tmp_path / "service_abort.png",
    )
    assert failures == []
    assert run.aborted
    assert run.vehicle.state.depth_m <= 0.1
