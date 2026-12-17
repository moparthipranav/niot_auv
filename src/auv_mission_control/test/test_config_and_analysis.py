import copy
from pathlib import Path

import pytest

from auv_mission_control import analysis, config_tools

SRC = Path(__file__).resolve().parents[2]
PATHS = {
    "mission_config": SRC / "auv_mission_planner" / "mission_config.yaml",
    "guidance": SRC / "auv_guidance" / "config" / "guidance_params.yaml",
}


@pytest.fixture
def defaults():
    return config_tools.load_defaults(PATHS)


def objectives(cfg):
    return config_tools.planner_section(cfg["mission_config"])["objectives"]


def check(cfg):
    return config_tools.validate(cfg["mission_config"], cfg["guidance"], cfg["launch"])


def test_installed_config_has_no_errors(defaults):
    assert check(defaults)["errors"] == []


@pytest.mark.parametrize("speed", [21.06, 0.0, -0.1, "fast"])
def test_drop_speed_typo_is_an_error(defaults, speed):
    cfg = copy.deepcopy(defaults)
    cfg["guidance"]["guidance_servo_server"]["ros__parameters"]["drop"]["max_speed_mps"] = speed
    assert "guidance drop.max_speed_mps must be between 0 and 0.3 m/s" in check(cfg)["errors"]


def test_waypoint_outside_arena_and_too_deep_are_errors(defaults):
    objectives(defaults)[0]["waypoint"]["x"] = 40.0
    objectives(defaults)[1]["waypoint"]["z"] = 9.0
    errors = check(defaults)["errors"]
    assert any("outside the arena" in e for e in errors)
    assert any("deeper than arena.safe_max_depth_m" in e for e in errors)


def test_duplicate_ids_bad_type_and_missing_payload_action(defaults):
    objs = objectives(defaults)
    objs[1]["id"] = objs[0]["id"]
    objs[2]["type"] = "SHARK"
    objs[3]["payload"]["action_type"] = "NONE"
    errors = check(defaults)["errors"]
    assert any("used twice" in e for e in errors)
    assert any("type must be one of" in e for e in errors)
    assert any("action_type is NONE" in e for e in errors)


def test_switched_off_objectives_are_left_out_and_not_checked(defaults):
    objs = objectives(defaults)
    objs[0]["enabled"] = False
    objs[0]["waypoint"]["x"] = 99.0  # would be an error if it were on
    assert check(defaults)["errors"] == []
    prepared = config_tools.prepare_mission_config(defaults["mission_config"])
    ids = [o["id"] for o in config_tools.planner_section(prepared)["objectives"]]
    assert objs[0]["id"] not in ids and len(ids) == len(objs) - 1
    assert all("enabled" not in o for o in config_tools.planner_section(prepared)["objectives"])


def test_pool_layout_is_left_out_of_the_planner_file(defaults):
    params = config_tools.planner_section(defaults["mission_config"])
    params["pool_layout"] = {"length_ahead_m": 4.0, "width_across_m": 3.0, "start_position": "middle of an edge"}
    assert check(defaults)["errors"] == []
    prepared = config_tools.prepare_mission_config(defaults["mission_config"])
    assert "pool_layout" not in config_tools.planner_section(prepared)
    assert "pool_layout" in params  # the profile keeps it


def test_abort_boundary_must_leave_room_around_the_start(defaults):
    arena = config_tools.planner_section(defaults["mission_config"])["arena"]
    arena["min_x_m"] = -0.05
    assert any("only 0.05 m from the start point" in w for w in check(defaults)["warnings"])
    arena["min_x_m"] = 0.5
    assert any("start point (0, 0) is outside" in e for e in check(defaults)["errors"])


def test_nothing_switched_on_is_an_error(defaults):
    for obj in objectives(defaults):
        obj["enabled"] = False
    assert "No objective is switched on" in check(defaults)["errors"]


def test_single_task_needs_an_enabled_objective(defaults):
    defaults["launch"].update(mode="task", objective_id="nope")
    assert any("Single-task mode" in e for e in check(defaults)["errors"])
    defaults["launch"]["objective_id"] = objectives(defaults)[2]["id"]
    assert check(defaults)["errors"] == []


def test_full_launch_command_waits_for_start(tmp_path):
    cmd = config_tools.launch_command({"mode": "full", "inference_host": "192.168.20.2"},
                                      tmp_path / "m.yaml", tmp_path / "g.yaml")
    assert cmd[:4] == ["ros2", "launch", "auv_mission_planner", "auv_full.launch.py"]
    assert "wait_for_start:=true" in cmd
    assert f"mission_config:={tmp_path / 'm.yaml'}" in cmd
    assert f"guidance_config:={tmp_path / 'g.yaml'}" in cmd
    assert "inference_host:=192.168.20.2" in cmd
    assert "use_remote_yolo:=true" in cmd


def test_task_launch_command(tmp_path):
    cmd = config_tools.launch_command({"mode": "task", "objective_id": "marker_bin_drop", "skip_transit": True},
                                      tmp_path / "m.yaml", tmp_path / "g.yaml")
    assert cmd[3] == "auv_task_test.launch.py"
    assert "objective_id:=marker_bin_drop" in cmd and "skip_transit:=true" in cmd


def test_empty_launch_setting_is_left_out(tmp_path):
    cmd = config_tools.launch_command({"mode": "task", "objective_id": "marker_bin_drop", "front_camera": ""},
                                      tmp_path / "m.yaml", tmp_path / "g.yaml")
    assert not any(arg.startswith("front_camera:=") for arg in cmd)
    assert all(not arg.endswith(":=") for arg in cmd)


def test_empty_camera_is_an_error_only_when_a_step_uses_it(defaults):
    defaults["launch"].update(front_camera="", mode="task", objective_id="marker_bin_drop")
    assert check(defaults)["errors"] == []  # the bin drop uses the bottom camera
    buoy = next(o for o in objectives(defaults) if o.get("type") == "BUOY")
    defaults["launch"]["objective_id"] = buoy["id"]
    errors = check(defaults)["errors"]
    assert any("front camera device (front_camera) is empty" in e and buoy["id"] in e for e in errors)
    buoy["camera"] = "bottom"
    assert check(defaults)["errors"] == []
    defaults["launch"].update(launch_vision=False, down_camera="")
    assert check(defaults)["errors"] == []


def test_required_cameras_follow_the_mode(defaults):
    launch = dict(defaults["launch"], mode="task", objective_id="marker_bin_drop")
    assert set(config_tools.required_camera_paths(defaults["mission_config"], launch)) == {"bottom"}
    launch["mode"] = "full"
    assert set(config_tools.required_camera_paths(defaults["mission_config"], launch)) == {"front", "bottom"}


def status(stage, results, started=True, abort=""):
    return {"active_stage": stage, "mission_started": started, "abort_reason": abort,
            "objectives": [{"id": k, "type": "PATH", "result": v} for k, v in results.items()]}


def make_run():
    t = 1000.0
    records = []

    def add(dt, topic, data):
        nonlocal t
        t += dt
        records.append({"t": t, "topic": topic, "data": data})

    add(0, "event", {"kind": "launch", "text": "Nodes launched"})
    add(1, "status", status("WAIT_START_COMMAND", {"a": "PENDING", "b": "PENDING"}, started=False))
    add(1, "dvl", True)
    add(1, "status", status("a:TRANSIT", {"a": "RUNNING", "b": "PENDING"}))
    for i in range(10):
        add(1, "odom", {"x": float(i), "y": 0.0, "z": 1.0, "yaw": 0.0})
    add(0, "dvl", False)
    add(3, "dvl", True)
    add(0, "detections", [{"class": "gate", "conf": 0.8, "camera": "front"}])
    add(1, "status", status("b:SEARCH", {"a": "SUCCESS", "b": "RUNNING"}))
    add(5, "status", status("OCTAGON_SURFACE", {"a": "SUCCESS", "b": "TIMED_OUT"}))
    add(4, "status", status("MISSION_COMPLETE", {"a": "SUCCESS", "b": "TIMED_OUT"}))
    return records


def test_summary_of_a_completed_run():
    summary = analysis.summarize(make_run(), meta={"run_id": "r"})
    assert summary["verdict"] == {"level": "warn", "text": "Mission complete: 1 of 2 objectives succeeded"}
    assert [s["stage"] for s in summary["stages"]] == [
        "WAIT_START_COMMAND", "a:TRANSIT", "b:SEARCH", "OCTAGON_SURFACE", "MISSION_COMPLETE"]
    a, b = summary["objectives"]
    assert a["result"] == "SUCCESS" and a["time_sec"] == pytest.approx(14.0)
    assert b["result"] == "TIMED_OUT" and b["stages"] == ["SEARCH"]
    assert summary["distance_m"] == pytest.approx(9.0)
    assert summary["max_depth_m"] == 1.0
    assert summary["dvl_lost_count"] == 1 and summary["dvl_lost_sec"] == pytest.approx(3.0)
    assert summary["mission_duration_sec"] == pytest.approx(23.0)
    assert summary["detections"][0]["class"] == "gate"
    kinds = [e["kind"] for e in summary["events"]]
    assert "start" in kinds and "launch" in kinds and kinds.count("dvl") == 2


def test_aborted_and_never_started_verdicts():
    records = make_run()[:5] + [{"t": 2000.0, "topic": "status",
                                 "data": status("SAFETY_SURFACE_COMPLETE", {"a": "ABORTED"}, abort="OPERATOR_ABORT")}]
    assert analysis.summarize(records)["verdict"]["text"] == "Aborted: OPERATOR_ABORT; safety surface completed"
    waiting = make_run()[:2]
    assert analysis.summarize(waiting)["verdict"]["text"].startswith("Mission never started")


def test_truncated_line_is_skipped(tmp_path):
    path = tmp_path / "telemetry.jsonl"
    path.write_text('{"t": 1, "topic": "dvl", "data": true}\n{"t": 2, "topic": "dv')
    assert analysis.read_records(path) == [{"t": 1, "topic": "dvl", "data": True}]


def test_log_problems_are_deduplicated(tmp_path):
    log = tmp_path / "launch.log"
    log.write_text("[INFO] [1.0] [a]: fine\n[WARN] [2.0] [a]: low\n[WARN] [3.0] [a]: low\n[ERROR] [4.0] [b]: bad\n")
    assert analysis.problem_lines(log) == ["[WARN] [2.0] [a]: low", "[ERROR] [4.0] [b]: bad"]


def test_shutdown_noise_is_not_reported(tmp_path):
    log = tmp_path / "launch.log"
    log.write_text("[ERROR] [1.0] [a]: real\n[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n"
                   "[a-1] Traceback (most recent call last):\n[a-1] KeyboardInterrupt\n"
                   "[ERROR] [a-1]: process has died [pid 1, exit code -2]\n")
    assert analysis.problem_lines(log) == [
        "[ERROR] [1.0] [a]: real", "(2 messages printed while the nodes were being stopped are not shown)"]


def as_browser_sends(value):
    """JSON from a browser has no 30.0: whole-number floats arrive as ints."""
    if isinstance(value, dict):
        return {k: as_browser_sends(v) for k, v in value.items()}
    if isinstance(value, list):
        return [as_browser_sends(v) for v in value]
    if isinstance(value, float) and value.is_integer():
        return int(value)
    return value


def test_number_types_are_restored_from_the_installed_files(defaults):
    sent = as_browser_sends(defaults)
    params = sent["guidance"]["guidance_servo_server"]["ros__parameters"]
    assert params["loop_rate_hz"] == 30 and isinstance(params["loop_rate_hz"], int)
    fixed, problems = config_tools.match_types(sent["guidance"], defaults["guidance"])
    assert fixed == defaults["guidance"] and problems == []
    assert isinstance(fixed["guidance_servo_server"]["ros__parameters"]["loop_rate_hz"], float)
    mission, _ = config_tools.match_types(sent["mission_config"], defaults["mission_config"])
    assert mission == defaults["mission_config"]
    assert isinstance(config_tools.planner_section(mission)["objectives"][0]["waypoint"]["x"], float)


def test_whole_numbers_stay_whole():
    fixed, problems = config_tools.match_types({"n": 5.0, "m": 5.5}, {"n": 3, "m": 3})
    assert fixed == {"n": 5, "m": 5.5} and isinstance(fixed["n"], int)
    assert problems == ["m must be a whole number"]
