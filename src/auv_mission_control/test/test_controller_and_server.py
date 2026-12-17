"""Controller and HTTP API, with a stand-in for `ros2 launch` and for the ROS node."""
import http.client
import json
import subprocess
import sys
import threading
import time
from collections import deque
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from auv_mission_control import config_tools
from auv_mission_control.analysis import read_records
from auv_mission_control.controller import ControllerError, MissionController
from auv_mission_control.ros_link import Recorder
from auv_mission_control.server import make_handler
from auv_mission_control.video import VideoRecorder

SRC = Path(__file__).resolve().parents[2]
PATHS = {
    "mission_config": SRC / "auv_mission_planner" / "mission_config.yaml",
    "guidance": SRC / "auv_guidance" / "config" / "guidance_params.yaml",
}
# Stands in for `ros2 launch`: logs, then exits cleanly on Ctrl-C like the real launch.
FAKE_LAUNCH = """
import signal, sys, time
signal.signal(signal.SIGINT, lambda *a: (print('[INFO] [launch]: shutting down', flush=True), sys.exit(0)))
print('[INFO] [launch]: all nodes started', flush=True)
print('[WARN] [jetson_pi_bridge]: No telemetry received from the Pi yet', flush=True)
while True:
    time.sleep(0.05)
"""


def wait_for(condition, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.05)


class Logger:
    def error(self, *a, **k):
        print(*a)

    warn = info = error


class FakeNode:
    def __init__(self):
        self.recorder = Recorder()
        self.track = deque()
        self.commands = []
        self.status = None
        self.odom = None  # (x, y) the Pi reports, or None for no odometry
        self.zero_works = True  # False: a Pi daemon without reset_origin
        self.resets = 0
        self.video = VideoRecorder()

    def start_video(self, run_dir, fps):
        self.video.start(run_dir, fps)

    def stop_video(self):
        return self.video.stop()

    def live(self):
        live = {"status": {"data": dict(self.status), "age": 0.1}} if self.status else {}
        if self.odom is not None:
            live["odom"] = {"data": {"x": self.odom[0], "y": self.odom[1], "z": 0.0}, "age": 0.1}
        return live

    def reset_origin(self, repeats=3):
        self.resets += 1
        if self.zero_works and self.odom is not None:
            self.odom = (0.0, 0.0)

    def send_command(self, command, repeats=5):
        self.commands.append(command)

    def reset_track(self):
        self.track.clear()

    def want_camera(self, name):
        return None

    def get_logger(self):
        return Logger()


@pytest.fixture
def setup(tmp_path):
    node = FakeNode()
    launched = []

    def popen(cmd, **kwargs):
        launched.append(cmd)
        return subprocess.Popen([sys.executable, "-c", FAKE_LAUNCH], **kwargs)

    controller = MissionController(node, tmp_path / "data", lambda: config_tools.load_defaults(PATHS),
                                   popen=popen, reachable=lambda host, port: None)
    yield controller, node, launched
    controller.stop()
    wait_for(lambda: not controller.running(), timeout=30)


def test_errors_block_the_launch(setup):
    controller, _, launched = setup
    cfg = controller.defaults()
    config_tools.planner_section(cfg["mission_config"])["objectives"][0]["waypoint"]["x"] = 99.0
    with pytest.raises(ControllerError) as error:
        controller.launch(cfg)
    assert any("outside the arena" in e for e in error.value.details["errors"])
    assert launched == []


def test_full_run_from_launch_to_results(setup):
    controller, node, launched = setup
    cfg = controller.defaults()
    cfg["launch"]["auto_stop_after_sec"] = 0.5
    objs = config_tools.planner_section(cfg["mission_config"])["objectives"]
    objs[0]["enabled"] = False
    meta = controller.launch(dict(cfg, profile_name="pool", notes="first try"))
    run_dir = controller.runs_dir / meta["run_id"]
    assert "wait_for_start:=true" in launched[0]
    written = config_tools.load_yaml(run_dir / "mission_config.yaml")
    assert [o["id"] for o in config_tools.planner_section(written)["objectives"]] == [o["id"] for o in objs[1:]]
    with pytest.raises(ControllerError):
        controller.launch(cfg)  # only one run at a time

    node.status = {"active_stage": "WAIT_START_COMMAND", "mission_started": False, "objectives": []}
    controller.start(0.2)
    with pytest.raises(ControllerError):
        controller.start(0.2)  # a countdown is already running
    wait_for(lambda: "start" in node.commands)
    node.status.update(start_requested=True, mission_started=True, active_stage="gate_pass:TRANSIT")
    node.recorder.write("status", node.status, force=True)
    controller.abort()
    wait_for(lambda: "abort" in node.commands)
    node.status.update(abort_reason="OPERATOR_ABORT", active_stage="SAFETY_SURFACE_COMPLETE")
    node.recorder.write("status", node.status, force=True)

    # The mission ended: the nodes stop by themselves and the results are written
    wait_for(lambda: (run_dir / "summary.json").exists(), timeout=40)
    assert not controller.running()
    summary = controller.get_run(meta["run_id"])
    assert summary["verdict"]["text"] == "Aborted: OPERATOR_ABORT; safety surface completed"
    assert summary["meta"]["start_command_at"] and summary["meta"]["abort_command_at"]
    assert summary["meta"]["exit_code"] == 0
    assert any("No telemetry received" in line for line in summary["log_problems"])
    texts = [r["data"]["text"] for r in read_records(run_dir / "telemetry.jsonl") if r["topic"] == "event"]
    assert texts[0].startswith("Nodes launched") and "Start command sent" in texts
    assert any(t.startswith("Automatic stop") for t in texts) and texts[-1] == "Nodes exited (code 0)"
    runs = controller.list_runs()
    assert runs[0]["run_id"] == meta["run_id"] and runs[0]["notes"] == "first try"
    assert controller.run_config(meta["run_id"])["launch"]["auto_stop_after_sec"] == 0.5


def test_run_files_keep_ros_parameter_types(setup):
    from test_config_and_analysis import as_browser_sends

    controller, _, _ = setup
    meta = controller.launch(as_browser_sends(controller.defaults()))
    run_dir = controller.runs_dir / meta["run_id"]
    guidance = config_tools.load_yaml(run_dir / "guidance_params.yaml")
    assert guidance == config_tools.load_yaml(PATHS["guidance"])
    assert isinstance(guidance["guidance_servo_server"]["ros__parameters"]["loop_rate_hz"], float)


def test_run_keeps_the_pool_layout_for_results(setup):
    controller, _, _ = setup
    cfg = controller.defaults()
    layout = {"length_ahead_m": 4.0, "width_across_m": 3.0, "start_position": "middle of an edge"}
    config_tools.planner_section(cfg["mission_config"])["pool_layout"] = layout
    meta = controller.launch(cfg)
    written = config_tools.load_yaml(controller.runs_dir / meta["run_id"] / "mission_config.yaml")
    assert "pool_layout" not in config_tools.planner_section(written)  # the planner never sees it
    assert config_tools.planner_section(controller.run_config(meta["run_id"])["mission_config"])["pool_layout"] == layout


def test_cancelled_countdown_sends_no_start(setup):
    controller, node, _ = setup
    controller.launch(controller.defaults())
    controller.start(0.5)
    controller.cancel_start()
    time.sleep(1.0)
    assert "start" not in node.commands
    assert controller.state()["countdown"] is None


def events(controller):
    path = controller.runs_dir / controller.state()["run"]["run_id"] / "telemetry.jsonl"
    return [r["data"]["text"] for r in read_records(path) if r["topic"] == "event"]


def test_position_is_zeroed_when_the_countdown_ends(setup):
    controller, node, _ = setup
    node.odom = (10.0, 14.0)  # e.g. --fake-odom, far outside the pool
    controller.launch(controller.defaults())
    controller.start(0.1)
    wait_for(lambda: "start" in node.commands)
    assert node.resets == 1 and node.odom == (0.0, 0.0)
    assert "The Pi reports position (0, 0)" in events(controller)


def test_start_is_cancelled_if_the_pi_cannot_zero_and_is_outside(setup):
    controller, node, _ = setup
    node.odom, node.zero_works = (50.0, 50.0), False
    controller.launch(controller.defaults())
    controller.start(0.1)
    wait_for(lambda: controller.state()["countdown"] is None, timeout=10)
    time.sleep(0.3)
    assert "start" not in node.commands
    assert any(t.startswith("Start cancelled: the Pi did not zero") for t in events(controller))


def test_start_without_zeroing_refuses_a_position_outside(setup):
    controller, node, _ = setup
    node.odom = (50.0, 50.0)
    controller.launch(controller.defaults())
    checks = {c["id"]: c for c in controller.preflight(run=controller.state()["run"])}
    assert checks["position"]["level"] == "fail"
    with pytest.raises(ControllerError, match="would abort at once"):
        controller.start(0, zero_position=False)
    node.odom = (0.0, 0.0)
    checks = {c["id"]: c for c in controller.preflight(run=controller.state()["run"])}
    assert checks["position"]["level"] == "ok"
    controller.start(0, zero_position=False)
    wait_for(lambda: "start" in node.commands)
    assert node.resets == 0


def test_zero_position_needs_running_nodes_and_no_start(setup):
    controller, node, _ = setup
    with pytest.raises(ControllerError, match="Launch the nodes first"):
        controller.zero_position()
    controller.launch(controller.defaults())
    controller.zero_position()
    assert node.resets == 1
    node.status = {"mission_started": True}
    with pytest.raises(ControllerError, match="has started"):
        controller.zero_position()


def test_start_needs_running_nodes(setup):
    controller, _, _ = setup
    with pytest.raises(ControllerError, match="Launch the nodes first"):
        controller.start(0)


def test_profiles_and_bad_names(setup):
    controller, _, _ = setup
    cfg = controller.defaults()
    controller.save_profile("pool_day-1", cfg)
    assert [p["name"] for p in controller.list_profiles()] == ["pool_day-1"]
    assert controller.get_profile("pool_day-1")["launch"]["mode"] == "full"
    for bad in ("../x", "a b", ""):
        with pytest.raises(ControllerError):
            controller.save_profile(bad, cfg)
    with pytest.raises(ControllerError):
        controller.get_run("../../etc")


@pytest.fixture
def api(setup):
    controller, node, _ = setup
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(controller))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def request(method, path, body=None):
        conn = http.client.HTTPConnection("127.0.0.1", server.server_address[1], timeout=10)
        conn.request(method, path, body=None if body is None else json.dumps(body),
                     headers={"Content-Type": "application/json"})
        response = conn.getresponse()
        data = response.read()
        conn.close()
        return response.status, data

    yield request
    server.shutdown()
    server.server_close()


def test_page_and_api(api):
    status, page = api("GET", "/")
    assert status == 200 and b"AUV Mission Control" in page
    assert api("GET", "/app.js")[0] == 200
    status, defaults = api("GET", "/api/defaults")
    defaults = json.loads(defaults)
    assert status == 200 and defaults["launch"]["mode"] == "full"
    status, checks = api("POST", "/api/validate", defaults)
    assert status == 200 and json.loads(checks)["errors"] == []
    status, state = api("GET", "/api/state")
    state = json.loads(state)
    assert state["process"]["running"] is False
    assert {c["id"] for c in state["preflight"]} >= {"nodes", "pi", "odom", "planner"}
    assert api("PUT", "/api/profiles/test", defaults)[0] == 200
    assert json.loads(api("GET", "/api/profiles")[1])["profiles"][0]["name"] == "test"
    status, parsed = api("POST", "/api/yaml/parse", {"text": "a: 1\nb: [1, 2]"})
    assert json.loads(parsed)["data"] == {"a": 1, "b": [1, 2]}
    assert api("POST", "/api/yaml/parse", {"text": "a: [1"})[0] == 400
    assert api("POST", "/api/start", {"delay_sec": 0})[0] == 409


def test_files_outside_the_page_are_not_served(api):
    for path in ("/../server.py", "/%2e%2e/server.py", "/api/runs/..%2f..%2fetc/files/run.json",
                 "/api/runs/20250101-000000_full/files/../../x"):
        assert api("GET", path)[0] == 404, path


def test_a_run_records_the_detection_video(setup):
    import numpy as np

    controller, node, _ = setup
    cfg = controller.defaults()
    cfg["launch"].update(record_video=True, video_fps=5)
    meta = controller.launch(cfg)
    assert node.video.active
    t = time.time()
    for i in range(3):
        node.video.add(np.zeros((48, 64, 3), dtype=np.uint8), {"t": t + i * 0.2, "run_t": i * 0.2})
    wait_for(lambda: (controller.state()["video"] or {}).get("frames_written", 0) >= 3)
    controller.stop()
    run_dir = controller.runs_dir / meta["run_id"]
    wait_for(lambda: (run_dir / "summary.json").exists(), timeout=40)
    assert not node.video.active
    run = controller.get_run(meta["run_id"])
    assert run["video"]["frames"] == 3 and run["video"]["fps"] == 5.0
    assert controller.run_file(meta["run_id"], run["video"]["file"]).exists()
    assert controller.run_file(meta["run_id"], "video_frames.jsonl").exists()
    assert [r for r in controller.list_runs() if r["run_id"] == meta["run_id"]][0]["video"] is True
    events = [e["text"] for e in run["events"]]
    assert any("Detection video saved" in e for e in events)


def test_video_settings_are_checked(setup):
    controller, _, _ = setup
    cfg = controller.defaults()
    cfg["launch"].update(record_video=True, video_fps=0.0)
    assert any("between 1 and 30" in e for e in controller.check_config(cfg)["errors"])
    cfg["launch"].update(video_fps=10.0, use_remote_yolo=False, launch_yolo=False)
    assert any("no YOLO" in w for w in controller.check_config(cfg)["warnings"])
    checks = {c["id"]: c for c in controller.hardware_checks(cfg)}
    assert checks["video"]["level"] in ("ok", "warn")


def test_run_files_are_streamed_with_ranges(setup):
    controller, _, _ = setup
    run_dir = controller.runs_dir / "20260101-000000_full"
    run_dir.mkdir(parents=True)
    (run_dir / "run.json").write_text("{}")
    body = bytes(range(256)) * 40
    (run_dir / "detection_video.mp4").write_bytes(body)
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(controller))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        def get(path, headers=None):
            conn = http.client.HTTPConnection("127.0.0.1", server.server_address[1], timeout=10)
            conn.request("GET", path, headers=headers or {})
            response = conn.getresponse()
            data = response.read()
            conn.close()
            return response, data

        url = "/api/runs/20260101-000000_full/files/detection_video.mp4"
        response, data = get(url)
        assert response.status == 200 and data == body
        assert response.getheader("Content-Type") == "video/mp4"
        assert "attachment" in response.getheader("Content-Disposition")
        response, data = get(url + "?inline=1", {"Range": "bytes=100-199"})
        assert response.status == 206 and data == body[100:200]
        assert response.getheader("Content-Range") == f"bytes 100-199/{len(body)}"
        assert response.getheader("Content-Disposition") is None
        response, data = get(url, {"Range": "bytes=-10"})
        assert response.status == 206 and data == body[-10:]
        response, data = get(url, {"Range": "bytes=9000-"})
        assert response.status == 206 and data == body[9000:]
        assert get(url, {"Range": "bytes=99999-"})[0].status == 416
    finally:
        server.shutdown()
        server.server_close()


# Stands in for `ros2 launch` with one node: launch passes Ctrl+C on to the node, as the real one does
LAUNCH_WITH_NODE = """
import signal, subprocess, sys, time
node = subprocess.Popen([sys.executable, '-c', '''
import signal, sys, time
def interrupted(*a):
    open(sys.argv[1], 'a').write('INT\\\\n')
signal.signal(signal.SIGINT, interrupted)
while True:
    time.sleep(0.05)
''', sys.argv[1]])
def stop(*a):
    time.sleep(0.3)  # the real launch takes a moment before passing Ctrl+C on
    node.send_signal(signal.SIGINT)
    time.sleep(0.5)  # the node cleans up; a second Ctrl+C would arrive now
    node.kill()
    sys.exit(0)
signal.signal(signal.SIGINT, stop)
while True:
    time.sleep(0.05)
"""


def test_stop_sends_ctrl_c_to_each_node_only_once(tmp_path):
    received = tmp_path / "node_signals"

    def popen(cmd, **kwargs):
        return subprocess.Popen([sys.executable, "-c", LAUNCH_WITH_NODE, str(received)], **kwargs)

    controller = MissionController(FakeNode(), tmp_path / "data", lambda: config_tools.load_defaults(PATHS),
                                   popen=popen, reachable=lambda host, port: None)
    controller.launch(controller.defaults())
    time.sleep(1.0)  # both processes running
    controller.stop()
    wait_for(lambda: not controller.running(), timeout=30)
    assert received.read_text().split() == ["INT"]
