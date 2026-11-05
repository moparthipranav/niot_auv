import time

import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Float32, String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from test_mission.mission_sequencer_node import MissionSequencerNode  # noqa: E402


LONG_SURGE_STEP = (
    '[{"name":"long_surge","type":"surge","command":[0.4,0,0,0],'
    '"duration_s":3.0}]'
)


class RecordingPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


def _wait_for(executor, predicate, timeout_s=2.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        executor.spin_once(timeout_sec=0.01)
    return predicate()


def _new_test_runtime():
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    overrides = [
        Parameter("dry_run", value=True),
        Parameter("rate_hz", value=50.0),
        Parameter("start_delay_s", value=0.0),
        Parameter("settle_s", value=0.0),
        Parameter("time_scale", value=20.0),
        Parameter("max_total_runtime_s", value=30.0),
        Parameter("steps_json", value=LONG_SURGE_STEP),
    ]
    mission = MissionSequencerNode(parameter_overrides=overrides)
    probe = Node("mission_sequencer_test_probe")
    commands = []
    states = []
    probe.create_subscription(
        Twist, "/cmd_vel_dry", lambda message: commands.append(message), 20
    )
    probe.create_subscription(
        String, "/mission_sequencer_node/state", lambda message: states.append(message.data), 20
    )
    depth_pub = probe.create_publisher(Float32, "/sensors/depth", 10)
    start_client = probe.create_client(Trigger, "/mission_sequencer_node/start")
    abort_client = probe.create_client(Trigger, "/mission_sequencer_node/abort")
    executor = SingleThreadedExecutor()
    executor.add_node(mission)
    executor.add_node(probe)
    assert _wait_for(executor, start_client.service_is_ready)
    return mission, probe, executor, commands, states, depth_pub, start_client, abort_client


def _cleanup(mission, probe, executor):
    executor.shutdown(timeout_sec=1.0)
    mission.destroy_node()
    probe.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _call(executor, client):
    future = client.call_async(Trigger.Request())
    assert _wait_for(executor, future.done)
    return future.result()


def test_depth_limit_aborts_and_surfaces():
    runtime = _new_test_runtime()
    mission, probe, executor, commands, states, depth_pub, start, _abort = runtime
    try:
        assert _call(executor, start).success
        depth_pub.publish(Float32(data=2.0))
        assert _wait_for(
            executor, lambda: "ABORTED_SURFACED" in states, timeout_s=3.0
        )
        assert any(message.linear.z > 0.0 for message in commands)
        assert commands[-1].linear.x == 0.0
        assert commands[-1].linear.z == 0.0
    finally:
        _cleanup(mission, probe, executor)


def test_abort_service_stops_mid_step_and_surfaces():
    runtime = _new_test_runtime()
    mission, probe, executor, commands, states, depth_pub, start, abort = runtime
    try:
        depth_pub.publish(Float32(data=0.8))
        assert _call(executor, start).success
        assert _wait_for(
            executor,
            lambda: any(message.linear.x > 0.0 for message in commands),
        )
        response = _call(executor, abort)
        assert response.success
        assert _wait_for(
            executor, lambda: "ABORTED_SURFACED" in states, timeout_s=1.0
        )
        assert any(
            message.linear.x == 0.0 and message.linear.z == 0.0
            for message in commands
        )
        assert any(message.linear.z > 0.0 for message in commands)
    finally:
        _cleanup(mission, probe, executor)


def test_node_shutdown_publishes_multiple_neutral_commands():
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    node = MissionSequencerNode(parameter_overrides=[
        Parameter("dry_run", value=True),
    ])
    recorder = RecordingPublisher()
    node.command_pub = recorder
    node.destroy_node()
    try:
        assert len(recorder.messages) >= 3
        assert all(
            message.linear.x == message.linear.y == message.linear.z
            == message.angular.z == 0.0
            for message in recorder.messages
        )
    finally:
        if rclpy.ok():
            rclpy.shutdown()
