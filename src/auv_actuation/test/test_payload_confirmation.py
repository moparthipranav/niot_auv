"""Payload success must depend on the Pi echoing the gripper PWM."""
import threading
import time

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool, Int32, Int32MultiArray

from auv_interfaces.action import ExecutePayload
from auv_interfaces.msg import ControlStatus
from payload_action_server import PayloadActionServer


def wait_for(condition, timeout_sec=10.0):
    deadline = time.monotonic() + timeout_sec
    while not condition():
        assert time.monotonic() < deadline, "timed out waiting for condition"
        time.sleep(0.01)


class FakePi:
    """Echo gripper commands like the Pi telemetry, after losing the first packets."""

    def __init__(self, lost_packets):
        self.lost_packets = lost_packets
        self.commands = []  # (time, PWM) of every gripper command
        self.node = rclpy.create_node("fake_pi")
        self.pwm_pub = self.node.create_publisher(Int32MultiArray, "/thrusters/pwm", 10)
        self.status_pub = self.node.create_publisher(ControlStatus, "/control/status", 10)
        self.arm_pub = self.node.create_publisher(Bool, "/payload/enable", 10)
        self.node.create_subscription(Int32, "/gripper/pwm", self._gripper_cb, 10)
        self.node.create_timer(0.05, self._heartbeat)

    def _gripper_cb(self, msg):
        self.commands.append((time.monotonic(), msg.data))
        if self.lost_packets > 0:
            self.lost_packets -= 1
            return
        self.pwm_pub.publish(Int32MultiArray(data=[1500] * 6 + [msg.data]))

    def _heartbeat(self):
        self.status_pub.publish(ControlStatus(enabled=True))
        self.arm_pub.publish(Bool(data=True))


def run_drop(lost_packets, open_sec=0.0, hold_timeout_sec=8.0, pi_out=None):
    rclpy.init(domain_id=87)
    server = PayloadActionServer()
    pi = FakePi(lost_packets)
    if pi_out is not None:
        pi_out.append(pi)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server)
    executor.add_node(pi.node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        client = ActionClient(pi.node, ExecutePayload, "/payload/execute")
        assert client.wait_for_server(timeout_sec=5.0)
        accepted = client.send_goal_async(
            ExecutePayload.Goal(action_type="DROP_MARKER", hold_timeout_sec=hold_timeout_sec, open_sec=open_sec)
        )
        wait_for(accepted.done)
        result = accepted.result().get_result_async()
        wait_for(result.done)
        return result.result().result, server._marker_drops_done
    finally:
        executor.shutdown(timeout_sec=2.0)
        thread.join(timeout=2.0)
        server.destroy_node()
        pi.node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    "lost_packets, success, drops",
    [(0, True, 1), (3, True, 1), (10_000, False, 0)],
)
def test_drop_requires_pi_confirmation(lost_packets, success, drops):
    result, drops_done = run_drop(lost_packets)
    assert result.success is success
    assert drops_done == drops
    if not success:
        assert result.status_msg == "NOT_CONFIRMED_BY_PI"


def test_dropper_stays_open_for_open_sec_then_closes():
    pis = []
    # open_sec longer than hold_timeout_sec: the arming wait limit must not cut the opening short
    result, drops_done = run_drop(0, open_sec=1.5, hold_timeout_sec=1.0, pi_out=pis)
    assert result.success and drops_done == 1
    opened = [t for t, pwm in pis[0].commands if pwm == 1900]
    assert opened[-1] - opened[0] == pytest.approx(1.5, abs=0.15)
    assert pis[0].commands[-1][1] == 1500  # closed at the end
