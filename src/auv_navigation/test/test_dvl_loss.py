"""DVL-loss tests: run the real Pi daemon (dry-run) with simulated sensors, over UDP."""
import json
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest
import rclpy
from std_msgs.msg import Bool, Float32

DAEMON_DIR = Path(__file__).resolve().parents[1]

# Replaces only the sensor readers. DVL validity follows the content of a file.
RUNNER = """
import sys
sys.path.insert(0, sys.argv.pop(1))
dvl_file = sys.argv.pop(1)
import pi4_control_daemon as daemon

def serial_reader(kind, port, state, stop):
    while not stop.is_set():
        if kind == 'INS':
            state.update_sensor('INS_ATT', [0.0, 0.0, 0.0])
            state.update_sensor('INS_IMU', [0.0] * 6)
        else:
            mode = open(dvl_file).read().strip()
            if mode != 'silent':
                state.update_sensor('DVL', [0.2, 0.0, 0.0, mode == 'valid', 1.4, 0.01])
        stop.wait(0.05)

def bar30_reader(state, stop):
    while not stop.is_set():
        state.update_sensor('BAR30', [0.5, 1000.0, 20.0])
        stop.wait(0.05)

daemon.serial_reader = serial_reader
daemon.bar30_reader = bar30_reader
daemon.main()
"""


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


class Pi:
    def __init__(self, tmp_path, dvl, extra_args):
        self.dvl_file = tmp_path / "dvl"
        self.set_dvl(dvl)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", 0))
        self.rx.settimeout(5.0)
        self.cmd_port = free_port()
        self.process = subprocess.Popen(
            [sys.executable, "-c", RUNNER, str(DAEMON_DIR), str(self.dvl_file),
             "--dry-run", "--arm-wait-s", "0", "--jetson-ip", "127.0.0.1",
             "--odom-port", str(self.rx.getsockname()[1]), "--cmd-port", str(self.cmd_port),
             *extra_args],
            stdout=subprocess.DEVNULL,
        )

    def set_dvl(self, mode):
        replacement = self.dvl_file.with_suffix(".new")
        replacement.write_text(mode)
        replacement.replace(self.dvl_file)

    def drive(self, seconds):
        """Command forward+sideways travel and a dive for a while; return the last telemetry."""
        setpoint = {"type": "setpoint", "valid": True, "mode": "TRANSIT_POSE", "vx_des": 0.4,
                    "vy_des": 0.2, "z_des": 1.0, "yaw_des": 0.0, "yaw_rate_des": 0.0}
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            for command in ({"type": "enable", "enabled": True}, setpoint):
                self.rx.sendto(json.dumps(command).encode(), ("127.0.0.1", self.cmd_port))
            telemetry = json.loads(self.rx.recv(4096))
        return telemetry

    def close(self):
        self.process.terminate()
        self.process.wait(timeout=5.0)
        self.rx.close()


@pytest.fixture
def start_pi(tmp_path):
    started = []

    def _start(dvl="valid", extra_args=()):
        started.append(Pi(tmp_path, dvl, extra_args))
        return started[-1]

    yield _start
    for pi in started:
        pi.close()


def assert_travelling(telemetry):
    assert telemetry["dvl_locked"] is True
    assert telemetry["altitude"] in (1.4, None)  # None in a short dropout or with the bench flag
    assert min(telemetry["pwms"][:2]) > 1520
    assert telemetry["pwms"][4] > telemetry["pwms"][5]  # sway


def assert_holding(telemetry):
    """No travel, but still actively diving to the commanded depth and not faulted."""
    assert telemetry["dvl_locked"] is False
    assert telemetry["altitude"] is None
    assert telemetry["pwms"][:2] == [1500, 1500]
    assert telemetry["pwms"][2] > 1595  # above trim: depth control is still running
    assert telemetry["control_status"]["status_msg"] == "DVL lost"
    assert telemetry["control_status"]["fault"] is False


@pytest.mark.parametrize("failure", ["invalid", "silent"])
def test_travel_stops_on_dvl_loss_and_resumes(start_pi, failure):
    pi = start_pi()
    telemetry = pi.drive(2.5)
    assert_travelling(telemetry)
    assert telemetry["altitude"] == 1.4
    pi.set_dvl(failure)
    assert_holding(pi.drive(2.5))
    pi.set_dvl("valid")
    assert_travelling(pi.drive(2.0))


def test_short_dvl_dropout_is_tolerated(start_pi):
    pi = start_pi()
    pi.drive(2.5)
    pi.set_dvl("invalid")
    assert_travelling(pi.drive(0.4))


def test_no_travel_before_first_lock(start_pi):
    assert_holding(start_pi(dvl="invalid").drive(2.0))


def test_bench_flag_disables_check(start_pi):
    telemetry = start_pi(dvl="invalid", extra_args=["--no-dvl-check"]).drive(2.0)
    assert_travelling(telemetry)


def test_bridge_publishes_dvl_lock():
    from jetson_pi_bridge import JetsonPiBridge

    port = free_port()
    rclpy.init(args=["--ros-args", "-p", f"odom_udp_port:={port}", "-p", "pi_ip:=127.0.0.1"],
               domain_id=88)
    bridge = JetsonPiBridge()
    listener = rclpy.create_node("dvl_listener")
    received = []
    listener.create_subscription(
        Bool, "/navigation/dvl_locked", lambda msg: received.append(msg.data), 10
    )
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for packet, expected in (({"dvl_locked": True}, True), ({"dvl_locked": False}, False)):
                received.clear()
                deadline = time.monotonic() + 5.0
                while not received or received[-1] is not expected:
                    assert time.monotonic() < deadline
                    sock.sendto(json.dumps(packet).encode(), ("127.0.0.1", port))
                    rclpy.spin_once(listener, timeout_sec=0.05)
            # A Pi running the old daemon must not be reported as a DVL failure
            time.sleep(0.2)
            while received:
                received.clear()
                rclpy.spin_once(listener, timeout_sec=0.2)
            sock.sendto(json.dumps({"odom": None}).encode(), ("127.0.0.1", port))
            rclpy.spin_once(listener, timeout_sec=0.5)
            assert received == []
    finally:
        bridge.shutdown()
        bridge.destroy_node()
        listener.destroy_node()
        rclpy.shutdown()


def test_bridge_publishes_altitude_only_when_measured():
    from jetson_pi_bridge import JetsonPiBridge

    port = free_port()
    rclpy.init(args=["--ros-args", "-p", f"odom_udp_port:={port}", "-p", "pi_ip:=127.0.0.1"],
               domain_id=88)
    bridge = JetsonPiBridge()
    listener = rclpy.create_node("altitude_listener")
    received = []
    listener.create_subscription(
        Float32, "/navigation/altitude", lambda msg: received.append(msg.data), 10
    )
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            deadline = time.monotonic() + 5.0
            while not received:
                assert time.monotonic() < deadline
                for altitude in (None, 1.25):
                    sock.sendto(json.dumps({"altitude": altitude}).encode(), ("127.0.0.1", port))
                rclpy.spin_once(listener, timeout_sec=0.05)
            assert set(received) == {1.25}
    finally:
        bridge.shutdown()
        bridge.destroy_node()
        listener.destroy_node()
        rclpy.shutdown()
