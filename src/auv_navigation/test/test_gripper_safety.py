"""The gripper closes when the Jetson stops commanding, and stays closed when it comes back."""
import json
import os
import pty
import select
import time
import tty

import pytest
import rclpy

from test_dvl_loss import encode_packet
from test_dvl_loss import start_pi  # noqa: F401  (pytest fixture)

ENABLE = {"type": "enable", "enabled": True}
SETPOINT = {"type": "setpoint", "valid": True, "mode": "IDLE", "vx_des": 0.0, "vy_des": 0.0,
            "z_des": 1.0, "yaw_des": 0.0, "yaw_rate_des": 0.0}
OPEN = {"type": "gripper", "pwm": 1900}
CLOSED = 1300  # dropper closed (1500 is the thrusters' neutral, not the dropper's)


def gripper_after(pi, seconds, commands):
    """Send these packets repeatedly for a while; return the gripper PWM the Pi last reported."""
    deadline = time.monotonic() + seconds
    pwm = None
    while time.monotonic() < deadline:
        for command in commands:
            os.write(pi.master_fd, encode_packet(command))
        ready, _, _ = select.select([pi.master_fd], [], [], 0.1)
        if ready:
            pi.rx_buffer.extend(os.read(pi.master_fd, 8192))
            while b"\n" in pi.rx_buffer:
                line, _, remainder = pi.rx_buffer.partition(b"\n")
                pi.rx_buffer = bytearray(remainder)
                packet = json.loads(line.decode("utf-8"))
                if "pwms" in packet:
                    pwm = packet["pwms"][6]
    assert pwm is not None, "Pi daemon sent no PWM telemetry"
    return pwm


def test_gripper_closes_when_the_jetson_goes_quiet_and_stays_closed(start_pi):
    pi = start_pi(extra_args=["--fake-odom", "--no-trim"])
    assert gripper_after(pi, 1.0, [ENABLE, SETPOINT, OPEN]) == 1900
    # The Jetson nodes stop mid-drop: no more setpoints (nothing says disable)
    assert gripper_after(pi, 2.5, []) == CLOSED
    # The next run starts commanding again: the old open command is not replayed
    assert gripper_after(pi, 1.0, [ENABLE, SETPOINT]) == CLOSED


def test_gripper_is_closed_from_the_start(start_pi):
    pi = start_pi(extra_args=["--fake-odom", "--no-trim"])
    assert gripper_after(pi, 1.0, [ENABLE, SETPOINT]) == CLOSED


def test_gripper_closes_when_control_is_disabled(start_pi):
    pi = start_pi(extra_args=["--fake-odom", "--no-trim"])
    assert gripper_after(pi, 1.0, [ENABLE, SETPOINT, OPEN]) == 1900
    assert gripper_after(pi, 0.5, [{"type": "enable", "enabled": False}, SETPOINT]) == CLOSED
    assert gripper_after(pi, 1.0, [ENABLE, SETPOINT]) == CLOSED


def test_bridge_closes_the_gripper_and_disables_when_it_stops():
    from jetson_pi_bridge import JetsonPiBridge

    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    serial_port = os.ttyname(slave_fd)
    rclpy.init(args=["--ros-args", "-p", f"serial_port:={serial_port}"], domain_id=89)
    bridge = JetsonPiBridge()
    os.close(slave_fd)
    try:
        bridge.shutdown()
        buffer = bytearray()
        deadline = time.monotonic() + 2.0
        while buffer.count(b"\n") < 2 and time.monotonic() < deadline:
            ready, _, _ = select.select([master_fd], [], [], 0.05)
            if ready:
                buffer.extend(os.read(master_fd, 4096))
        packets = [json.loads(line) for line in buffer.decode("utf-8").splitlines() if line.strip()]
        assert packets[:2] == [{"type": "gripper", "pwm": CLOSED}, {"type": "enable", "enabled": False}]
    finally:
        bridge.destroy_node()
        rclpy.shutdown()
        os.close(master_fd)
