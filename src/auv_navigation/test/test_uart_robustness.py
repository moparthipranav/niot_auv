"""UART robustness: the Pi daemon survives failed writes and reports what it sends;
the Jetson bridge recovers from a failed read instead of going silent."""
import json
import os
import pty
import select
import subprocess
import sys
import threading
import time
import tty
from pathlib import Path

import rclpy
import serial
from auv_interfaces.msg import ControlStatus

import pi4_control_daemon as daemon

DAEMON_DIR = Path(__file__).resolve().parents[1]

# Real daemon, simulated sensors: the INS and DVL work, the Bar30 never answers.
RUNNER = """
import sys
sys.path.insert(0, sys.argv.pop(1))
import pi4_control_daemon as daemon

def serial_reader(kind, port, state, stop):
    while not stop.is_set():
        if kind == 'INS':
            state.update_sensor('INS_ATT', [0.0, 0.0, 0.0])
            state.update_sensor('INS_IMU', [0.0] * 6)
        else:
            state.update_sensor('DVL', [0.0, 0.0, 0.0, True, 1.4, 0.01])
        stop.wait(0.05)

def bar30_reader(state, stop):
    pass

daemon.serial_reader = serial_reader
daemon.bar30_reader = bar30_reader
daemon.main()
"""

ALL_OK = {'INS_ATT': 0.01, 'INS_IMU': 0.01, 'DVL': 0.05, 'BAR30': 0.02}


def telemetry(odom=None, status='Disabled'):
    return {
        'odom': odom,
        'dvl_locked': True,
        'altitude': 1.4,
        'control_status': {'enabled': False, 'fault': False, 'active_mode': '',
                           'thruster_saturated': False, 'status_msg': status},
        'pwms': [1500] * 7,
    }


def test_report_shows_sent_odometry_and_sensor_ages():
    odom = {'x': 1.5, 'y': -2.0, 'z': 0.8, 'yaw': 0.0}
    line = daemon.describe_telemetry(telemetry(odom), ALL_OK, sent=30, failed=0)
    assert line.startswith('[TX->JETSON] odom=SENT x=+1.50 y=-2.00 z=0.80')
    assert 'status=Disabled' in line
    assert 'BAR30 ok 0.02s' in line
    assert 'uart_tx 30 sent' in line and 'FAILED' not in line


def test_report_names_missing_and_stale_sensors():
    ages = dict(ALL_OK, INS_ATT=None, BAR30=0.9)
    line = daemon.describe_telemetry(telemetry(), ages, sent=30, failed=0)
    assert 'odom=NOT SENT (INS_ATT missing, BAR30 stale 0.90s)' in line
    assert 'DVL ok 0.05s' in line


def test_report_shows_failed_writes_and_fake_odometry():
    line = daemon.describe_telemetry(
        telemetry({'x': 10.0, 'y': 14.0, 'z': 1.0, 'yaw': 0.0}), None,
        sent=12, failed=18, last_error='SerialTimeoutException: Write timeout')
    assert 'sensors: fake odometry' in line
    assert 'uart_tx 12 sent, 18 FAILED (SerialTimeoutException: Write timeout)' in line


class TimingOutPort:
    def __init__(self):
        self.reset = False

    def write(self, data):
        raise serial.SerialTimeoutException('Write timeout')

    def reset_output_buffer(self):
        self.reset = True


def test_write_timeout_is_reported_not_raised():
    port = TimingOutPort()
    error = daemon.send_telemetry(port, telemetry())
    assert error == 'SerialTimeoutException: Write timeout'
    assert port.reset


def test_pi_keeps_running_while_jetson_does_not_read(tmp_path):
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    log_path = tmp_path / 'pi.log'
    with open(log_path, 'w') as log:
        process = subprocess.Popen(
            [sys.executable, '-u', '-c', RUNNER, str(DAEMON_DIR), '--dry-run',
             '--arm-wait-s', '0', '--serial-port', os.ttyname(slave_fd)],
            stdout=log, stderr=subprocess.STDOUT,
        )
    try:
        # Nobody reads: the pty fills and every write times out.
        deadline = time.monotonic() + 15.0
        while 'FAILED' not in log_path.read_text():
            assert process.poll() is None, log_path.read_text()
            assert time.monotonic() < deadline, log_path.read_text()
            time.sleep(0.2)
        assert process.poll() is None, log_path.read_text()

        # The Jetson reads again: telemetry flows, with the missing Bar30 named.
        buffer = bytearray()
        packets = []
        deadline = time.monotonic() + 5.0
        while len(packets) < 40:
            assert time.monotonic() < deadline
            if select.select([master_fd], [], [], 0.1)[0]:
                buffer.extend(os.read(master_fd, 65536))
                *lines, rest = buffer.split(b'\n')
                buffer = bytearray(rest)
                for line in lines:
                    try:
                        packets.append(json.loads(line))
                    except ValueError:
                        pass  # the line cut by the dropped write
        assert packets[-1]['odom'] is None
        assert process.poll() is None
    finally:
        process.terminate()
        process.wait(timeout=5.0)
        os.close(master_fd)
        os.close(slave_fd)
    output = log_path.read_text()
    assert 'Traceback' not in output, output
    assert 'odom=NOT SENT (BAR30 missing)' in output
    assert 'INS_ATT ok' in output


class FailingPort:
    def read_until(self, *args, **kwargs):
        raise serial.SerialException('device reports readiness to read but returned no data')

    def write(self, data):
        return len(data)

    def close(self):
        pass


def open_pty():
    master_fd, slave_fd = pty.openpty()
    tty.setraw(slave_fd)
    return master_fd, slave_fd, os.ttyname(slave_fd)


def test_bridge_reopens_port_after_read_failure():
    from jetson_pi_bridge import JetsonPiBridge

    first_master, first_slave, first_port = open_pty()
    second_master, second_slave, second_port = open_pty()
    thread_errors = []
    previous_hook = threading.excepthook
    threading.excepthook = thread_errors.append
    rclpy.init(args=['--ros-args', '-p', f'serial_port:={first_port}'], domain_id=89)
    bridge = JetsonPiBridge()
    listener = rclpy.create_node('status_listener')
    received = []
    listener.create_subscription(
        ControlStatus, '/control/status', lambda msg: received.append(msg.status_msg), 10)
    try:
        # The port fails; the bridge must reopen it (here: the second pty) and carry on.
        bridge._serial_port = second_port
        bridge._serial = FailingPort()
        deadline = time.monotonic() + 5.0
        while 'Running' not in received:
            assert time.monotonic() < deadline, 'bridge did not recover from the read failure'
            os.write(second_master, (json.dumps(
                {'control_status': {'status_msg': 'Running'}}) + '\n').encode())
            rclpy.spin_once(listener, timeout_sec=0.1)
        assert bridge._rx_thread.is_alive()
    finally:
        bridge.shutdown()
        bridge.destroy_node()
        listener.destroy_node()
        rclpy.shutdown()
        threading.excepthook = previous_hook
        for fd in (first_master, first_slave, second_master, second_slave):
            os.close(fd)
    assert not bridge._rx_thread.is_alive()
    assert thread_errors == []  # no exception from the reader at shutdown either
