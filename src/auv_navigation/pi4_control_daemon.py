#!/usr/bin/env python3
"""Raspberry Pi 4 autonomous odometry + 6-DOF PID + thruster control daemon.

Runs purely on Python + numpy + pigpio (no ROS 2 needed on Pi 4):
- Reads INS (/dev/ttyUSB1), DVL (/dev/ttyUSB0), and Bar30 (I2C)
- Computes local 30 Hz odometry (x, y, z, roll, pitch, yaw, vx, vy, vz, gx, gy, gz)
- Receives /guidance/setpoint and /control/enable over UDP from Jetson (port 5006)
- Runs 6-DOF PID + 6x6 thruster allocation + trims + deadband + limits + ramp
- Drives pigpio ESC pins [27, 22, 12, 18, 4, 17] with 8 s arming & failsafe
- Streams odometry + ControlStatus back to Jetson over UDP (port 5005)
"""
import argparse
import json
import math
import signal
import socket
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

INS_PORT = '/dev/ttyUSB1'
DVL_PORT = '/dev/ttyUSB0'
BAUD = 115200
BAR30_PERIOD_S = 0.05
TARE_BAR30_START = True
SENSOR_TIMEOUT_S = 0.5
SETPOINT_TIMEOUT_S = 1.5

PINS = [27, 22, 12, 18, 4, 17]
NEUTRAL_PWM = 1500
PWM_MIN = 1350
PWM_MAX = 1750

ALLOCATION_MATRIX = np.array([
    [1.0,  1.0,  0.0,  0.0,  0.0,  0.0],   # Surge
    [0.0,  0.0,  0.0,  0.0,  0.0,  0.0],   # Sway
    [0.0,  0.0,  1.0,  1.0,  1.0,  1.0],   # Depth
    [0.0,  0.0,  0.0,  0.0,  1.0, -1.0],   # Roll
    [0.0,  0.0,  1.0, -1.0,  0.0,  0.0],   # Pitch
    [-1.0, 1.0,  0.0,  0.0,  0.0,  0.0],   # Yaw
], dtype=float)
ALLOCATION_PINV = np.linalg.pinv(ALLOCATION_MATRIX)

TRIMS_US = [0.0, 0.0, 107.0, 115.0, 60.0, 60.0]
LIMITS_MIN = [1410, 1410, 1570, 1570, 1550, 1550]
LIMITS_MAX = [1590, 1590, 1640, 1640, 1600, 1600]
VERT_INDICES = {2, 3, 4, 5}
HORIZ_INDICES = {0, 1}

OUTPUT_DEADBAND_US = 2.0
MIN_EFFECTIVE_US = 40.0
DEADBAND_RANGE_US = 50.0
MAX_PWM_STEP = 10


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def normalize_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def crc8_valid(line: str) -> bool:
    if '*' not in line:
        return False
    body, checksum = line.rsplit('*', 1)
    try:
        expected = int(checksum[:2], 16)
        raw = body.encode('ascii')
    except (ValueError, UnicodeError):
        return False
    crc = 0
    for byte in raw:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc == expected


def nmea_valid(line: str) -> bool:
    if '*' not in line:
        return True
    body, suffix = line.rsplit('*', 1)
    try:
        expected = int(suffix[:2], 16)
    except ValueError:
        return False
    crc = 0
    for ch in body.lstrip('$'):
        crc ^= ord(ch)
    return crc == expected


@dataclass
class PIDAxis:
    kp: float
    ki: float
    kd: float
    i_max: float
    max_output: float
    deadzone: float = 0.0
    sign: float = 1.0
    integral: float = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error: float, rate_meas: float, dt: float, rate_des: float = 0.0) -> float:
        if abs(error) <= self.deadzone:
            if abs(rate_des) <= 1e-6:
                return 0.0
            return clamp(self.sign * self.kd * (rate_des - rate_meas), -self.max_output, self.max_output)

        if self.ki > 0.0 and dt > 0.0:
            self.integral = clamp(self.integral + error * dt, -self.i_max, self.i_max)
        else:
            self.integral = 0.0

        raw = self.sign * (self.kp * error + self.ki * self.integral + self.kd * (rate_des - rate_meas))
        return clamp(raw, -self.max_output, self.max_output)


class SharedState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.sensors: Dict[str, Tuple[float, list]] = {}
        self.enabled: bool = False
        self.setpoint: Optional[dict] = None
        self.setpoint_mono: Optional[float] = None

    def update_sensor(self, key: str, values: list) -> None:
        with self.lock:
            self.sensors[key] = (time.monotonic(), values)

    def get_sensor(self, key: str, max_age_s: float = SENSOR_TIMEOUT_S):
        now = time.monotonic()
        with self.lock:
            sample = self.sensors.get(key)
            if sample is None:
                return None
            t_mono, vals = sample
            if (now - t_mono) > max_age_s:
                return None
            return list(vals)

    def update_command(self, pkt: dict) -> None:
        with self.lock:
            msg_type = pkt.get('type')
            if msg_type == 'enable':
                self.enabled = bool(pkt.get('enabled', False))
            elif msg_type == 'setpoint':
                self.setpoint = pkt
                self.setpoint_mono = time.monotonic()
            elif 'enabled' in pkt:
                self.enabled = bool(pkt['enabled'])


def serial_reader(kind: str, port: str, state: SharedState, stop: threading.Event) -> None:
    import serial

    while not stop.is_set():
        try:
            with serial.Serial(port, BAUD, timeout=0.25) as ser:
                print(f'[{kind}] Connected {port}')
                while not stop.is_set():
                    raw = ser.readline()
                    if not raw or not raw.endswith(b'\n'):
                        continue
                    line = raw.decode('utf-8', errors='replace').strip()
                    if kind == 'DVL':
                        if not line.startswith('wrz,') or not crc8_valid(line):
                            continue
                        f = line.split('*', 1)[0].split(',')
                        if len(f) < 7:
                            continue
                        try:
                            vx, vy, vz = map(float, f[1:4])
                            valid = f[4].strip().lower() == 'y'
                            alt, fom = float(f[5]), float(f[6])
                            if all(math.isfinite(v) for v in (vx, vy, vz, alt, fom)):
                                state.update_sensor('DVL', [vx, vy, vz, valid, alt, fom])
                        except ValueError:
                            continue
                    else:
                        if not line.startswith(('$PRDID', '$PSBGI')) or not nmea_valid(line):
                            continue
                        f = line.split('*', 1)[0].split(',')
                        try:
                            if line.startswith('$PRDID'):
                                p, r, y = map(float, f[1:4])
                                if all(map(math.isfinite, (p, r, y))):
                                    state.update_sensor('INS_ATT', [p, r, y])
                            elif line.startswith('$PSBGI'):
                                vals = list(map(float, f[2:8]))
                                if len(vals) == 6 and all(map(math.isfinite, vals)):
                                    state.update_sensor('INS_IMU', vals)
                        except (ValueError, IndexError):
                            continue
        except Exception as exc:
            print(f'[{kind}] Error: {exc}; retrying...')
            stop.wait(1.0)


def bar30_reader(state: SharedState, stop: threading.Event) -> None:
    from ms5837 import MS5837_30BA

    sensor = MS5837_30BA()
    try:
        if not sensor.init():
            raise RuntimeError('Bar30 init() failed')
        sensor.setFluidDensity(997)
        depth_offset = 0.0
        if TARE_BAR30_START and sensor.read():
            depth_offset = sensor.depth()
            print(f'[BAR30] Initialized (tare offset: {depth_offset:.3f} m)')
        while not stop.is_set():
            t0 = time.monotonic()
            try:
                if sensor.read():
                    d = max(0.0, sensor.depth() - depth_offset)
                    state.update_sensor('BAR30', [d, sensor.pressure(), sensor.temperature()])
            except Exception as exc:
                print(f'[BAR30] Read error: {exc}')
            stop.wait(max(0.0, BAR30_PERIOD_S - (time.monotonic() - t0)))
    except Exception as exc:
        print(f'[BAR30] Fatal: {exc}')


def udp_cmd_listener(port: int, state: SharedState, stop: threading.Event) -> None:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('0.0.0.0', port))
    sock.settimeout(0.1)
    print(f'[UDP] Listening for Jetson setpoints on 0.0.0.0:{port}')
    try:
        while not stop.is_set():
            try:
                data, _ = sock.recvfrom(4096)
                pkt = json.loads(data.decode('utf-8'))
                if isinstance(pkt, dict):
                    state.update_command(pkt)
            except socket.timeout:
                continue
            except (ValueError, UnicodeDecodeError):
                continue
    finally:
        sock.close()


def apply_deadband_comp(pwm_val: float) -> float:
    delta = pwm_val - NEUTRAL_PWM
    if abs(delta) < OUTPUT_DEADBAND_US:
        return float(NEUTRAL_PWM)
    if abs(delta) < DEADBAND_RANGE_US:
        scaled = MIN_EFFECTIVE_US + (abs(delta) / DEADBAND_RANGE_US) * (DEADBAND_RANGE_US - MIN_EFFECTIVE_US)
        return NEUTRAL_PWM + (scaled if delta > 0.0 else -scaled)
    return pwm_val


def main() -> None:
    parser = argparse.ArgumentParser(description='Pi 4 Odometry + 6-DOF Control Daemon')
    parser.add_argument('--jetson-ip', default='192.168.10.1', help='Jetson IP address')
    parser.add_argument('--odom-port', type=int, default=5005, help='UDP port to send odom/status to Jetson')
    parser.add_argument('--cmd-port', type=int, default=5006, help='UDP port to receive setpoints/enable')
    parser.add_argument('--rate-hz', type=float, default=30.0, help='Control & odometry rate')
    parser.add_argument('--arm-wait-s', type=float, default=8.0, help='ESC neutral arming time')
    parser.add_argument('--negate-ins-yaw', action='store_true', help='Negate INS yaw for ENU frame')
    parser.add_argument('--no-trim', action='store_true', help='Disable trims (air/bench test)')
    parser.add_argument('--dry-run', action='store_true', help='Disable pigpio hardware output')
    args = parser.parse_args()

    state = SharedState()
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda s, f: stop.set())
    signal.signal(signal.SIGTERM, lambda s, f: stop.set())

    pi = None
    if not args.dry_run:
        import pigpio

        pi = pigpio.pi()
        if not pi.connected:
            raise RuntimeError('pigpio daemon not running; start with sudo pigpiod')

    def write_pwms(pwms: List[int]) -> None:
        if pi is None:
            return
        for gpio, pwm in zip(PINS, pwms):
            pi.set_servo_pulsewidth(gpio, int(clamp(pwm, PWM_MIN, PWM_MAX)))

    threads = [
        threading.Thread(target=serial_reader, args=('INS', INS_PORT, state, stop), daemon=True),
        threading.Thread(target=serial_reader, args=('DVL', DVL_PORT, state, stop), daemon=True),
        threading.Thread(target=bar30_reader, args=(state, stop), daemon=True),
        threading.Thread(target=udp_cmd_listener, args=(args.cmd_port, state, stop), daemon=True),
    ]
    for t in threads:
        t.start()

    pids = {
        'surge': PIDAxis(120.0, 15.0, 10.0, 40.0, 160.0, deadzone=0.02, sign=1.0),
        'sway': PIDAxis(120.0, 0.0, 10.0, 40.0, 160.0, deadzone=0.02, sign=1.0),
        'depth': PIDAxis(320.0, 0.0, 80.0, 80.0, 280.0, deadzone=0.05, sign=1.0),
        'roll': PIDAxis(286.5, 0.0, 57.3, 40.0, 140.0, deadzone=math.radians(3.0), sign=-1.0),
        'pitch': PIDAxis(286.5, 0.0, 57.3, 40.0, 140.0, deadzone=math.radians(3.0), sign=-1.0),
        'yaw': PIDAxis(286.5, 0.0, 68.8, 40.0, 160.0, deadzone=math.radians(2.0), sign=1.0),
    }
    surge_ff = 120.0

    tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / max(args.rate_hz, 1.0)
    start_mono = time.monotonic()
    last_mono = start_mono
    armed = args.arm_wait_s <= 0.0
    current_pwms = [NEUTRAL_PWM] * len(PINS)
    write_pwms(current_pwms)

    pos_x, pos_y = 0.0, 0.0
    vx_est, vy_est, vz_est = 0.0, 0.0, 0.0
    prev_depth: Optional[float] = None
    prev_depth_mono: Optional[float] = None
    last_mode = ''

    try:
        while not stop.is_set():
            now = time.monotonic()
            dt = max(1e-3, now - last_mono)
            last_mono = now

            att = state.get_sensor('INS_ATT')
            imu = state.get_sensor('INS_IMU')
            dvl = state.get_sensor('DVL')
            bar = state.get_sensor('BAR30')

            odom_valid = att is not None and bar is not None
            odom_pkt = None
            if odom_valid:
                pitch = math.radians(float(att[0]))
                roll = math.radians(float(att[1]))
                yaw_deg = -float(att[2]) if args.negate_ins_yaw else float(att[2])
                yaw = normalize_angle(math.radians(yaw_deg))

                depth = float(bar[0])
                if prev_depth is not None and prev_depth_mono is not None:
                    dt_d = now - prev_depth_mono
                    if dt_d > 1e-3:
                        vz_est = 0.3 * ((depth - prev_depth) / dt_d) + 0.7 * vz_est
                prev_depth = depth
                prev_depth_mono = now

                if imu is not None:
                    gx = math.radians(float(imu[0]))
                    gy = math.radians(float(imu[1]))
                    gz_deg = -float(imu[2]) if args.negate_ins_yaw else float(imu[2])
                    gz = math.radians(gz_deg)
                else:
                    gx = gy = gz = 0.0

                if dvl is not None and bool(dvl[3]):
                    vx_est, vy_est = float(dvl[0]), float(dvl[1])
                else:
                    vx_est *= 0.85
                    vy_est *= 0.85

                pos_x += (vx_est * math.cos(yaw) - vy_est * math.sin(yaw)) * dt
                pos_y += (vx_est * math.sin(yaw) + vy_est * math.cos(yaw)) * dt

                odom_pkt = {
                    'x': pos_x,
                    'y': pos_y,
                    'z': depth,
                    'roll': roll,
                    'pitch': pitch,
                    'yaw': yaw,
                    'vx': vx_est,
                    'vy': vy_est,
                    'vz': vz_est,
                    'gx': gx,
                    'gy': gy,
                    'gz': gz,
                }

            with state.lock:
                enabled = state.enabled
                sp = dict(state.setpoint) if state.setpoint is not None else None
                sp_mono = state.setpoint_mono

            saturated = False
            fault = False
            status_msg = 'Running'
            active_mode = sp.get('mode', '') if sp else ''

            if not armed:
                if (now - start_mono) < args.arm_wait_s:
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    enabled_out = False
                    status_msg = 'Arming'
                else:
                    armed = True
                    print('[PWM] ESC arming wait complete.')
                    enabled_out = enabled
            else:
                enabled_out = enabled

            if armed:
                sp_fresh = sp is not None and sp_mono is not None and (now - sp_mono) < SETPOINT_TIMEOUT_S
                if not enabled:
                    for p in pids.values():
                        p.reset()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    status_msg = 'Disabled'
                elif not odom_valid:
                    for p in pids.values():
                        p.reset()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    fault = True
                    status_msg = 'Odometry timeout'
                elif not sp_fresh:
                    for p in pids.values():
                        p.reset()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    fault = True
                    status_msg = 'Setpoint timeout'
                elif not bool(sp.get('valid', False)):
                    for p in pids.values():
                        p.reset()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    fault = True
                    status_msg = 'Invalid setpoint'
                elif active_mode.upper() in ('DISARM', 'STOP'):
                    for p in pids.values():
                        p.reset()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    status_msg = 'Stopped by mode'
                else:
                    if active_mode != last_mode:
                        for p in pids.values():
                            p.reset()
                        last_mode = active_mode

                    z_des = float(sp.get('z_des', 1.0))
                    depth_active = not (
                        active_mode.upper() == 'SURFACE_YAW'
                        or (active_mode.upper() == 'SURFACE_OCTAGON' and z_des <= 0.05)
                    )
                    use_trim = not args.no_trim
                    h_trim = use_trim
                    v_trim = use_trim and depth_active

                    vx_des = float(sp.get('vx_des', 0.0))
                    vy_des = float(sp.get('vy_des', 0.0))
                    yaw_des = float(sp.get('yaw_des', 0.0))
                    yaw_rate_des = float(sp.get('yaw_rate_des', 0.0))

                    u_surge = clamp(surge_ff * vx_des + pids['surge'].update(vx_des - vx_est, vx_est, dt), -160.0, 160.0)
                    u_sway = pids['sway'].update(vy_des - vy_est, vy_est, dt)
                    u_depth = pids['depth'].update(z_des - depth, vz_est, dt) if depth_active else 0.0
                    u_roll = pids['roll'].update(-roll, gx, dt) if depth_active else 0.0
                    u_pitch = pids['pitch'].update(-pitch, gy, dt) if depth_active else 0.0
                    u_yaw = pids['yaw'].update(normalize_angle(yaw_des - yaw), gz, dt, rate_des=yaw_rate_des)

                    wrench = np.array([u_surge, u_sway, u_depth, u_roll, u_pitch, u_yaw], dtype=float)
                    raw_deltas = ALLOCATION_PINV @ wrench

                    next_pwms = list(current_pwms)
                    for i in range(len(PINS)):
                        if i in VERT_INDICES and not depth_active:
                            target_pwm = NEUTRAL_PWM
                        else:
                            trim = TRIMS_US[i] if ((i in HORIZ_INDICES and h_trim) or (i in VERT_INDICES and v_trim)) else 0.0
                            comp = apply_deadband_comp(NEUTRAL_PWM + trim + float(raw_deltas[i]))
                            rounded = int(round(comp))
                            if rounded <= LIMITS_MIN[i] or rounded >= LIMITS_MAX[i]:
                                saturated = True
                            target_pwm = int(clamp(rounded, LIMITS_MIN[i], LIMITS_MAX[i]))
                        diff = target_pwm - next_pwms[i]
                        next_pwms[i] = target_pwm if abs(diff) <= MAX_PWM_STEP else next_pwms[i] + (MAX_PWM_STEP if diff > 0 else -MAX_PWM_STEP)

                    current_pwms = next_pwms
                    write_pwms(current_pwms)

            telemetry = {
                'odom': odom_pkt,
                'control_status': {
                    'enabled': bool(enabled_out),
                    'fault': bool(fault),
                    'active_mode': active_mode,
                    'thruster_saturated': bool(saturated),
                    'status_msg': status_msg,
                },
                'pwms': current_pwms,
            }
            tx_sock.sendto(json.dumps(telemetry).encode('utf-8'), (args.jetson_ip, args.odom_port))

            sleep_s = period - (time.monotonic() - now)
            if sleep_s > 0 and stop.wait(sleep_s):
                break
    finally:
        stop.set()
        write_pwms([NEUTRAL_PWM] * len(PINS))
        tx_sock.close()
        if pi is not None:
            pi.stop()
        for t in threads:
            t.join(timeout=1.0)


if __name__ == '__main__':
    main()
