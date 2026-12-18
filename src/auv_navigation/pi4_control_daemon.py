#!/usr/bin/env python3
"""Raspberry Pi 4 autonomous odometry + 6-DOF PID + thruster control daemon.

Integrates the pool-tested thruster control, trims, limits, gyro-yaw,
DVL spin-freeze, depth ramping, rate-gated yaw PID, dynamic roll-priority
sway, horizontal reverse scaling, and capsize recovery from
auv_waypoint_gyro_fixed_v3_2.py / auv_step_trajectory_gyro_fixed_2.py.

Runs purely on Python + numpy + pigpio (no ROS 2 needed on Pi 4):
- Reads INS (/dev/ttyUSB1), DVL (/dev/ttyUSB0), and Bar30 (I2C)
- Computes local 30 Hz odometry (gyro-integrated yaw + DVL spin-freeze)
- Receives /guidance/setpoint and /control/enable over UART from Jetson
- Drives pigpio ESC pins [27, 22, 12, 18, 4, 17] with 8 s arming & failsafe
- Streams odometry + ControlStatus + PWMs back to Jetson over UART
"""
import argparse
import math
import signal
import threading
import time
from typing import Dict, List, Optional, Tuple

from serial_json import MAX_PACKET_BYTES, decode_packet, encode_packet

INS_PORT = '/dev/ttyUSB1'
DVL_PORT = '/dev/ttyUSB0'
BAUD = 115200
BAR30_PERIOD_S = 0.05
TARE_BAR30_START = True
SENSOR_TIMEOUT_S = 0.5
TX_REPORT_PERIOD_S = 1.0  # how often to print what is being sent to the Jetson
SETPOINT_TIMEOUT_S = 1.5
DVL_LOST_S = 0.75  # no valid bottom lock for this long: x/y are frozen, so stop surge/sway

PINS = [27, 22, 12, 18, 4, 17]
GRIPPER_PIN = 6
NEUTRAL_PWM = 1500  # thrusters stopped
GRIPPER_CLOSED_PWM = 1300  # dropper closed (the payload server's gripper_neutral_pwm)
PWM_MIN = 1350
PWM_MAX = 1750

# Pool-tuned trims & asymmetric limits (from auv_waypoint_gyro_fixed_v3_2.py)
TRIMS_US = [0.0, 0.0, 95.0, 95.0, 65.0, 60.0]
LIMITS_MIN = [1350, 1350, 1420, 1420, 1400, 1400]
LIMITS_MAX = [1640, 1640, 1640, 1640, 1625, 1625]
VERT_INDICES = {2, 3, 4, 5}
HORIZ_INDICES = {0, 1}
HORIZ_REV_SCALE = 1.25  # T200 reverse thrust is ~78% of forward

OUTPUT_DEADBAND_US = 2.0
MIN_EFFECTIVE_US = 40.0
DEADBAND_RANGE_US = 50.0
MAX_PWM_STEP = 10  # 10 us/tick @ 30 Hz == 300 us/s (matches 30 us/tick @ 10 Hz)

# Pool-tuned PID gains, thresholds, and caps (in deg / m / us)
DEPTH_KP, DEPTH_KI, DEPTH_KD = 80.0, 12.0, 20.0
DEPTH_I_MAX_US = 25.0
DEPTH_THRESHOLD_M = 0.02
DEPTH_I_ZONE_M = 0.12
DEPTH_MAX_US = 70.0
DESCENT_RATE_MPS = 0.15
ASCENT_RATE_MPS = 0.10
SURFACE_CUTOFF_M = 0.06

YAW_KP, YAW_KI, YAW_KD = 5.0, 0.6, 2.2
YAW_I_MAX_US = 12.0
YAW_THRESHOLD_DEG = 2.0
YAW_EXIT_DEG = 0.2
YAW_I_ZONE_DEG = 8.0
YAW_I_MAX_RATE_DPS = 4.0
YAW_MAX_US = 70.0
DVL_SPIN_FREEZE_DPS = 5.0

PITCH_KP, PITCH_KD = 2.5, 0.5
ASCENT_PITCH_KP = 4.5
PITCH_THRESHOLD_DEG = 1.5
PITCH_MAX_US = 70.0
ASCENT_ATT_MAX_US = 75.0

ROLL_KP, ROLL_KD = 2.5, 1.0
ROLL_THRESHOLD_DEG = 1.5
ROLL_EXIT_DEG = 0.75
ROLL_SWAY_THRESHOLD_DEG = 4.0
ROLL_SWAY_EXIT_DEG = 2.5
ROLL_MAX_US = 70.0

SURGE_FF_US_PER_MPS = 120.0
SURGE_KP = 150.0
SURGE_THRESHOLD_MPS = 0.01
SURGE_MAX_US = 80.0

SWAY_FF_US_PER_MPS = 120.0
SWAY_KP, SWAY_KD = 90.0, 130.0
SWAY_VEL_THRESHOLD_MPS = 0.02
SWAY_MAX_US = 40.0

DEPTH_SIGN = 1.0
YAW_SIGN = 1.0
PITCH_SIGN = -1.0
ROLL_SIGN = -1.0
SURGE_SIGN = 1.0
SWAY_SIGN = 1.0

CAPSIZE_ENTER_DEG = 90.0
CAPSIZE_EXIT_DEG = 45.0
CAPSIZE_ROLL_US = 100.0


def clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def wrap180(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


def normalize_rad(rad: float) -> float:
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


class SharedState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.sensors: Dict[str, Tuple[int, list]] = {}
        self.enabled: bool = False
        self.setpoint: Optional[dict] = None
        self.setpoint_mono: Optional[float] = None
        self.gripper_pwm: int = GRIPPER_CLOSED_PWM
        self.origin_reset_pending: bool = False  # set by a reset_origin packet, used by the control loop

    def update_sensor(self, key: str, values: list) -> None:
        with self.lock:
            self.sensors[key] = (time.monotonic_ns(), values)

    def get_sensor_with_ts(self, key: str, max_age_s: float = SENSOR_TIMEOUT_S):
        now_ns = time.monotonic_ns()
        with self.lock:
            sample = self.sensors.get(key)
            if sample is None:
                return None, None
            t_ns, vals = sample
            if (now_ns - t_ns) / 1e9 > max_age_s:
                return None, None
            return list(vals), t_ns

    def sensor_age_s(self, key: str) -> Optional[float]:
        """Seconds since the last sample, or None if none has ever arrived."""
        with self.lock:
            sample = self.sensors.get(key)
        if sample is None:
            return None
        return (time.monotonic_ns() - sample[0]) / 1e9

    def update_command(self, pkt: dict) -> None:
        with self.lock:
            msg_type = pkt.get('type')
            if msg_type == 'enable':
                self.enabled = bool(pkt.get('enabled', False))
            elif msg_type == 'setpoint':
                self.setpoint = pkt
                self.setpoint_mono = time.monotonic()
            elif msg_type == 'gripper':
                self.gripper_pwm = int(clamp(float(pkt.get('pwm', GRIPPER_CLOSED_PWM)), 1000.0, 2000.0))
            elif msg_type == 'reset_origin':
                self.origin_reset_pending = True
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


def uart_cmd_listener(uart, state: SharedState, stop: threading.Event) -> None:
    print('[UART] Listening for Jetson setpoints')
    last_en = None
    last_grip = None
    while not stop.is_set():
        try:
            raw = uart.read_until(b'\n', MAX_PACKET_BYTES + 1)
        except (OSError, TypeError, AttributeError) as exc:
            # TypeError/AttributeError: pyserial reading the port closed at shutdown
            if not stop.is_set():
                print(f'[UART] Read failed: {exc}', flush=True)
                stop.set()
            break
        pkt = decode_packet(raw)
        if pkt is None:
            continue
        try:
            state.update_command(pkt)
        except (TypeError, ValueError):
            continue
        msg_type = pkt.get('type')
        if msg_type == 'enable':
            en_val = bool(pkt.get('enabled', False))
            if en_val != last_en:
                print(f'[UART RX] enable={en_val}', flush=True)
                last_en = en_val
        elif msg_type == 'reset_origin':
            print('[UART RX] reset_origin', flush=True)
        elif msg_type == 'gripper':
            g_val = int(pkt.get('pwm', NEUTRAL_PWM))
            if g_val != last_grip:
                print(f'[UART RX] gripper_pwm={g_val} us', flush=True)
                last_grip = g_val


REPORTED_SENSORS = ('INS_ATT', 'INS_IMU', 'DVL', 'BAR30')
ODOM_REQUIRED = ('INS_ATT', 'BAR30')  # without both, no odometry is sent


def sensor_state(age_s: Optional[float]) -> str:
    if age_s is None:
        return 'missing'
    if age_s > SENSOR_TIMEOUT_S:
        return f'stale {age_s:.2f}s'
    return f'ok {age_s:.2f}s'


def describe_telemetry(telemetry: dict, ages: Optional[Dict[str, Optional[float]]],
                       sent: int, failed: int, last_error: str = '') -> str:
    """One line saying what the Pi sends to the Jetson and why odometry is missing.

    ages is None with --fake-odom; otherwise it maps each sensor to the seconds since
    its last sample (None if it never arrived).
    """
    odom = telemetry.get('odom')
    if odom is not None:
        odom_str = (f"odom=SENT x={odom['x']:+.2f} y={odom['y']:+.2f} z={odom['z']:.2f} "
                    f"yaw={math.degrees(odom['yaw']):+.1f}deg")
    else:
        reasons = []
        if ages is not None:
            for key in ODOM_REQUIRED:
                state = sensor_state(ages.get(key))
                if not state.startswith('ok'):
                    reasons.append(f'{key} {state}')
        odom_str = 'odom=NOT SENT ({})'.format(', '.join(reasons) or 'yaw not initialised')
    altitude = telemetry.get('altitude')
    status = telemetry.get('control_status') or {}
    parts = [
        odom_str,
        'dvl_lock={} alt={}'.format('yes' if telemetry.get('dvl_locked') else 'no',
                                    'none' if altitude is None else f'{altitude:.2f}'),
        "status={}{}".format(status.get('status_msg', ''), ' FAULT' if status.get('fault') else ''),
    ]
    if ages is None:
        sensors_str = 'sensors: fake odometry'
    else:
        sensors_str = 'sensors: ' + ', '.join(
            f'{key} {sensor_state(ages.get(key))}' for key in REPORTED_SENSORS)
    if failed:
        uart_str = f'uart_tx {sent} sent, {failed} FAILED ({last_error})'
    else:
        uart_str = f'uart_tx {sent} sent'
    return '[TX->JETSON] ' + ' '.join(parts) + ' | ' + sensors_str + ' | ' + uart_str


def send_telemetry(uart, telemetry: dict) -> Optional[str]:
    """Write one telemetry packet; return an error message instead of raising.

    A write timeout or a vanished port must never stop the control loop: the thrusters
    would keep their last PWM. The packet is dropped and the next one tries again.
    """
    try:
        uart.write(encode_packet(telemetry))
        return None
    except (OSError, ValueError) as exc:  # serial.SerialException is an OSError
        try:
            uart.reset_output_buffer()  # drop a half-written line
        except Exception:
            pass
        return f'{type(exc).__name__}: {exc}'


def apply_deadband_comp(pwm_val: float) -> float:
    delta = pwm_val - NEUTRAL_PWM
    abs_d = abs(delta)
    if abs_d < OUTPUT_DEADBAND_US:
        return float(NEUTRAL_PWM)
    if abs_d < DEADBAND_RANGE_US:
        span = max(1e-6, DEADBAND_RANGE_US - OUTPUT_DEADBAND_US)
        scaled = MIN_EFFECTIVE_US + ((abs_d - OUTPUT_DEADBAND_US) / span) * (DEADBAND_RANGE_US - MIN_EFFECTIVE_US)
        return NEUTRAL_PWM + (scaled if delta > 0.0 else -scaled)
    return pwm_val


def main() -> None:
    parser = argparse.ArgumentParser(description='Pi 4 Pool-Tuned Odometry + Control Daemon')
    parser.add_argument('--serial-port', default='/dev/serial0', help='UART connected to the Jetson')
    parser.add_argument('--serial-baud', type=int, default=460800, help='UART baud rate')
    parser.add_argument('--rate-hz', type=float, default=30.0, help='Control & odometry rate')
    parser.add_argument('--arm-wait-s', type=float, default=8.0, help='ESC neutral arming time')
    parser.add_argument('--no-gyro-yaw', action='store_true', help='Use INS $PRDID yaw instead of integrated GyroZ')
    parser.add_argument('--negate-ins-yaw', action='store_true', help='Negate yaw/GyroZ for ENU frame')
    parser.add_argument('--no-trim', action='store_true', help='Disable trims (air/bench test)')
    parser.add_argument('--no-dvl-check', action='store_true',
                        help='Bench only: keep surge/sway and report lock even without DVL bottom lock')
    parser.add_argument('--fake-odom', action='store_true', help='Use fake bench odometry (no INS/DVL/Bar30 needed)')
    parser.add_argument('--dry-run', action='store_true', help='Disable pigpio hardware output')
    args = parser.parse_args()

    import serial

    uart = serial.Serial(args.serial_port, args.serial_baud, timeout=0.1, write_timeout=0.5)
    use_gyro_yaw = not args.no_gyro_yaw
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

    def write_pwms(pwms: List[int], gripper_pwm: int = GRIPPER_CLOSED_PWM) -> None:
        if pi is None:
            return
        for gpio, pwm in zip(PINS, pwms):
            pi.set_servo_pulsewidth(gpio, int(clamp(pwm, PWM_MIN, PWM_MAX)))
        pi.set_servo_pulsewidth(GRIPPER_PIN, int(clamp(gripper_pwm, 1000, 2000)))

    threads = [
        threading.Thread(target=uart_cmd_listener, args=(uart, state, stop), daemon=True),
    ]
    if not args.fake_odom:
        threads.extend([
            threading.Thread(target=serial_reader, args=('INS', INS_PORT, state, stop), daemon=True),
            threading.Thread(target=serial_reader, args=('DVL', DVL_PORT, state, stop), daemon=True),
            threading.Thread(target=bar30_reader, args=(state, stop), daemon=True),
        ])
    else:
        print('[BENCH] Running with --fake-odom (x=10.0, y=14.0, z=1.0, rpy=0)')
    for t in threads:
        t.start()

    period = 1.0 / max(args.rate_hz, 1.0)
    start_mono = time.monotonic()
    last_mono = start_mono
    armed = args.arm_wait_s <= 0.0
    current_pwms = [NEUTRAL_PWM] * len(PINS)
    write_pwms(current_pwms)

    # Odometry & controller state. (0, 0) and heading 0 are where the AUV was at start-up, or
    # when the Jetson last sent reset_origin (the UI's Zero position button).
    pos_x, pos_y = 0.0, 0.0
    fake_x, fake_y = 10.0, 14.0  # --fake-odom position until the first reset_origin
    vx_est, vy_est, vz_est = 0.0, 0.0, 0.0
    start_yaw_deg: Optional[float] = None
    gyro_yaw_deg: Optional[float] = None
    last_imu_ns: Optional[int] = None
    last_dvl_ns: Optional[int] = None
    last_dvl_lock_ns: Optional[int] = None
    dvl_locked = True
    prev_depth: Optional[float] = None
    prev_depth_mono: Optional[float] = None
    active_depth_sp: Optional[float] = None

    depth_int = 0.0
    yaw_int = 0.0
    yaw_active = False
    roll_latched = False
    capsize_active = False
    capsize_dir = 1
    last_mode = ''
    last_print = 0.0
    last_tx_report = 0.0
    tx_sent = 0
    tx_failed = 0
    tx_last_error = ''

    def reset_controllers() -> None:
        nonlocal depth_int, yaw_int, yaw_active, roll_latched, active_depth_sp
        depth_int = 0.0
        yaw_int = 0.0
        yaw_active = False
        roll_latched = False
        active_depth_sp = None

    try:
        while not stop.is_set():
            now = time.monotonic()
            dt = max(1e-3, now - last_mono)
            last_mono = now

            with state.lock:
                reset_origin = state.origin_reset_pending
                state.origin_reset_pending = False
                reset_refused = reset_origin and state.enabled
            if reset_refused:
                print('[ORIGIN] Zero position refused: thrusters are enabled', flush=True)
            elif reset_origin:
                pos_x, pos_y = 0.0, 0.0
                fake_x, fake_y = 0.0, 0.0
                # The next INS attitude becomes heading 0 (straight ahead = +x)
                start_yaw_deg = None
                gyro_yaw_deg = None
                print('[ORIGIN] Position zeroed: here is (0, 0), straight ahead is +x', flush=True)

            if args.fake_odom:
                cur_pitch = 0.0
                cur_roll = 0.0
                cur_yaw_deg = 0.0
                start_yaw_deg = 0.0
                gx = gy = gz = 0.0
                vx_est = vy_est = vz_est = 0.0
                pos_x, pos_y = fake_x, fake_y
                cur_depth = 1.0
                altitude = 1.0
                odom_valid = True
                odom_pkt = {
                    'x': pos_x, 'y': pos_y, 'z': cur_depth,
                    'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0,
                    'vx': 0.0, 'vy': 0.0, 'vz': 0.0,
                    'gx': 0.0, 'gy': 0.0, 'gz': 0.0,
                }
            else:
                att, _ = state.get_sensor_with_ts('INS_ATT')
                imu, imu_ns = state.get_sensor_with_ts('INS_IMU')
                dvl, dvl_ns = state.get_sensor_with_ts('DVL')
                bar, _ = state.get_sensor_with_ts('BAR30')

                gx = gy = gz = 0.0
                if imu is not None:
                    gx, gy, gz = float(imu[0]), float(imu[1]), float(imu[2])
                    if args.negate_ins_yaw:
                        gz = -gz
                    if imu_ns is not None and imu_ns != last_imu_ns:
                        if last_imu_ns is not None and gyro_yaw_deg is not None:
                            dt_imu = (imu_ns - last_imu_ns) / 1e9
                            if 0.0 < dt_imu < 1.0:
                                gyro_yaw_deg = (gyro_yaw_deg + gz * dt_imu) % 360.0
                        last_imu_ns = imu_ns

                cur_pitch = cur_roll = cur_yaw_deg = None
                if att is not None:
                    cur_pitch, cur_roll, ins_yaw = float(att[0]), float(att[1]), float(att[2])
                    if args.negate_ins_yaw:
                        ins_yaw = (-ins_yaw) % 360.0
                    if start_yaw_deg is None:
                        start_yaw_deg = ins_yaw
                        gyro_yaw_deg = ins_yaw
                    cur_yaw_deg = gyro_yaw_deg if (use_gyro_yaw and gyro_yaw_deg is not None) else ins_yaw

                    if not capsize_active and abs(cur_roll) > CAPSIZE_ENTER_DEG:
                        capsize_active = True
                        capsize_dir = 1 if cur_roll >= 0.0 else -1
                        reset_controllers()
                        print(f'[CAPSIZE] Roll={cur_roll:+.1f} deg -> self-righting')
                    elif capsize_active and abs(cur_roll) < CAPSIZE_EXIT_DEG:
                        capsize_active = False
                        reset_controllers()
                        print(f'[CAPSIZE] Recovered (Roll={cur_roll:+.1f} deg)')
                elif use_gyro_yaw and gyro_yaw_deg is not None:
                    cur_yaw_deg = gyro_yaw_deg

                # Dead-reckon (x, y) with DVL spin-freeze during turns
                dvl_ok = dvl is not None and bool(dvl[3])
                if dvl is not None and dvl_ns is not None and dvl_ns != last_dvl_ns:
                    if last_dvl_ns is not None and dvl_ok and cur_yaw_deg is not None and abs(gz) <= DVL_SPIN_FREEZE_DPS:
                        dt_dvl = (dvl_ns - last_dvl_ns) / 1e9
                        if 0.0 < dt_dvl < 1.0:
                            psi = math.radians(wrap180(cur_yaw_deg - (start_yaw_deg or 0.0)))
                            vx_b, vy_b = float(dvl[0]), float(dvl[1])
                            pos_x += (vx_b * math.cos(psi) - vy_b * math.sin(psi)) * dt_dvl
                            pos_y += (vx_b * math.sin(psi) + vy_b * math.cos(psi)) * dt_dvl
                    last_dvl_ns = dvl_ns

                altitude = float(dvl[4]) if dvl_ok else None
                if dvl_ok:
                    last_dvl_lock_ns = dvl_ns
                was_locked = dvl_locked
                dvl_locked = args.no_dvl_check or (
                    last_dvl_lock_ns is not None
                    and (time.monotonic_ns() - last_dvl_lock_ns) / 1e9 <= DVL_LOST_S
                )
                if dvl_locked != was_locked:
                    print('[DVL] Bottom lock regained' if dvl_locked
                          else '[DVL] Bottom lock lost -> surge/sway stopped', flush=True)

                if dvl_ok:
                    vx_est, vy_est = float(dvl[0]), float(dvl[1])
                else:
                    vx_est *= 0.85
                    vy_est *= 0.85

                odom_valid = (cur_yaw_deg is not None) and (bar is not None)
                odom_pkt = None
                cur_depth = None
                if odom_valid:
                    cur_depth = float(bar[0])
                    if prev_depth is not None and prev_depth_mono is not None:
                        dt_d = now - prev_depth_mono
                        if dt_d > 1e-3:
                            vz_est = 0.3 * ((cur_depth - prev_depth) / dt_d) + 0.7 * vz_est
                    prev_depth = cur_depth
                    prev_depth_mono = now

                    yaw_rad = normalize_rad(math.radians(wrap180(cur_yaw_deg - (start_yaw_deg or 0.0))))
                    odom_pkt = {
                        'x': pos_x,
                        'y': pos_y,
                        'z': cur_depth,
                        'roll': math.radians(cur_roll or 0.0),
                        'pitch': math.radians(cur_pitch or 0.0),
                        'yaw': yaw_rad,
                        'vx': vx_est,
                        'vy': vy_est,
                        'vz': vz_est,
                        'gx': math.radians(gx),
                        'gy': math.radians(gy),
                        'gz': math.radians(gz),
                    }

            with state.lock:
                enabled = state.enabled
                sp = dict(state.setpoint) if state.setpoint is not None else None
                sp_mono = state.setpoint_mono
                # Closed unless the Jetson is still commanding: a Jetson that stopped or died
                # mid-drop must not leave the gripper open
                link_alive = sp_mono is not None and (now - sp_mono) < SETPOINT_TIMEOUT_S
                if not (armed and enabled and link_alive):
                    state.gripper_pwm = GRIPPER_CLOSED_PWM  # forget it, or the next run would reopen it
                gripper_pwm = state.gripper_pwm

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
                    enabled_out = enabled
                    print('[PWM] ESC arming wait complete.')
            else:
                enabled_out = enabled

            if armed:
                sp_fresh = sp is not None and sp_mono is not None and (now - sp_mono) < SETPOINT_TIMEOUT_S
                if capsize_active:
                    u_rec = -ROLL_SIGN * capsize_dir * CAPSIZE_ROLL_US
                    next_pwms = [NEUTRAL_PWM, NEUTRAL_PWM, NEUTRAL_PWM, NEUTRAL_PWM,
                                 int(clamp(NEUTRAL_PWM + u_rec, PWM_MIN, PWM_MAX)),
                                 int(clamp(NEUTRAL_PWM - u_rec, PWM_MIN, PWM_MAX))]
                    current_pwms = next_pwms
                    write_pwms(current_pwms)
                    status_msg = 'Capsize recovery'
                elif not enabled:
                    reset_controllers()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    status_msg = 'Disabled'
                elif not odom_valid:
                    reset_controllers()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    fault = True
                    status_msg = 'Odometry timeout'
                elif not sp_fresh:
                    reset_controllers()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    fault = True
                    status_msg = 'Setpoint timeout'
                elif not bool(sp.get('valid', False)):
                    reset_controllers()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    fault = True
                    status_msg = 'Invalid setpoint'
                elif active_mode.upper() in ('DISARM', 'STOP'):
                    reset_controllers()
                    current_pwms = [NEUTRAL_PWM] * len(PINS)
                    write_pwms(current_pwms)
                    status_msg = 'Stopped by mode'
                else:
                    if active_mode != last_mode:
                        yaw_int = 0.0
                        last_mode = active_mode

                    tgt_z = max(0.0, float(sp.get('z_des', 1.0)))
                    if active_depth_sp is None:
                        active_depth_sp = cur_depth
                    if active_depth_sp < tgt_z:
                        active_depth_sp = min(tgt_z, active_depth_sp + DESCENT_RATE_MPS * dt)
                    elif active_depth_sp > tgt_z:
                        active_depth_sp = max(tgt_z, active_depth_sp - ASCENT_RATE_MPS * dt)

                    surfaced_reached = (tgt_z <= SURFACE_CUTOFF_M and cur_depth <= SURFACE_CUTOFF_M)
                    submerged_mode = (
                        tgt_z > SURFACE_CUTOFF_M
                        and active_mode.upper() != 'SURFACE_YAW'
                    )
                    ascending_to_surface = (tgt_z <= SURFACE_CUTOFF_M and not surfaced_reached)
                    pitch_ctrl_active = submerged_mode or ascending_to_surface
                    roll_ctrl_active = submerged_mode or ascending_to_surface

                    use_trim = not args.no_trim
                    v_trim = use_trim and submerged_mode

                    # 1. Depth PID with I-zone
                    u_depth = 0.0
                    if submerged_mode:
                        depth_err = active_depth_sp - cur_depth
                        if abs(depth_err) > DEPTH_THRESHOLD_M:
                            if abs(tgt_z - cur_depth) <= DEPTH_I_ZONE_M:
                                depth_int = clamp(depth_int + DEPTH_KI * depth_err * dt, -DEPTH_I_MAX_US, DEPTH_I_MAX_US)
                            u_depth = clamp(
                                DEPTH_SIGN * (DEPTH_KP * depth_err + depth_int - DEPTH_KD * vz_est),
                                -DEPTH_MAX_US, DEPTH_MAX_US,
                            )
                        else:
                            u_depth = clamp(DEPTH_SIGN * depth_int, -DEPTH_MAX_US, DEPTH_MAX_US)
                    else:
                        depth_int = 0.0

                    # 2. Rate-gated Yaw PID with hysteresis
                    u_yaw = 0.0
                    yaw_des_deg = math.degrees(float(sp.get('yaw_des', 0.0)))
                    yaw_cur_rel_deg = wrap180(cur_yaw_deg - (start_yaw_deg or 0.0))
                    yaw_err_deg = wrap180(yaw_des_deg - yaw_cur_rel_deg)
                    yaw_rate_des_dps = math.degrees(float(sp.get('yaw_rate_des', 0.0)))

                    if abs(yaw_err_deg) > YAW_THRESHOLD_DEG or abs(yaw_rate_des_dps) > 1.0:
                        yaw_active = True
                    elif abs(yaw_err_deg) <= YAW_EXIT_DEG:
                        yaw_active = False
                        yaw_int *= 0.85

                    if yaw_active:
                        if abs(yaw_err_deg) <= YAW_I_ZONE_DEG and abs(yaw_rate_des_dps) <= 1.0:
                            if yaw_err_deg * yaw_int < 0.0:
                                yaw_int = 0.0
                            if abs(gz) < YAW_I_MAX_RATE_DPS:
                                yaw_int = clamp(yaw_int + YAW_KI * yaw_err_deg * dt, -YAW_I_MAX_US, YAW_I_MAX_US)
                        else:
                            yaw_int = 0.0
                        u_yaw = clamp(
                            YAW_SIGN * (YAW_KP * yaw_err_deg + yaw_int + YAW_KD * (yaw_rate_des_dps - gz)),
                            -YAW_MAX_US, YAW_MAX_US,
                        )

                    # 3. Sway demand & Dynamic Roll-Priority on T5/T6
                    vx_des = float(sp.get('vx_des', 0.0))
                    vy_des = float(sp.get('vy_des', 0.0))
                    if not dvl_locked:
                        # Position is frozen: hold depth and heading, but do not travel blind
                        vx_des = vy_des = 0.0
                        status_msg = 'DVL lost'
                    sway_needed = submerged_mode and (abs(vy_des) > SWAY_VEL_THRESHOLD_MPS)
                    roll_enter = ROLL_SWAY_THRESHOLD_DEG if sway_needed else ROLL_THRESHOLD_DEG
                    roll_exit = ROLL_SWAY_EXIT_DEG if sway_needed else ROLL_EXIT_DEG

                    u_pitch = 0.0
                    u_roll = 0.0
                    roll_correcting = False
                    if cur_pitch is not None and pitch_ctrl_active:
                        pitch_err = 0.0 - cur_pitch
                        if abs(pitch_err) > PITCH_THRESHOLD_DEG:
                            p_kp = ASCENT_PITCH_KP if ascending_to_surface else PITCH_KP
                            p_cap = ASCENT_ATT_MAX_US if ascending_to_surface else PITCH_MAX_US
                            u_pitch = clamp(PITCH_SIGN * (p_kp * pitch_err - PITCH_KD * gy), -p_cap, p_cap)

                    if cur_roll is not None and roll_ctrl_active:
                        roll_err = wrap180(0.0 - cur_roll)
                        if abs(roll_err) > roll_enter:
                            roll_latched = True
                        elif abs(roll_err) <= roll_exit:
                            roll_latched = False
                        if roll_latched:
                            roll_correcting = True
                            r_cap = ASCENT_ATT_MAX_US if ascending_to_surface else ROLL_MAX_US
                            u_roll = clamp(ROLL_SIGN * (ROLL_KP * roll_err - ROLL_KD * gx), -r_cap, r_cap)
                    else:
                        roll_latched = False

                    # 4. Surge & Sway
                    u_surge = 0.0
                    if abs(vx_des) > SURGE_THRESHOLD_MPS or abs(vx_est) > SURGE_THRESHOLD_MPS:
                        u_surge = clamp(
                            SURGE_SIGN * (SURGE_FF_US_PER_MPS * vx_des + SURGE_KP * (vx_des - vx_est)),
                            -SURGE_MAX_US, SURGE_MAX_US,
                        )

                    u_sway = 0.0
                    if sway_needed and not roll_correcting:
                        u_sway = clamp(
                            SWAY_SIGN * (SWAY_FF_US_PER_MPS * vy_des + SWAY_KP * (vy_des - vy_est)),
                            -SWAY_MAX_US, SWAY_MAX_US,
                        )

                    # 5. Pool-proven thruster mixing + 1.25x horizontal reverse scaling
                    d1 = u_surge - u_yaw
                    d2 = u_surge + u_yaw
                    if d1 < 0.0:
                        d1 *= HORIZ_REV_SCALE
                    if d2 < 0.0:
                        d2 *= HORIZ_REV_SCALE

                    raw_pwms = [
                        NEUTRAL_PWM + d1,
                        NEUTRAL_PWM + d2,
                        NEUTRAL_PWM + (TRIMS_US[2] if v_trim else 0.0) + u_depth + u_pitch,
                        NEUTRAL_PWM + (TRIMS_US[3] if v_trim else 0.0) + u_depth - u_pitch,
                        NEUTRAL_PWM + (TRIMS_US[4] if v_trim else 0.0) + u_depth + u_roll + u_sway,
                        NEUTRAL_PWM + (TRIMS_US[5] if v_trim else 0.0) + u_depth - u_roll - u_sway,
                    ]

                    next_pwms = list(current_pwms)
                    for i in range(len(PINS)):
                        if i in VERT_INDICES and not roll_ctrl_active:
                            target_pwm = NEUTRAL_PWM
                        else:
                            comp = apply_deadband_comp(raw_pwms[i])
                            rounded = int(round(comp))
                            if rounded <= LIMITS_MIN[i] or rounded >= LIMITS_MAX[i]:
                                saturated = True
                            target_pwm = int(clamp(rounded, LIMITS_MIN[i], LIMITS_MAX[i]))
                        diff = target_pwm - next_pwms[i]
                        if abs(diff) <= MAX_PWM_STEP:
                            next_pwms[i] = target_pwm
                        else:
                            next_pwms[i] += MAX_PWM_STEP if diff > 0 else -MAX_PWM_STEP

                    current_pwms = next_pwms
                    write_pwms(current_pwms, gripper_pwm)

            telemetry = {
                'odom': odom_pkt,
                'dvl_locked': bool(dvl_locked),
                'altitude': altitude,  # metres from the DVL to the floor, None without lock
                'control_status': {
                    'enabled': bool(enabled_out),
                    'fault': bool(fault),
                    'active_mode': active_mode,
                    'thruster_saturated': bool(saturated),
                    'status_msg': status_msg,
                },
                'pwms': current_pwms + [gripper_pwm],
            }
            tx_error = send_telemetry(uart, telemetry)
            if tx_error is None:
                tx_sent += 1
            else:
                if tx_failed == 0:
                    print(f'[UART] Send to Jetson failed: {tx_error}', flush=True)
                tx_failed += 1
                tx_last_error = tx_error

            if (now - last_tx_report) >= TX_REPORT_PERIOD_S:
                ages = None if args.fake_odom else {
                    key: state.sensor_age_s(key) for key in REPORTED_SENSORS}
                print(describe_telemetry(telemetry, ages, tx_sent, tx_failed, tx_last_error),
                      flush=True)
                tx_sent = tx_failed = 0
                tx_last_error = ''
                last_tx_report = now

            if (now - last_print) >= 0.5:
                if sp is not None:
                    sp_str = (
                        f"SP[{sp.get('mode', '')} v={bool(sp.get('valid', False))}] "
                        f"vx={float(sp.get('vx_des', 0.0)):+.2f} vy={float(sp.get('vy_des', 0.0)):+.2f} "
                        f"z={float(sp.get('z_des', 0.0)):.2f} "
                        f"yaw={math.degrees(float(sp.get('yaw_des', 0.0))):+.1f}deg "
                        f"yr={math.degrees(float(sp.get('yaw_rate_des', 0.0))):+.1f}dps"
                    )
                else:
                    sp_str = 'SP[NONE]'
                pwms_all = current_pwms + [gripper_pwm]
                print(
                    f"[{status_msg:16s} en={int(enabled_out)}] {sp_str} | "
                    f"PWM T1={pwms_all[0]} T2={pwms_all[1]} T3={pwms_all[2]} "
                    f"T4={pwms_all[3]} T5={pwms_all[4]} T6={pwms_all[5]} T7={pwms_all[6]}",
                    flush=True,
                )
                last_print = now

            sleep_s = period - (time.monotonic() - now)
            if sleep_s > 0 and stop.wait(sleep_s):
                break
    finally:
        stop.set()
        write_pwms([NEUTRAL_PWM] * len(PINS))
        uart.close()
        if pi is not None:
            pi.stop()
        for t in threads:
            t.join(timeout=1.0)


if __name__ == '__main__':
    main()
