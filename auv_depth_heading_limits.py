#!/usr/bin/env python3
"""2. NIOT SAVe AUV - 4-Axis Hold (TRIM Logic + Per-Thruster Limits + Smooth Deadband).
- Vertical trims & vertical limits ONLY engage when USE_DEPTH_HOLD = True and USE_TRIM = True.
- Safe for surface Heading-only testing (set USE_DEPTH_HOLD = False -> T3-T6 stay at 1500).
Run with: python3 auv_2_trim_with_limits.py
"""
import csv
import math
import os
import signal
import threading
import time
from datetime import datetime, timezone
from pathlib import Path

# =============================================================
# 1. MISSION TARGETS, SWITCHES & THRESHOLDS
# =============================================================
ENABLE_THRUSTERS    = True
TARGET_DEPTH_M      = 0.1
TARGET_YAW_DEG      = 222    # None = auto-lock INS heading at start
HOLD_DURATION_S     = 90.0

USE_DEPTH_HOLD      = True
USE_YAW_HOLD        = True
USE_PITCH_HOLD      = True
USE_ROLL_HOLD       = True

DEPTH_THRESHOLD_M   = 0.05
YAW_THRESHOLD_DEG   = 2
PITCH_THRESHOLD_DEG = 3.0
ROLL_THRESHOLD_DEG  = 3.0

# =============================================================
# 2. THRUSTER TRIMS, PER-THRUSTER LIMITS & DEADBAND COMP
# =============================================================
USE_TRIM = True   # Master switch: set False to zero all trims (air/bench test)

TRIM_T1 = 0       # Right Horizontal (pin 27)
TRIM_T2 = 0       # Left Horizontal  (pin 22)
TRIM_T3 = 107     # Front Vertical   (1500 + 110 = 1610)
TRIM_T4 = 115     # Rear Vertical    (1500 + 115 = 1615)
TRIM_T5 = 60      # Left Wing        (1500 + 55  = 1555)
TRIM_T6 = 60      # Right Wing       (1500 + 55  = 1555)

# Per-thruster (min, max) limits (T3-T6 limits only apply when USE_DEPTH_HOLD & USE_TRIM are True)
THRUSTER_LIMITS = [
    (1410, 1590),     # T1: Right Horizontal (pin 27)
    (1410, 1590),     # T2: Left Horizontal  (pin 22)
    (1570, 1640),     # T3: Front Vertical   (pin 12)
    (1570, 1640),     # T4: Rear Vertical    (pin 18)
    (1550, 1600),     # T5: Left Wing        (pin 4)
    (1550, 1600),     # T6: Right Wing       (pin 17)
    (1500, 1500),     # T7: Gripper          (pin 6)
]

# Smooth deadband compensation: maps (2..45 us) -> (35..45 us)
OUTPUT_DEADBAND_US = 2.0
MIN_EFFECTIVE_US   = 40.0
DEADBAND_RANGE_US  = 50.0

# =============================================================
# 3. CONTROLLER GAINS, SIGNS & SAFETY LIMITS
# =============================================================
DEPTH_KP, DEPTH_KD = 80.0, 20.0
YAW_KP,   YAW_KD   = 2.5,  0.6
PITCH_KP, PITCH_KD = 2.5,  0.5
ROLL_KP,  ROLL_KD  = 2.5,  0.5

DEPTH_SIGN = 1
YAW_SIGN   = 1
PITCH_SIGN = -1
ROLL_SIGN  = -1

DEPTH_MAX_US = 70.0
YAW_MAX_US   = 80.0
PITCH_MAX_US = 70.0
ROLL_MAX_US  = 70.0

# =============================================================
# 4. HARDWARE & LOGGING SETTINGS
# =============================================================
OUTPUT_DIR        = 'AUV_SYNC_LOGS_02-12-2026'
LOG_RATE_HZ       = 10.0
CONTROL_RATE_HZ   = 10.0
BAR30_PERIOD_S    = 0.10
TARE_BAR30_START  = True
SENSOR_TIMEOUT_MS = 500.0
ARM_WAIT_S        = 8.0
MAX_PWM_STEP      = 30

INS_PORT = '/dev/ttyUSB1'
DVL_PORT = '/dev/ttyUSB0'
BAUD     = 115200

PINS = [27, 22, 12, 18, 4, 17, 6]
THRUSTER_NAMES = ['T1_Right_PWM', 'T2_Left_PWM', 'T3_Front_PWM', 'T4_Rear_PWM',
                  'T5_LWing_PWM', 'T6_RWing_PWM', 'T7_Gripper_PWM']
NEUTRAL = 1500
PWM_MIN = 1350
PWM_MAX = 1750


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


def wrap180(angle_deg):
    return (angle_deg + 180.0) % 360.0 - 180.0


def apply_deadband_comp(pwm_val):
    """Smoothly jump ESC deadband (1500 +/- 2..45 us -> 35..45 us)."""
    delta = pwm_val - NEUTRAL
    if abs(delta) < OUTPUT_DEADBAND_US:
        return float(NEUTRAL)
    if abs(delta) < DEADBAND_RANGE_US:
        scaled = MIN_EFFECTIVE_US + (abs(delta) / DEADBAND_RANGE_US) * (DEADBAND_RANGE_US - MIN_EFFECTIVE_US)
        return NEUTRAL + (scaled if delta > 0 else -scaled)
    return pwm_val


def crc8_valid(line):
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
            crc = ((crc << 1) ^ 0x07) & 0xff if crc & 0x80 else (crc << 1) & 0xff
    return crc == expected


def nmea_valid(line):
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


class SyncLogger:
    INS_ATT_COLS = ['Pitch_deg', 'Roll_deg', 'Yaw_deg']
    INS_IMU_COLS = ['GyroX_dps', 'GyroY_dps', 'GyroZ_dps', 'AccelX_mps2', 'AccelY_mps2', 'AccelZ_mps2']
    DVL_COLS     = ['Vx_mps', 'Vy_mps', 'Vz_mps', 'DVL_Valid', 'Altitude_m', 'FOM_mps']
    BAR30_COLS   = ['Depth_m', 'Pressure_mbar', 'Temperature_C']

    def __init__(self, csv_path):
        self.lock = threading.Lock()
        self.start_mono = time.monotonic()
        self.latest = {}
        self.pwm = [NEUTRAL] * len(PINS)

        self.file = open(csv_path, 'w', newline='', buffering=1)
        self.writer = csv.writer(self.file)
        self.writer.writerow(
            ['Timestamp_UTC', 'Elapsed_s']
            + self.INS_ATT_COLS + self.INS_IMU_COLS + self.DVL_COLS + self.BAR30_COLS
            + THRUSTER_NAMES
            + ['INS_Att_Age_ms', 'INS_IMU_Age_ms', 'DVL_Age_ms', 'Bar30_Age_ms']
        )

    def update_sensor(self, key, values):
        mono_ns = time.monotonic_ns()
        with self.lock:
            self.latest[key] = (mono_ns, values)

    def get_fresh(self, key, max_age_ms=SENSOR_TIMEOUT_MS):
        now_ns = time.monotonic_ns()
        with self.lock:
            sample = self.latest.get(key)
            if sample is None:
                return None
            t_ns, vals = sample
            if (now_ns - t_ns) / 1e6 > max_age_ms:
                return None
            return list(vals)

    def update_all_pwms(self, pwms):
        with self.lock:
            self.pwm = [int(round(p)) for p in pwms]

    def write_snapshot(self):
        now_utc = datetime.now(timezone.utc).isoformat(timespec='milliseconds')
        now_mono_ns = time.monotonic_ns()
        elapsed_s = round((now_mono_ns / 1e9) - self.start_mono, 4)
        with self.lock:
            def extract(key, width):
                sample = self.latest.get(key)
                if sample is None:
                    return [''] * width, ''
                t_mono_ns, vals = sample
                return vals, round(max(0.0, (now_mono_ns - t_mono_ns) / 1e6), 1)

            ins_att, att_age = extract('INS_ATTITUDE', len(self.INS_ATT_COLS))
            ins_imu, imu_age = extract('INS_IMU', len(self.INS_IMU_COLS))
            dvl, dvl_age     = extract('DVL_RAW', len(self.DVL_COLS))
            bar30, bar30_age = extract('BAR30_RAW', len(self.BAR30_COLS))
            self.writer.writerow(
                [now_utc, elapsed_s] + ins_att + ins_imu + dvl + bar30
                + list(self.pwm) + [att_age, imu_age, dvl_age, bar30_age]
            )

    def close(self):
        with self.lock:
            self.file.flush()
            os.fsync(self.file.fileno())
            self.file.close()


def sync_writer_loop(logs, stop, rate_hz):
    period = 1.0 / rate_hz
    next_tick = time.monotonic()
    while not stop.is_set():
        logs.write_snapshot()
        next_tick += period
        sleep_s = next_tick - time.monotonic()
        if sleep_s < 0:
            next_tick = time.monotonic()
            sleep_s = 0.0
        if stop.wait(sleep_s):
            break


def serial_reader(kind, port, logs, stop):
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
                            valid = f[4].strip().lower()
                            alt, fom = float(f[5]), float(f[6])
                            if all(math.isfinite(v) for v in (vx, vy, vz, alt, fom)):
                                logs.update_sensor('DVL_RAW', [vx, vy, vz, valid, alt, fom])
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
                                    logs.update_sensor('INS_ATTITUDE', [p, r, y])
                            elif line.startswith('$PSBGI'):
                                vals = list(map(float, f[2:8]))
                                if len(vals) == 6 and all(map(math.isfinite, vals)):
                                    logs.update_sensor('INS_IMU', vals)
                        except (ValueError, IndexError):
                            continue
        except Exception as exc:
            print(f'[{kind}] Error: {exc}; retrying...')
            stop.wait(1.0)


def bar30_reader(logs, stop, interval):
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
        else:
            print('[BAR30] Initialized (freshwater)')
        while not stop.is_set():
            t0 = time.monotonic()
            try:
                if sensor.read():
                    d = max(0.0, sensor.depth() - depth_offset)
                    logs.update_sensor('BAR30_RAW', [d, sensor.pressure(), sensor.temperature()])
            except Exception as exc:
                print(f'[BAR30] Read error: {exc}')
            stop.wait(max(0.0, interval - (time.monotonic() - t0)))
    except Exception as exc:
        print(f'[BAR30] Fatal: {exc}')


def apply_pwms_ramped(pi, target_pwms, current_pwms, logs, active_vert_limits):
    for i, (gpio, tgt) in enumerate(zip(PINS, target_pwms)):
        tgt = apply_deadband_comp(tgt)
        # Bypass vertical thruster limits when depth hold or trim is OFF (keeps T3-T6 at 1500)
        if i in (2, 3, 4, 5) and not active_vert_limits:
            lo, hi = PWM_MIN, PWM_MAX
        else:
            lo, hi = THRUSTER_LIMITS[i]
        tgt = int(clamp(round(tgt), max(PWM_MIN, lo), min(PWM_MAX, hi)))
        diff = tgt - current_pwms[i]
        if abs(diff) <= MAX_PWM_STEP:
            current_pwms[i] = tgt
        else:
            current_pwms[i] += MAX_PWM_STEP if diff > 0 else -MAX_PWM_STEP
        if pi is not None:
            pi.set_servo_pulsewidth(gpio, current_pwms[i])
    logs.update_all_pwms(current_pwms)


def apply_neutral_now(pi, logs):
    neutral = [NEUTRAL] * len(PINS)
    if pi is not None:
        for gpio in PINS:
            pi.set_servo_pulsewidth(gpio, NEUTRAL)
    logs.update_all_pwms(neutral)


def main():
    output_dir = Path(OUTPUT_DIR)
    output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = output_dir / datetime.now().strftime('AUV_TRIM_LIMITS_OLD_%d-%m-%Y_%H-%M-%S.csv')

    logs = SyncLogger(csv_path)
    stop = threading.Event()
    pi = None
    current_pwms = [NEUTRAL] * len(PINS)

    signal.signal(signal.SIGINT, lambda s, f: stop.set())
    signal.signal(signal.SIGTERM, lambda s, f: stop.set())

    threads = [
        threading.Thread(target=serial_reader, args=('INS', INS_PORT, logs, stop), daemon=True),
        threading.Thread(target=serial_reader, args=('DVL', DVL_PORT, logs, stop), daemon=True),
        threading.Thread(target=bar30_reader, args=(logs, stop, BAR30_PERIOD_S), daemon=True),
        threading.Thread(target=sync_writer_loop, args=(logs, stop, LOG_RATE_HZ), daemon=True),
    ]

    try:
        for t in threads:
            t.start()
        print('Logging to:', csv_path)

        if ENABLE_THRUSTERS:
            import pigpio
            pi = pigpio.pi()
            if not pi.connected:
                raise RuntimeError('pigpio daemon not running; start with sudo pigpiod')
            print(f'[PWM] Arming at 1500 us for {ARM_WAIT_S} s...')
            apply_neutral_now(pi, logs)
            if stop.wait(ARM_WAIT_S):
                return
        else:
            print('[DRY RUN] Thrusters disabled')
            apply_neutral_now(None, logs)
            if stop.wait(2.0):
                return

        h_trim = USE_TRIM and USE_YAW_HOLD
        v_trim = USE_TRIM and USE_DEPTH_HOLD
        tr1 = TRIM_T1 if h_trim else 0
        tr2 = TRIM_T2 if h_trim else 0
        tr3 = TRIM_T3 if v_trim else 0
        tr4 = TRIM_T4 if v_trim else 0
        tr5 = TRIM_T5 if v_trim else 0
        tr6 = TRIM_T6 if v_trim else 0

        target_yaw = TARGET_YAW_DEG
        prev_depth = None
        period = 1.0 / CONTROL_RATE_HZ
        start_time = time.monotonic()
        last_time = start_time
        last_print = 0.0

        print(f'[HOLD] Mode 2: TRIM + LIMITS + DEADBAND for {HOLD_DURATION_S} s (v_trim={v_trim})')

        while not stop.is_set():
            now = time.monotonic()
            elapsed = now - start_time
            if elapsed >= HOLD_DURATION_S:
                break
            dt = max(1e-3, now - last_time)
            last_time = now

            u_depth = u_yaw = u_pitch = u_roll = 0.0

            bar = logs.get_fresh('BAR30_RAW')
            cur_depth = bar[0] if bar is not None else None
            if USE_DEPTH_HOLD and cur_depth is not None:
                depth_err = TARGET_DEPTH_M - cur_depth
                depth_rate = 0.0 if prev_depth is None else (cur_depth - prev_depth) / dt
                prev_depth = cur_depth
                if abs(depth_err) > DEPTH_THRESHOLD_M:
                    u_depth = clamp(DEPTH_SIGN * (DEPTH_KP * depth_err - DEPTH_KD * depth_rate), -DEPTH_MAX_US, DEPTH_MAX_US)

            att = logs.get_fresh('INS_ATTITUDE')
            imu = logs.get_fresh('INS_IMU')
            cur_pitch = cur_roll = cur_yaw = None
            if att is not None:
                cur_pitch, cur_roll, cur_yaw = att
                gx, gy, gz = (imu[0], imu[1], imu[2]) if imu is not None else (0.0, 0.0, 0.0)
                if target_yaw is None:
                    target_yaw = cur_yaw
                    print(f'[YAW] Locked heading target: {target_yaw:.2f} deg')
                if USE_YAW_HOLD:
                    yaw_err = wrap180(target_yaw - cur_yaw)
                    if abs(yaw_err) > YAW_THRESHOLD_DEG:
                        u_yaw = clamp(YAW_SIGN * (YAW_KP * yaw_err - YAW_KD * gz), -YAW_MAX_US, YAW_MAX_US)
                if USE_PITCH_HOLD:
                    pitch_err = 0.0 - cur_pitch
                    if abs(pitch_err) > PITCH_THRESHOLD_DEG:
                        u_pitch = clamp(PITCH_SIGN * (PITCH_KP * pitch_err - PITCH_KD * gy), -PITCH_MAX_US, PITCH_MAX_US)
                if USE_ROLL_HOLD:
                    roll_err = 0.0 - cur_roll
                    if abs(roll_err) > ROLL_THRESHOLD_DEG:
                        u_roll = clamp(ROLL_SIGN * (ROLL_KP * roll_err - ROLL_KD * gx), -ROLL_MAX_US, ROLL_MAX_US)

            t1 = NEUTRAL + tr1 - u_yaw
            t2 = NEUTRAL + tr2 + u_yaw
            t3 = NEUTRAL + tr3 + u_depth + u_pitch
            t4 = NEUTRAL + tr4 + u_depth - u_pitch
            t5 = NEUTRAL + tr5 + u_depth + u_roll
            t6 = NEUTRAL + tr6 + u_depth - u_roll
            t7 = NEUTRAL

            apply_pwms_ramped(pi, [t1, t2, t3, t4, t5, t6, t7], current_pwms, logs, active_vert_limits=v_trim)

            if now - last_print >= 0.5:
                d_s = f'{cur_depth:.2f}m' if cur_depth is not None else 'NO_DATA'
                p_s = f'{cur_pitch:+.1f}' if cur_pitch is not None else '--'
                r_s = f'{cur_roll:+.1f}' if cur_roll is not None else '--'
                y_s = f'{cur_yaw:.1f}' if cur_yaw is not None else '--'
                print(
                    f'[{elapsed:4.1f}/{HOLD_DURATION_S:.0f}s] D={d_s} P={p_s} R={r_s} Y={y_s} | '
                    f'PWM T1={current_pwms[0]} T2={current_pwms[1]} T3={current_pwms[2]} '
                    f'T4={current_pwms[3]} T5={current_pwms[4]} T6={current_pwms[5]}'
                )
                last_print = now

            sleep_s = period - (time.monotonic() - now)
            if sleep_s > 0 and stop.wait(sleep_s):
                break
        print('[DONE] Hold duration finished')

    finally:
        stop.set()
        print('[SAFE] Setting all thrusters to 1500 us')
        apply_neutral_now(pi, logs)
        if pi is not None:
            pi.stop()
        for t in threads:
            t.join(timeout=1.0)
        logs.close()
        print('[SAVED]', csv_path)


if __name__ == '__main__':
    main()