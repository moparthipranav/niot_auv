#!/usr/bin/env python3
"""Raspberry Pi 5 hardware I/O daemon (pure Python, no ROS 2 required).

Reads INS (/dev/ttyUSB1), DVL (/dev/ttyUSB0), and Bar30 (I2C) and streams
JSON packets over UDP to the Main Compute. Receives 7-channel PWM commands
over UDP and drives pigpio pins with a 0.5 s watchdog failsafe (1500 us).
"""
import argparse
import json
import math
import signal
import socket
import threading
import time

INS_PORT = '/dev/ttyUSB1'
DVL_PORT = '/dev/ttyUSB0'
BAUD = 115200
BAR30_PERIOD_S = 0.05
TARE_BAR30_START = True
SENSOR_TIMEOUT_MS = 500.0

PINS = [27, 22, 12, 18, 4, 17, 6]
NEUTRAL_PWM = 1500
PWM_MIN = 1350
PWM_MAX = 1750


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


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


class SensorCache:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.latest = {}

    def update(self, key: str, values) -> None:
        now_ns = time.monotonic_ns()
        with self.lock:
            self.latest[key] = (now_ns, values)

    def snapshot(self) -> dict:
        now_ns = time.monotonic_ns()

        def extract(key: str):
            sample = self.latest.get(key)
            if sample is None:
                return None, None
            t_ns, vals = sample
            age_ms = round(max(0.0, (now_ns - t_ns) / 1e6), 1)
            return vals, age_ms

        with self.lock:
            att, att_age = extract('INS_ATTITUDE')
            imu, imu_age = extract('INS_IMU')
            dvl, dvl_age = extract('DVL_RAW')
            bar, bar_age = extract('BAR30_RAW')

        return {
            'ins_att': att,
            'ins_imu': imu,
            'dvl': dvl,
            'bar30': bar,
            'ages_ms': {
                'ins_att': att_age,
                'ins_imu': imu_age,
                'dvl': dvl_age,
                'bar30': bar_age,
            },
        }


def serial_reader(kind: str, port: str, cache: SensorCache, stop: threading.Event) -> None:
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
                                cache.update('DVL_RAW', [vx, vy, vz, valid, alt, fom])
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
                                    cache.update('INS_ATTITUDE', [p, r, y])
                            elif line.startswith('$PSBGI'):
                                vals = list(map(float, f[2:8]))
                                if len(vals) == 6 and all(map(math.isfinite, vals)):
                                    cache.update('INS_IMU', vals)
                        except (ValueError, IndexError):
                            continue
        except Exception as exc:
            print(f'[{kind}] Error: {exc}; retrying...')
            stop.wait(1.0)


def bar30_reader(cache: SensorCache, stop: threading.Event, interval: float) -> None:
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
                    cache.update('BAR30_RAW', [d, sensor.pressure(), sensor.temperature()])
            except Exception as exc:
                print(f'[BAR30] Read error: {exc}')
            stop.wait(max(0.0, interval - (time.monotonic() - t0)))
    except Exception as exc:
        print(f'[BAR30] Fatal: {exc}')


def pwm_receiver_loop(
    listen_port: int,
    watchdog_sec: float,
    arm_wait_s: float,
    dry_run: bool,
    stop: threading.Event,
) -> None:
    pi = None
    if not dry_run:
        import pigpio

        pi = pigpio.pi()
        if not pi.connected:
            raise RuntimeError('pigpio daemon not running; start with sudo pigpiod')

    def write_pwms(pwms):
        if pi is None:
            return
        for gpio, pwm in zip(PINS, pwms):
            pi.set_servo_pulsewidth(gpio, int(clamp(pwm, PWM_MIN, PWM_MAX)))

    write_pwms([NEUTRAL_PWM] * len(PINS))
    print(f'[PWM] Arming at {NEUTRAL_PWM} us for {arm_wait_s} s...')
    if stop.wait(arm_wait_s):
        write_pwms([NEUTRAL_PWM] * len(PINS))
        if pi is not None:
            pi.stop()
        return

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(('0.0.0.0', listen_port))
    sock.settimeout(0.1)
    last_cmd_mono = 0.0
    in_failsafe = True

    print(f'[PWM] Listening on UDP 0.0.0.0:{listen_port}')
    try:
        while not stop.is_set():
            try:
                data, _ = sock.recvfrom(1024)
                payload = json.loads(data.decode('utf-8'))
                pwms = payload.get('pwms', payload) if isinstance(payload, dict) else payload
                if isinstance(pwms, list) and len(pwms) == len(PINS):
                    clean = [int(clamp(round(float(p)), PWM_MIN, PWM_MAX)) for p in pwms]
                    write_pwms(clean)
                    last_cmd_mono = time.monotonic()
                    in_failsafe = False
            except socket.timeout:
                pass
            except (ValueError, KeyError, TypeError):
                continue

            if not in_failsafe and (time.monotonic() - last_cmd_mono) > watchdog_sec:
                write_pwms([NEUTRAL_PWM] * len(PINS))
                in_failsafe = True
                print('[PWM] Watchdog timeout -> 1500 us neutral')
    finally:
        write_pwms([NEUTRAL_PWM] * len(PINS))
        sock.close()
        if pi is not None:
            pi.stop()


def main() -> None:
    parser = argparse.ArgumentParser(description='Pi 5 AUV Sensor & PWM UDP Daemon')
    parser.add_argument('--main-ip', default='192.168.10.1', help='Main compute IP address')
    parser.add_argument('--sensor-port', type=int, default=5005, help='UDP port for outgoing sensors')
    parser.add_argument('--pwm-port', type=int, default=5006, help='UDP port for incoming PWMs')
    parser.add_argument('--rate-hz', type=float, default=30.0, help='Sensor UDP stream rate')
    parser.add_argument('--watchdog-sec', type=float, default=0.5, help='PWM watchdog timeout')
    parser.add_argument('--arm-wait-s', type=float, default=8.0, help='ESC arming neutral wait')
    parser.add_argument('--dry-run', action='store_true', help='Disable pigpio hardware output')
    args = parser.parse_args()

    cache = SensorCache()
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda s, f: stop.set())
    signal.signal(signal.SIGTERM, lambda s, f: stop.set())

    threads = [
        threading.Thread(target=serial_reader, args=('INS', INS_PORT, cache, stop), daemon=True),
        threading.Thread(target=serial_reader, args=('DVL', DVL_PORT, cache, stop), daemon=True),
        threading.Thread(target=bar30_reader, args=(cache, stop, BAR30_PERIOD_S), daemon=True),
        threading.Thread(
            target=pwm_receiver_loop,
            args=(args.pwm_port, args.watchdog_sec, args.arm_wait_s, args.dry_run, stop),
            daemon=True,
        ),
    ]
    for t in threads:
        t.start()

    tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    period = 1.0 / max(args.rate_hz, 1.0)
    print(f'[UDP] Streaming sensors to {args.main_ip}:{args.sensor_port} at {args.rate_hz} Hz')

    try:
        while not stop.is_set():
            t0 = time.monotonic()
            packet = json.dumps(cache.snapshot()).encode('utf-8')
            tx_sock.sendto(packet, (args.main_ip, args.sensor_port))
            sleep_s = period - (time.monotonic() - t0)
            if sleep_s > 0 and stop.wait(sleep_s):
                break
    finally:
        stop.set()
        tx_sock.close()
        for t in threads:
            t.join(timeout=1.0)


if __name__ == '__main__':
    main()
