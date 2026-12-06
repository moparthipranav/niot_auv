import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float64MultiArray, Int32MultiArray

from auv_interfaces.msg import ControlStatus, MotionSetpoint

NEUTRAL_PWM = 1500
PWM_MIN = 1350
PWM_MAX = 1750

# Default 6x6 allocation matrix for NIOT SAVe AUV (gripper T7 belongs to payload):
# Rows: [Surge, Sway, Depth, Roll, Pitch, Yaw]
# Cols: [T1(R_Horiz), T2(L_Horiz), T3(Front_V), T4(Rear_V), T5(L_Wing), T6(R_Wing)]
DEFAULT_ALLOCATION_MATRIX = [
    1.0,  1.0,  0.0,  0.0,  0.0,  0.0,   # Surge
    0.0,  0.0,  0.0,  0.0,  0.0,  0.0,   # Sway
    0.0,  0.0,  1.0,  1.0,  1.0,  1.0,   # Depth / Heave
    0.0,  0.0,  0.0,  0.0,  1.0, -1.0,   # Roll
    0.0,  0.0,  1.0, -1.0,  0.0,  0.0,   # Pitch
    -1.0, 1.0,  0.0,  0.0,  0.0,  0.0,   # Yaw
]

DEFAULT_TRIMS = [0.0, 0.0, 107.0, 115.0, 60.0, 60.0]
DEFAULT_LIMITS_MIN = [1410, 1410, 1570, 1570, 1550, 1550]
DEFAULT_LIMITS_MAX = [1590, 1590, 1640, 1640, 1600, 1600]
DEFAULT_PINS = [27, 22, 12, 18, 4, 17]


def clamp(value: float, min_value: float, max_value: float) -> float:
    return max(min_value, min(value, max_value))


def normalize_angle(angle_rad: float) -> float:
    """Normalize an angle to [-pi, pi]."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi

# A quaternion is a four-dimensional number system that extends complex numbers which are widely used to represent the 3-D rotions smoothly and compactly
def rpy_from_quaternion(q) -> Tuple[float, float, float]:
    """Convert geometry_msgs Quaternion to (roll, pitch, yaw) in radians."""
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


@dataclass
class PIDAxis:
    """Single-axis PID controller with error deadzone and integral anti-windup."""

    kp: float  # Proportional gain (Reacts to the current error e(t)). Large error products a stronger corrective commands
    ki: float  # Intergral(I) Accumulates past error over time to eliminate steady state offset (such as slight positive/negative buoyancy) in depth or constant trim bias 
    kd: float  # Derivative(D) react to the rate of change of error to damp overshoot and oscillation as the axis approaches its target
    i_max: float
    max_output: float
    deadzone: float = 0.0
    sign: float = 1.0
    integral: float = 0.0

    def reset(self) -> None:
        self.integral = 0.0

    def update(self, error: float, rate_meas: float, dt: float, rate_des: float = 0.0) -> float:
        if abs(error) <= self.deadzone:
            # Freeze integral inside deadzone to avoid hunting/chatter
            if abs(rate_des) <= 1e-6:
                return 0.0
            d_only = self.sign * self.kd * (rate_des - rate_meas)
            return clamp(d_only, -self.max_output, self.max_output)

        if self.ki > 0.0 and dt > 0.0:
            self.integral = clamp(self.integral + error * dt, -self.i_max, self.i_max)
        else:
            self.integral = 0.0

        raw = self.sign * (
            self.kp * error
            + self.ki * self.integral
            + self.kd * (rate_des - rate_meas)
        )
        return clamp(raw, -self.max_output, self.max_output)


class MotionControlServer(Node):
    """6-DOF PID + thruster allocation + ESC conditioning server."""

    def __init__(self) -> None:
        super().__init__("motion_control_server")

        # Timing and safety parameters
        self.declare_parameter("control_rate_hz", 30.0)
        self.declare_parameter("setpoint_timeout_sec", 1.5)
        self.declare_parameter("odometry_timeout_sec", 0.5)
        self.declare_parameter("arm_wait_s", 8.0)

        # Thruster geometry & hardware parameters
        self.declare_parameter("thruster_count", 6)
        self.declare_parameter("allocation_matrix", DEFAULT_ALLOCATION_MATRIX)
        self.declare_parameter("vertical_thruster_indices", [2, 3, 4, 5])
        self.declare_parameter("horizontal_thruster_indices", [0, 1])

        self.declare_parameter("use_trim", True)
        self.declare_parameter("trims_us", DEFAULT_TRIMS)
        self.declare_parameter("thruster_limits_min", DEFAULT_LIMITS_MIN)
        self.declare_parameter("thruster_limits_max", DEFAULT_LIMITS_MAX)

        # ESC deadband compensation & slew-rate ramping (10 us/tick @ 30 Hz == 300 us/s)
        self.declare_parameter("output_deadband_us", 2.0)
        self.declare_parameter("min_effective_us", 40.0)
        self.declare_parameter("deadband_range_us", 50.0)
        self.declare_parameter("max_pwm_step", 10)
        self.declare_parameter("pwm_scale_us", 200.0)

        # Optional direct pigpio output
        self.declare_parameter("enable_hardware_pwm", False)
        self.declare_parameter("thruster_pins", DEFAULT_PINS)

        # Axis enable switches
        self.declare_parameter("use_depth_hold", True)
        self.declare_parameter("use_yaw_hold", True)
        self.declare_parameter("use_pitch_hold", True)
        self.declare_parameter("use_roll_hold", True)

        # Axis signs & deadzones
        self.declare_parameter("depth_sign", 1.0)
        self.declare_parameter("yaw_sign", 1.0)
        self.declare_parameter("pitch_sign", -1.0)
        self.declare_parameter("roll_sign", -1.0)

        self.declare_parameter("thresholds.depth_m", 0.05)
        self.declare_parameter("thresholds.yaw_deg", 2.0)
        self.declare_parameter("thresholds.pitch_deg", 3.0)
        self.declare_parameter("thresholds.roll_deg", 3.0)
        self.declare_parameter("thresholds.surge_mps", 0.02)
        self.declare_parameter("thresholds.sway_mps", 0.02)

        # 6-DOF PID gains (wrench units are PWM-us equivalents scaled through pinv(B))
        self.declare_parameter("gains.surge_kp", 120.0)
        self.declare_parameter("gains.surge_ki", 15.0)
        self.declare_parameter("gains.surge_kd", 10.0)
        self.declare_parameter("gains.surge_ff", 120.0)
        self.declare_parameter("gains.surge_i_max", 40.0)
        self.declare_parameter("gains.surge_max", 160.0)

        self.declare_parameter("gains.sway_kp", 120.0)
        self.declare_parameter("gains.sway_ki", 0.0)
        self.declare_parameter("gains.sway_kd", 10.0)
        self.declare_parameter("gains.sway_ff", 0.0)
        self.declare_parameter("gains.sway_i_max", 40.0)
        self.declare_parameter("gains.sway_max", 160.0)

        self.declare_parameter("gains.depth_kp", 320.0)   # 4 * 80.0 us/m
        self.declare_parameter("gains.depth_ki", 0.0)
        self.declare_parameter("gains.depth_kd", 80.0)    # 4 * 20.0 us/(m/s)
        self.declare_parameter("gains.depth_i_max", 80.0)
        self.declare_parameter("gains.depth_max", 280.0)  # 4 * 70.0 us

        self.declare_parameter("gains.yaw_kp", 286.5)     # 2 * 2.5 * 180/pi
        self.declare_parameter("gains.yaw_ki", 0.0)
        self.declare_parameter("gains.yaw_kd", 68.8)      # 2 * 0.6 * 180/pi
        self.declare_parameter("gains.yaw_i_max", 40.0)
        self.declare_parameter("gains.yaw_max", 160.0)    # 2 * 80.0 us

        self.declare_parameter("gains.pitch_kp", 286.5)   # 2 * 2.5 * 180/pi
        self.declare_parameter("gains.pitch_ki", 0.0)
        self.declare_parameter("gains.pitch_kd", 57.3)    # 2 * 0.5 * 180/pi
        self.declare_parameter("gains.pitch_i_max", 40.0)
        self.declare_parameter("gains.pitch_max", 140.0)  # 2 * 70.0 us

        self.declare_parameter("gains.roll_kp", 286.5)
        self.declare_parameter("gains.roll_ki", 0.0)
        self.declare_parameter("gains.roll_kd", 57.3)
        self.declare_parameter("gains.roll_i_max", 40.0)
        self.declare_parameter("gains.roll_max", 140.0)

        self._load_parameters()

        self._enabled = False
        self._setpoint: Optional[MotionSetpoint] = None
        self._setpoint_time: Optional[float] = None
        self._odom: Optional[Odometry] = None
        self._odom_time: Optional[float] = None
        self._last_mode: str = ""
        self._sway_warned: bool = False
        self._last_loop_time: float = time.monotonic()
        self._start_time: float = self._last_loop_time
        self._armed: bool = self._arm_wait_s <= 0.0
        self._current_pwms: List[int] = [NEUTRAL_PWM] * self._thruster_count

        self._pi = None
        if self._enable_hardware_pwm:
            self._init_pigpio()

        self._thruster_pub = self.create_publisher(Float64MultiArray, "/thrusters/command", 10)
        self._pwm_pub = self.create_publisher(Int32MultiArray, "/thrusters/pwm", 10)
        self._status_pub = self.create_publisher(ControlStatus, "/control/status", 10)

        self.create_subscription(MotionSetpoint, "/guidance/setpoint", self._setpoint_cb, 10)
        self.create_subscription(Odometry, "/odometry/filtered", self._odometry_cb, 10)
        self.create_subscription(Bool, "/control/enable", self._enable_cb, 10)

        rate = max(float(self.get_parameter("control_rate_hz").value), 1.0)
        self.create_timer(1.0 / rate, self._control_loop)

    def _load_parameters(self) -> None:
        self._setpoint_timeout = float(self.get_parameter("setpoint_timeout_sec").value)
        self._odometry_timeout = float(self.get_parameter("odometry_timeout_sec").value)
        self._arm_wait_s = float(self.get_parameter("arm_wait_s").value)

        self._thruster_count = int(self.get_parameter("thruster_count").value)
        self._vert_indices = set(int(i) for i in self.get_parameter("vertical_thruster_indices").value)
        self._horiz_indices = set(int(i) for i in self.get_parameter("horizontal_thruster_indices").value)

        self._use_trim = bool(self.get_parameter("use_trim").value)
        self._trims = list(self.get_parameter("trims_us").value)
        self._limits_min = list(self.get_parameter("thruster_limits_min").value)
        self._limits_max = list(self.get_parameter("thruster_limits_max").value)

        self._output_deadband_us = float(self.get_parameter("output_deadband_us").value)
        self._min_effective_us = float(self.get_parameter("min_effective_us").value)
        self._deadband_range_us = float(self.get_parameter("deadband_range_us").value)
        self._max_pwm_step = int(self.get_parameter("max_pwm_step").value)
        self._pwm_scale_us = max(float(self.get_parameter("pwm_scale_us").value), 1.0)

        self._enable_hardware_pwm = bool(self.get_parameter("enable_hardware_pwm").value)
        self._pins = [int(p) for p in self.get_parameter("thruster_pins").value]

        self._use_depth_hold = bool(self.get_parameter("use_depth_hold").value)
        self._use_yaw_hold = bool(self.get_parameter("use_yaw_hold").value)
        self._use_pitch_hold = bool(self.get_parameter("use_pitch_hold").value)
        self._use_roll_hold = bool(self.get_parameter("use_roll_hold").value)

        flat_matrix = list(self.get_parameter("allocation_matrix").value)
        expected_size = self._thruster_count * 6
        self._allocation: Optional[np.ndarray] = None
        self._allocation_pinv: Optional[np.ndarray] = None
        if self._thruster_count > 0 and len(flat_matrix) == expected_size:
            self._allocation = np.array(flat_matrix, dtype=float).reshape((6, self._thruster_count))
            self._allocation_pinv = np.linalg.pinv(self._allocation)
        else:
            self.get_logger().error(
                "Thruster allocation is not configured correctly; output will remain zero. "
                "Set thruster_count and a row-major 6 x thruster_count allocation_matrix."
            )

        self._surge_ff = float(self.get_parameter("gains.surge_ff").value)
        self._sway_ff = float(self.get_parameter("gains.sway_ff").value)
        self._sway_actuated = (
            self._allocation is not None and bool(np.any(np.abs(self._allocation[1, :]) > 1e-6))
        )
        self._pids: Dict[str, PIDAxis] = {
            "surge": PIDAxis(
                kp=float(self.get_parameter("gains.surge_kp").value),
                ki=float(self.get_parameter("gains.surge_ki").value),
                kd=float(self.get_parameter("gains.surge_kd").value),
                i_max=float(self.get_parameter("gains.surge_i_max").value),
                max_output=float(self.get_parameter("gains.surge_max").value),
                deadzone=float(self.get_parameter("thresholds.surge_mps").value),
                sign=1.0,
            ),
            "sway": PIDAxis(
                kp=float(self.get_parameter("gains.sway_kp").value),
                ki=float(self.get_parameter("gains.sway_ki").value),
                kd=float(self.get_parameter("gains.sway_kd").value),
                i_max=float(self.get_parameter("gains.sway_i_max").value),
                max_output=float(self.get_parameter("gains.sway_max").value),
                deadzone=float(self.get_parameter("thresholds.sway_mps").value),
                sign=1.0,
            ),
            "depth": PIDAxis(
                kp=float(self.get_parameter("gains.depth_kp").value),
                ki=float(self.get_parameter("gains.depth_ki").value),
                kd=float(self.get_parameter("gains.depth_kd").value),
                i_max=float(self.get_parameter("gains.depth_i_max").value),
                max_output=float(self.get_parameter("gains.depth_max").value),
                deadzone=float(self.get_parameter("thresholds.depth_m").value),
                sign=float(self.get_parameter("depth_sign").value),
            ),
            "roll": PIDAxis(
                kp=float(self.get_parameter("gains.roll_kp").value),
                ki=float(self.get_parameter("gains.roll_ki").value),
                kd=float(self.get_parameter("gains.roll_kd").value),
                i_max=float(self.get_parameter("gains.roll_i_max").value),
                max_output=float(self.get_parameter("gains.roll_max").value),
                deadzone=math.radians(float(self.get_parameter("thresholds.roll_deg").value)),
                sign=float(self.get_parameter("roll_sign").value),
            ),
            "pitch": PIDAxis(
                kp=float(self.get_parameter("gains.pitch_kp").value),
                ki=float(self.get_parameter("gains.pitch_ki").value),
                kd=float(self.get_parameter("gains.pitch_kd").value),
                i_max=float(self.get_parameter("gains.pitch_i_max").value),
                max_output=float(self.get_parameter("gains.pitch_max").value),
                deadzone=math.radians(float(self.get_parameter("thresholds.pitch_deg").value)),
                sign=float(self.get_parameter("pitch_sign").value),
            ),
            "yaw": PIDAxis(
                kp=float(self.get_parameter("gains.yaw_kp").value),
                ki=float(self.get_parameter("gains.yaw_ki").value),
                kd=float(self.get_parameter("gains.yaw_kd").value),
                i_max=float(self.get_parameter("gains.yaw_i_max").value),
                max_output=float(self.get_parameter("gains.yaw_max").value),
                deadzone=math.radians(float(self.get_parameter("thresholds.yaw_deg").value)),
                sign=float(self.get_parameter("yaw_sign").value),
            ),
        }

    def _init_pigpio(self) -> None:
        try:
            import pigpio

            self._pi = pigpio.pi()
            if not self._pi.connected:
                self.get_logger().error("pigpio daemon not running; hardware PWM disabled.")
                self._pi = None
            else:
                self._write_hardware_pwms([NEUTRAL_PWM] * self._thruster_count)
        except Exception as exc:
            self.get_logger().error(f"Failed to initialize pigpio: {exc}")
            self._pi = None

    def _reset_pids(self) -> None:
        for pid in self._pids.values():
            pid.reset()

    def _setpoint_cb(self, msg: MotionSetpoint) -> None:
        self._setpoint = msg
        self._setpoint_time = time.monotonic()

    def _odometry_cb(self, msg: Odometry) -> None:
        self._odom = msg
        self._odom_time = time.monotonic()

    def _enable_cb(self, msg: Bool) -> None:
        new_state = bool(msg.data)
        if not new_state and self._enabled:
            self._reset_pids()
            self._publish_neutral_now()
        self._enabled = new_state

    def _write_hardware_pwms(self, pwms: List[int]) -> None:
        if self._pi is None:
            return
        for pin, pwm in zip(self._pins, pwms):
            self._pi.set_servo_pulsewidth(pin, int(pwm))

    def _publish_outputs(self, pwms: List[int]) -> None:
        norm = [(p - NEUTRAL_PWM) / self._pwm_scale_us for p in pwms]

        cmd_msg = Float64MultiArray()
        cmd_msg.data = norm
        self._thruster_pub.publish(cmd_msg)

        pwm_msg = Int32MultiArray()
        pwm_msg.data = [int(p) for p in pwms]
        self._pwm_pub.publish(pwm_msg)

        self._write_hardware_pwms(pwms)

    def _publish_neutral_now(self) -> None:
        self._current_pwms = [NEUTRAL_PWM] * self._thruster_count
        self._publish_outputs(self._current_pwms)

    def _publish_status(
        self,
        enabled: bool,
        fault: bool,
        text: str,
        mode: str = "",
        saturated: bool = False,
    ) -> None:
        msg = ControlStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.enabled = enabled
        msg.fault = fault
        msg.status_msg = text
        msg.active_mode = mode
        msg.thruster_saturated = saturated
        self._status_pub.publish(msg)

    def _apply_deadband_comp(self, pwm_val: float) -> float:
        delta = pwm_val - NEUTRAL_PWM
        if abs(delta) < self._output_deadband_us:
            return float(NEUTRAL_PWM)
        if abs(delta) < self._deadband_range_us:
            span = self._deadband_range_us - self._min_effective_us
            scaled = self._min_effective_us + (abs(delta) / self._deadband_range_us) * span
            return NEUTRAL_PWM + (scaled if delta > 0.0 else -scaled)
        return pwm_val

    def _resolve_mode_flags(self, setpoint: MotionSetpoint) -> Tuple[bool, bool, bool]:
        """Return (depth_active, h_trim_active, v_trim_active) from setpoint.mode."""
        mode = (setpoint.mode or "").upper()
        if mode in ("DISARM", "STOP"):
            return False, False, False

        if mode == "SURFACE_YAW" or (mode == "SURFACE_OCTAGON" and float(setpoint.z_des) <= 0.05):
            depth_active = False
        else:
            depth_active = self._use_depth_hold

        h_trim = self._use_trim and self._use_yaw_hold
        v_trim = self._use_trim and depth_active
        return depth_active, h_trim, v_trim

    def _condition_and_ramp_pwms(
        self,
        raw_deltas: np.ndarray,
        depth_active: bool,
        h_trim: bool,
        v_trim: bool,
    ) -> Tuple[List[int], bool]:
        saturated = False
        next_pwms = list(self._current_pwms)

        for i in range(self._thruster_count):
            if i in self._vert_indices and not depth_active:
                # Keep vertical thrusters neutral and bypass vertical limits when depth hold is OFF
                target_pwm = NEUTRAL_PWM
            else:
                trim = 0.0
                if i < len(self._trims):
                    if i in self._horiz_indices and h_trim:
                        trim = float(self._trims[i])
                    elif i in self._vert_indices and v_trim:
                        trim = float(self._trims[i])

                raw_pwm = NEUTRAL_PWM + trim + float(raw_deltas[i])
                comp_pwm = self._apply_deadband_comp(raw_pwm)

                lo = self._limits_min[i] if i < len(self._limits_min) else PWM_MIN
                hi = self._limits_max[i] if i < len(self._limits_max) else PWM_MAX
                lo = max(PWM_MIN, int(lo))
                hi = min(PWM_MAX, int(hi))

                rounded = int(round(comp_pwm))
                if rounded <= lo or rounded >= hi:
                    if lo < hi:
                        saturated = True
                target_pwm = int(clamp(rounded, lo, hi))

            diff = target_pwm - next_pwms[i]
            if abs(diff) <= self._max_pwm_step:
                next_pwms[i] = target_pwm
            else:
                next_pwms[i] += self._max_pwm_step if diff > 0 else -self._max_pwm_step

        self._current_pwms = next_pwms
        return next_pwms, saturated

    def _control_loop(self) -> None:
        now = time.monotonic()
        dt = max(1e-3, now - self._last_loop_time)
        self._last_loop_time = now

        if not self._armed:
            if (now - self._start_time) < self._arm_wait_s:
                self._publish_neutral_now()
                self._publish_status(False, False, "Arming")
                return
            self._armed = True
            self.get_logger().info("ESC arming wait complete.")

        if not self._enabled:
            self._reset_pids()
            self._publish_neutral_now()
            self._publish_status(False, False, "Disabled")
            return

        odom_fresh = (
            self._odom is not None
            and self._odom_time is not None
            and (now - self._odom_time) < self._odometry_timeout
        )
        if not odom_fresh:
            self._reset_pids()
            self._publish_neutral_now()
            self._publish_status(True, True, "Odometry timeout")
            return

        setpoint_fresh = (
            self._setpoint is not None
            and self._setpoint_time is not None
            and (now - self._setpoint_time) < self._setpoint_timeout
        )
        if not setpoint_fresh:
            self._reset_pids()
            self._publish_neutral_now()
            self._publish_status(True, True, "Setpoint timeout")
            return

        setpoint = self._setpoint
        if not setpoint.valid:
            self._reset_pids()
            self._publish_neutral_now()
            self._publish_status(True, True, "Invalid setpoint", mode=setpoint.mode)
            return

        if self._allocation_pinv is None:
            self._reset_pids()
            self._publish_neutral_now()
            self._publish_status(True, True, "Thruster allocation not configured", mode=setpoint.mode)
            return

        if setpoint.mode != self._last_mode:
            self._reset_pids()
            self._last_mode = setpoint.mode

        depth_active, h_trim, v_trim = self._resolve_mode_flags(setpoint)
        if (setpoint.mode or "").upper() in ("DISARM", "STOP"):
            self._reset_pids()
            self._publish_neutral_now()
            self._publish_status(True, False, "Stopped by mode", mode=setpoint.mode)
            return

        odom = self._odom
        measured_roll, measured_pitch, measured_yaw = rpy_from_quaternion(odom.pose.pose.orientation)
        measured_depth = float(odom.pose.pose.position.z)

        measured_surge = float(odom.twist.twist.linear.x)
        measured_sway = float(odom.twist.twist.linear.y)
        measured_heave = float(odom.twist.twist.linear.z)

        measured_roll_rate = float(odom.twist.twist.angular.x)
        measured_pitch_rate = float(odom.twist.twist.angular.y)
        measured_yaw_rate = float(odom.twist.twist.angular.z)

        surge_err = float(setpoint.vx_des) - measured_surge
        sway_err = float(setpoint.vy_des) - measured_sway
        depth_err = float(setpoint.z_des) - measured_depth
        yaw_err = normalize_angle(float(setpoint.yaw_des) - measured_yaw)
        pitch_err = 0.0 - measured_pitch
        roll_err = 0.0 - measured_roll

        if abs(float(setpoint.vy_des)) > 1e-3 and not self._sway_actuated and not self._sway_warned:
            self.get_logger().warning(
                "Received non-zero vy_des but allocation_matrix sway row is all zeros; sway is ignored."
            )
            self._sway_warned = True

        u_surge = clamp(
            self._surge_ff * float(setpoint.vx_des)
            + self._pids["surge"].update(surge_err, measured_surge, dt),
            -self._pids["surge"].max_output,
            self._pids["surge"].max_output,
        )
        u_sway = clamp(
            self._sway_ff * float(setpoint.vy_des)
            + self._pids["sway"].update(sway_err, measured_sway, dt),
            -self._pids["sway"].max_output,
            self._pids["sway"].max_output,
        )
        u_depth = self._pids["depth"].update(depth_err, measured_heave, dt) if depth_active else 0.0
        u_roll = self._pids["roll"].update(roll_err, measured_roll_rate, dt) if (depth_active and self._use_roll_hold) else 0.0
        u_pitch = self._pids["pitch"].update(pitch_err, measured_pitch_rate, dt) if (depth_active and self._use_pitch_hold) else 0.0
        u_yaw = self._pids["yaw"].update(
            yaw_err, measured_yaw_rate, dt, rate_des=float(setpoint.yaw_rate_des)
        ) if self._use_yaw_hold else 0.0

        # 6-DOF body-frame wrench vector: [Fx, Fy, Fz, Mx, My, Mz]
        wrench = np.array([u_surge, u_sway, u_depth, u_roll, u_pitch, u_yaw], dtype=float)
        raw_deltas = self._allocation_pinv @ wrench

        pwms, saturated = self._condition_and_ramp_pwms(raw_deltas, depth_active, h_trim, v_trim)
        self._publish_outputs(pwms)
        self._publish_status(
            enabled=True,
            fault=False,
            text="Running",
            mode=setpoint.mode,
            saturated=saturated,
        )

    def shutdown(self) -> None:
        self._publish_neutral_now()
        if self._pi is not None:
            self._pi.stop()
            self._pi = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MotionControlServer()
    try:
        rclpy.spin(node)
    finally:
        if rclpy.ok():
            node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()