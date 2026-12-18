# auv_guidance/guidance_servo_server.py
import math
import time
from typing import Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from auv_interfaces.action import ExecuteGuidance
from auv_interfaces.msg import MotionSetpoint, TargetDetection, TargetDetectionArray
from terminal_guidance import (
    AlignShot, BarHeight, HoldPosition, LookAround, Sighting, State, TouchTarget, drop_error,
)

DOWNWARD_CLASSES = ("bin", "target_marker")
ALTITUDE_TIMEOUT_SEC = 1.0
FALLBACK_SEEN_SEC = 1.0  # a fallback drop needs the target seen this recently
BAR_MEASURE_SEC = 5.0  # longest wait for a level view of the bar once aligned

# Final-stage settings. guidance_params.yaml explains each one and holds the vehicle's values.
TERMINAL_DEFAULTS = {
    "touch": {
        "approach_speed_mps": 0.25,
        "contact_speed_mps": 0.15,
        "slow_within_m": 0.8,
        "contact_window_m": 0.4,
        "push_through_m": 0.3,
        "max_offset_m": 0.15,
        "blind_within_m": 0.8,
        "max_travel_m": 2.5,
        "max_depth_change_m": 0.6,
        "nose_ahead_of_camera_m": 0.0,
        "back_off_m": 0.6,
        "back_off_speed_mps": 0.2,
    },
    "shot": {
        "range_m": 1.5,
        "range_tol_m": 0.25,
        "side_tol_m": 0.06,
        "height_tol_m": 0.06,
        "angle_tol_deg": 8.0,
        "max_speed_mps": 0.06,
        "align_speed_mps": 0.2,
        "max_depth_change_m": 0.6,
        "launcher_right_m": 0.0,
        "launcher_below_m": 0.0,
    },
    "drop": {
        "tol_m": 0.08,
        "max_speed_mps": 0.06,
        "max_tilt_deg": 5.0,
        "dropper_forward_m": 0.0,
        "dropper_right_m": 0.0,
        "camera_above_dvl_m": 0.0,
        "target_height_m": 0.0,
        "align_gain": 0.5,
        "align_speed_mps": 0.15,
        "fallback_tol_m": 0.30,
        "fallback_tol_px": 60.0,
        "min_height_m": 0.25,
        "min_depth_m": 0.15,
    },
    "bar": {
        "clearance_m": 0.0,  # 0 = keep the waypoint's depth
        "min_depth_m": 0.3,
        "past_bar_m": 1.0,
        "max_tilt_deg": 3.0,
    },
}


def _clamp(val: float, low: float, high: float) -> float:
    return max(low, min(high, val))


def _normalize_angle(rad: float) -> float:
    while rad > math.pi:
        rad -= 2.0 * math.pi
    while rad < -math.pi:
        rad += 2.0 * math.pi
    return rad


def _tilt_from_quaternion(q) -> float:
    """Angle between the vehicle's vertical axis and true vertical (roll and pitch together)."""
    return math.acos(_clamp(1.0 - 2.0 * (q.x * q.x + q.y * q.y), -1.0, 1.0))


def _yaw_from_quaternion(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class GuidanceServoServer(Node):
    def __init__(self) -> None:
        super().__init__("guidance_servo_server")

        # Declare parameters matching mission_config.yaml
        self.declare_parameter("loop_rate_hz", 30.0)
        self.declare_parameter("vision_coast_timeout_sec", 0.5)
        self.declare_parameter("target_lost_timeout_sec", 3.0)
        self.declare_parameter("min_detection_confidence", 0.55)
        self.declare_parameter("default_cruise_depth_m", 1.0)
        self.declare_parameter("servo_hold_duration_sec", 0.8)
        self.declare_parameter("gate_clearance_dist_m", 1.8)
        self.declare_parameter("gate_pass_surge_mps", 0.45)
        self.declare_parameter("gate_pass_timeout_sec", 8.0)

        self.declare_parameter("velocity_limits.max_surge_mps", 0.80)
        self.declare_parameter("velocity_limits.max_sway_mps", 0.40)
        self.declare_parameter("velocity_limits.max_yaw_rate_dps", 25.0)
        self.declare_parameter("velocity_limits.max_vertical_speed_mps", 0.25)

        self.declare_parameter("servo_gains.kp_yaw_from_u", 0.04)
        self.declare_parameter("servo_gains.yaw_sign", -1.0)
        self.declare_parameter("servo_gains.yaw_lookahead_sec", 0.35)
        self.declare_parameter("servo_gains.kp_sway_from_u", 0.0015)
        self.declare_parameter("servo_gains.sway_sign", 1.0)
        self.declare_parameter("servo_gains.pixel_deadband_px", 8.0)
        self.declare_parameter("servo_gains.kp_surge_from_area_err", 0.0002)
        self.declare_parameter("servo_gains.kp_surge_from_v", 0.002)
        self.declare_parameter("servo_gains.kp_z_from_v", 0.0)
        self.declare_parameter("servo_gains.desired_target_area_px", 18000.0)
        self.declare_parameter("servo_gains.desired_area_buoy_px", 18000.0)
        self.declare_parameter("servo_gains.desired_area_gate_px", 35000.0)
        self.declare_parameter("servo_gains.desired_area_torpedo_px", 16000.0)
        self.declare_parameter("servo_gains.desired_area_bin_px", 22000.0)

        # Focal lengths in pixels for an image 640 px wide; scaled to the size received
        self.declare_parameter("camera.front_focal_px", 620.5)
        self.declare_parameter("camera.bottom_focal_px", 620.5)
        self._front_focal = float(self.get_parameter("camera.front_focal_px").value)
        self._bottom_focal = float(self.get_parameter("camera.bottom_focal_px").value)
        self._terminal_cfg = {
            group: {
                name: float(self.declare_parameter(f"{group}.{name}", default).value)
                for name, default in settings.items()
            }
            for group, settings in TERMINAL_DEFAULTS.items()
        }

        self._loop_rate = float(self.get_parameter("loop_rate_hz").value)
        self._coast_timeout = float(self.get_parameter("vision_coast_timeout_sec").value)
        self._lost_timeout = float(self.get_parameter("target_lost_timeout_sec").value)
        self._min_conf = float(self.get_parameter("min_detection_confidence").value)
        self._default_depth = float(self.get_parameter("default_cruise_depth_m").value)
        self._servo_hold_sec = float(self.get_parameter("servo_hold_duration_sec").value)
        self._gate_clear_dist = float(self.get_parameter("gate_clearance_dist_m").value)
        self._gate_surge = float(self.get_parameter("gate_pass_surge_mps").value)
        self._gate_pass_timeout = float(self.get_parameter("gate_pass_timeout_sec").value)

        self._max_surge = float(self.get_parameter("velocity_limits.max_surge_mps").value)
        self._max_sway = float(self.get_parameter("velocity_limits.max_sway_mps").value)
        self._max_yaw_rate = math.radians(float(self.get_parameter("velocity_limits.max_yaw_rate_dps").value))
        self._max_vz = float(self.get_parameter("velocity_limits.max_vertical_speed_mps").value)

        self._kp_yaw_u = float(self.get_parameter("servo_gains.kp_yaw_from_u").value)
        self._servo_yaw_sign = float(self.get_parameter("servo_gains.yaw_sign").value)
        self._yaw_lookahead_sec = max(0.05, float(self.get_parameter("servo_gains.yaw_lookahead_sec").value))
        self._kp_sway_u = float(self.get_parameter("servo_gains.kp_sway_from_u").value)
        self._servo_sway_sign = float(self.get_parameter("servo_gains.sway_sign").value)
        self._pixel_deadband_px = float(self.get_parameter("servo_gains.pixel_deadband_px").value)
        self._kp_surge_area = float(self.get_parameter("servo_gains.kp_surge_from_area_err").value)
        self._kp_surge_v = float(self.get_parameter("servo_gains.kp_surge_from_v").value)
        self._kp_z_v = float(self.get_parameter("servo_gains.kp_z_from_v").value)
        self._desired_area = float(self.get_parameter("servo_gains.desired_target_area_px").value)
        self._class_areas = {
            "buoy": float(self.get_parameter("servo_gains.desired_area_buoy_px").value),
            "gate": float(self.get_parameter("servo_gains.desired_area_gate_px").value),
            "torpedo_target": float(self.get_parameter("servo_gains.desired_area_torpedo_px").value),
            "bin": float(self.get_parameter("servo_gains.desired_area_bin_px").value),
        }

        self._cb_group = ReentrantCallbackGroup()
        self._latest_odom: Optional[Odometry] = None
        self._last_odom_mono: Optional[float] = None
        self._vision_detections: dict[str, Tuple[TargetDetection, float]] = {}
        self._image_scale: float = 1.0
        self._altitude: Optional[Tuple[float, float]] = None  # metres above the floor, time
        self._dvl_locked: bool = True  # sources that never report lock are assumed to have it
        self._goal_active: bool = False
        self._last_z_des: float = self._default_depth
        self._last_yaw_des: float = 0.0
        self._has_published_setpoint: bool = False

        self.create_subscription(Odometry, "/odometry/filtered", self._odom_cb, 10, callback_group=self._cb_group)
        self.create_subscription(
            TargetDetectionArray, "/vision/targets", self._vision_cb, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            Bool, "/navigation/dvl_locked", self._dvl_cb, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            Float32, "/navigation/altitude", self._altitude_cb, 10, callback_group=self._cb_group
        )
        self._setpoint_pub = self.create_publisher(MotionSetpoint, "/guidance/setpoint", 10)
        # 5 Hz: the Pi treats 1.5 s without a setpoint as a lost link (thrusters and gripper to neutral)
        self._idle_timer = self.create_timer(0.2, self._idle_publish_cb, callback_group=self._cb_group)

        self._action_server = ActionServer(
            self,
            ExecuteGuidance,
            "/guidance/execute",
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )

    def _odom_cb(self, msg: Odometry) -> None:
        self._latest_odom = msg
        self._last_odom_mono = time.monotonic()

    def _dvl_cb(self, msg: Bool) -> None:
        self._dvl_locked = bool(msg.data)

    def _altitude_cb(self, msg: Float32) -> None:
        self._altitude = (float(msg.data), time.monotonic())

    def _current_altitude(self) -> Optional[float]:
        if self._altitude is None or time.monotonic() - self._altitude[1] > ALTITUDE_TIMEOUT_SEC:
            return None
        return self._altitude[0]

    def _vision_cb(self, msg: TargetDetectionArray) -> None:
        received_mono = time.monotonic()
        if msg.image_width > 0:
            self._image_scale = msg.image_width / 640.0
        for detection in msg.detections:
            self._vision_detections[detection.class_name] = (detection, received_mono)

    def _goal_cb(self, goal_request: ExecuteGuidance.Goal) -> GoalResponse:
        valid_modes = {
            "TRANSIT_POSE",
            "FOLLOW_PATH",
            "SEARCH_SWEEP",
            "VISUAL_SERVO",
            "PASS_GATE",
            "SURFACE_OCTAGON",
            "TOUCH_TARGET",
            "ALIGN_SHOT",
            "LOOK_AROUND",
            "HOLD_POSITION",
        }
        if goal_request.mode not in valid_modes:
            self.get_logger().warn(f"Rejected unknown guidance mode: {goal_request.mode}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle) -> CancelResponse:
        self.get_logger().info("Canceling active ExecuteGuidance goal")
        return CancelResponse.ACCEPT

    def _get_current_pose(self) -> Optional[Tuple[float, float, float, float]]:
        if self._latest_odom is None or self._last_odom_mono is None:
            return None
        if (time.monotonic() - self._last_odom_mono) > 0.5:
            return None
        p = self._latest_odom.pose.pose.position
        yaw = _yaw_from_quaternion(self._latest_odom.pose.pose.orientation)
        return float(p.x), float(p.y), float(p.z), float(yaw)

    def _find_best_detection(self, target_class: str) -> Optional[TargetDetection]:
        cached = self._vision_detections.get(target_class)
        if cached is None or (time.monotonic() - cached[1]) > self._coast_timeout:
            return None
        detection = cached[0]
        return detection if detection.confidence >= self._min_conf else None

    def _sighting(self, *target_classes: str) -> Optional[Sighting]:
        """Latest detection of the first class that is visible, as angles and metres."""
        for target_class in target_classes:
            det = self._find_best_detection(target_class)
            if det is None:
                continue
            focal = self._front_focal * self._image_scale
            return Sighting(
                stamp=self._vision_detections[target_class][1],
                tan_right=float(det.err_u_px) / focal,
                tan_down=float(det.err_v_px) / focal,
                range_m=float(det.relative_offset_body.x) if det.relative_offset_body.x > 0.0 else None,
                turn_right=float(det.yaw_rad) if det.has_yaw else None,
                size_ok=det.area_px >= 0.75 * self._desired_area_for_class("torpedo_target"),
            )
        return None

    def _state(self, pose: Tuple[float, float, float, float]) -> State:
        velocity = self._latest_odom.twist.twist.linear
        return State(
            time.monotonic(), *pose, vx=float(velocity.x), vy=float(velocity.y),
            dvl_locked=self._dvl_locked,
        )

    def _drop_error(self, det: TargetDetection) -> Optional[Tuple[float, float]]:
        """Metres (forward, right) still to move before the drop.

        None (align in pixels instead) without a trustworthy height above the target: no altitude,
        not submerged (out of water the DVL reports whatever is nearby), or a height so small that
        the metres tolerance would cover the whole image.
        """
        altitude = self._current_altitude()
        if altitude is None:
            return None
        cfg = self._terminal_cfg["drop"]
        depth = float(self._latest_odom.pose.pose.position.z) if self._latest_odom is not None else 0.0
        height = altitude + cfg["camera_above_dvl_m"] - cfg["target_height_m"]
        if depth < cfg["min_depth_m"] or height < cfg["min_height_m"]:
            self.get_logger().warning(
                f"Aligning in pixels: height above the target {height:.2f} m (min {cfg['min_height_m']:.2f}), "
                f"depth {depth:.2f} m (min {cfg['min_depth_m']:.2f}).",
                throttle_duration_sec=5.0,
            )
            return None
        focal = self._bottom_focal * self._image_scale
        return drop_error(float(det.err_u_px) / focal, float(det.err_v_px) / focal, altitude, cfg)

    def _steady_for_drop(self) -> bool:
        cfg = self._terminal_cfg["drop"]
        velocity = self._latest_odom.twist.twist.linear
        tilt = _tilt_from_quaternion(self._latest_odom.pose.pose.orientation)
        return (
            math.hypot(velocity.x, velocity.y) <= cfg["max_speed_mps"]
            and tilt <= math.radians(cfg["max_tilt_deg"])
            and self._dvl_locked
        )

    def _publish_setpoint(
        self,
        mode: str,
        vx: float = 0.0,
        vy: float = 0.0,
        z_des: float = 1.0,
        yaw_des: float = 0.0,
        yaw_rate_des: float = 0.0,
        valid: bool = True,
    ) -> None:
        msg = MotionSetpoint()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.valid = valid
        msg.mode = mode
        msg.vx_des = _clamp(vx, -self._max_surge, self._max_surge)
        msg.vy_des = _clamp(vy, -self._max_sway, self._max_sway)
        msg.z_des = float(z_des)
        msg.yaw_des = _normalize_angle(float(yaw_des))
        msg.yaw_rate_des = _clamp(yaw_rate_des, -self._max_yaw_rate, self._max_yaw_rate)
        if valid:
            self._last_z_des = msg.z_des
            self._last_yaw_des = msg.yaw_des
            self._has_published_setpoint = True
        self._setpoint_pub.publish(msg)

    def _idle_publish_cb(self) -> None:
        if self._goal_active:
            return
        if not self._has_published_setpoint:
            pose = self._get_current_pose()
            if pose is None:
                self._publish_setpoint("IDLE", 0.0, 0.0, self._default_depth, 0.0, 0.0, valid=False)
                return
            self._last_z_des = self._default_depth
            self._last_yaw_des = pose[3]
            self._has_published_setpoint = True
        self._publish_setpoint(
            "IDLE",
            vx=0.0,
            vy=0.0,
            z_des=self._last_z_des,
            yaw_des=self._last_yaw_des,
            yaw_rate_des=0.0,
            valid=True,
        )

    def _desired_area_for_class(self, class_name: str) -> float:
        return self._class_areas.get(class_name, self._desired_area)

    def _compute_servo_commands(
        self, det: TargetDetection, z_des: float, yaw_cur: float, surge_scale: float = 1.0,
        z_cur: Optional[float] = None,
    ) -> Tuple[float, float, float, float, float]:
        err_u = float(det.err_u_px) # This gives the horizontal offset
        err_v = float(det.err_v_px) # this gives the vertical offset
        # If the detected errors are less than the pixel deadband, we ignore them
        if abs(err_u) <= self._pixel_deadband_px:
            err_u = 0.0
        if abs(err_v) <= self._pixel_deadband_px:
            err_v = 0.0

        area = max(float(det.area_px), 1.0)
        desired_area = self._desired_area_for_class(det.class_name) # I did not understand why we need areas
        area_err = desired_area - area

        if det.class_name in ("bin", "target_marker"):
            # Downward-facing camera: err_v drives surge (vx), err_u drives sway (vy on T5/T6); hold heading steady
            vx = _clamp(
                -self._kp_surge_v * err_v * surge_scale,
                -self._max_surge * surge_scale,
                self._max_surge * surge_scale,
            )
            vy = _clamp(
                self._servo_sway_sign * self._kp_sway_u * err_u,
                -self._max_sway,
                self._max_sway,
            )
            yaw_rate = 0.0
            yaw_des = yaw_cur
            z_cmd = z_des
        else:
            yaw_rate = _clamp(self._servo_yaw_sign * self._kp_yaw_u * err_u, -self._max_yaw_rate, self._max_yaw_rate)
            vy = 0.0
            vx = _clamp(self._kp_surge_area * area_err * surge_scale, 0.0, self._max_surge * surge_scale)
            # Reduce forward surge when target is far off-center to keep it inside FOV
            if abs(err_u) > 120.0:
                vx *= 0.4
            z_cmd = z_des
            if self._kp_z_v > 0.0 and z_cur is not None and det.class_name in ("torpedo_target", "buoy"):
                z_cmd = _clamp(z_cur + self._kp_z_v * err_v, max(0.2, z_des - 0.5), z_des + 0.5)
            yaw_des = _normalize_angle(yaw_cur + yaw_rate * self._yaw_lookahead_sec)

        return vx, vy, z_cmd, yaw_des, yaw_rate

    def _execute_cb(self, goal_handle) -> ExecuteGuidance.Result:
        goal = goal_handle.request
        mode = goal.mode # Predefined goal modes
        target_pose: PoseStamped = goal.target_pose # mission planner is giving this 
        # target positions
        tx = float(target_pose.pose.position.x) 
        ty = float(target_pose.pose.position.y)
        tz = float(target_pose.pose.position.z) if target_pose.pose.position.z > 0.0 else self._default_depth
        tyaw = _yaw_from_quaternion(target_pose.pose.orientation)
        timeout_sec = float(goal.timeout_sec) if goal.timeout_sec > 0.0 else 30.0
        pos_tol = float(goal.pos_tolerance) if goal.pos_tolerance > 0.0 else 0.35
        yaw_tol = float(goal.yaw_tolerance) if goal.yaw_tolerance > 0.0 else math.radians(10.0)
        servo_hold_sec = (
            float(goal.hold_duration_sec)
            if getattr(goal, "hold_duration_sec", 0.0) > 0.0
            else self._servo_hold_sec
        )
        gate_clear_dist = (
            float(goal.clearance_dist_m)
            if getattr(goal, "clearance_dist_m", 0.0) > 0.0
            else self._gate_clear_dist
        )
        gate_surge = (
            float(goal.pass_surge_mps)
            if getattr(goal, "pass_surge_mps", 0.0) > 0.0
            else self._gate_surge
        )
        gate_pass_timeout = (
            float(goal.pass_timeout_sec)
            if getattr(goal, "pass_timeout_sec", 0.0) > 0.0
            else self._gate_pass_timeout
        )

        start_mono = time.monotonic()
        last_seen_mono: Optional[float] = None
        last_det: Optional[TargetDetection] = None
        aligned_since_mono: Optional[float] = None
        # Bin/marker: last alignment error and the wider limit for a drop when time runs out
        servo_last_err: Optional[Tuple[float, float]] = None
        gate_drive_sec = 0.0
        gate_tick_mono = 0.0
        gate_entry_xy: Optional[Tuple[float, float]] = None
        gate_locked_yaw: Optional[float] = None
        gate_stage = "ALIGN"

        # Feedback-gated state for TRANSIT_POSE / SURFACE_OCTAGON
        transit_settled_since: Optional[float] = None

        # Feedback-gated lawnmower/box search state for SEARCH_SWEEP
        search_waypoints: Optional[list] = None
        search_wp_idx = 0
        search_stage = "ALIGN_YAW"
        search_stage_since: Optional[float] = None

        bar = BarHeight(self._terminal_cfg["bar"])
        gate_z = tz
        gate_settled_since: Optional[float] = None

        # Final-stage modes are run by terminal_guidance.py, one step per loop
        terminal = None
        if mode == "TOUCH_TARGET":
            terminal = TouchTarget(
                self._terminal_cfg["touch"], tz, self._servo_yaw_sign, self._lost_timeout
            )
        elif mode == "ALIGN_SHOT":
            terminal = AlignShot(
                self._terminal_cfg["shot"], tz, tyaw, self._servo_yaw_sign, self._servo_sway_sign,
                servo_hold_sec, self._lost_timeout,
            )
        elif mode == "LOOK_AROUND":
            terminal = LookAround(tz, servo_hold_sec)
        elif mode == "HOLD_POSITION":  # e.g. stay over the bin while the dropper is open
            drop_cfg = self._terminal_cfg["drop"]
            terminal = HoldPosition(tx, ty, tz, tyaw, servo_hold_sec,
                                    drop_cfg["align_gain"], drop_cfg["align_speed_mps"])

        rate = self.create_rate(max(self._loop_rate, 1.0))
        self._goal_active = True

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._publish_setpoint(mode, 0.0, 0.0, self._last_z_des, self._last_yaw_des, 0.0, valid=True)
                    goal_handle.canceled()
                    res = ExecuteGuidance.Result()
                    res.success = False
                    res.outcome_code = "CANCELED"
                    return res

                now = time.monotonic()
                elapsed = now - start_mono
                if elapsed > timeout_sec:
                    self._publish_setpoint(mode, 0.0, 0.0, self._last_z_des, self._last_yaw_des, 0.0, valid=True)
                    if (
                        mode == "VISUAL_SERVO"
                        and servo_last_err is not None
                        and last_seen_mono is not None
                        and now - last_seen_mono <= FALLBACK_SEEN_SEC
                        and servo_last_err[0] <= servo_last_err[1]
                    ):
                        # Not perfectly aligned, but close enough to drop rather than give up
                        self.get_logger().warning(
                            f"Visual servo timed out after {elapsed:.1f}s; error {servo_last_err[0]:.2f} is "
                            f"within the fallback limit {servo_last_err[1]:.2f}, so it counts as aligned."
                        )
                        res = ExecuteGuidance.Result()
                        res.success = True
                        res.outcome_code = "REACHED_FALLBACK"
                        res.final_pos_error = float(servo_last_err[0])
                        goal_handle.succeed()
                        return res
                    self.get_logger().warning(
                        f"Guidance goal {mode} timed out after {elapsed:.1f}s."
                        + (f" Not ready to fire: {', '.join(terminal.blocked_by)}."
                           if isinstance(terminal, AlignShot) else "")
                    )
                    res = ExecuteGuidance.Result()
                    res.success = False
                    res.outcome_code = "TIMEOUT"
                    goal_handle.abort()
                    return res

                pose = self._get_current_pose()
                if pose is None:
                    self._publish_setpoint(mode, 0.0, 0.0, tz, tyaw, 0.0, valid=False)
                    rate.sleep()
                    continue

                x, y, z, yaw = pose
                dx = tx - x
                dy = ty - y
                dist_xy = math.hypot(dx, dy)
                yaw_err = _normalize_angle(tyaw - yaw)

                det = self._find_best_detection(goal.target_class) if goal.target_class else None
                target_visible = det is not None
                if det is not None:
                    last_det = det
                    last_seen_mono = now

                feedback = ExecuteGuidance.Feedback()
                feedback.position_error = float(dist_xy)
                feedback.yaw_error = float(abs(yaw_err))
                feedback.elapsed_sec = float(elapsed)
                feedback.target_visible = bool(target_visible)

                if terminal is not None:
                    if mode == "ALIGN_SHOT":  # aim at the heart; use the whole board if it is not seen
                        sighting = self._sighting(goal.target_class, "torpedo_target")
                    else:
                        sighting = self._sighting(goal.target_class)
                    step = terminal.step(self._state(pose), sighting)
                    self._publish_setpoint(mode, vx=step.vx, vy=step.vy, z_des=step.z, yaw_des=step.yaw)
                    feedback.position_error = float(step.error)
                    feedback.target_visible = sighting is not None
                    goal_handle.publish_feedback(feedback)
                    if step.outcome:
                        evidence = getattr(terminal, "evidence", "")
                        self.get_logger().info(
                            f"{mode}: {step.outcome}" + (f" ({evidence})" if evidence else "")
                        )
                        res = ExecuteGuidance.Result()
                        res.success = step.outcome == "REACHED"
                        res.outcome_code = step.outcome
                        res.final_pos_error = float(step.error)
                        if res.success:
                            goal_handle.succeed()
                        else:
                            goal_handle.abort()
                        return res

                elif mode in ("TRANSIT_POSE", "SURFACE_OCTAGON"):
                    heading_to_goal = math.atan2(dy, dx)
                    yaw_to_goal_err = _normalize_angle(heading_to_goal - yaw)
                    depth_tol = 0.10
                    yaw_gate_rad = math.radians(10.0)

                    if dist_xy > pos_tol:
                        desired_yaw = heading_to_goal
                        # Feedback-gated turn-then-move: hold vx=0 until heading & depth are aligned
                        if abs(yaw_to_goal_err) > yaw_gate_rad or (mode == "SURFACE_OCTAGON" and abs(z - tz) > depth_tol):
                            vx = 0.0
                        else:
                            vx = _clamp(0.55 * dist_xy * max(0.0, math.cos(yaw_to_goal_err)), 0.0, self._max_surge * 0.65)
                        transit_settled_since = None
                    else:
                        desired_yaw = tyaw
                        vx = 0.0

                    yaw_rate = _clamp(1.0 * _normalize_angle(desired_yaw - yaw), -self._max_yaw_rate, self._max_yaw_rate)
                    # Send the target depth itself: the Pi ramps its own depth setpoint
                    # (0.15 m/s down, 0.10 m/s up). Clamping around the measured depth capped
                    # the Pi's depth error at 7.5 cm, so a sinking vehicle was never pulled back.
                    z_cmd = tz

                    self._publish_setpoint(mode, vx=vx, vy=0.0, z_des=z_cmd, yaw_des=desired_yaw, yaw_rate_des=yaw_rate)
                    goal_handle.publish_feedback(feedback)

                    if dist_xy <= pos_tol and abs(z - tz) <= depth_tol and abs(yaw_err) <= yaw_tol:
                        if transit_settled_since is None:
                            transit_settled_since = now
                        elif (now - transit_settled_since) >= 0.5:
                            res = ExecuteGuidance.Result()
                            res.success = True
                            res.outcome_code = "REACHED"
                            res.final_pos_error = float(dist_xy)
                            res.final_yaw_error = float(abs(yaw_err))
                            goal_handle.succeed()
                            return res
                    else:
                        transit_settled_since = None

                elif mode == "FOLLOW_PATH":
                    active_det = det
                    if active_det is None and last_det is not None and last_seen_mono is not None:
                        if (now - last_seen_mono) <= self._coast_timeout:
                            active_det = last_det

                    if active_det is None:
                        self._publish_setpoint(mode, 0.0, 0.0, tz, yaw, 0.0)
                        goal_handle.publish_feedback(feedback)
                        detection_expired = (
                            now - start_mono
                            if last_seen_mono is None
                            else now - last_seen_mono
                        ) > self._coast_timeout
                        if detection_expired:
                            self.get_logger().warning(
                                "Path guidance lost the orange path."
                            )
                            res = ExecuteGuidance.Result()
                            res.success = False
                            res.outcome_code = "TARGET_LOST"
                            goal_handle.abort()
                            return res
                    else:
                        if dist_xy <= pos_tol:
                            desired_yaw = tyaw
                            vx = 0.0
                        else:
                            camera_yaw_rate = _clamp(
                                -self._kp_yaw_u * float(active_det.err_u_px),
                                -self._max_yaw_rate,
                                self._max_yaw_rate,
                            )
                            heading_to_goal = math.atan2(dy, dx)
                            desired_yaw = _normalize_angle(
                                heading_to_goal
                                + camera_yaw_rate / max(self._loop_rate, 1.0)
                            )
                            yaw_error_to_path = _normalize_angle(desired_yaw - yaw)
                            vx = _clamp(
                                0.30 * max(0.0, math.cos(yaw_error_to_path)),
                                0.0,
                                self._max_surge * 0.5,
                            )
                        yaw_error_to_path = _normalize_angle(desired_yaw - yaw)
                        yaw_rate = _clamp(
                            1.2 * yaw_error_to_path,
                            -self._max_yaw_rate,
                            self._max_yaw_rate,
                        )
                        self._publish_setpoint(
                            mode,
                            vx=vx,
                            z_des=tz,
                            yaw_des=desired_yaw,
                            yaw_rate_des=yaw_rate,
                        )
                        goal_handle.publish_feedback(feedback)

                        if dist_xy <= pos_tol and abs(yaw_err) <= yaw_tol:
                            res = ExecuteGuidance.Result()
                            res.success = True
                            res.outcome_code = "REACHED"
                            res.final_pos_error = float(dist_xy)
                            res.final_yaw_error = float(abs(yaw_err))
                            goal_handle.succeed()
                            return res

                elif mode == "SEARCH_SWEEP":
                    if target_visible:
                        self._publish_setpoint(mode, 0.0, 0.0, tz, yaw, 0.0)
                        res = ExecuteGuidance.Result()
                        res.success = True
                        res.outcome_code = "REACHED"
                        res.final_pos_error = float(dist_xy)
                        res.final_yaw_error = float(abs(yaw_err))
                        goal_handle.succeed()
                        return res

                    # Build a closed-loop expanding box/lawnmower grid around the starting pose
                    if search_waypoints is None:
                        r = _clamp(pos_tol, 0.6, 2.5)
                        step = min(0.8, r * 0.5)
                        cy, sy = math.cos(yaw), math.sin(yaw)

                        def rel_pt(lx: float, ly: float) -> Tuple[float, float]:
                            return (x + lx * cy - ly * sy, y + lx * sy + ly * cy)

                        search_waypoints = [
                            rel_pt(step, 0.0),
                            rel_pt(step, step),
                            rel_pt(-step, step),
                            rel_pt(-step, -step),
                            rel_pt(r, -step),
                            rel_pt(r, r),
                            rel_pt(-r, r),
                            rel_pt(-r, -r),
                            rel_pt(0.0, 0.0),
                        ]
                        search_wp_idx = 0
                        search_stage = "ALIGN_YAW"
                        search_stage_since = None

                    swx, swy = search_waypoints[search_wp_idx]
                    sdx, sdy = swx - x, swy - y
                    sdist = math.hypot(sdx, sdy)
                    leg_yaw = math.atan2(sdy, sdx) if sdist > 0.15 else yaw
                    leg_yaw_err = _normalize_angle(leg_yaw - yaw)
                    align_tol_rad = math.radians(6.0)
                    realign_tol_rad = math.radians(15.0)
                    leg_arrive_m = 0.25

                    if search_stage == "ALIGN_YAW":
                        vx = 0.0
                        desired_yaw = leg_yaw
                        yaw_rate = _clamp(1.0 * leg_yaw_err, -self._max_yaw_rate * 0.6, self._max_yaw_rate * 0.6)
                        if abs(leg_yaw_err) <= align_tol_rad:
                            if search_stage_since is None:
                                search_stage_since = now
                            elif (now - search_stage_since) >= 0.4:
                                search_stage = "CRUISE_LEG"
                                search_stage_since = None
                        else:
                            search_stage_since = None
                    elif search_stage == "CRUISE_LEG":
                        desired_yaw = leg_yaw
                        yaw_rate = _clamp(1.0 * leg_yaw_err, -self._max_yaw_rate * 0.5, self._max_yaw_rate * 0.5)
                        if abs(leg_yaw_err) > realign_tol_rad:
                            vx = 0.0
                            search_stage = "ALIGN_YAW"
                            search_stage_since = None
                        elif sdist <= leg_arrive_m:
                            vx = 0.0
                            search_stage = "SETTLE"
                            search_stage_since = now
                        else:
                            vx = _clamp(0.4 * sdist, 0.12, 0.25)
                    else:  # SETTLE
                        vx = 0.0
                        desired_yaw = yaw
                        yaw_rate = 0.0
                        if search_stage_since is None or (now - search_stage_since) >= 0.5:
                            search_wp_idx = (search_wp_idx + 1) % len(search_waypoints)
                            search_stage = "ALIGN_YAW"
                            search_stage_since = None

                    self._publish_setpoint(mode, vx=vx, vy=0.0, z_des=tz, yaw_des=desired_yaw, yaw_rate_des=yaw_rate)
                    feedback.position_error = float(sdist)
                    feedback.yaw_error = float(abs(leg_yaw_err))
                    goal_handle.publish_feedback(feedback)

                elif mode == "VISUAL_SERVO":
                    active_det = det
                    if active_det is None and last_det is not None and last_seen_mono is not None:
                        if (now - last_seen_mono) <= self._coast_timeout:
                            active_det = last_det

                    if active_det is None:
                        self._publish_setpoint(mode, 0.0, 0.0, self._last_z_des, yaw, 0.0)
                        goal_handle.publish_feedback(feedback)
                        detection_expired = (
                            now - start_mono
                            if last_seen_mono is None
                            else now - last_seen_mono
                        ) > self._lost_timeout
                        if detection_expired:
                            self.get_logger().warning(
                                "Visual servo could not acquire the target before "
                                "the detection coast timeout."
                            )
                            res = ExecuteGuidance.Result()
                            res.success = False
                            res.outcome_code = "TARGET_LOST"
                            goal_handle.abort()
                            return res
                    else:
                        vx, vy, z_cmd, yaw_des, yaw_rate = self._compute_servo_commands(
                            active_det, tz, yaw, surge_scale=0.6, z_cur=z
                        )
                        err_tol = pos_tol
                        metres = (
                            self._drop_error(active_det)
                            if active_det.class_name in DOWNWARD_CLASSES else None
                        )
                        if metres is not None:
                            # Height above the floor is known: steer the dropper, not the camera, in metres
                            drop_cfg = self._terminal_cfg["drop"]
                            gain, limit = drop_cfg["align_gain"], drop_cfg["align_speed_mps"]
                            vx = _clamp(gain * metres[0], -limit, limit)
                            vy = self._servo_sway_sign * _clamp(gain * metres[1], -limit, limit)
                        self._publish_setpoint(mode, vx=vx, vy=vy, z_des=z_cmd, yaw_des=yaw_des, yaw_rate_des=yaw_rate)

                        if metres is not None:
                            px_err = math.hypot(*metres)
                            err_tol = self._terminal_cfg["drop"]["tol_m"]
                            area_ok = self._steady_for_drop()
                            servo_last_err = (px_err, self._terminal_cfg["drop"]["fallback_tol_m"])
                        elif active_det.class_name in DOWNWARD_CLASSES:
                            px_err = math.hypot(float(active_det.err_u_px), float(active_det.err_v_px))
                            area_ok = True
                            servo_last_err = (px_err, self._terminal_cfg["drop"]["fallback_tol_px"])
                        elif active_det.class_name in ("torpedo_target", "buoy"):
                            px_err = math.hypot(float(active_det.err_u_px), float(active_det.err_v_px))
                            target_area = self._desired_area_for_class(active_det.class_name)
                            area_ok = float(active_det.area_px) >= (0.75 * target_area)
                        else:
                            px_err = abs(float(active_det.err_u_px))
                            target_area = self._desired_area_for_class(active_det.class_name)
                            area_ok = float(active_det.area_px) >= (0.75 * target_area)
                        if px_err <= err_tol and area_ok:
                            if aligned_since_mono is None:
                                aligned_since_mono = now
                            elif (now - aligned_since_mono) >= servo_hold_sec:
                                self._publish_setpoint(mode, 0.0, 0.0, z_cmd, yaw, 0.0)
                                self.get_logger().info(
                                    "Visual servo alignment hold completed."
                                )
                                res = ExecuteGuidance.Result()
                                res.success = True
                                res.outcome_code = "REACHED"
                                res.final_pos_error = float(px_err)
                                res.final_yaw_error = float(abs(yaw_err))
                                goal_handle.succeed()
                                return res
                        else:
                            aligned_since_mono = None

                        feedback.position_error = float(px_err)
                        feedback.target_visible = True
                        goal_handle.publish_feedback(feedback)

                elif mode == "PASS_GATE":
                    if gate_stage == "ALIGN":
                        active_det = det
                        if active_det is None and last_det is not None and last_seen_mono is not None:
                            if (now - last_seen_mono) <= self._coast_timeout:
                                active_det = last_det

                        if active_det is None:
                            # If never seen yet, steer toward gate waypoint; if lost after seeing, report TARGET_LOST
                            if last_seen_mono is not None and (now - last_seen_mono) > self._coast_timeout:
                                self.get_logger().warning(
                                    "Gate target was lost after acquisition."
                                )
                                res = ExecuteGuidance.Result()
                                res.success = False
                                res.outcome_code = "TARGET_LOST"
                                goal_handle.abort()
                                return res
                            heading_to_gate = math.atan2(dy, dx)
                            gate_yaw_err = _normalize_angle(heading_to_gate - yaw)
                            vx = 0.0 if abs(gate_yaw_err) > math.radians(10.0) else _clamp(0.4 * dist_xy, 0.0, 0.35)
                            self._publish_setpoint(mode, vx=vx, vy=0.0, z_des=tz, yaw_des=heading_to_gate, yaw_rate_des=0.0)
                        else:
                            vx, vy, z_cmd, yaw_des, yaw_rate = self._compute_servo_commands(
                                active_det, tz, yaw, surge_scale=0.35
                            )
                            self._publish_setpoint(mode, vx=0.0, vy=vy, z_des=z_cmd, yaw_des=yaw_des, yaw_rate_des=yaw_rate)
                            # Without a configured clearance and bar width, keep the waypoint's depth
                            sighting = self._sighting(goal.target_class)
                            bar_sighted = (
                                self._terminal_cfg["bar"]["clearance_m"] > 0.0
                                and active_det.relative_offset_body.x > 0.0
                            )
                            if bar_sighted and sighting is not None:
                                top_px = float(active_det.err_v_px) - 0.5 * float(active_det.height_px)
                                bar.add(
                                    self._state(pose), sighting, top_px / (self._front_focal * self._image_scale),
                                    _tilt_from_quaternion(self._latest_odom.pose.pose.orientation),
                                )
                            if abs(float(active_det.err_u_px)) <= pos_tol:
                                if aligned_since_mono is None:
                                    aligned_since_mono = now
                                elif (now - aligned_since_mono) >= (
                                    0.5 if bar.ready or not bar_sighted else BAR_MEASURE_SEC
                                ):
                                    gate_locked_yaw = yaw
                                    if bar_sighted and not bar.ready:
                                        self.get_logger().warning(
                                            "Bar height not measured (vehicle tilted?): keeping the waypoint's depth."
                                        )
                                    if bar.ready:
                                        gate_z, fits = bar.crossing_depth(tz)
                                        gate_clear_dist = bar.distance_to_clear(gate_clear_dist)
                                        gate_pass_timeout = max(
                                            gate_pass_timeout, 1.5 * gate_clear_dist / max(gate_surge, 0.05)
                                        )
                                        self.get_logger().info(
                                            f"Crossing the bar at {gate_z:.2f} m depth, driving {gate_clear_dist:.1f} m."
                                        )
                                        if not fits:
                                            self.get_logger().warning(
                                                "The bar is too shallow for the full clearance: crossing at min_depth_m."
                                            )
                                    gate_stage = "SET_HEIGHT"
                            else:
                                aligned_since_mono = None

                        goal_handle.publish_feedback(feedback)

                    elif gate_stage == "SET_HEIGHT":
                        # Reach the crossing depth before moving; the bar may leave the view meanwhile
                        self._publish_setpoint(mode, z_des=gate_z, yaw_des=gate_locked_yaw)
                        goal_handle.publish_feedback(feedback)
                        if gate_z != tz and abs(z - gate_z) > 0.10:
                            gate_settled_since = None
                        elif gate_settled_since is None:
                            gate_settled_since = now
                        if gate_z == tz or (
                            gate_settled_since is not None and now - gate_settled_since >= 0.5
                        ):
                            gate_stage = "DRIVE_THROUGH"
                            gate_tick_mono = now
                            gate_entry_xy = (x, y)

                    elif gate_stage == "DRIVE_THROUGH":
                        pass_yaw = gate_locked_yaw if gate_locked_yaw is not None else yaw
                        self._publish_setpoint(mode, vx=gate_surge, vy=0.0, z_des=gate_z, yaw_des=pass_yaw, yaw_rate_des=0.0)
                        # Progress along the locked heading; sideways drift is not progress
                        traveled = (
                            (x - gate_entry_xy[0]) * math.cos(pass_yaw)
                            + (y - gate_entry_xy[1]) * math.sin(pass_yaw)
                        )
                        # The Pi stops travel while DVL lock is lost, so that time does not count
                        if self._dvl_locked:
                            gate_drive_sec += now - gate_tick_mono
                        gate_tick_mono = now

                        feedback.position_error = float(max(0.0, gate_clear_dist - traveled))
                        goal_handle.publish_feedback(feedback)

                        cleared = traveled >= gate_clear_dist
                        if cleared or gate_drive_sec >= gate_pass_timeout:
                            self._publish_setpoint(mode, 0.0, 0.0, gate_z, pass_yaw, 0.0)
                            res = ExecuteGuidance.Result()
                            res.success = cleared
                            res.outcome_code = "REACHED" if cleared else "GATE_NOT_CLEARED"
                            res.final_pos_error = float(max(0.0, gate_clear_dist - traveled))
                            res.final_yaw_error = float(abs(_normalize_angle(pass_yaw - yaw)))
                            if cleared:
                                goal_handle.succeed()
                            else:
                                self.get_logger().warning(
                                    f"Gate not cleared: {traveled:.2f} of {gate_clear_dist:.2f} m "
                                    f"in {gate_drive_sec:.1f}s."
                                )
                                goal_handle.abort()
                            return res

                rate.sleep()

        finally:
            self._goal_active = False
            self.destroy_rate(rate)
            if rclpy.ok():
                self._publish_setpoint(mode, 0.0, 0.0, self._last_z_des, self._last_yaw_des, 0.0, valid=True)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GuidanceServoServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Stop / Ctrl+C: a normal exit
    finally:
        rclpy.try_shutdown()
        executor.shutdown(timeout_sec=2.0)
        node.destroy_node()