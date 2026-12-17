"""Regression tests for visual-servo bugs, run against the real action server."""
import math
import threading
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32

from auv_interfaces.action import ExecuteGuidance
from auv_interfaces.msg import MotionSetpoint, TargetDetection, TargetDetectionArray
from guidance_servo_server import GuidanceServoServer

PARAMS = Path(__file__).resolve().parents[1] / "config" / "guidance_params.yaml"


def make_detection(class_name="torpedo_target", err_u=0.0, err_v=0.0, area=16000.0):
    det = TargetDetection()
    det.class_name = class_name
    det.confidence = 0.9
    det.err_u_px = float(err_u)
    det.err_v_px = float(err_v)
    det.area_px = float(area)
    return det


class Harness:
    """Feed odometry and detections to the server and record its setpoints."""

    def __init__(self):
        self.yaw_deg = 0.0
        self.x = 0.0
        self.y = 0.0
        self.z = 1.0
        self.vx = 0.0
        self.altitude = None  # None: not published, as with an old Pi daemon
        self.detection = None
        self.setpoints = []
        self.server = GuidanceServoServer()
        self.node = rclpy.create_node("guidance_test_harness")
        self.odom_pub = self.node.create_publisher(Odometry, "/odometry/filtered", 10)
        self.vision_pub = self.node.create_publisher(TargetDetectionArray, "/vision/targets", 10)
        self.dvl_pub = self.node.create_publisher(Bool, "/navigation/dvl_locked", 10)
        self.altitude_pub = self.node.create_publisher(Float32, "/navigation/altitude", 10)
        self.node.create_subscription(MotionSetpoint, "/guidance/setpoint", self.setpoints.append, 10)
        self.client = ActionClient(self.node, ExecuteGuidance, "/guidance/execute")
        self.node.create_timer(1.0 / 30.0, self._publish)
        self.executor = MultiThreadedExecutor(num_threads=6)
        self.executor.add_node(self.server)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        assert self.client.wait_for_server(timeout_sec=5.0)
        wait_for(lambda: self.server._get_current_pose() is not None)

    def _publish(self):
        odom = Odometry()
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = self.z
        odom.twist.twist.linear.x = self.vx
        half_yaw = math.radians(self.yaw_deg) / 2.0
        odom.pose.pose.orientation.z = math.sin(half_yaw)
        odom.pose.pose.orientation.w = math.cos(half_yaw)
        self.odom_pub.publish(odom)
        if self.altitude is not None:
            self.altitude_pub.publish(Float32(data=self.altitude))
        if self.detection is not None:
            self.vision_pub.publish(TargetDetectionArray(detections=[self.detection]))

    def start_servo(self, waypoint_yaw_deg=0.0, timeout_sec=10.0):
        """Start a VISUAL_SERVO goal and return the future holding its result."""
        target = self.detection.class_name
        wait_for(lambda: self.server._find_best_detection(target) is not None)
        goal = ExecuteGuidance.Goal()
        goal.mode = "VISUAL_SERVO"
        goal.target_class = target
        goal.timeout_sec = timeout_sec
        goal.pos_tolerance = 18.0
        goal.hold_duration_sec = 0.3
        goal.target_pose.pose.position.z = 1.0
        half_yaw = math.radians(waypoint_yaw_deg) / 2.0
        goal.target_pose.pose.orientation.z = math.sin(half_yaw)
        goal.target_pose.pose.orientation.w = math.cos(half_yaw)
        accepted = self.client.send_goal_async(goal)
        wait_for(accepted.done)
        return accepted.result().get_result_async()

    def start_goal(self, **fields):
        goal = ExecuteGuidance.Goal(**fields)
        goal.target_pose.pose.position.z = 1.0
        goal.target_pose.pose.orientation.w = 1.0
        accepted = self.client.send_goal_async(goal)
        wait_for(accepted.done)
        return accepted.result().get_result_async()

    def start_gate_drive(self, pass_timeout_sec):
        """Align on a gate and return the result future once the drive-through has begun."""
        self.detection = make_detection("gate")
        wait_for(lambda: self.server._find_best_detection("gate") is not None)
        goal = ExecuteGuidance.Goal(
            mode="PASS_GATE", target_class="gate", timeout_sec=30.0, pos_tolerance=20.0,
            clearance_dist_m=1.8, pass_surge_mps=0.45, pass_timeout_sec=pass_timeout_sec,
        )
        goal.target_pose.pose.position.z = 1.0
        accepted = self.client.send_goal_async(goal)
        wait_for(accepted.done)
        wait_for(lambda: self.setpoints and self.setpoints[-1].vx_des > 0.4)
        return accepted.result().get_result_async()

    def close(self):
        self.executor.shutdown(timeout_sec=2.0)
        self.thread.join(timeout=2.0)
        self.server.destroy_node()
        self.node.destroy_node()


def wait_for(condition, timeout_sec=10.0):
    deadline = time.monotonic() + timeout_sec
    while not condition():
        assert time.monotonic() < deadline, "timed out waiting for condition"
        time.sleep(0.01)


@pytest.fixture
def harness():
    rclpy.init(args=["--ros-args", "--params-file", str(PARAMS)], domain_id=87)
    h = Harness()
    yield h
    h.close()
    rclpy.shutdown()


def test_holds_aligned_yaw_instead_of_waypoint_yaw(harness):
    harness.yaw_deg = 22.0
    harness.detection = make_detection()
    wait_for(lambda: abs(math.degrees(harness.server._get_current_pose()[3]) - 22.0) < 0.1)

    result = harness.start_servo(waypoint_yaw_deg=30.0)
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"

    time.sleep(1.2)  # long enough to include an idle setpoint
    assert harness.setpoints[-1].mode == "IDLE"
    assert math.degrees(harness.setpoints[-1].yaw_des) == pytest.approx(22.0, abs=0.5)


def test_torpedo_height_error_blocks_alignment_and_commands_depth(harness):
    harness.detection = make_detection(err_v=200.0)
    result = harness.start_servo(timeout_sec=1.5)
    wait_for(result.done)
    assert result.result().result.outcome_code == "TIMEOUT"
    # Target is below the image centre, so the vehicle must go deeper than 1.0 m
    assert max(sp.z_des for sp in harness.setpoints) > 1.1


def test_servo_survives_short_detection_dropout(harness):
    harness.detection = make_detection(err_u=60.0)
    result = harness.start_servo()
    time.sleep(0.3)
    harness.detection = None
    time.sleep(1.4)
    assert not result.done()
    harness.detection = make_detection()
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"


def test_servo_still_gives_up_when_target_is_gone(harness):
    harness.detection = make_detection(err_u=60.0)
    result = harness.start_servo()
    harness.detection = None
    wait_for(result.done, timeout_sec=6.0)
    assert result.result().result.outcome_code == "TARGET_LOST"


def test_configured_yaw_gain_is_proportional(harness):
    def yaw_rate(err_u):
        return abs(harness.server._compute_servo_commands(make_detection(err_u=err_u), 1.0, 0.0)[4])

    assert 0.0 < yaw_rate(20) < yaw_rate(60) < yaw_rate(120) < harness.server._max_yaw_rate


def test_bin_servo_uses_downward_camera_axes(harness):
    vx, vy, _, _, yaw_rate = harness.server._compute_servo_commands(
        make_detection("bin", err_u=50.0, err_v=-50.0), 1.0, 0.0
    )
    assert vx > 0.0  # bin ahead (towards the top of the image)
    assert vy != 0.0
    assert yaw_rate == 0.0


def test_gate_passes_only_after_full_clearance(harness):
    result = harness.start_gate_drive(pass_timeout_sec=5.0)
    harness.x = 1.7
    time.sleep(0.4)
    assert not result.done()
    harness.x = 1.9
    wait_for(result.done)
    assert result.result().result.success
    assert result.result().result.outcome_code == "REACHED"


@pytest.mark.parametrize("x, y", [(0.0, 0.0), (1.0, 0.0), (0.0, 2.5)])
def test_gate_not_passed_if_blocked_or_pushed_sideways(harness, x, y):
    result = harness.start_gate_drive(pass_timeout_sec=1.0)
    harness.x, harness.y = x, y
    wait_for(result.done)
    assert not result.result().result.success
    assert result.result().result.outcome_code == "GATE_NOT_CLEARED"


def test_gate_timer_pauses_during_dvl_loss(harness):
    result = harness.start_gate_drive(pass_timeout_sec=1.0)
    harness.dvl_pub.publish(Bool(data=False))
    time.sleep(1.6)
    assert not result.done()
    harness.dvl_pub.publish(Bool(data=True))
    harness.x = 1.9
    wait_for(result.done)
    assert result.result().result.success


def test_bin_alignment_in_metres_when_altitude_is_known(harness):
    cfg = harness.server._terminal_cfg["drop"]
    cfg["dropper_forward_m"] = 0.30
    cfg["target_height_m"] = 0.0
    harness.altitude = 1.0
    wait_for(lambda: harness.server._current_altitude() is not None)
    # Centred under the camera, so the 30 cm dropper offset still has to be corrected (backwards)
    harness.detection = make_detection("target_marker")
    result = harness.start_servo(timeout_sec=10.0)
    wait_for(lambda: harness.setpoints[-1].mode == "VISUAL_SERVO" and harness.setpoints[-1].vx_des < -0.05)
    time.sleep(0.6)
    assert not result.done()
    # Under the dropper (30 cm ahead = 186 px up), but still moving
    harness.vx = 0.2
    harness.detection = make_detection("target_marker", err_v=-186.0)
    time.sleep(0.8)
    assert not result.done()
    harness.vx = 0.0
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"


def test_bin_alignment_speed_follows_the_drop_settings(harness):
    cfg = harness.server._terminal_cfg["drop"]
    assert (cfg["align_gain"], cfg["align_speed_mps"]) == (0.5, 0.15)
    cfg["target_height_m"] = 0.0
    harness.altitude = 1.0
    wait_for(lambda: harness.server._current_altitude() is not None)
    # 200 px below the centre at 1 m: about 0.32 m behind, so 0.5 x 0.32 is limited to 0.15 m/s
    harness.detection = make_detection("target_marker", err_v=200.0)
    harness.start_servo(timeout_sec=5.0)
    wait_for(lambda: harness.setpoints[-1].mode == "VISUAL_SERVO" and harness.setpoints[-1].vx_des < -0.1)
    assert harness.setpoints[-1].vx_des == pytest.approx(-0.15)
    # 24 cm behind (outside tol_m, so still aligning): 0.5 m/s per metre gives 0.12 m/s
    harness.detection = make_detection("target_marker", err_v=148.92)
    wait_for(lambda: harness.setpoints[-1].vx_des > -0.14)
    assert harness.setpoints[-1].vx_des == pytest.approx(-0.12, abs=0.002)


@pytest.mark.parametrize("err_v, outcome", [(155.0, "REACHED_FALLBACK"), (250.0, "TIMEOUT")])
def test_bin_alignment_that_times_out_close_enough_still_counts(harness, err_v, outcome):
    harness.server._terminal_cfg["drop"]["target_height_m"] = 0.0
    harness.altitude = 1.0
    wait_for(lambda: harness.server._current_altitude() is not None)
    # 155 px at 1 m: 0.25 m off, outside tol_m 0.20 but inside fallback_tol_m 0.30; 250 px: 0.40 m
    harness.detection = make_detection("target_marker", err_v=err_v)
    result = harness.start_servo(timeout_sec=1.5)
    wait_for(result.done)
    assert result.result().result.outcome_code == outcome
    assert result.result().result.success == (outcome == "REACHED_FALLBACK")


@pytest.mark.parametrize("altitude, depth", [(0.13, 1.0), (1.0, 0.0)])
def test_untrustworthy_height_aligns_in_pixels(harness, altitude, depth):
    # (0.13 m, 1 m deep): the camera would be 3 cm above the target, so 0.20 m covers the whole image.
    # (1 m, at the surface): out of water on the bench the DVL reports whatever is nearby.
    harness.server._terminal_cfg["drop"]["tol_m"] = 0.20
    harness.altitude = altitude
    harness.z = depth
    wait_for(lambda: harness.server._current_altitude() is not None)
    wait_for(lambda: abs(harness.server._latest_odom.pose.pose.position.z - depth) < 1e-6)
    # The bench run that dropped: marker 210 px from the centre
    harness.detection = make_detection("target_marker", err_u=82.0, err_v=-193.0)
    assert harness.server._drop_error(harness.detection) is None
    result = harness.start_servo(timeout_sec=1.5)
    wait_for(result.done)
    assert result.result().result.outcome_code == "TIMEOUT"  # 210 px: beyond even the 60 px fallback


def test_fallback_in_pixels_without_altitude(harness):
    # 50 px: outside the 18 px tolerance, inside fallback_tol_px 60
    harness.detection = make_detection("target_marker", err_u=50.0)
    result = harness.start_servo(timeout_sec=1.5)
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED_FALLBACK"


def test_no_fallback_when_the_target_was_not_seen_recently(harness):
    harness.detection = make_detection("target_marker", err_u=50.0)
    # Gone after 0.2 s (plus the 0.3 s coast): about 2 s unseen at the timeout, under the 3 s lost limit
    result = harness.start_servo(timeout_sec=2.5)
    time.sleep(0.2)
    harness.detection = None
    wait_for(result.done)
    assert result.result().result.outcome_code == "TIMEOUT"


def test_bin_alignment_falls_back_to_pixels_without_altitude(harness):
    harness.detection = make_detection("target_marker", err_v=10.0)
    result = harness.start_servo()
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"


def test_touch_goal_reports_contact_after_backing_off(harness):
    harness.detection = make_detection("buoy")
    harness.detection.relative_offset_body.x = 0.6
    result = harness.start_goal(mode="TOUCH_TARGET", target_class="buoy", timeout_sec=20.0)
    harness.vx = 0.15
    wait_for(lambda: harness.setpoints and harness.setpoints[-1].vx_des > 0.1)
    time.sleep(0.5)
    harness.x = 0.4
    harness.detection = None
    time.sleep(0.5)
    assert not result.done()
    harness.vx = 0.0  # stopped by the buoy
    wait_for(lambda: harness.setpoints[-1].vx_des < 0.0)
    harness.x = -0.3
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"


def test_shot_waits_until_square_to_the_board(harness):
    board = make_detection("heart")
    board.relative_offset_body.x = 1.5
    board.has_yaw, board.yaw_rad = True, math.radians(20.0)
    harness.detection = board
    result = harness.start_goal(
        mode="ALIGN_SHOT", target_class="heart", timeout_sec=20.0, hold_duration_sec=0.3
    )
    time.sleep(1.0)
    assert not result.done()
    assert harness.setpoints[-1].yaw_des < -0.2  # turn right
    board.yaw_rad = 0.0
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"


def test_gate_is_crossed_above_the_measured_bar(harness):
    gate = make_detection("gate", err_v=100.0)  # box from 50 to 150 px below the centre
    gate.height_px = 100.0
    gate.relative_offset_body.x = 3.0  # top at 1.0 + 3.0 * 50 / 620.5 = 1.24 m
    harness.detection = gate
    result = harness.start_goal(
        mode="PASS_GATE", target_class="gate", timeout_sec=30.0, pos_tolerance=20.0,
        clearance_dist_m=1.8, pass_surge_mps=0.45, pass_timeout_sec=15.0,
    )
    wait_for(lambda: harness.setpoints and harness.setpoints[-1].z_des < 0.95)
    assert harness.setpoints[-1].z_des == pytest.approx(0.79, abs=0.02)
    time.sleep(0.7)
    assert harness.setpoints[-1].vx_des == 0.0  # not moving until at the crossing depth
    harness.z = 0.79
    wait_for(lambda: harness.setpoints[-1].vx_des > 0.4)
    assert harness.setpoints[-1].z_des == pytest.approx(0.79, abs=0.02)
    harness.x = 2.5  # 1.8 m would count as cleared, but the bar was 3 m away
    time.sleep(0.4)
    assert not result.done()
    harness.x = 4.1
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"


def test_transit_sends_the_target_depth_not_one_near_the_measured_depth(harness):
    # The vehicle has sunk well below a shallow transit target
    harness.z = 0.65
    wait_for(lambda: abs(harness.server._get_current_pose()[2] - 0.65) < 0.01)
    goal = ExecuteGuidance.Goal(mode="TRANSIT_POSE", timeout_sec=5.0, pos_tolerance=0.3)
    goal.target_pose.pose.position.x = 2.0
    goal.target_pose.pose.position.z = 0.2
    goal.target_pose.pose.orientation.w = 1.0
    accepted = harness.client.send_goal_async(goal)
    wait_for(accepted.done)
    wait_for(lambda: any(s.mode == "TRANSIT_POSE" for s in harness.setpoints))
    time.sleep(0.3)
    transit = [s for s in harness.setpoints if s.mode == "TRANSIT_POSE"]
    # The full 0.45 m error reaches the Pi, so its depth controller pulls the vehicle back up
    assert all(s.z_des == pytest.approx(0.2) for s in transit)
    harness.client._cancel_goal_async(accepted.result())


def test_hold_position_goal_holds_then_reports_reached(harness):
    harness.x = 0.2  # 20 cm past the point to hold
    wait_for(lambda: abs(harness.server._get_current_pose()[0] - 0.2) < 1e-6)
    result = harness.start_goal(mode="HOLD_POSITION", timeout_sec=5.0, hold_duration_sec=0.8)
    wait_for(lambda: harness.setpoints and harness.setpoints[-1].mode == "HOLD_POSITION")
    assert harness.setpoints[-1].vx_des == pytest.approx(-0.1, abs=0.01)  # back towards the point
    assert not result.done()
    wait_for(result.done)
    assert result.result().result.outcome_code == "REACHED"
