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
        self.detection = None
        self.setpoints = []
        self.server = GuidanceServoServer()
        self.node = rclpy.create_node("guidance_test_harness")
        self.odom_pub = self.node.create_publisher(Odometry, "/odometry/filtered", 10)
        self.vision_pub = self.node.create_publisher(TargetDetectionArray, "/vision/targets", 10)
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
        odom.pose.pose.position.z = 1.0
        half_yaw = math.radians(self.yaw_deg) / 2.0
        odom.pose.pose.orientation.z = math.sin(half_yaw)
        odom.pose.pose.orientation.w = math.cos(half_yaw)
        self.odom_pub.publish(odom)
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
