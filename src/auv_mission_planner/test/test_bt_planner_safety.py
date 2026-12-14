"""Regression tests for the behaviour-tree planner, with guidance stubbed out."""
import threading
import time

import pytest
import rclpy
import yaml
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from auv_interfaces.action import ExecuteGuidance
from auv_interfaces.msg import ControlStatus
from auv_mission_planner.bt_pytrees.bt_mission_planner_pytrees import BTPyTreesPlannerNode


def wait_for(condition, timeout_sec=10.0):
    deadline = time.monotonic() + timeout_sec
    while not condition():
        assert time.monotonic() < deadline, "timed out waiting for condition"
        time.sleep(0.01)


class World:
    """Publish vehicle state and answer guidance goals as instructed by the test."""

    def __init__(self):
        self.x = 0.0
        self.odom_on = True
        self.finish_modes = set()  # modes that reach their goal immediately
        self.fail_surface = False
        self.goals = []
        self.enables = []
        group = ReentrantCallbackGroup()
        self.node = rclpy.create_node("planner_test_world")
        self.odom_pub = self.node.create_publisher(Odometry, "/odometry/filtered", 10)
        self.status_pub = self.node.create_publisher(ControlStatus, "/control/status", 10)
        self.node.create_subscription(
            Bool, "/control/enable", lambda msg: self.enables.append(msg.data), 10
        )
        self.node.create_timer(0.03, self._publish)
        self.server = ActionServer(
            self.node, ExecuteGuidance, "/guidance/execute", self._execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group,
        )

    def modes(self):
        return [goal.mode for goal in self.goals]

    def _publish(self):
        if self.odom_on:
            odom = Odometry()
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.z = 1.0
            odom.pose.pose.orientation.w = 1.0
            self.odom_pub.publish(odom)
        self.status_pub.publish(ControlStatus(enabled=True, status_msg="Running"))

    def _execute(self, handle):
        self.goals.append(handle.request)
        result = ExecuteGuidance.Result(outcome_code="FAILED")
        mode = handle.request.mode
        if mode == "SURFACE_OCTAGON" and self.fail_surface:
            handle.abort()
            return result
        if mode == "SURFACE_OCTAGON" or mode in self.finish_modes:
            handle.succeed()
            return ExecuteGuidance.Result(success=True, outcome_code="REACHED")
        while rclpy.ok() and not handle.is_cancel_requested:
            time.sleep(0.01)
        if rclpy.ok():
            handle.canceled()
        return result


@pytest.fixture
def start(tmp_path):
    """Return a function that starts the planner with the given settings."""
    cleanup = []

    def _start(objective_id="", **world_settings):
        config = {
            "mission": {
                "total_timeout_sec": 100.0,
                "tick_rate_hz": 30.0,
                "odom_state_timeout_sec": 0.2,
                "health_grace_sec": 1.0,
                "default_cruise_depth": 1.2,
                "octagon_waypoint": {"x": 4.0, "y": 1.0, "z": 0.05, "yaw_deg": 0.0},
            },
            "arena": {"min_x_m": -1.0, "max_x_m": 6.0, "min_y_m": -5.0, "max_y_m": 5.0},
            "objectives": [{
                "id": "task",
                "type": "PATH",
                "waypoint": {"x": 2.0, "y": 0.0, "z": 1.0, "yaw_deg": 0.0},
                "timeout_sec": 60.0,
            }],
        }
        path = tmp_path / "mission.yaml"
        path.write_text(yaml.safe_dump({"bt_mission_planner": {"ros__parameters": config}}))
        rclpy.init(
            args=["--ros-args", "-p", f"mission_config_path:={path}",
                  "-p", f"objective_id:={objective_id}"] if objective_id else
                 ["--ros-args", "-p", f"mission_config_path:={path}"],
            domain_id=87,
        )
        world = World()
        for name, value in world_settings.items():
            setattr(world, name, value)
        planner = BTPyTreesPlannerNode()
        executor = MultiThreadedExecutor(num_threads=6)
        executor.add_node(world.node)
        executor.add_node(planner)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        cleanup.append((executor, thread, world, planner))
        wait_for(lambda: world.goals)
        return world, planner

    yield _start
    for executor, thread, world, planner in cleanup:
        rclpy.shutdown()
        executor.shutdown(timeout_sec=2.0)
        thread.join(timeout=2.0)
        planner.destroy_node()
        world.node.destroy_node()


def test_short_odometry_gap_does_not_restart_mission(start):
    world, planner = start()
    world.odom_on = False
    time.sleep(0.7)  # stale (> 0.2 s), but shorter than the grace period
    world.odom_on = True
    time.sleep(0.6)
    assert world.modes() == ["FOLLOW_PATH"]
    assert planner._bb["abort_reason"] == ""


def test_long_odometry_loss_aborts(start):
    world, planner = start()
    world.odom_on = False
    wait_for(lambda: planner._bb["abort_reason"] == "SYSTEM_UNHEALTHY")
    wait_for(lambda: "SURFACE_OCTAGON" in world.modes())


def test_abort_never_rearms_after_fault_clears(start):
    world, planner = start()
    world.x = 7.0
    wait_for(lambda: planner._bb["active_stage"] == "SAFETY_SURFACE_COMPLETE")
    wait_for(lambda: world.enables and world.enables[-1] is False)
    sent = len(world.enables)
    goals = len(world.goals)

    world.x = 0.0  # back inside the arena: the mission must stay over
    time.sleep(1.5)
    assert True not in world.enables[sent:]
    assert len(world.goals) == goals
    assert planner._bb["abort_reason"] == "OUTSIDE_ARENA"


def test_disarms_even_if_emergency_surface_fails(start):
    world, planner = start(fail_surface=True)
    world.x = 7.0
    wait_for(lambda: planner._bb["active_stage"] == "SAFETY_SURFACE_COMPLETE")
    wait_for(lambda: world.enables[-1] is False)
    assert planner._bb["mission_active"] is False


def test_full_mission_reaches_octagon_submerged_before_surfacing(start):
    world, planner = start(finish_modes={"FOLLOW_PATH", "TRANSIT_POSE"})
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE")
    assert world.modes() == ["FOLLOW_PATH", "TRANSIT_POSE", "SURFACE_OCTAGON"]
    transit = world.goals[1].target_pose.pose.position
    assert (transit.x, transit.y, transit.z) == (4.0, 1.0, 1.2)


def test_single_task_surfaces_in_place(start):
    world, planner = start(objective_id="task", finish_modes={"FOLLOW_PATH"})
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE")
    assert world.modes() == ["FOLLOW_PATH", "SURFACE_OCTAGON"]
    surface = world.goals[1].target_pose.pose.position
    assert (surface.x, surface.y) == (0.0, 0.0)
