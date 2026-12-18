"""Regression tests for the behaviour-tree planner, with guidance stubbed out."""
import json
import threading
import time

import pytest
import rclpy
import yaml
from py_trees.common import Status
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String

from auv_interfaces.action import ExecuteGuidance, ExecutePayload
from auv_interfaces.msg import ControlStatus, TargetDetection, TargetDetectionArray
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
        self.dvl_locked = None  # None: nothing published, as with simulators
        self.accept_delay = 0.0
        self.goal_sec = 0.0
        self.finish_modes = set()  # modes that reach their goal immediately
        self.fail_modes = set()  # running goals of these modes fail at once
        self.seen = set()  # classes the bottom camera sees now
        self.fail_surface = False
        self.goals = []
        self.canceled = []
        self.enables = []
        self.cameras = []  # each change of the active camera
        group = ReentrantCallbackGroup()
        self.node = rclpy.create_node("planner_test_world")
        self.odom_pub = self.node.create_publisher(Odometry, "/odometry/filtered", 10)
        self.status_pub = self.node.create_publisher(ControlStatus, "/control/status", 10)
        self.vision_pub = self.node.create_publisher(TargetDetectionArray, "/vision/targets", 10)
        self.dvl_pub = self.node.create_publisher(Bool, "/navigation/dvl_locked", 10)
        self.node.create_subscription(
            Bool, "/control/enable", lambda msg: self.enables.append(msg.data), 10
        )
        self.node.create_subscription(String, "/vision/active_camera", self._camera, 10)
        self.node.create_timer(0.03, self._publish)
        self.server = ActionServer(
            self.node, ExecuteGuidance, "/guidance/execute", self._execute,
            goal_callback=self._accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.payload_goals = []  # (time received, goal)
        self.payload_done_mono = None
        self.payload_server = ActionServer(
            self.node, ExecutePayload, "/payload/execute", self._payload,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group,
        )

    def _camera(self, msg):
        if self.cameras[-1:] != [msg.data]:
            self.cameras.append(msg.data)

    def _accept(self, _):
        time.sleep(self.accept_delay)
        return GoalResponse.ACCEPT

    def modes(self):
        return [goal.mode for goal in self.goals]

    def _publish(self):
        if self.odom_on:
            odom = Odometry()
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.z = 1.0
            odom.pose.pose.orientation.w = 1.0
            self.odom_pub.publish(odom)
        if self.dvl_locked is not None:
            self.dvl_pub.publish(Bool(data=self.dvl_locked))
        self.status_pub.publish(ControlStatus(enabled=True, status_msg="Running"))
        if self.seen:
            frame = TargetDetectionArray(
                detections=[TargetDetection(class_name=c, confidence=0.9) for c in sorted(self.seen)])
            frame.header.frame_id = "bottom_camera"
            self.vision_pub.publish(frame)

    def _payload(self, handle):
        """Like the payload server: open for open_sec, then close and succeed."""
        self.payload_goals.append((time.monotonic(), handle.request))
        time.sleep(handle.request.open_sec)
        self.payload_done_mono = time.monotonic()
        handle.succeed()
        return ExecutePayload.Result(success=True, status_msg="COMPLETED_DROP_MARKER")

    def _execute(self, handle):
        self.goals.append(handle.request)
        result = ExecuteGuidance.Result(outcome_code="FAILED")
        mode = handle.request.mode
        if mode == "SURFACE_OCTAGON" and self.fail_surface:
            handle.abort()
            return result
        if mode == "SURFACE_OCTAGON" or mode in self.finish_modes:
            time.sleep(self.goal_sec)
            handle.succeed()
            return ExecuteGuidance.Result(success=True, outcome_code="REACHED")
        while rclpy.ok() and not handle.is_cancel_requested:
            if mode in self.fail_modes:
                handle.abort()
                return ExecuteGuidance.Result(outcome_code="TARGET_LOST")
            time.sleep(0.01)
        if rclpy.ok():
            self.canceled.append(mode)
            handle.canceled()
        return result


@pytest.fixture
def start(tmp_path):
    """Return a function that starts the planner with the given settings."""
    cleanup = []

    def _start(objective_id="", mission=None, objectives=None, wait_for_start=False, **world_settings):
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
        config["mission"].update(mission or {})
        config["objectives"] = objectives or config["objectives"]
        path = tmp_path / "mission.yaml"
        path.write_text(yaml.safe_dump({"bt_mission_planner": {"ros__parameters": config}}))
        args = ["--ros-args", "-p", f"mission_config_path:={path}"]
        if objective_id:
            args += ["-p", f"objective_id:={objective_id}"]
        if wait_for_start:
            args += ["-p", "wait_for_start:=true"]
        rclpy.init(args=args, domain_id=87)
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
        if not wait_for_start:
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


def test_lasting_dvl_loss_aborts(start):
    world, planner = start(mission={"dvl_lost_abort_sec": 1.0}, dvl_locked=True)
    world.dvl_locked = False
    wait_for(lambda: planner._bb["abort_reason"] == "DVL_LOST")
    wait_for(lambda: "SURFACE_OCTAGON" in world.modes())


def test_short_dvl_loss_does_not_abort(start):
    world, planner = start(mission={"dvl_lost_abort_sec": 1.0}, dvl_locked=True)
    for _ in range(3):  # each gap is tolerated and the timer restarts on lock
        world.dvl_locked = False
        time.sleep(0.6)
        world.dvl_locked = True
        time.sleep(0.2)
    assert planner._bb["abort_reason"] == ""
    assert world.modes() == ["FOLLOW_PATH"]


def test_dvl_unlocked_before_start_gets_full_allowance(start):
    world, planner = start(mission={"dvl_lost_abort_sec": 1.5})
    planner._bb["dvl_lost_since"] = time.monotonic() - 60.0  # unlocked on deck
    time.sleep(0.5)
    assert planner._bb["abort_reason"] == ""
    wait_for(lambda: planner._bb["abort_reason"] == "DVL_LOST")


# From x=0 the octagon (4, 1) is 4.12 m away: 8.2 s of travel at 0.5 m/s, plus 1 s fixed.
RESERVE = {"octagon_reserve_speed_mps": 0.5, "octagon_reserve_fixed_sec": 1.0}


def objective(name):
    return {"id": name, "type": "PATH", "timeout_sec": 60.0,
            "waypoint": {"x": 2.0, "y": 0.0, "z": 1.0}}


def test_objectives_stop_in_time_for_octagon(start):
    world, planner = start(
        mission={"total_timeout_sec": 11.5, **RESERVE},
        objectives=[objective("first"), objective("second")],
        finish_modes={"TRANSIT_POSE"},
    )
    time.sleep(1.0)
    assert world.modes() == ["FOLLOW_PATH"]  # not interrupted early
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE")
    # The running objective is cancelled, the second never starts, and it is not an abort
    assert world.modes() == ["FOLLOW_PATH", "TRANSIT_POSE", "SURFACE_OCTAGON"]
    assert world.canceled == ["FOLLOW_PATH"]
    assert planner._bb["abort_reason"] == ""


def test_reserve_grows_with_distance_and_spares_active_payload(start):
    world, planner = start(mission=RESERVE)
    assert planner._octagon_reserve_sec(planner._bb) == pytest.approx(9.25, abs=0.1)
    world.x = 4.0
    wait_for(lambda: planner._octagon_reserve_sec(planner._bb) == pytest.approx(3.0, abs=0.1))

    bb = dict(planner._bb, mission_start_mono=time.monotonic() - 99.0)
    assert not planner._must_go_to_octagon(dict(bb, active_stage="task:PAYLOAD"), "task")
    assert planner._must_go_to_octagon(dict(bb, active_stage="task:PAYLOAD"), "next")
    assert planner._must_go_to_octagon(dict(bb, active_stage="task:SERVO"), "task")


def test_single_task_ignores_octagon_reserve(start):
    world, planner = start(objective_id="task", mission={"octagon_reserve_fixed_sec": 99.0})
    time.sleep(0.5)
    assert world.modes() == ["FOLLOW_PATH"]
    assert world.canceled == []


def test_goal_halted_before_acceptance_is_still_cancelled(start):
    world, planner = start()
    leaf = next(b for b in planner._tree.root.iterate() if b.name == "FollowOrangePath")
    world.accept_delay = 0.5
    leaf.initialise()
    leaf.terminate(Status.INVALID)
    wait_for(lambda: len(world.canceled) == 1)


def test_camera_follows_the_running_task(start):
    bin_task = {
        "id": "bin", "type": "BIN_DROP", "target_class": "bin", "timeout_sec": 60.0,
        "waypoint": {"x": 1.0, "y": 0.0, "z": 1.0},
    }
    world, planner = start(
        objectives=[objective("first"), bin_task],
        finish_modes={"FOLLOW_PATH", "TRANSIT_POSE", "SEARCH_SWEEP", "VISUAL_SERVO"},
        goal_sec=0.3,
    )
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE", timeout_sec=20.0)
    wait_for(lambda: world.cameras[-1] == "none")
    # A first "none" may be missed if discovery is slower than the start of the mission
    assert [c for i, c in enumerate(world.cameras) if i or c != "none"] == ["front", "bottom", "none"]


def test_abort_stops_the_camera(start):
    world, planner = start()
    wait_for(lambda: world.cameras[-1:] == ["front"])
    world.x = 7.0
    wait_for(lambda: world.cameras[-1] == "none")


def test_no_camera_before_the_mission_is_active(start):
    world, planner = start()
    planner._bb["mission_active"] = False
    assert planner._active_camera() == "none"


def test_late_frames_from_the_other_camera_are_ignored(start):
    _, planner = start(objective_id="task", objectives=[dict(objective("task"), camera="bottom")])
    frame = TargetDetectionArray(detections=[TargetDetection(class_name="bin", confidence=0.9)])
    frame.header.frame_id = "front_camera"
    planner._vision_cb(frame)
    assert planner._bb["latest_targets"] == [] and planner._bb["last_bin_pose"] is None
    frame.header.frame_id = "bottom_camera"
    planner._vision_cb(frame)
    assert len(planner._bb["latest_targets"]) == 1 and planner._bb["last_bin_pose"] is not None


ALL_MODES = {"TRANSIT_POSE", "SEARCH_SWEEP", "VISUAL_SERVO", "TOUCH_TARGET", "ALIGN_SHOT"}


@pytest.mark.parametrize("stage, mode, target", [
    ({"touch": {"enabled": True}}, "TOUCH_TARGET", "buoy"),
    ({"shot": {"enabled": True}}, "ALIGN_SHOT", "heart"),
])
def test_final_stage_runs_after_alignment(start, stage, mode, target):
    task = {"id": "task", "type": "X", "target_class": "buoy", "timeout_sec": 60.0,
            "waypoint": {"x": 1.0, "y": 0.0, "z": 1.0}, **stage}
    world, planner = start(objective_id="task", objectives=[task], finish_modes=ALL_MODES)
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE")
    assert world.modes() == ["TRANSIT_POSE", "SEARCH_SWEEP", "VISUAL_SERVO", mode, "SURFACE_OCTAGON"]
    assert world.goals[3].target_class == target


OCTAGON_CHECK = {"octagon_check": {"camera": "front", "target_class": "octagon"}}


def see_octagon(planner, x, y, count=6):
    """Feed sightings of an octagon at map position (x, y); the vehicle is at (0, 0) facing +x."""
    det = TargetDetection(class_name="octagon", confidence=0.9, center_u_px=320.0, width_px=200.0)
    det.relative_offset_body.x, det.relative_offset_body.y = x, y
    frame = TargetDetectionArray(image_width=640, detections=[det])
    frame.header.frame_id = "front_camera"
    for _ in range(count):
        planner._vision_cb(frame)


def test_surfaces_under_the_octagon_seen_by_camera(start):
    world, planner = start(mission=OCTAGON_CHECK, finish_modes={"FOLLOW_PATH"})
    see_octagon(planner, 3.0, 2.0)
    assert planner._bb["octagon_seen_at"] is None  # only while heading for the octagon
    world.finish_modes.add("FOLLOW_PATH")
    wait_for(lambda: planner._bb["active_stage"] == "OCTAGON_TRANSIT")
    wait_for(lambda: world.cameras[-1:] == ["front"])
    see_octagon(planner, 3.0, 2.0)
    assert planner._bb["octagon_seen_at"] == {"x": pytest.approx(3.0), "y": pytest.approx(2.0)}
    # The transit in progress is not answered by the stub, so let the rest of the tree finish
    world.finish_modes.add("TRANSIT_POSE")
    leaf = next(b for b in planner._tree.root.iterate() if b.name == "TransitToPose")
    leaf._done_status = Status.SUCCESS
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE")
    assert world.modes()[-2:] == ["TRANSIT_POSE", "SURFACE_OCTAGON"]
    assert "LOOK_AROUND" not in world.modes()  # already seen on the way
    for goal in world.goals[-2:]:
        assert (goal.target_pose.pose.position.x, goal.target_pose.pose.position.y) == (3.0, 2.0)
    assert world.goals[-2].target_pose.pose.position.z == 1.2


def test_unseen_octagon_is_looked_for_then_surfaces_at_the_waypoint(start):
    world, planner = start(
        mission=OCTAGON_CHECK, finish_modes={"FOLLOW_PATH", "TRANSIT_POSE", "LOOK_AROUND"}
    )
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE")
    assert world.modes() == ["FOLLOW_PATH", "TRANSIT_POSE", "LOOK_AROUND", "SURFACE_OCTAGON"]
    assert world.goals[-1].target_pose.pose.position.x == 4.0


def test_implausible_octagon_sightings_are_rejected(start):
    _, planner = start(mission=OCTAGON_CHECK)
    planner._bb["active_stage"] = "OCTAGON_LOOK"
    planner._octagon_cfg = {**planner._octagon_cfg, "max_correction_m": 2.5}
    for x, y in ((1.0, -1.0), (6.1, 1.0)):  # too far from the waypoint; outside the walls
        planner._bb["active_stage"] = "OCTAGON_LOOK"
        see_octagon(planner, x, y)
    see_octagon(planner, 3.0, 1.0, count=3)  # plausible, but too few
    assert len(planner._octagon_sightings) <= 3
    assert planner._bb["octagon_seen_at"] is None


def send_command(world, text):
    if not hasattr(world, "command_pub"):
        world.command_pub = world.node.create_publisher(String, "/mission/command", 10)
        wait_for(lambda: world.command_pub.get_subscription_count() > 0)
    publisher = world.command_pub
    for _ in range(5):
        publisher.publish(String(data=text))
        time.sleep(0.05)


def test_waits_for_start_command_before_enabling(start):
    world, planner = start(wait_for_start=True)
    wait_for(lambda: planner._bb["active_stage"] == "WAIT_START_COMMAND")
    time.sleep(0.5)
    assert world.goals == []
    assert True not in world.enables
    send_command(world, "start")
    wait_for(lambda: world.goals)
    assert world.modes() == ["FOLLOW_PATH"]
    assert planner._bb["mission_active"] is True


def test_operator_abort_surfaces_and_records_the_objective(start):
    world, planner = start()
    wait_for(lambda: planner._bb["objective_results"]["task"] == "RUNNING")
    send_command(world, "abort")
    wait_for(lambda: planner._bb["active_stage"] == "SAFETY_SURFACE_COMPLETE")
    assert planner._bb["abort_reason"] == "OPERATOR_ABORT"
    assert "SURFACE_OCTAGON" in world.modes()
    assert planner._bb["objective_results"]["task"] == "ABORTED"
    assert world.enables[-1] is False


def test_abort_before_start_never_enables(start):
    world, planner = start(wait_for_start=True)
    wait_for(lambda: planner._bb["active_stage"] == "WAIT_START_COMMAND")
    send_command(world, "abort")
    wait_for(lambda: planner._bb["active_stage"] == "ABORTED_BEFORE_START")
    send_command(world, "start")
    time.sleep(0.5)
    assert world.goals == []
    assert True not in world.enables


def test_status_reports_objective_results(start):
    world, planner = start(finish_modes={"FOLLOW_PATH", "TRANSIT_POSE"})
    statuses = []
    world.node.create_subscription(String, "/mission/status", lambda m: statuses.append(json.loads(m.data)), 10)
    wait_for(lambda: planner._bb["active_stage"] == "MISSION_COMPLETE")
    wait_for(lambda: statuses and statuses[-1]["active_stage"] == "MISSION_COMPLETE")
    assert statuses[-1]["objectives"] == [{"id": "task", "type": "PATH", "result": "SUCCESS"}]
    assert statuses[-1]["mission_started"] is True


def test_timed_out_objective_is_reported(start):
    objectives = [{"id": "slow", "type": "PATH", "timeout_sec": 0.5,
                   "waypoint": {"x": 2.0, "y": 0.0, "z": 1.0, "yaw_deg": 0.0}}]
    world, planner = start(objectives=objectives)
    wait_for(lambda: planner._bb["objective_results"]["slow"] == "TIMED_OUT")


def test_final_stage_is_kept_after_a_failed_surface(start):
    world, planner = start(objective_id="task", finish_modes={"FOLLOW_PATH"}, fail_surface=True)
    wait_for(lambda: planner._bb["active_stage"] == "SAFETY_SURFACE_COMPLETE")
    time.sleep(0.5)
    assert planner._bb["active_stage"] == "SAFETY_SURFACE_COMPLETE"
    assert world.enables[-1] is False


@pytest.mark.parametrize("obj_type", ["PATH", "BIN_DROP", "GATE", "BUOY", "TORPEDO"])
def test_every_objective_type_reports_its_result(start, obj_type):
    task = {"id": "task", "type": obj_type, "target_class": "thing", "timeout_sec": 0.6,
            "waypoint": {"x": 2.0, "y": 0.0, "z": 1.0, "yaw_deg": 0.0}}
    world, planner = start(objectives=[task])
    wait_for(lambda: planner._bb["objective_results"]["task"] == "TIMED_OUT")


def bin_task(**search):
    return {"id": "bin", "type": "BIN_DROP", "target_class": "bin", "marker_class": "target_marker",
            "timeout_sec": 60.0, "max_retries": 5, "pos_tolerance_m": 0.3,
            "waypoint": {"x": 1.0, "y": 0.0, "z": 0.6, "yaw_deg": 0.0}, "search": search}


def stages_seen(planner, stages, wanted):
    stage = planner._bb["active_stage"]
    if stages[-1:] != [stage]:
        stages.append(stage)
    return stage == wanted


def test_with_the_sweep_off_it_looks_instead_of_sweeping(start):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=False, look_sec=30.0)],
                           finish_modes={"TRANSIT_POSE"})
    wait_for(lambda: planner._bb["active_stage"] == "bin:LOOK_BIN")
    time.sleep(0.5)
    assert world.modes() == ["TRANSIT_POSE"]
    world.seen = {"bin"}
    wait_for(lambda: world.modes()[-1:] == ["VISUAL_SERVO"])
    assert "SEARCH_SWEEP" not in world.modes()


def test_with_the_sweep_off_an_unseen_bin_fails_after_looking(start):
    world, planner = start(objective_id="bin", objectives=[dict(bin_task(sweep=False, look_sec=0.2), max_retries=2)],
                           finish_modes={"TRANSIT_POSE"})
    wait_for(lambda: planner._bb["objective_results"].get("bin") not in (None, "PENDING", "RUNNING"),
             timeout_sec=15.0)
    assert "SEARCH_SWEEP" not in world.modes() and "VISUAL_SERVO" not in world.modes()


@pytest.mark.parametrize("sweep", [False, True])
def test_a_lost_bin_is_looked_for_where_it_was_last_seen(start, sweep):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=sweep, look_sec=30.0)],
                           finish_modes={"TRANSIT_POSE"})
    world.seen = {"bin"}
    world.x = 1.0
    wait_for(lambda: world.modes()[-1:] == ["VISUAL_SERVO"])
    time.sleep(0.3)  # the bin's position is remembered while it is seen
    world.finish_modes = set()  # the return trip keeps running until the test ends it
    world.seen = set()
    world.x = 1.8  # it drifted off the bin and lost it
    time.sleep(0.8)  # guidance gives up only after the target has been gone a while
    world.fail_modes = {"VISUAL_SERVO"}
    wait_for(lambda: planner._bb["active_stage"] == "bin:RETURN_BIN_SEEN")
    world.fail_modes = set()
    # The stage is set just before the goal reaches guidance
    wait_for(lambda: world.modes()[-1:] == ["TRANSIT_POSE"])
    goal = world.goals[-1]
    assert goal.target_pose.pose.position.x == pytest.approx(1.0, abs=0.01)
    assert goal.target_pose.pose.position.z == pytest.approx(0.6)  # the waypoint's depth
    # Seen again on the way back: the trip stops and alignment starts at once
    world.seen = {"bin"}
    wait_for(lambda: world.modes()[-1:] == ["VISUAL_SERVO"])
    wait_for(lambda: "TRANSIT_POSE" in world.canceled)
    assert "SEARCH_SWEEP" not in world.modes()


def test_with_the_sweep_on_it_sweeps_only_after_looking_where_the_bin_was(start):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=True, look_sec=0.3)],
                           finish_modes={"TRANSIT_POSE"})
    world.seen = {"bin"}
    wait_for(lambda: world.modes()[-1:] == ["VISUAL_SERVO"])
    time.sleep(0.3)
    world.seen = set()
    time.sleep(0.8)
    world.fail_modes = {"VISUAL_SERVO"}
    stages = []
    wait_for(lambda: stages_seen(planner, stages, "bin:SEARCH_BIN"))
    world.fail_modes = set()
    assert stages.index("bin:RETURN_BIN_SEEN") < stages.index("bin:LOOK_BIN") < stages.index("bin:SEARCH_BIN")
    wait_for(lambda: world.modes()[-2:] == ["TRANSIT_POSE", "SEARCH_SWEEP"])


def test_old_configs_still_sweep_for_a_bin_never_seen(start):
    world, planner = start(objective_id="bin", objectives=[bin_task()], finish_modes={"TRANSIT_POSE"})
    wait_for(lambda: world.modes()[-1:] == ["SEARCH_SWEEP"])


def servo_targets(world):
    return [g.target_class for g in world.goals if g.mode == "VISUAL_SERVO"]


def test_only_the_marker_in_view_skips_the_bin_servo(start):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=False, look_sec=30.0)],
                           finish_modes={"TRANSIT_POSE"})
    wait_for(lambda: planner._bb["active_stage"] == "bin:LOOK_BIN")
    world.x = 0.7
    world.seen = {"target_marker"}  # close to the bin: only the marker is recognised
    wait_for(lambda: servo_targets(world))
    assert servo_targets(world) == ["target_marker"]
    assert planner._bb["active_stage"] == "bin:SERVO_MARKER"
    # The marker lies in the bin, so its sighting is remembered as the bin's position
    assert planner._bb["last_bin_pose"]["x"] == pytest.approx(0.7, abs=0.01)


def test_the_marker_stops_the_sweep(start):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=True)], finish_modes={"TRANSIT_POSE"})
    wait_for(lambda: world.modes()[-1:] == ["SEARCH_SWEEP"])
    world.seen = {"target_marker"}
    wait_for(lambda: servo_targets(world) == ["target_marker"])
    wait_for(lambda: "SEARCH_SWEEP" in world.canceled)


def test_with_bin_and_marker_in_view_the_bin_servo_still_runs_first(start):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=False, look_sec=30.0)],
                           finish_modes={"TRANSIT_POSE"})
    world.seen = {"bin", "target_marker"}
    wait_for(lambda: servo_targets(world))
    assert servo_targets(world) == ["bin"]
    assert planner._bb["active_stage"] == "bin:SERVO_BIN"


def test_the_trip_back_for_a_lost_marker_ends_when_the_marker_is_seen(start):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=False, look_sec=30.0)],
                           finish_modes={"TRANSIT_POSE"})
    world.x = 1.0
    world.seen = {"target_marker"}
    wait_for(lambda: servo_targets(world) == ["target_marker"])
    time.sleep(0.3)  # the position is remembered while the marker is seen
    world.finish_modes = set()  # the trip back keeps running until the test ends it
    world.seen = set()
    world.x = 1.5
    time.sleep(0.8)
    world.fail_modes = {"VISUAL_SERVO"}  # marker lost: the servo gives up
    wait_for(lambda: planner._bb["active_stage"] == "bin:RETURN_LAST_BIN")
    world.fail_modes = set()
    wait_for(lambda: world.modes()[-1:] == ["TRANSIT_POSE"])
    goal = world.goals[-1]
    assert goal.target_pose.pose.position.x == pytest.approx(1.0, abs=0.01)
    assert goal.target_pose.pose.position.z == pytest.approx(0.6)  # the waypoint's depth
    # Seen again before the trip is over (on the bench the depth is never reached):
    # the trip stops and the marker servo, then the drop, follow at once
    world.seen = {"target_marker"}
    wait_for(lambda: "TRANSIT_POSE" in world.canceled)
    wait_for(lambda: servo_targets(world)[-1:] == ["target_marker"] and world.modes()[-1] == "VISUAL_SERVO")


def test_after_the_drop_it_holds_position_then_surfaces(start):
    task = dict(bin_task(sweep=False, look_sec=30.0),
                payload={"required": True, "action_type": "DROP_MARKER", "open_sec": 1.0})
    world, planner = start(objective_id="bin", objectives=[task], finish_modes={"TRANSIT_POSE", "VISUAL_SERVO"})
    world.x = 0.8
    world.seen = {"target_marker"}  # only the marker: straight to the marker alignment, which succeeds
    wait_for(lambda: world.payload_goals)
    opened_mono, drop = world.payload_goals[0]
    assert (drop.action_type, drop.open_sec) == ("DROP_MARKER", pytest.approx(1.0))
    assert planner._bb["active_stage"] == "bin:DROP_HOLD"
    # Holding position over the bin while the dropper is open
    wait_for(lambda: "HOLD_POSITION" in world.modes())
    hold = [g for g in world.goals if g.mode == "HOLD_POSITION"][0]
    assert hold.target_pose.pose.position.x == pytest.approx(0.8, abs=0.01)
    assert hold.target_pose.pose.position.z == pytest.approx(0.6)  # the waypoint's depth
    assert hold.hold_duration_sec > 1.0  # outlasts the opening; ended when the dropper closes
    # Closed after open_sec: the hold ends, the objective succeeds, then it surfaces
    wait_for(lambda: "HOLD_POSITION" in world.canceled)
    assert world.payload_done_mono - opened_mono == pytest.approx(1.0, abs=0.1)
    wait_for(lambda: planner._bb["objective_results"].get("bin") == "SUCCESS")
    wait_for(lambda: "SURFACE_OCTAGON" in world.modes())
    assert world.modes().index("SURFACE_OCTAGON") > world.modes().index("HOLD_POSITION")


@pytest.mark.parametrize("seen, target", [({"bin"}, "bin"), ({"target_marker"}, "target_marker")])
def test_the_bin_seen_during_the_transit_stops_it_and_starts_alignment(start, seen, target):
    world, planner = start(objective_id="bin", objectives=[bin_task(sweep=False, look_sec=30.0)])
    wait_for(lambda: world.modes() == ["TRANSIT_POSE"])  # still on the way to the waypoint
    time.sleep(0.3)
    assert planner._bb["active_stage"] == "bin:TRANSIT"
    world.x = 0.4
    world.seen = seen  # passing over the bin
    wait_for(lambda: "TRANSIT_POSE" in world.canceled)
    wait_for(lambda: servo_targets(world) == [target])
    assert world.modes() == ["TRANSIT_POSE", "VISUAL_SERVO"]
    assert planner._bb["last_bin_pose"]["x"] == pytest.approx(0.4, abs=0.01)


@pytest.mark.parametrize("success, code, status", [
    (True, "REACHED", Status.SUCCESS),
    (True, "REACHED_FALLBACK", Status.SUCCESS),
    (False, "TIMEOUT", Status.FAILURE),
    (False, "TARGET_LOST", Status.FAILURE),
])
def test_a_fallback_alignment_lets_the_drop_go_ahead(success, code, status):
    from types import SimpleNamespace
    from auv_mission_planner.bt_pytrees.pytrees_mission_actions import _guidance_result
    assert _guidance_result(SimpleNamespace(success=success, outcome_code=code)) == status
