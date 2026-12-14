import json
import math
import time
from typing import Callable, List
import yaml
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
import py_trees
from py_trees.common import OneShotPolicy, Status

from auv_interfaces.msg import ControlStatus, TargetDetectionArray

from .pytrees_mission_actions import (
    make_payload_leaf,
    make_pass_gate_leaf,
    make_path_follow_leaf,
    make_surface_leaf,
    make_search_leaf,
    make_servo_leaf,
    make_transit_leaf,
)


class LambdaCondition(py_trees.behaviour.Behaviour):
    def __init__(self, name: str, blackboard: dict, predicate: Callable[[dict], bool]):
        super().__init__(name=name)
        self._blackboard = blackboard
        self._predicate = predicate

    def update(self) -> Status:
        return Status.SUCCESS if self._predicate(self._blackboard) else Status.FAILURE


class WaitStartupLeaf(py_trees.behaviour.Behaviour):
    """Hold root in RUNNING while waiting for initial odometry/health before mission starts."""

    def __init__(self, bb: dict) -> None:
        super().__init__(name="WaitSystemHealthy")
        self._bb = bb

    def update(self) -> Status:
        if not self._bb.get("mission_active", False):
            if not self._bb.get("abort_reason"):
                self._bb["active_stage"] = "WAIT_SYSTEM_HEALTH"
            return Status.RUNNING
        return Status.FAILURE


class EnableControlLeaf(py_trees.behaviour.Behaviour):
    """Wait for control server status & arming to finish, then enable /control/enable & /payload/enable."""

    def __init__(self, node: Node, bb: dict, enable_pub, payload_enable_pub) -> None:
        super().__init__(name="EnableControl")
        self._node = node
        self._bb = bb
        self._enable_pub = enable_pub
        self._payload_enable_pub = payload_enable_pub

    def update(self) -> Status:
        if not self._bb.get("control_status_received", False):
            self._bb["active_stage"] = "WAIT_CONTROL_STATUS"
            return Status.RUNNING
        if self._bb.get("control_status_text", "") == "Arming":
            self._bb["active_stage"] = "WAIT_ARMING"
            return Status.RUNNING

        msg = Bool()
        msg.data = True
        self._enable_pub.publish(msg)
        self._payload_enable_pub.publish(msg)
        if self._bb.get("mission_start_mono") is None:
            self._bb["mission_start_mono"] = time.monotonic()
        self._bb["mission_active"] = True
        self._bb["last_enable_pub_mono"] = time.monotonic()
        return Status.SUCCESS


class DisarmControlLeaf(py_trees.behaviour.Behaviour):
    """Publish /control/enable = False and /payload/enable = False once the mission completes."""

    def __init__(
        self,
        enable_pub,
        payload_enable_pub,
        bb: dict,
        completion_stage: str = "MISSION_COMPLETE",
    ) -> None:
        super().__init__(name="DisarmControl")
        self._enable_pub = enable_pub
        self._payload_enable_pub = payload_enable_pub
        self._bb = bb
        self._completion_stage = completion_stage

    def update(self) -> Status:
        msg = Bool()
        msg.data = False
        self._enable_pub.publish(msg)
        self._payload_enable_pub.publish(msg)
        self._bb["mission_active"] = False
        self._bb["active_stage"] = self._completion_stage
        return Status.SUCCESS


class BTPyTreesPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("bt_mission_planner")

        self.declare_parameter("mission_config_path", "")
        self.declare_parameter("objective_id", "")
        self.declare_parameter("skip_transit", False)
        cfg_path = self.get_parameter("mission_config_path").get_parameter_value().string_value
        objective_id = self.get_parameter("objective_id").get_parameter_value().string_value.strip()
        self._single_task = bool(objective_id)
        self._skip_transit = bool(self.get_parameter("skip_transit").value)
        cfg_root = self._load_config(cfg_path)
        planner_cfg = cfg_root.get("bt_mission_planner", {}).get("ros__parameters", {})

        mission_cfg = planner_cfg.get("mission", {})
        self._arena_cfg = planner_cfg.get("arena", {})
        self._total_timeout = float(mission_cfg.get("total_timeout_sec", 300.0))
        self._tick_rate = float(mission_cfg.get("tick_rate_hz", 15.0))
        self._odom_state = float(mission_cfg.get("odom_state_timeout_sec", 0.5))
        self._health_grace = float(mission_cfg.get("health_grace_sec", 2.0))
        self._vision_state = float(mission_cfg.get("vision_state_timeout_sec", 0.5))
        self._min_conf = float(
            cfg_root.get("guidance_servo_server", {})
            .get("ros__parameters", {})
            .get("min_detection_confidence", 0.55)
        )

        objectives = planner_cfg.get("objectives", [])
        if objective_id:
            objectives = [o for o in objectives if o.get("id") == objective_id]
            if not objectives:
                self.get_logger().error(f"No objective matched objective_id='{objective_id}'")
            else:
                self.get_logger().info(f"Running single-objective test: {objective_id}")

        self._start_mono = time.monotonic()
        self._bb = {
            "last_odom_mono": None,
            "last_vision_mono": None,
            "latest_odom": None,
            "latest_targets": [],
            "vision_cache": {},
            "control_enabled": False,
            "control_fault": False,
            "control_status_received": False,
            "control_status_text": "",
            "mission_start_mono": None,
            "mission_active": False,
            "abort_reason": "",
            "unhealthy_since": None,
            "last_enable_pub_mono": 0.0,
            "last_bin_pose": None,
            "mission_config": mission_cfg,
            "current_objective": objectives[0] if objectives else {},
            "active_stage": "INIT",
        }

        self.create_subscription(Odometry, "/odometry/filtered", self._odom_cb, 10)
        self.create_subscription(TargetDetectionArray, "/vision/targets", self._vision_cb, 10)
        self.create_subscription(ControlStatus, "/control/status", self._ctrl_cb, 10)
        self._enable_pub = self.create_publisher(Bool, "/control/enable", 10)
        self._payload_enable_pub = self.create_publisher(Bool, "/payload/enable", 10)
        self._status_pub = self.create_publisher(String, "/mission/status", 10)

        root = self._build_trees(objectives)
        self._tree = py_trees.trees.BehaviourTree(root)
        self._tree.setup(timeout=15.0)
        self._timer = self.create_timer(1.0 / max(self._tick_rate, 1.0), self._tick_tree)

    def _load_config(self, path: str) -> dict:
        if not path:
            return {}
        with open(path, "r", encoding="utf-8") as f:
            return yaml.safe_load(f) or {}

    def _odom_cb(self, msg: Odometry) -> None:
        self._bb["latest_odom"] = msg
        self._bb["last_odom_mono"] = time.monotonic()

    def _vision_cb(self, msg: TargetDetectionArray) -> None:
        received_mono = time.monotonic()
        cache = self._bb["vision_cache"]
        for detection in getattr(msg, "detections", []):
            class_name = getattr(detection, "class_name", "")
            if class_name:
                cache[class_name] = (detection, received_mono)
                if class_name == "bin" and getattr(detection, "confidence", 0.0) >= self._min_conf:
                    self._record_bin_pose(detection)
        self._bb["latest_targets"] = [
            detection
            for detection, seen_mono in cache.values()
            if (received_mono - seen_mono) <= self._vision_state
        ]
        self._bb["last_vision_mono"] = received_mono

    def _record_bin_pose(self, detection) -> None:
        odom = self._bb.get("latest_odom")
        if odom is None:
            return
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        yaw_rad = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        rel = getattr(detection, "relative_offset_body", None)
        bx, by = float(p.x), float(p.y)
        if rel is not None and float(rel.x) > 0.0:
            bx += float(rel.x) * math.cos(yaw_rad) - float(rel.y) * math.sin(yaw_rad)
            by += float(rel.x) * math.sin(yaw_rad) + float(rel.y) * math.cos(yaw_rad)
        self._bb["last_bin_pose"] = {
            "x": bx,
            "y": by,
            "z": float(p.z),
            "yaw_deg": math.degrees(yaw_rad),
        }

    def _ctrl_cb(self, msg: ControlStatus) -> None:
        self._bb["control_status_received"] = True
        self._bb["control_enabled"] = bool(getattr(msg, "enabled", True))
        self._bb["control_fault"] = bool(getattr(msg, "fault", False))
        self._bb["control_status_text"] = str(getattr(msg, "status_msg", ""))

    def _system_healthy(self, bb: dict) -> bool:
        now = time.monotonic()
        last_odom = bb["last_odom_mono"]
        if last_odom is None or (now - last_odom) > self._odom_state:
            return False
        if bb["control_fault"]:
            return False
        return True

    def _safe_to_run(self, bb: dict) -> bool:
        """Safety guard. Once the mission has started, an abort is permanent."""
        if bb["abort_reason"]:
            return False

        healthy = self._system_healthy(bb)
        if not bb["mission_active"]:
            return healthy

        now = time.monotonic()
        if healthy:
            bb["unhealthy_since"] = None
        elif bb["unhealthy_since"] is None:
            bb["unhealthy_since"] = now

        reason = ""
        if not healthy and (now - bb["unhealthy_since"]) > self._health_grace:
            reason = "SYSTEM_UNHEALTHY"
        elif not self._mission_time_left(bb):
            reason = "MISSION_TIMEOUT"
        elif not self._within_arena(bb):
            reason = "OUTSIDE_ARENA"

        if reason:
            bb["abort_reason"] = reason
            self.get_logger().error(f"Mission aborted: {reason}")
            return False
        return True

    def _mission_time_left(self, bb: dict) -> bool:
        start = bb.get("mission_start_mono")
        if start is None:
            return True
        return (time.monotonic() - start) < self._total_timeout

    def _within_arena(self, bb: dict) -> bool:
        if not self._arena_cfg:
            return True
        odom = bb.get("latest_odom")
        if odom is None:
            return False
        p = odom.pose.pose.position
        min_x = float(self._arena_cfg.get("min_x_m", -1e6))
        max_x = float(self._arena_cfg.get("max_x_m", 1e6))
        min_y = float(self._arena_cfg.get("min_y_m", -1e6))
        max_y = float(self._arena_cfg.get("max_y_m", 1e6))
        max_z = float(self._arena_cfg.get("safe_max_depth_m", 1e6))
        return (min_x <= p.x <= max_x) and (min_y <= p.y <= max_y) and (p.z <= max_z)

    def _class_visible(self, bb: dict, target_class: str) -> bool:
        now = time.monotonic()
        last_vis = bb["last_vision_mono"]
        if last_vis is None or (now - last_vis) > self._vision_state:
            return False
        for det in bb.get("latest_targets", []):
            if getattr(det, "class_name", "") == target_class and getattr(det, "confidence", 0.0) >= self._min_conf:
                return True
        return False

    def _target_visible(self, bb: dict) -> bool:
        target_class = bb.get("current_objective", {}).get("target_class", "")
        return self._class_visible(bb, target_class)

    def _set_stage(self, obj: dict, stage: str):
        def _fn(bb: dict) -> None:
            bb["current_objective"] = obj
            bb["active_stage"] = stage
        return _fn

    def _build_objective(self, obj: dict) -> py_trees.behaviour.Behaviour:
        obj_id = obj.get("id", "obj")
        timeout_sec = float(obj.get("timeout_sec", 60.0))
        max_retries = int(obj.get("max_retries", 1))
        servo_enabled = bool(obj.get("servo", {}).get("enabled", True))
        payload_required = bool(obj.get("payload", {}).get("required", False))
        path_cfg = obj.get("path", {})
        follow_path = obj.get("type") == "PATH" or bool(path_cfg.get("follow", False))

        transit = make_transit_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:TRANSIT"))
        path_follow = make_path_follow_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:PATH"))
        search = make_search_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:SEARCH"))
        servo = make_servo_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:SERVO"))
        pass_gate = make_pass_gate_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:PASS_GATE"))
        payload = make_payload_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:PAYLOAD"))

        if obj.get("type") == "BIN_DROP":
            bin_cls = obj.get("target_class", "bin")
            marker_cls = obj.get("marker_class", "target_marker")

            acquire_bin = py_trees.composites.Selector(name=f"{obj_id}_AcquireBin", memory=True)
            acquire_bin.add_children([
                LambdaCondition(f"{obj_id}_BinVisible", self._bb, lambda b, c=bin_cls: self._class_visible(b, c)),
                make_search_leaf(
                    self, self._bb, self._set_stage(obj, f"{obj_id}:SEARCH_BIN"),
                    target_class_override=bin_cls, name="SearchForBin",
                ),
            ])
            servo_bin = make_servo_leaf(
                self, self._bb, self._set_stage(obj, f"{obj_id}:SERVO_BIN"),
                target_class_override=bin_cls, name="ServoAlignBin",
            )
            bin_stage = py_trees.composites.Sequence(name=f"{obj_id}_BinStage", memory=True)
            bin_stage.add_children([acquire_bin, servo_bin])
            retry_bin = py_trees.decorators.Retry(name=f"{obj_id}_RetryBin", child=bin_stage, num_failures=max_retries)

            # If marker detection is lost, return to last remembered bin pose and re-search
            return_to_bin = py_trees.composites.Sequence(name=f"{obj_id}_ReturnToLastBin", memory=True)
            return_to_bin.add_children([
                LambdaCondition(f"{obj_id}_HasLastBin", self._bb, lambda b: b.get("last_bin_pose") is not None),
                make_transit_leaf(
                    self, self._bb, self._set_stage(obj, f"{obj_id}:RETURN_LAST_BIN"),
                    pose_bb_key="last_bin_pose", name="GoToLastBinPose",
                ),
            ])
            recover_or_skip = py_trees.decorators.FailureIsSuccess(
                name=f"{obj_id}_RecoverOrContinue", child=return_to_bin
            )
            recover_and_search_marker = py_trees.composites.Sequence(name=f"{obj_id}_RecoverMarker", memory=True)
            recover_and_search_marker.add_children([
                recover_or_skip,
                make_search_leaf(
                    self, self._bb, self._set_stage(obj, f"{obj_id}:SEARCH_MARKER"),
                    target_class_override=marker_cls, pose_bb_key="last_bin_pose", name="SearchForMarker",
                ),
            ])
            acquire_marker = py_trees.composites.Selector(name=f"{obj_id}_AcquireMarker", memory=True)
            acquire_marker.add_children([
                LambdaCondition(f"{obj_id}_MarkerVisible", self._bb, lambda b, c=marker_cls: self._class_visible(b, c)),
                recover_and_search_marker,
            ])
            servo_marker = make_servo_leaf(
                self, self._bb, self._set_stage(obj, f"{obj_id}:SERVO_MARKER"),
                target_class_override=marker_cls, pose_bb_key="last_bin_pose", name="ServoAlignMarker",
            )
            marker_stage = py_trees.composites.Sequence(name=f"{obj_id}_MarkerStage", memory=True)
            marker_stage.add_children([acquire_marker, servo_marker])
            retry_act = py_trees.decorators.Retry(name=f"{obj_id}_RetryMarker", child=marker_stage, num_failures=max_retries)

            obj_seq = py_trees.composites.Sequence(name=f"{obj_id}_Seq", memory=True)
            if self._skip_transit:
                obj_seq.add_children([retry_bin, retry_act])
            else:
                obj_seq.add_children([transit, retry_bin, retry_act])

            if payload_required:
                obj_seq.add_child(payload)

            timeout_node = py_trees.decorators.Timeout(
                name=f"{obj_id}_Timeout",
                child=obj_seq,
                duration=timeout_sec,
            )
            return py_trees.decorators.FailureIsSuccess(
                name=f"{obj_id}_SkipOnFail",
                child=timeout_node,
            )

        acquire_selector = py_trees.composites.Selector(name=f"{obj_id}_Acquire", memory=True)
        acquire_selector.add_children([
            LambdaCondition(f"{obj_id}_TargetVisible", self._bb, self._target_visible),
            search,
        ])

        act_seq = py_trees.composites.Sequence(name=f"{obj_id}_ActSeq", memory=True)
        act_seq.add_child(acquire_selector)
        if servo_enabled:
            act_seq.add_child(servo)
        if obj.get("type") == "GATE" and obj.get("gate_pass"):
            act_seq.add_child(pass_gate)

        retry_act = py_trees.decorators.Retry(
            name=f"{obj_id}_Retry",
            child=act_seq,
            num_failures=max_retries,
        )

        obj_seq = py_trees.composites.Sequence(name=f"{obj_id}_Seq", memory=True)
        if follow_path:
            path_retry = py_trees.decorators.Retry(
                name=f"{obj_id}_PathRetry",
                child=path_follow,
                num_failures=max_retries,
            )
            obj_seq.add_child(path_retry)
            if obj.get("type") != "PATH":
                obj_seq.add_child(retry_act)
        else:
            if self._skip_transit:
                obj_seq.add_child(retry_act)
            else:
                obj_seq.add_children([transit, retry_act])

        if payload_required:
            # Payload runs once after alignment succeeds so timeouts never fire/drop twice
            obj_seq.add_child(payload)

        timeout_node = py_trees.decorators.Timeout(
            name=f"{obj_id}_Timeout",
            child=obj_seq,
            duration=timeout_sec,
        )
        return py_trees.decorators.FailureIsSuccess(
            name=f"{obj_id}_SkipOnFail",
            child=timeout_node,
        )

    def _add_octagon_exit(self, mission_seq: py_trees.composites.Sequence) -> None:
        """Travel to the octagon submerged, then rise vertically inside it."""
        mission_cfg = self._bb["mission_config"]
        wp = mission_cfg.get("octagon_waypoint", {"x": 10.0, "y": 24.0})
        octagon = {
            "id": "octagon",
            "waypoint": {
                "x": wp["x"],
                "y": wp["y"],
                "z": float(mission_cfg.get("default_cruise_depth", 1.0)),
                "yaw_deg": wp.get("yaw_deg", 0.0),
            },
            "pos_tolerance_m": 0.3,
            "timeout_sec": 120.0,
        }
        mission_seq.add_child(py_trees.decorators.FailureIsSuccess(
            name="OctagonTransitBestEffort",
            child=make_transit_leaf(self, self._bb, self._set_stage(octagon, "OCTAGON_TRANSIT")),
        ))
        mission_seq.add_child(make_surface_leaf(
            self,
            self._bb,
            lambda bb: bb.update({"active_stage": "OCTAGON_SURFACE"}),
            emergency=False,
        ))

    def _build_trees(self, objectives: List[dict]) -> py_trees.behaviour.Behaviour:
        guard = LambdaCondition("IsSafeToRun", self._bb, self._safe_to_run)

        mission_seq = py_trees.composites.Sequence(name="MissionObjectives", memory=True)
        for obj in objectives:
            mission_seq.add_child(self._build_objective(obj))

        if self._single_task:
            # Task tests surface where they finish instead of driving to the octagon
            mission_seq.add_child(make_surface_leaf(
                self,
                self._bb,
                lambda bb: bb.update({"active_stage": "SURFACE_IN_PLACE"}),
                emergency=True,
            ))
        else:
            self._add_octagon_exit(mission_seq)
        mission_seq.add_child(DisarmControlLeaf(self._enable_pub, self._payload_enable_pub, self._bb))

        run_seq = py_trees.composites.Sequence(name="EnableAndRun", memory=True)
        run_seq.add_children([
            EnableControlLeaf(self, self._bb, self._enable_pub, self._payload_enable_pub),
            mission_seq,
        ])

        mission_oneshot = py_trees.decorators.OneShot(
            name="MissionOneShot",
            child=run_seq,
            policy=OneShotPolicy.ON_COMPLETION,
        )

        guarded_mission = py_trees.composites.Sequence(name="GuardedMission", memory=False)
        guarded_mission.add_children([guard, mission_oneshot])

        emergency_surface = make_surface_leaf(
            self,
            self._bb,
            lambda bb: bb.update({"active_stage": "SAFETY_SURFACE"}),
            emergency=True,
        )
        emergency_surface_seq = py_trees.composites.Sequence(
            name="EmergencySurfaceAndDisarm",
            memory=True,
        )
        emergency_surface_seq.add_children([
            py_trees.decorators.FailureIsSuccess(
                name="DisarmEvenIfSurfaceFails", child=emergency_surface
            ),
            DisarmControlLeaf(
                self._enable_pub,
                self._payload_enable_pub,
                self._bb,
                completion_stage="SAFETY_SURFACE_COMPLETE",
            ),
        ])
        emergency_surface_once = py_trees.decorators.OneShot(
            name="EmergencySurfaceOneShot",
            child=emergency_surface_seq,
            policy=OneShotPolicy.ON_COMPLETION,
        )
        emergency_branch = py_trees.composites.Sequence(
            name="EmergencyBranch",
            memory=False,
        )
        emergency_branch.add_children([
            LambdaCondition("WasMissionActive", self._bb, lambda bb: bool(bb.get("mission_active", False))),
            emergency_surface_once,
        ])
        root = py_trees.composites.Selector(name="MissionOrSurface", memory=False)
        root.add_children([guarded_mission, emergency_branch, WaitStartupLeaf(self._bb)])
        return root

    def _tick_tree(self) -> None:
        if self._bb.get("mission_active", False):
            now = time.monotonic()
            if (now - self._bb.get("last_enable_pub_mono", 0.0)) >= 1.0:
                en_msg = Bool()
                en_msg.data = True
                self._enable_pub.publish(en_msg)
                self._payload_enable_pub.publish(en_msg)
                self._bb["last_enable_pub_mono"] = now

        self._tree.tick()
        start = self._bb.get("mission_start_mono") or self._start_mono
        msg = String()
        msg.data = json.dumps({
            "root_status": self._tree.root.status.name,
            "active_stage": self._bb.get("active_stage", ""),
            "elapsed_sec": round(time.monotonic() - start, 2),
            "control_enabled": self._bb.get("control_enabled", False),
            "system_healthy": self._system_healthy(self._bb),
            "within_arena": self._within_arena(self._bb),
        })
        self._status_pub.publish(msg)

    def disarm(self) -> None:
        msg = Bool()
        msg.data = False
        self._enable_pub.publish(msg)
        self._payload_enable_pub.publish(msg)
        self._bb["mission_active"] = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BTPyTreesPlannerNode()
    try:
        rclpy.spin(node)
    finally:
        if rclpy.ok():
            node.disarm()
        node._tree.root.stop(Status.INVALID)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
