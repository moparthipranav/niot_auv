import json
import time
from typing import Callable, List
import yaml # To load the mission config file
import rclpy
from rclpy.node import Node
from std_msgs.msg import Odometry, String
import py_trees
from py_trees.common import Status



from auv_interfaces.msg import ControlStatus, TargetDetectionArray

from .pytrees_mission_actions import (
    make_payload_leaf,
    make_pass_gate_leaf,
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

class BTPyTreesPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("bt_mission_planner")

        self.declare_parameter("mission_config_path", "")
        cfg_path = self.get_parameter("mission_config_path").get_parameter_value().string_value
        cfg_root = self._load_config(cfg_path)
        planner_cfg = cfg_root.get("bt_mission_planner", {}).get("ros__parameters", {})

        mission_cfg = planner_cfg.get("mission", {})
        self._total_timeout = float(mission_cfg.get("total_timeout_sec"))
        self._tick_rate = float(mission_cfg.get("tick_rate_hz"))
        self._odom_state = float(mission_cfg.get("odom_state_timeout_sec"))
        self._vision_state = float(mission_cfg.get("vision_state_timeout_sec"))
        self._min_conf = float(
            cfg_root.get("guidance_servo_server", {})
            .get("ros__parameters", {})
            .get("min_detection_confidence")
        )

        objectives = planner_cfg.get("objectives", [])

        self._start_mono = time.monotonic()
        self._bb = {
            "last_odom_mono": None,
            "last_vision_mono": None,
            "latest_odom": None,
            "latest_targets": [],
            "control_enabled": False,
            "control_fault": False,
            "mission_config": mission_cfg,
            "current_objective": objectives[0] if objectives else {},
            "active_stage": "INIT",
        }

        self.create_subscription(Odometry, "/odometry/filtered", self._odom_cb, 10)
        self.create_subscription(TargetDetectionArray, "/vision/targets", self._vision_cb, 10)
        self.create_subscription(ControlStatus, "/control/status", self._ctrl_cb, 10)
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

    # updating the blackboard variables 

    def _odom_cb(self, msg: Odometry) -> None:
        self._bb["latest_odom"] = msg
        self._bb["latest_odom_mono"] = time.monotonic()

    def _vision_cb(self, msg: TargetDetectionArray) -> None:
        self._bb["latest_targets"] = getattr(msg, "detections", [])
        self._bb["last_vision_mono"] = time.monotonic()

    def _ctrl_cb(self, msg: ControlStatus) -> None:
        self._bb["control_enabled"] = bool(getattr(msg, "enabled", True))
        self._bb["control_fault"] = bool(getattr(msg, "fault", False))


    def _system_healthy(self, bb:dict) -> bool:
        now = time.monotonic()
        last_odom = bb["last_odom_mono"]
        if last_odom is None or (now - last_odom) > self._odom_state:
            return False
        if bb["control_fault"]:
            return False
        return True

    def _mission_time_left(self, bb: dict) -> bool:
        return (time.monotonic() - self._start_mono) < self._total_timeout

    def _target_visible(self, bb: dict) -> bool:
        now = time.monotonic()
        last_vis = bb["last_vision_mono"]
        if last_vis is None or (now - last_vis) > self._vision_state:
            return False
        target_class = bb.get("current_objective", {}).get("target_class", "")
        for det in bb.get("latest_targets", []):
            if getattr(det, "class_name", "") == target_class and getattr(det, "confidence", 0.0) >= self._min_conf:
                return True
        return False

    def _set_stage(self, obj: dict, stage: str):
        def _fn(bb: dict) -> None:
            bb["current_objective"] = obj
            bb["active_stage"] = stage
        return _fn

    def _build_objective(self, obj: dict) -> py_trees.behaviour.Behaviour:
        obj_id = obj.get("id", "obj")
        timeout_sec = float(obj.get("timeout_sec"))
        max_retries = int(obj.get("max_retries", 1))
        servo_enabled = bool(obj.get("servo", {}).get("enabled",  True))
        payload_required = bool(obj.get("payload", {}).get("required", False))

        transit = make_transit_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:TRANSIT"))
        search = make_search_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}: SEARCH"))
        servo = make_servo_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}: SERVO"))
        pass_gate = make_pass_gate_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}: PASS_GATE"))
        payload = make_payload_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}: PAYLOAD"))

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
        if payload_required:
            act_seq.add_child(payload)

        retry_act = py_trees.decorators.Retry(
            name=f"{obj_id}_Retry",
            child=act_seq,
            num_failures=max_retries,
        )

        obj_seq = py_trees.composites.Sequence(name=f"{obj_id}_Seq", memory=True)
        obj_seq.add_children([transit, retry_act])

        # Advance to next objective even if this one misses/times out so the run never stalls
        skip_on_fail = py_trees.decorators.FailureIsSuccess(name=f"{obj_id}_SkipOnFail", child=obj_seq)
        return py_trees.decorators.Timeout(name=f"{obj_id}_Timeout", child=skip_on_fail, duration=timeout_sec)

    def _build_trees(self, objectives: List[dict]) -> py_trees.behaviour.Behaviour:
        guard_seq = py_trees.composites.Sequence(name="SafetyAndTimeGuard", memory=False)
        guard_seq.add_children([
            LambdaCondition("IsSystemHealthy", self._bb, self._system_healthy),
            LambdaCondition("IsMissionTimeRemaining", self._bb, self._mission_time_left)
        ])

        mission_seq = py_trees.composites.Sequence(name="MissionObjectives", memory=True)
        for obj in objectives:
            mission_seq.add_child(self._build_objective(obj))

        guarded_mission = py_trees.composites.Sequence(name="GuardedMission", memory=True)
        guarded_mission.add_children([guard_seq, mission_seq])

        surface = make_surface_leaf(
            self,
            self._bb,
            lambda bb: bb.update({"active_stage": "SAFETY_SURFACE"}),
        )
        root = py_trees.composites.Selector(name="MissionOrSurface", memory=False)
        root.add_children([guarded_mission, surface])
        return root

    def _tick_tree(self) -> None:
        self._tree.tick()
        msg = String()
        msg.data = json.dumps({
            "root_status": self._tree.root.status.name,
            "active_stage": self._bb.get("active_stage", ""),
            "elapsed_sec": round(time.monotonic() - self._start_mono, 2),
            "control_enabled": self._bb.get("control_enabled", False),
        })
        self._status_pub.publish(msg)

def main(args=None) -> None:
    rclpy.init(args=args)
    node = BTPyTreesPlannerNode()
    try:
        rclpy.spin(node)
    finally:
        node._tree.root.stop(Status.INVALID)
        node.destroy_node()
        rclpy.shutdown()