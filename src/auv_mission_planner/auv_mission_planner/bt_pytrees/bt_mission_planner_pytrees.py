import json
import math
import time
from collections import deque
from statistics import median
from typing import Callable, List
import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
import py_trees
from py_trees.common import OneShotPolicy, Status

from auv_interfaces.msg import ControlStatus, TargetDetectionArray

from ..cameras import camera_for
from .pytrees_mission_actions import (
    make_final_stage_leaf,
    make_hold_position_leaf,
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


class LookForTarget(py_trees.behaviour.Behaviour):
    """Hold still (guidance idles at the last depth and heading) and watch for the target.

    SUCCESS as soon as it is seen, FAILURE after look_sec without it.
    """

    def __init__(self, name: str, bb: dict, seen: Callable[[dict], bool], look_sec: float, pre_tick_fn=None):
        super().__init__(name=name)
        self._bb = bb
        self._seen = seen
        self._look_sec = max(0.0, float(look_sec))
        self._pre_tick_fn = pre_tick_fn
        self._since = 0.0

    def initialise(self) -> None:
        self._since = time.monotonic()
        if self._pre_tick_fn is not None:
            self._pre_tick_fn(self._bb)

    def update(self) -> Status:
        if self._seen(self._bb):
            return Status.SUCCESS
        if time.monotonic() - self._since >= self._look_sec:
            return Status.FAILURE
        return Status.RUNNING


def until_seen(name: str, bb: dict, seen: Callable[[dict], bool], child) -> py_trees.behaviour.Behaviour:
    """Run child, but succeed (and cancel the child's guidance goal) the moment the target is seen."""
    node = py_trees.composites.Selector(name=name, memory=False)
    node.add_children([LambdaCondition(f"{name}_Seen", bb, seen), child])
    return node


class WaitStartupLeaf(py_trees.behaviour.Behaviour):
    """Hold root in RUNNING while waiting for initial odometry/health before mission starts."""

    def __init__(self, bb: dict) -> None:
        super().__init__(name="WaitSystemHealthy")
        self._bb = bb

    def update(self) -> Status:
        if not self._bb.get("mission_active", False):
            # Once a mission has run, keep its final stage (e.g. SAFETY_SURFACE_COMPLETE)
            if not self._bb.get("abort_reason") and self._bb.get("mission_start_mono") is None:
                self._bb["active_stage"] = "WAIT_SYSTEM_HEALTH"
            return Status.RUNNING
        return Status.FAILURE


class RecordResultDecorator(py_trees.decorators.Decorator):
    """Write an objective's outcome to the blackboard for /mission/status and the results page."""

    def __init__(self, child, bb: dict, obj_id: str, timeout_sec: float) -> None:
        super().__init__(name=f"{obj_id}_RecordResult", child=child)
        self._bb = bb
        self._obj_id = obj_id
        self._timeout_sec = timeout_sec
        self._start_mono = time.monotonic()

    def initialise(self) -> None:
        self._start_mono = time.monotonic()
        self._bb["objective_results"][self._obj_id] = "RUNNING"

    def update(self) -> Status:
        status = self.decorated.status
        if status == Status.SUCCESS:
            self._bb["objective_results"][self._obj_id] = "SUCCESS"
        elif status == Status.FAILURE:
            timed_out = (time.monotonic() - self._start_mono) >= self._timeout_sec - 0.05
            self._bb["objective_results"][self._obj_id] = "TIMED_OUT" if timed_out else "FAILED"
        return status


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
        if self._bb.get("wait_for_start", False) and not self._bb.get("start_requested", False):
            # Healthy and armed, but the operator has not pressed Start: thrusters stay neutral
            self._bb["active_stage"] = "WAIT_START_COMMAND"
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
        # true: hold the thrusters at neutral until "start" arrives on /mission/command
        self.declare_parameter("wait_for_start", False)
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
        self._dvl_lost_abort = float(mission_cfg.get("dvl_lost_abort_sec", 15.0))
        self._reserve_speed = max(0.05, float(mission_cfg.get("octagon_reserve_speed_mps", 0.35)))
        self._reserve_fixed = float(mission_cfg.get("octagon_reserve_fixed_sec", 45.0))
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

        # The marker lies in the bin, so a marker sighting also marks where the bin is
        self._bin_pose_classes = {"bin"}
        for o in objectives:
            if o.get("type") == "BIN_DROP":
                self._bin_pose_classes.add(o.get("target_class", "bin"))
                self._bin_pose_classes.add(o.get("marker_class", "target_marker"))

        # Optional: how to confirm the octagon by camera before surfacing
        self._octagon_cfg = mission_cfg.get("octagon_check", {})
        self._octagon_sightings = deque(maxlen=30)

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
            "dvl_lost_since": None,
            "octagon_now": False,
            "last_enable_pub_mono": 0.0,
            "last_bin_pose": None,
            "octagon_seen_at": None,  # x, y once the octagon has been confirmed by camera
            "mission_config": mission_cfg,
            "current_objective": objectives[0] if objectives else {},
            "active_stage": "INIT",
            "wait_for_start": bool(self.get_parameter("wait_for_start").value),
            "start_requested": False,
            "objective_results": {o.get("id", "obj"): "PENDING" for o in objectives},
        }
        self._objective_types = {o.get("id", "obj"): o.get("type", "") for o in objectives}

        self.create_subscription(Odometry, "/odometry/filtered", self._odom_cb, 10)
        self.create_subscription(TargetDetectionArray, "/vision/targets", self._vision_cb, 10)
        self.create_subscription(ControlStatus, "/control/status", self._ctrl_cb, 10)
        self.create_subscription(Bool, "/navigation/dvl_locked", self._dvl_cb, 10)
        self.create_subscription(String, "/mission/command", self._command_cb, 10)
        self._enable_pub = self.create_publisher(Bool, "/control/enable", 10)
        self._payload_enable_pub = self.create_publisher(Bool, "/payload/enable", 10)
        self._camera_pub = self.create_publisher(String, "/vision/active_camera", 10)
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

    def _active_camera(self) -> str:
        """Camera whose images go to YOLO: the running task's, or none between tasks."""
        obj = self._bb["current_objective"]
        stage = self._bb["active_stage"]
        if not self._bb["mission_active"] or self._bb["abort_reason"]:
            return "none"
        if self._octagon_cfg and stage in ("OCTAGON_TRANSIT", "OCTAGON_LOOK"):
            return camera_for({"id": "octagon_check", **self._octagon_cfg})
        return camera_for(obj) if stage.startswith(f"{obj.get('id', 'obj')}:") else "none"

    def _vision_cb(self, msg: TargetDetectionArray) -> None:
        # Drop late results from the other camera after a switch
        frame = msg.header.frame_id
        if frame in ("front_camera", "bottom_camera") and frame != f"{self._active_camera()}_camera":
            return
        received_mono = time.monotonic()
        cache = self._bb["vision_cache"]
        for detection in getattr(msg, "detections", []):
            class_name = getattr(detection, "class_name", "")
            if class_name:
                cache[class_name] = (detection, received_mono)
                if (class_name in getattr(self, "_bin_pose_classes", {"bin"}) and frame != "front_camera"
                        and getattr(detection, "confidence", 0.0) >= self._min_conf):
                    self._record_bin_pose(detection)
                if class_name == self._octagon_cfg.get("target_class"):
                    self._record_octagon(detection, msg.image_width)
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
        if rel is not None and (rel.x or rel.y):
            bx += float(rel.x) * math.cos(yaw_rad) - float(rel.y) * math.sin(yaw_rad)
            by += float(rel.x) * math.sin(yaw_rad) + float(rel.y) * math.cos(yaw_rad)
        self._bb["last_bin_pose"] = {
            "x": bx,
            "y": by,
            "z": float(p.z),
            "yaw_deg": math.degrees(yaw_rad),
        }

    def _record_octagon(self, detection, image_width: int) -> None:
        """Locate the octagon on the map; accept it once several sightings agree."""
        if not self._bb["active_stage"].startswith("OCTAGON_") or self._bb["latest_odom"] is None:
            return
        rel = detection.relative_offset_body
        half_width = detection.width_px / 2.0
        cut_off = image_width > 0 and (
            detection.center_u_px - half_width < 3 or detection.center_u_px + half_width > image_width - 3
        )
        if detection.confidence < self._min_conf or cut_off or not (rel.x or rel.y):
            return
        pose = self._bb["latest_odom"].pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x = pose.position.x + rel.x * math.cos(yaw) - rel.y * math.sin(yaw)
        y = pose.position.y + rel.x * math.sin(yaw) + rel.y * math.cos(yaw)

        wp = self._bb["mission_config"].get("octagon_waypoint", {"x": 10.0, "y": 24.0})
        limit = float(self._octagon_cfg.get("max_correction_m", 3.0))
        if math.hypot(x - float(wp["x"]), y - float(wp["y"])) > limit or not self._inside_walls(x, y):
            return
        self._octagon_sightings.append((x, y))
        if len(self._octagon_sightings) < int(self._octagon_cfg.get("min_sightings", 5)):
            return
        x = median(s[0] for s in self._octagon_sightings)
        y = median(s[1] for s in self._octagon_sightings)
        agree = sum(math.hypot(sx - x, sy - y) < 0.5 for sx, sy in self._octagon_sightings)
        if agree < 0.6 * len(self._octagon_sightings):
            return
        if self._bb["octagon_seen_at"] is None:
            self.get_logger().info(f"Octagon confirmed by camera near ({x:.1f}, {y:.1f})")
        self._bb["octagon_seen_at"] = {"x": x, "y": y}

    def _inside_walls(self, x: float, y: float) -> bool:
        arena = self._arena_cfg
        return (
            float(arena.get("min_x_m", -1e6)) <= x <= float(arena.get("max_x_m", 1e6))
            and float(arena.get("min_y_m", -1e6)) <= y <= float(arena.get("max_y_m", 1e6))
        )

    def _command_cb(self, msg: String) -> None:
        """Operator commands from the mission control UI: "start" or "abort"."""
        command = msg.data.strip().lower()
        if command == "start":
            if not self._bb["start_requested"]:
                self.get_logger().info("Start command received")
            self._bb["start_requested"] = True
        elif command == "abort":
            self._abort("OPERATOR_ABORT")
            if self._bb.get("mission_start_mono") is None:  # never started: nothing to surface
                self._bb["active_stage"] = "ABORTED_BEFORE_START"
        else:
            self.get_logger().warn(f"Unknown mission command '{msg.data}'")

    def _abort(self, reason: str) -> None:
        """Abort for good; the tree's emergency branch surfaces if the mission was running."""
        if self._bb["abort_reason"]:
            return
        self._bb["abort_reason"] = reason
        self.get_logger().error(f"Mission aborted: {reason}")
        results = self._bb["objective_results"]
        for obj_id, result in results.items():
            if result == "RUNNING":
                results[obj_id] = "ABORTED"

    def _ctrl_cb(self, msg: ControlStatus) -> None:
        self._bb["control_status_received"] = True
        self._bb["control_enabled"] = bool(getattr(msg, "enabled", True))
        self._bb["control_fault"] = bool(getattr(msg, "fault", False))
        self._bb["control_status_text"] = str(getattr(msg, "status_msg", ""))

    def _dvl_cb(self, msg: Bool) -> None:
        if msg.data:
            self._bb["dvl_lost_since"] = None
        elif self._bb["dvl_lost_since"] is None:
            self._bb["dvl_lost_since"] = time.monotonic()

    def _dvl_lost_too_long(self, bb: dict) -> bool:
        lost_since = bb["dvl_lost_since"]
        if lost_since is None or bb["active_stage"] in ("OCTAGON_SURFACE", "SURFACE_IN_PLACE"):
            return False
        # The DVL may only lock after diving, so never count time before the mission started
        lost_since = max(lost_since, bb["mission_start_mono"] or lost_since)
        return (time.monotonic() - lost_since) > self._dvl_lost_abort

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
        elif self._dvl_lost_too_long(bb):
            reason = "DVL_LOST"
        elif not self._mission_time_left(bb):
            reason = "MISSION_TIMEOUT"
        elif not self._within_arena(bb):
            reason = "OUTSIDE_ARENA"

        if reason:
            self._abort(reason)
            return False
        return True

    def _mission_time_left(self, bb: dict) -> bool:
        start = bb.get("mission_start_mono")
        if start is None:
            return True
        return (time.monotonic() - start) < self._total_timeout

    def _octagon_reserve_sec(self, bb: dict) -> float:
        """Time needed to reach the octagon from here and surface inside it."""
        odom = bb.get("latest_odom")
        if odom is None:
            return self._reserve_fixed
        p = odom.pose.pose.position
        wp = bb["mission_config"].get("octagon_waypoint", {"x": 10.0, "y": 24.0})
        distance = math.hypot(float(wp["x"]) - p.x, float(wp["y"]) - p.y)
        return self._reserve_fixed + distance / self._reserve_speed

    def _must_go_to_octagon(self, bb: dict, obj_id: str) -> bool:
        """True once only the octagon reserve is left. Never interrupts a drop or shot."""
        if bb["active_stage"] == f"{obj_id}:PAYLOAD":
            return False
        start = bb.get("mission_start_mono")
        if start is not None and not bb["octagon_now"]:
            time_left = self._total_timeout - (time.monotonic() - start)
            reserve = self._octagon_reserve_sec(bb)
            if time_left <= reserve:
                bb["octagon_now"] = True
                self.get_logger().warn(
                    f"{time_left:.0f}s left and {reserve:.0f}s needed for the octagon: "
                    f"leaving objectives from '{obj_id}' onwards"
                )
        if bb["octagon_now"]:
            results = bb["objective_results"]
            if results.get(obj_id) == "PENDING":
                results[obj_id] = "SKIPPED_FOR_TIME"
            elif results.get(obj_id) == "RUNNING":
                results[obj_id] = "STOPPED_FOR_TIME"
        return bb["octagon_now"]

    def _with_octagon_reserve(self, obj: dict) -> py_trees.behaviour.Behaviour:
        """Skip or interrupt an objective when it would use up the octagon's time."""
        obj_id = obj.get("id", "obj")
        selector = py_trees.composites.Selector(name=f"{obj_id}_OrOctagon", memory=False)
        selector.add_children([
            LambdaCondition(
                f"{obj_id}_OctagonTimeReached", self._bb,
                lambda bb, i=obj_id: self._must_go_to_octagon(bb, i),
            ),
            self._build_objective(obj),
        ])
        return selector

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

            search_cfg = obj.get("search", {}) or {}
            sweep = bool(search_cfg.get("sweep", True))
            look_sec = float(search_cfg.get("look_sec", 5.0))
            only_bin_seen = lambda b, c=bin_cls: self._class_visible(b, c)  # noqa: E731
            marker_seen = lambda b, c=marker_cls: self._class_visible(b, c)  # noqa: E731
            # The marker lies in the bin: seeing it counts as finding the bin. Close to the bin
            # the marker can fill the image while the bin's edges are out of view.
            bin_seen = lambda b: only_bin_seen(b) or marker_seen(b)  # noqa: E731
            has_last_bin = lambda b: b.get("last_bin_pose") is not None  # noqa: E731

            # Bin not in view: go back to where it was last seen (at the waypoint's depth) and look;
            # never seen: sweep for it, or with the sweep off just look from where the AUV is.
            # Every step ends the moment the bin (or its marker) is seen, so alignment starts straight away.
            return_to_seen = py_trees.composites.Sequence(name=f"{obj_id}_ReturnToBinSeen", memory=True)
            return_to_seen.add_children([
                LambdaCondition(f"{obj_id}_BinSeenBefore", self._bb, has_last_bin),
                until_seen(f"{obj_id}_GoBackUntilSeen", self._bb, bin_seen, make_transit_leaf(
                    self, self._bb, self._set_stage(obj, f"{obj_id}:RETURN_BIN_SEEN"),
                    pose_bb_key="last_bin_pose", name="GoToBinLastSeen", depth_from_waypoint=True,
                )),
                LookForTarget(f"{obj_id}_LookAtBinSeen", self._bb, bin_seen, look_sec,
                              self._set_stage(obj, f"{obj_id}:LOOK_BIN")),
            ])
            if sweep:
                find_bin = until_seen(f"{obj_id}_SweepUntilSeen", self._bb, bin_seen, make_search_leaf(
                    self, self._bb, self._set_stage(obj, f"{obj_id}:SEARCH_BIN"),
                    target_class_override=bin_cls, name="SearchForBin",
                ))
            else:
                find_bin = py_trees.composites.Sequence(name=f"{obj_id}_LookHere", memory=True)
                find_bin.add_children([
                    py_trees.decorators.Inverter(
                        name=f"{obj_id}_BinNeverSeen",
                        child=LambdaCondition(f"{obj_id}_BinSeenBeforeCheck", self._bb, has_last_bin),
                    ),
                    LookForTarget(f"{obj_id}_LookForBin", self._bb, bin_seen, look_sec,
                                  self._set_stage(obj, f"{obj_id}:LOOK_BIN")),
                ])
            acquire_bin = py_trees.composites.Selector(name=f"{obj_id}_AcquireBin", memory=True)
            acquire_bin.add_children([
                LambdaCondition(f"{obj_id}_BinVisible", self._bb, bin_seen),
                return_to_seen,
                find_bin,
            ])
            servo_bin = make_servo_leaf(
                self, self._bb, self._set_stage(obj, f"{obj_id}:SERVO_BIN"),
                target_class_override=bin_cls, name="ServoAlignBin",
            )
            # Only the marker in view: skip the bin servo, the marker servo does the final alignment
            align_bin = py_trees.composites.Selector(name=f"{obj_id}_AlignBin", memory=True)
            align_bin.add_children([
                LambdaCondition(f"{obj_id}_OnlyMarkerVisible", self._bb,
                                lambda b: marker_seen(b) and not only_bin_seen(b)),
                servo_bin,
            ])
            bin_stage = py_trees.composites.Sequence(name=f"{obj_id}_BinStage", memory=True)
            bin_stage.add_children([acquire_bin, align_bin])
            retry_bin = py_trees.decorators.Retry(name=f"{obj_id}_RetryBin", child=bin_stage, num_failures=max_retries)

            # If marker detection is lost, return to last remembered bin pose (at the waypoint's depth)
            # and re-search. The trip ends the moment the marker is seen again, so alignment and the
            # drop start straight away instead of after the whole trip.
            return_to_bin = py_trees.composites.Sequence(name=f"{obj_id}_ReturnToLastBin", memory=True)
            return_to_bin.add_children([
                LambdaCondition(f"{obj_id}_HasLastBin", self._bb, lambda b: b.get("last_bin_pose") is not None),
                until_seen(f"{obj_id}_GoBackUntilMarkerSeen", self._bb, marker_seen, make_transit_leaf(
                    self, self._bb, self._set_stage(obj, f"{obj_id}:RETURN_LAST_BIN"),
                    pose_bb_key="last_bin_pose", name="GoToLastBinPose", depth_from_waypoint=True,
                )),
            ])
            recover_or_skip = py_trees.decorators.FailureIsSuccess(
                name=f"{obj_id}_RecoverOrContinue", child=return_to_bin
            )
            recover_and_search_marker = py_trees.composites.Sequence(name=f"{obj_id}_RecoverMarker", memory=True)
            if sweep:
                find_marker = make_search_leaf(
                    self, self._bb, self._set_stage(obj, f"{obj_id}:SEARCH_MARKER"),
                    target_class_override=marker_cls, pose_bb_key="last_bin_pose", name="SearchForMarker",
                )
            else:
                find_marker = LookForTarget(f"{obj_id}_LookForMarker", self._bb, marker_seen, look_sec,
                                            self._set_stage(obj, f"{obj_id}:LOOK_MARKER"))
            recover_and_search_marker.add_children([recover_or_skip, find_marker])
            acquire_marker = py_trees.composites.Selector(name=f"{obj_id}_AcquireMarker", memory=True)
            acquire_marker.add_children([
                LambdaCondition(f"{obj_id}_MarkerVisible", self._bb, marker_seen),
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
                # The bin (or its marker) seen on the way: stop there and align instead of
                # driving on to the waypoint and coming back
                obj_seq.add_children([until_seen(f"{obj_id}_TransitUntilBinSeen", self._bb, bin_seen, transit),
                                      retry_bin, retry_act])

            if payload_required:
                # Open the dropper and keep it open for open_sec while holding position over the bin;
                # then it closes and the objective ends (task mode surfaces next)
                open_sec = float(obj.get("payload", {}).get("open_sec", 10.0))
                drop = make_payload_leaf(self, self._bb, self._set_stage(obj, f"{obj_id}:DROP_HOLD"))
                hold = py_trees.decorators.FailureIsSuccess(
                    name=f"{obj_id}_HoldIfPossible",
                    child=make_hold_position_leaf(
                        self, self._bb, self._set_stage(obj, f"{obj_id}:DROP_HOLD"),
                        open_sec + 5.0, "HoldOverBin",
                    ),
                )
                drop_and_hold = py_trees.composites.Parallel(
                    name=f"{obj_id}_DropAndHold",
                    policy=py_trees.common.ParallelPolicy.SuccessOnSelected(children=[drop]),
                    children=[drop, hold],
                )
                obj_seq.add_child(drop_and_hold)

            timeout_node = py_trees.decorators.Timeout(
                name=f"{obj_id}_Timeout",
                child=obj_seq,
                duration=timeout_sec,
            )
            return py_trees.decorators.FailureIsSuccess(
                name=f"{obj_id}_SkipOnFail",
                child=RecordResultDecorator(timeout_node, self._bb, obj_id, timeout_sec),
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
        if obj.get("touch", {}).get("enabled", False):
            act_seq.add_child(make_final_stage_leaf(
                self, self._bb, self._set_stage(obj, f"{obj_id}:TOUCH"),
                "TOUCH_TARGET", "touch", obj.get("target_class", "buoy"), "TouchTarget",
            ))
        if obj.get("shot", {}).get("enabled", False):
            act_seq.add_child(make_final_stage_leaf(
                self, self._bb, self._set_stage(obj, f"{obj_id}:ALIGN_SHOT"),
                "ALIGN_SHOT", "shot", obj["shot"].get("aim_class", "heart"), "AlignShot",
            ))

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
            child=RecordResultDecorator(timeout_node, self._bb, obj_id, timeout_sec),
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
        if self._octagon_cfg:
            mission_seq.add_child(self._octagon_check(octagon))
        mission_seq.add_child(make_surface_leaf(
            self,
            self._bb,
            lambda bb: bb.update({"active_stage": "OCTAGON_SURFACE"}),
            emergency=False,
        ))

    def _octagon_check(self, octagon: dict) -> py_trees.behaviour.Behaviour:
        """Look for the octagon if it was not seen on the way, then move under it.

        Surfacing still goes ahead at the waypoint if it is never seen.
        """
        def confirmed(bb: dict) -> bool:
            return bb["octagon_seen_at"] is not None

        octagon = {**octagon, "look": {
            "timeout_sec": float(self._octagon_cfg.get("look_timeout_sec", 30.0)), "hold_duration_sec": 2.0,
        }}
        find = py_trees.composites.Selector(name="FindOctagon", memory=True)
        find.add_children([
            LambdaCondition("OctagonSeenOnTheWay", self._bb, confirmed),
            make_final_stage_leaf(
                self, self._bb, self._set_stage(octagon, "OCTAGON_LOOK"),
                "LOOK_AROUND", "look", self._octagon_cfg.get("target_class", "octagon"), "LookForOctagon",
            ),
        ])

        def centre(bb: dict) -> None:
            wp = {**octagon["waypoint"], **(bb["octagon_seen_at"] or {})}
            self._set_stage({**octagon, "waypoint": wp}, "OCTAGON_CENTRE")(bb)

        move = py_trees.composites.Sequence(name="MoveUnderOctagon", memory=True)
        move.add_children([
            find,
            LambdaCondition("OctagonConfirmed", self._bb, confirmed),
            make_transit_leaf(self, self._bb, centre, name="TransitUnderOctagon"),
        ])
        return py_trees.decorators.FailureIsSuccess(name="OctagonCheckBestEffort", child=move)

    def _build_trees(self, objectives: List[dict]) -> py_trees.behaviour.Behaviour:
        guard = LambdaCondition("IsSafeToRun", self._bb, self._safe_to_run)

        mission_seq = py_trees.composites.Sequence(name="MissionObjectives", memory=True)
        for obj in objectives:
            if self._single_task:
                mission_seq.add_child(self._build_objective(obj))
            else:
                mission_seq.add_child(self._with_octagon_reserve(obj))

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
        self._camera_pub.publish(String(data=self._active_camera()))
        start = self._bb.get("mission_start_mono") or self._start_mono
        msg = String()
        msg.data = json.dumps({
            "root_status": self._tree.root.status.name,
            "active_stage": self._bb.get("active_stage", ""),
            "elapsed_sec": round(time.monotonic() - start, 2),
            "control_enabled": self._bb.get("control_enabled", False),
            "system_healthy": self._system_healthy(self._bb),
            "within_arena": self._within_arena(self._bb),
            "dvl_locked": self._bb["dvl_lost_since"] is None,
            "abort_reason": self._bb["abort_reason"],
            "active_camera": self._active_camera(),
            "octagon_confirmed": self._bb["octagon_seen_at"] is not None,
            "wait_for_start": self._bb["wait_for_start"],
            "start_requested": self._bb["start_requested"],
            "mission_started": self._bb.get("mission_start_mono") is not None,
            "time_left_sec": round(max(0.0, self._total_timeout - (time.monotonic() - start)), 1)
            if self._bb.get("mission_start_mono") is not None else self._total_timeout,
            "objectives": [
                {"id": obj_id, "type": self._objective_types.get(obj_id, ""), "result": result}
                for obj_id, result in self._bb["objective_results"].items()
            ],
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
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Stop / Ctrl+C: a normal exit
    finally:
        if rclpy.ok():
            node.disarm()
        node._tree.root.stop(Status.INVALID)
        node.destroy_node()
        rclpy.try_shutdown()
