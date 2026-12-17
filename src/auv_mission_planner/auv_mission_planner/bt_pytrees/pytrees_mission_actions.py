import math
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from py_trees.common import Status

from auv_interfaces.action import ExecuteGuidance, ExecutePayload
from .pytrees_action_leaf import RosActionLeaf

def _make_pose_stamped(node: Node, wp: dict, frame_id: str = "map") -> PoseStamped:
    yaw_rad = math.radians(float(wp.get("yaw_deg", 0.0)))
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = float(wp["x"])
    msg.pose.position.y = float(wp["y"])
    msg.pose.position.z = float(wp["z"])
    msg.pose.orientation.z = math.sin(yaw_rad * 0.5)
    msg.pose.orientation.w = math.cos(yaw_rad * 0.5)

    return msg

def _guidance_result(result_msg) -> Status:
    # REACHED_FALLBACK: a bin/marker alignment that timed out close enough to drop anyway
    if result_msg.success and result_msg.outcome_code in ("REACHED", "REACHED_FALLBACK"):
        return Status.SUCCESS
    return Status.FAILURE

def make_transit_leaf(
    node: Node,
    bb: dict,
    pre_tick_fn=None,
    pose_bb_key: str = "",
    name: str = "TransitToPose",
    depth_from_waypoint: bool = False,
) -> RosActionLeaf:
    def build_goal(b: dict) -> ExecuteGuidance.Goal:
        obj = b["current_objective"]
        wp = (b.get(pose_bb_key) if pose_bb_key else None) or obj["waypoint"]
        if depth_from_waypoint:
            # A remembered position: go there at the objective's depth, not the depth it had then
            wp = dict(wp, z=obj["waypoint"]["z"])
        goal = ExecuteGuidance.Goal()
        goal.mode = "TRANSIT_POSE"
        goal.target_pose = _make_pose_stamped(node, wp)
        goal.target_class = obj.get("target_class", "")
        goal.timeout_sec = float(obj.get("timeout_sec", 60.0))
        goal.pos_tolerance = float(obj.get("pos_tolerance_m", obj.get("pos_tolerance", 0.35)))
        goal.yaw_tolerance = math.radians(float(obj.get("yaw_tolerance_deg", 10.0)))
        return goal

    return RosActionLeaf(name, node, "/guidance/execute", ExecuteGuidance, bb, build_goal, _guidance_result, pre_tick_fn)

def make_path_follow_leaf(node: Node, bb: dict, pre_tick_fn=None) -> RosActionLeaf:
    def build_goal(b: dict) -> ExecuteGuidance.Goal:
        obj = b["current_objective"]
        path_cfg = obj.get("path", {})
        goal = ExecuteGuidance.Goal()
        goal.mode = "FOLLOW_PATH"
        path_waypoint = path_cfg.get("waypoint", obj["waypoint"])
        goal.target_pose = _make_pose_stamped(node, path_waypoint)
        goal.target_class = path_cfg.get("target_class", "orange_path")
        goal.timeout_sec = float(path_cfg.get("timeout_sec", obj.get("timeout_sec", 60.0)))
        goal.pos_tolerance = float(obj.get("pos_tolerance_m", 0.35))
        goal.yaw_tolerance = math.radians(float(obj.get("yaw_tolerance_deg", 10.0)))
        return goal

    return RosActionLeaf(
        "FollowOrangePath",
        node,
        "/guidance/execute",
        ExecuteGuidance,
        bb,
        build_goal,
        _guidance_result,
        pre_tick_fn,
    )

def make_search_leaf(
    node: Node,
    bb: dict,
    pre_tick_fn=None,
    target_class_override: str = "",
    pose_bb_key: str = "",
    name: str = "SearchForTarget",
) -> RosActionLeaf:
    def build_goal(b: dict) -> ExecuteGuidance.Goal:
        obj = b["current_objective"]
        s_cfg = obj.get("search", {})
        wp = (b.get(pose_bb_key) if pose_bb_key else None) or obj["waypoint"]
        goal = ExecuteGuidance.Goal()
        goal.mode = "SEARCH_SWEEP"
        goal.target_pose = _make_pose_stamped(node, wp)
        goal.target_class = target_class_override or obj.get("target_class", "")
        goal.timeout_sec = float(s_cfg.get("timeout_sec", obj.get("timeout_sec", 30.0)))
        goal.pos_tolerance = float(s_cfg.get("radius_m", obj.get("pos_tolerance_m", 2.0)))
        goal.yaw_tolerance = math.radians(15.0)
        return goal

    return RosActionLeaf(name, node, "/guidance/execute", ExecuteGuidance, bb, build_goal, _guidance_result, pre_tick_fn)

def make_servo_leaf(
    node: Node,
    bb: dict,
    pre_tick_fn=None,
    target_class_override: str = "",
    pose_bb_key: str = "",
    name: str = "ServoAlignTarget",
) -> RosActionLeaf:
    def build_goal(b:dict) -> ExecuteGuidance.Goal:
        obj = b["current_objective"]
        v_cfg = obj.get("servo", {})
        wp = (b.get(pose_bb_key) if pose_bb_key else None) or obj["waypoint"]
        goal = ExecuteGuidance.Goal()
        goal.mode = "VISUAL_SERVO"
        goal.target_pose = _make_pose_stamped(node, wp)
        goal.target_class = target_class_override or obj.get("target_class", "")
        goal.timeout_sec = float(v_cfg.get("timeout_sec", 25.0))
        goal.pos_tolerance = float(v_cfg.get("pixel_err_tol_px", 20.0))
        goal.yaw_tolerance = math.radians(float(obj.get("yaw_tolerance_deg", 10.0)))
        goal.hold_duration_sec = float(v_cfg.get("hold_duration_sec", 0.0))
        return goal

    return RosActionLeaf(name, node, "/guidance/execute", ExecuteGuidance, bb, build_goal, _guidance_result, pre_tick_fn)

def make_final_stage_leaf(
    node: Node, bb: dict, pre_tick_fn, mode: str, config_key: str, target_class: str, name: str,
) -> RosActionLeaf:
    """TOUCH_TARGET, ALIGN_SHOT or LOOK_AROUND. Their limits are in guidance_params.yaml."""
    def build_goal(b: dict) -> ExecuteGuidance.Goal:
        obj = b["current_objective"]
        cfg = obj.get(config_key, {})
        goal = ExecuteGuidance.Goal()
        goal.mode = mode
        goal.target_pose = _make_pose_stamped(node, obj["waypoint"])
        goal.target_class = target_class
        goal.timeout_sec = float(cfg.get("timeout_sec", 45.0))
        goal.hold_duration_sec = float(cfg.get("hold_duration_sec", 1.0))
        return goal

    return RosActionLeaf(name, node, "/guidance/execute", ExecuteGuidance, bb, build_goal, _guidance_result, pre_tick_fn)

def make_payload_leaf(node: Node, bb: dict, pre_tick_fn=None) -> RosActionLeaf:
    def build_goal(b: dict) -> ExecutePayload.Goal:
        obj = b["current_objective"]
        p_cfg = obj.get("payload", {})
        goal = ExecutePayload.Goal()
        goal.action_type = str(p_cfg.get("action_type", "NONE"))
        goal.hold_timeout_sec = float(p_cfg.get("hold_timeout_sec", 5.0))
        goal.open_sec = float(p_cfg.get("open_sec", 0.0))
        return goal

    def handle_result(result_msg) -> Status:
        return Status.SUCCESS if result_msg.success else Status.FAILURE

    return RosActionLeaf("ExecutePayload", node, "/payload/execute", ExecutePayload, bb, build_goal, handle_result, pre_tick_fn)

def make_hold_position_leaf(node: Node, bb: dict, pre_tick_fn, hold_sec: float, name: str) -> RosActionLeaf:
    """Stay where the vehicle is now (x, y, heading) at the objective's depth for hold_sec."""
    def build_goal(b: dict) -> ExecuteGuidance.Goal:
        obj = b["current_objective"]
        odom = b.get("latest_odom")
        if odom is not None:
            p = odom.pose.pose.position
            q = odom.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            here = {"x": float(p.x), "y": float(p.y), "z": obj["waypoint"]["z"], "yaw_deg": math.degrees(yaw)}
        else:
            here = obj["waypoint"]
        goal = ExecuteGuidance.Goal()
        goal.mode = "HOLD_POSITION"
        goal.target_pose = _make_pose_stamped(node, here)
        goal.hold_duration_sec = float(hold_sec)
        goal.timeout_sec = float(hold_sec) + 10.0
        return goal

    return RosActionLeaf(name, node, "/guidance/execute", ExecuteGuidance, bb, build_goal, _guidance_result, pre_tick_fn)

def make_pass_gate_leaf(node: Node, bb: dict, pre_tick_fn=None) -> RosActionLeaf:
    def build_goal(b: dict) -> ExecuteGuidance.Goal:
        obj = b["current_objective"]
        g_cfg = obj.get("gate_pass", {})
        servo_cfg = obj.get("servo", {})
        # Encode clearance_dist_m in pos_tolerance and pass_timeout_sec in timeout_sec
        # when guidance_servo_server runs PASS_GATE, or use gate_pass fields cleanly.
        goal = ExecuteGuidance.Goal()
        goal.mode = "PASS_GATE"
        goal.target_pose = _make_pose_stamped(node, obj["waypoint"])
        goal.target_class = obj.get("target_class", "l_gate")
        goal.timeout_sec = float(obj.get("timeout_sec", 40.0))
        goal.pos_tolerance = float(servo_cfg.get("pixel_err_tol_px", 22.0))
        goal.yaw_tolerance = math.radians(float(obj.get("yaw_tolerance_deg", 8.0)))
        goal.clearance_dist_m = float(g_cfg.get("clearance_dist_m", 1.8))
        goal.pass_surge_mps = float(g_cfg.get("pass_surge_mps", 0.45))
        goal.pass_timeout_sec = float(g_cfg.get("pass_timeout_sec", 8.0))
        return goal

    return RosActionLeaf(
        "PassGate",
        node,
        "/guidance/execute",
        ExecuteGuidance,
        bb,
        build_goal,
        _guidance_result,
        pre_tick_fn,
    )


def make_surface_leaf(
    node: Node,
    bb: dict,
    pre_tick_fn=None,
    emergency: bool = False,
) -> RosActionLeaf:
    def build_goal(b: dict) -> ExecuteGuidance.Goal:
        mission = b.get("mission_config", {})
        surface_depth = float(mission.get("surface_depth_m", 0.05))
        if emergency:
            odom = b.get("latest_odom")
            if odom is not None:
                p = odom.pose.pose.position
                q = odom.pose.pose.orientation
                yaw_rad = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                waypoint = {"x": float(p.x), "y": float(p.y), "z": surface_depth, "yaw_deg": math.degrees(yaw_rad)}
            else:
                waypoint = {"x": 0.0, "y": 0.0, "z": surface_depth, "yaw_deg": 0.0}
            name_timeout = 45.0
        else:
            wp = mission.get("octagon_waypoint", {"x": 10.0, "y": 24.0, "yaw_deg": 0.0})
            wp = {**wp, **(b.get("octagon_seen_at") or {})}
            waypoint = {
                "x": float(wp.get("x", 10.0)),
                "y": float(wp.get("y", 24.0)),
                "z": float(wp.get("z", surface_depth)),
                "yaw_deg": float(wp.get("yaw_deg", 0.0)),
            }
            name_timeout = 120.0

        goal = ExecuteGuidance.Goal()
        goal.mode = "SURFACE_OCTAGON"
        goal.target_pose = _make_pose_stamped(node, waypoint)
        goal.target_class = ""
        goal.timeout_sec = name_timeout
        goal.pos_tolerance = 0.5
        goal.yaw_tolerance = math.radians(10.0)
        return goal

    leaf_name = "EmergencySurfaceInPlace" if emergency else "SurfaceOctagon"
    return RosActionLeaf(
        leaf_name,
        node,
        "/guidance/execute",
        ExecuteGuidance,
        bb,
        build_goal,
        _guidance_result,
        pre_tick_fn,
    )