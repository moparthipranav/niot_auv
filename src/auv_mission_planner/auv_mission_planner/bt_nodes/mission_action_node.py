from auv_interfaces.action import ExecuteGuidance, ExecutePayload
from .base_action_node import BTStatus, RosActionBTNode
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
import math

def _make_pose_stamped(node: Node, wp: dict, frame_id: str = "map") -> PoseStamped:
    yaw_rad = math.radians(float(wp.get("yaw_deg", 0.0)))
    msg = PoseStamped()
    msg.header.fram_id = frame_id
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x = float(wp["x"])
    msg.pose.position.y = float(wp["y"])
    msg.pose.position.y = float(wp["z"])
    msg.pose.orientation.z = math.sin(yaw_rad * 0.5)
    msg.pose.orientation.w = math.cos(yaw_rad * 0.5)
    return msg

def _guidance_result_to_status(result_msg) -> BTStatus:
    if result_msg.success and result_msg.outcome_code == "REACHED":
        return BTStatus.SUCCESS

    return BTStatus.FAILURE

def create_transit_node(node: None) -> RosActionBTNode:
    def build_goal(bb: dict) -> ExecuteGuidance.Goal:
        obj = bb["current_objective"]
        goal = ExecuteGuidance.Goal()
        goal.mode = "TRANSIT POSE"
        goal.target_pose = _make_pose_stamped(node, obj["waypoint"])
        goal.target_class = obj.get("target_class", "")
        goal.timeout_sec = float(obj.get("timeout_sec"))
        goal.pos_tolerance = float(obj.get("pos_tolerance_m"))
        goal.yaw_tolerance = math.radians(float(obj.get("yaw_tolerance_deg")))
        return goal

    return RosActionBTNode(node, "/guidance/execute", ExecuteGuidance,build_goal, _guidance_result_to_status)

def create_search_node(node: Node) -> RosActionBTNode:
    def build_goal(bb: dict) -> ExecuteGuidance.Goal:
        obj = bb["current_objective"]
        search_cfg = obj.get("search", {})
        goal = ExecuteGuidance.Goal()
        goal.mode = "SEARCH_SWEEP"
        goal.target_pose = _make_pose_stamped(node, obj["waypoint"])
        goal.target_class = obj.get("target_class", "")
        goal.timeout_sec = float(search_cfg.get("timeout_sec"))
        goal.pos_tolerance = float(search_cfg.get("radius_m"))
        goal.yaw_tolerance = math.radians(15.0)
        return goal

    return RosActionBTNode(node, "/guidance/execute", ExecuteGuidance, build_goal, _guidance_result_to_status)

def create_servo_align_node(node: Node) -> RosActionBTNode:
    def build_goal(bb: dict) -> ExecuteGuidance.Goal:
        obj = bb["current_objective"]
        servo_cfg = obj.get("servo", {})
        goal = ExecuteGuidance.Goal()
        goal.mode = "VISUAL_SERVO"
        goal.target_pose = _make_pose_stamped(node, obj["waypoint"])
        goal.target_class = obj.get("target_class", "")
        goal.timeout_sec = float(servo_cfg.get("timeout_sec"))
        goal.pos_tolerance = float(servo_cfg.get("radius_m"))
        goal.yaw_tolerance = math.radians(float(obj.get("yaw_tolerance_deg")))
        return goal

    return RosActionBTNode(node, "/guidance/execute", ExecuteGuidance, build_goal, _guidance_result_to_status)

def create_payload_node(node: Node) -> RosActionBTNode:
    def build_goal(bb: dict) -> ExecutePayload.Goal:
        payload_cfg = bb["current_objective"].get("payload", {})
        goal = ExecutePayload.Goal()
        goal.action_type = payload_cfg.get("action_type")
        goal.hold_timeout_sec = float(payload_cfg.get("hold_timeout_sec"))
        return goal
    

