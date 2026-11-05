import time
import rclpy
import py_trees_ros
import py_trees
from rclpy.qos import qos_profile_system_default
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from auv_interfaces.msg import BinDetection
from py_trees.common import Status

from auv_mission_planner.dropper_behaviors import (
    CheckTargetBin,
    ConfirmBinDetection,
    CheckBinAligned,
    CenterBinSway,
    CenterBinSurge,
    DescendToDropAltitude,
    WaitForVehicleStable,
    ReleasePayloadGripper,
    BinSearchSweep,
    WaitForBinMarker,
)

def create_dropper_tree(cmd_publisher, gripper_publisher, clock=None,
                        max_detection_age=0.75, alignment_tolerance=0.05,
                        detection_confirm_sec=1.0, drop_altitude=1.0,
                        target_marker='X'):
    clock = clock or time.time
    if target_marker is not None:
        target_marker = target_marker.strip().upper()
        if target_marker not in ('X', 'O'):
            raise ValueError("target_marker must be either 'X' or 'O'")
    # Dynamic Selector (memory=False ensures reactivity on sensor loss)
    root = py_trees.composites.Selector(name="DropperMissionRoot", memory=False)

    # 1. Main Drop Sequence
    drop_seq = py_trees.composites.Sequence(name="DropSequence", memory=False)
    is_target_bin_detected = CheckTargetBin(
        target_marker, clock=clock, max_age=max_detection_age,
    )
    confirm_bin_detection = ConfirmBinDetection(
        cmd_publisher, target_marker=target_marker,
        hold_time=detection_confirm_sec, clock=clock,
        max_age=max_detection_age,
    )

    align_seq = py_trees.composites.Sequence(name="CenterOverBin", memory=False)
    center_sway = CenterBinSway(
        cmd_publisher, deadband=alignment_tolerance, clock=clock,
        max_age=max_detection_age, name="CenterBinSway"
    )
    center_surge = CenterBinSurge(
        cmd_publisher, deadband=alignment_tolerance, clock=clock,
        max_age=max_detection_age, name="CenterBinSurge"
    )
    align_seq.add_children([center_sway, center_surge])

    alignment_check = CheckBinAligned(
        tolerance=alignment_tolerance, clock=clock,
        max_age=max_detection_age,
    )
    align_selector = py_trees.composites.Selector(
        name="AlignToBin", memory=False
    )
    align_selector.add_children([alignment_check, align_seq])

    descend_alt = DescendToDropAltitude(
        cmd_publisher, target_altitude=drop_altitude, clock=clock,
        max_age=max_detection_age, name="DescendToDropAltitude"
    )
    wait_for_stability = WaitForVehicleStable(
        cmd_publisher, clock=clock, max_age=max_detection_age
    )
    release_payload = ReleasePayloadGripper(
        cmd_publisher, gripper_publisher, target_marker=target_marker,
        release_hold_time=2.0, clock=clock,
        max_age=max_detection_age, name="ReleasePayloadGripper"
    )
    wait_for_marker = WaitForBinMarker(
        cmd_publisher, target_marker=target_marker,
        clock=clock, max_age=max_detection_age
    )

    drop_seq.add_children(
        [is_target_bin_detected, confirm_bin_detection, align_selector,
         wait_for_marker, descend_alt, wait_for_stability, release_payload]
    )

    # 2. Fallback Search Branch
    search_seq = py_trees.composites.Sequence(name="SearchPhaseRoot", memory=True)
    search_sweep = BinSearchSweep(
        cmd_publisher, clock=clock, name="BinSearchSweep"
    )
    search_seq.add_children([search_sweep])

    root.add_children([drop_seq, search_seq])
    return root

class DropperMissionNode(rclpy.node.Node):
    def __init__(self):
        super().__init__('dropper_mission_node')
        self.declare_parameter('detection_confirm_sec', 1.0)
        self.declare_parameter('drop_altitude', 1.0)
        self.declare_parameter('target_marker', 'X')
        detection_confirm_sec = float(
            self.get_parameter('detection_confirm_sec').value
        )
        drop_altitude = float(self.get_parameter('drop_altitude').value)
        target_marker = str(self.get_parameter('target_marker').value)

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/control/requests/dropper', 10)
        self.gripper_pub = self.create_publisher(Bool, '/actuators/gripper_open', 10)
        self.task_completed_pub = self.create_publisher(
            String, '/mission/task_completed', 10
        )
        self.select_source_pub = self.create_publisher(
            String, '/control/select_source', 10
        )
        self.active_task = 'idle'
        self.task_active = False

        # Build Behavior Tree
        tree_root = create_dropper_tree(
            self.cmd_pub,
            self.gripper_pub,
            clock=lambda: self.get_clock().now().nanoseconds * 1e-9,
            detection_confirm_sec=detection_confirm_sec,
            drop_altitude=drop_altitude,
            target_marker=target_marker,
        )
        self.tree = py_trees_ros.trees.BehaviourTree(
            root=tree_root,
            unicode_tree_debug=True
        )

        self.blackboard = py_trees.blackboard.Client(
            name="DropperMissionNode"
        )
        self.blackboard.register_key(
            key="bin_detection", access=py_trees.common.Access.WRITE
        )
        self.blackboard.register_key(
            key="vehicle_stable", access=py_trees.common.Access.WRITE
        )
        self.blackboard.register_key(
            key="vehicle_stable_received_at",
            access=py_trees.common.Access.WRITE
        )
        self.stability_subscription = self.create_subscription(
            Bool,
            '/state/vehicle_stable',
            self.vehicle_stability_callback,
            qos_profile_system_default,
        )
        self.bin_detection_subscription = self.create_subscription(
            BinDetection,
            '/vision/bin_detection',
            self.bin_detection_callback,
            qos_profile_system_default,
        )
        self.active_task_subscription = self.create_subscription(
            String, '/mission/active_task', self.active_task_callback, 10
        )

        self.tree.setup(timeout=15.0, node=self)
        self.timer = self.create_timer(0.1, self.tick_tree)  # 10 Hz Execution

    def tick_tree(self):
        if self.active_task != 'dropper':
            if self.task_active:
                self.tree.root.stop(Status.INVALID)
                self.task_active = False
                self.gripper_pub.publish(Bool(data=False))
            return

        self.task_active = True
        self.tree.tick()
        if self.tree.root.status == Status.SUCCESS:
            self.task_completed_pub.publish(String(data='dropper'))

    def active_task_callback(self, message):
        previous_task = self.active_task
        self.active_task = message.data.strip().lower()
        if self.active_task == 'dropper' and previous_task != 'dropper':
            self.select_source_pub.publish(String(data='dropper'))

    def bin_detection_callback(self, message):
        self.blackboard.bin_detection = message

    def vehicle_stability_callback(self, message):
        self.blackboard.vehicle_stable = message.data
        self.blackboard.vehicle_stable_received_at = (
            self.get_clock().now().nanoseconds * 1e-9
        )


def main(args=None):
    rclpy.init(args=args)
    node = DropperMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.tree.shutdown()
        node.destroy_node()
        rclpy.shutdown()
