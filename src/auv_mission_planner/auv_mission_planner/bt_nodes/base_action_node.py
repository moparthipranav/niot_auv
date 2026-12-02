from enum import Enum
from typing import Any, Callable, Optional
from rclpy.action import ActionClient
from rclpy.node import Node


class BTStatus(Enum):
    SUCCESS = 1
    FAILURE = 2
    RUNNING = 3

class RosActionBTNode:
    """Non-blocking wrapper turning a ROS 2 action into a tickable BT leaf node"""

    def __init__(
        self, 
        node: Node,
        action_name: str,
        action_type: Any,
        goal_builder: Callable[[dict], Any],
        result_handler: Optional[Callable[[Any], BTStatus]] = None
    ) -> None:
        self._node = node
        self._client = ActionClient(node, action_type, action_name)
        self._goal_builder = goal_builder
        self._result_handler = result_handler or self._default_result_handler

        self._goal_handle = None
        self._goal_future = None
        self._result_future = None
        self._done_status: Optional[BTStatus] = None
        self._active = False

    def _default_result_handler(self, result_msg: Any) -> BTStatus:
        return BTStatus.SUCCESS if getattr(result_msg, "success", False) else BTStatus

    def tick(self, blackboard: dict) -> BTStatus:
        if not self._active:
            self._start(blackboard)

        if self._done_status is not None:
            status = self._done_status
            self._reset()
            return status

        # Step 1: Wait for goal acceptance
        if self._goal_handle is None and self._goal_future is not None:
            if self._goal_future.done():
                goal_handle = self._goal_future.result()
                if not goal_handle or not goal_handle.accepted:
                    self._node.get_logger().warn(f"{type(self).__name__}: goal rejected")
                    self._reset()
                    return BTStatus.FAILURE
                self._goal_handle = goal_handle
                self._result_future = goal_handle.get_result_async()

            return BTStatus.RUNNING

        # Poll the results asynchronously
        if self._result_future is not None:
            if self._result_future.done():
                wrapped_result = self._result_future.result()
                self._done_status = self._result_handler(wrapped_result.result)
            return BTStatus.RUNNING

        return BTStatus.RUNNING

    def _start(self, blackboard: dict) -> None:
        self._reset()
        self._active = True
        if not self._client.wait_for_server(timeout_sec=0.2):
            self._node.get_logger().error(f"{type(self).__name__}: action server unavailable")
            self._done_status = BTStatus.FAILURE
            return

        goal_msg = self._goal_builder(blackboard)
        self._goal_future = self._client.send_goal_async(goal_msg)

    def halt(self) -> None:
        """Cancel active ROS 2 goal when preempted by fallback, safety abort or timeout."""
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        self._reset()

    def _reset(self) -> None:
        self._goal_handle = None # the object obtained from _goal_future.result() once the action server accepts the goal. If None -> no goal is running on the server. If Not None -> the server has started executing the goal. Use this handle to request the final outcome or prempt/stop it early
        self._goal_future = None # whether the action server has responded to my request to start the task yet.
        self._result_future = None # The future returned by goal_handle.get_result_async() after the goal is accepted.
        self._done_status = None # what the behaviour tree should report on its tick
        self._active = False