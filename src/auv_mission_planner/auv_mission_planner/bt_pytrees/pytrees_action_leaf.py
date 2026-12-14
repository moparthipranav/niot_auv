import py_trees
from py_trees.common import Status
from typing import Any, Callable, Optional
from rclpy.node import Node
from rclpy.action import ActionClient


class RosActionLeaf(py_trees.behaviour.Behaviour):

    def __init__(
        self,
        name: str,
        node: Node,
        action_name: str,
        action_type: Any,
        blackboard: dict,
        goal_builder: Callable[[dict], Any],
        result_handler: Optional[Callable[[Any], Status]] = None,
        pre_tick_fn: Optional[Callable[[dict], None]] = None,
    ) -> None:
        super().__init__(name=name)
        self._node = node
        self._client = ActionClient(node, action_type, action_name)
        self._blackboard = blackboard
        self._goal_builder = goal_builder
        self._result_handler = result_handler or self._default_result_handler
        self._pre_tick_fn = pre_tick_fn

        self._goal_handle = None # used to know if the goal is accepted by the action server
        self._goal_future = None # has the server accepted the request
        self._result_future = None # has the goal finished ?
        self._done_status = None

    def _default_result_handler(self, result_msgs: Any) -> Status:
        return Status.SUCCESS if getattr(result_msgs, "success", False) else Status.FAILURE

    def initialise(self) -> None:
        self._reset_async_state()
        if self._pre_tick_fn is not None:
            self._pre_tick_fn(self._blackboard)

        if not self._client.wait_for_server(timeout_sec=0.2):
            self._node.get_logger().warn(f"[{self.name}] Action server unavailable")
            self._done_status = Status.FAILURE
            return

        goal_msg = self._goal_builder(self._blackboard) # The goal is already written in the blackboard
        self._goal_future = self._client.send_goal_async(goal_msg)

    def update(self) -> Status:
        if self._done_status is not None:
            return self._done_status

        if self._goal_handle is None and self._goal_future is not None:
            if self._goal_future.done():
                goal_handle = self._goal_future.result()
                if not goal_handle or not goal_handle.accepted:
                    self._node.get_logger().warn(f"[{self.name}] Goal rejected")
                    self._done_status = Status.FAILURE
                    return Status.FAILURE
                self._goal_handle = goal_handle
                self._result_future = goal_handle.get_result_async()
            return Status.RUNNING

        if self._result_future is not None:
            if self._result_future.done():
                wrapped_result = self._result_future.result()
                self._done_status = self._result_handler(wrapped_result.result)
                return self._done_status
            return Status.RUNNING

        return Status.RUNNING

    def terminate(self, new_status: Status) -> None:
        # py_trees passes INVALID when halted/preempted by timeout, fallback or safety guard
        if new_status == Status.INVALID and self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
        elif new_status == Status.INVALID and self._goal_future is not None:
            # Halted before the server replied: cancel as soon as the goal is accepted
            self._goal_future.add_done_callback(self._cancel_if_accepted)
        self._reset_async_state()

    @staticmethod
    def _cancel_if_accepted(goal_future) -> None:
        goal_handle = goal_future.result()
        if goal_handle and goal_handle.accepted:
            goal_handle.cancel_goal_async()

    def _reset_async_state(self) -> None:
        self._goal_handle = None
        self._goal_future = None
        self._result_future = None
        self._done_status = None

