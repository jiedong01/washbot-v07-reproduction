"""Shared Nav2 two-stage goal client: ComputePathToPose then NavigateToPose.

Never publishes cmd_vel. Callers remain responsible for motion admission.
"""

from __future__ import annotations

import math
from typing import Callable, Optional, Sequence, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


PoseXYZ = Tuple[float, float, float]


def yaw_to_quaternion(yaw: float) -> Quaternion:
    half = 0.5 * float(yaw)
    quaternion = Quaternion()
    quaternion.x = 0.0
    quaternion.y = 0.0
    quaternion.z = math.sin(half)
    quaternion.w = math.cos(half)
    return quaternion


def make_pose_stamped(
    frame_id: str,
    x: float,
    y: float,
    yaw: float,
    stamp=None,
) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    if stamp is not None:
        pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation = yaw_to_quaternion(yaw)
    return pose


class Nav2GoalClient:
    """Async path-check + navigate client used by waypoint and patrol nodes."""

    def __init__(
        self,
        node: Node,
        navigate_action: str = '/navigate_to_pose',
        compute_path_action: str = '/compute_path_to_pose',
        frame_id: str = 'map',
        require_path_check: bool = True,
        path_safety_checker: Optional[
            Callable[[Sequence[PoseStamped]], bool]
        ] = None,
    ) -> None:
        self.node = node
        self.frame_id = frame_id
        self.require_path_check = require_path_check
        self.path_safety_checker = path_safety_checker
        self.navigate_client = ActionClient(
            node, NavigateToPose, navigate_action
        )
        self.plan_client = ActionClient(
            node, ComputePathToPose, compute_path_action
        )
        self._generation = 0
        self._busy = False
        self._active_goal_handle = None
        self._on_done: Optional[Callable[[bool, str], None]] = None

    @property
    def busy(self) -> bool:
        return self._busy

    def cancel(self) -> None:
        self._generation += 1
        handle = self._active_goal_handle
        self._active_goal_handle = None
        self._busy = False
        if handle is not None:
            handle.cancel_goal_async()

    def wait_servers(self, timeout_sec: float = 5.0) -> bool:
        navigate_ok = self.navigate_client.wait_for_server(
            timeout_sec=timeout_sec
        )
        if not self.require_path_check:
            return navigate_ok
        plan_ok = self.plan_client.wait_for_server(timeout_sec=timeout_sec)
        return navigate_ok and plan_ok

    def goto(
        self,
        x: float,
        y: float,
        yaw: float,
        on_done: Callable[[bool, str], None],
    ) -> bool:
        if self._busy:
            on_done(False, 'nav2_client_busy')
            return False
        self._on_done = on_done
        self._busy = True
        self._generation += 1
        generation = self._generation
        pose = make_pose_stamped(
            self.frame_id,
            x,
            y,
            yaw,
            stamp=self.node.get_clock().now().to_msg(),
        )
        if self.require_path_check:
            request = ComputePathToPose.Goal()
            request.goal = pose
            request.planner_id = ''
            request.use_start = False
            future = self.plan_client.send_goal_async(request)
            future.add_done_callback(
                lambda done, token=generation, goal_pose=pose: (
                    self._on_path_goal_response(done, token, goal_pose)
                )
            )
            return True
        return self._send_navigate(pose, generation)

    def _finish(self, generation: int, success: bool, reason: str) -> None:
        if generation != self._generation:
            return
        self._busy = False
        self._active_goal_handle = None
        callback = self._on_done
        self._on_done = None
        if callback is not None:
            callback(success, reason)

    def _on_path_goal_response(self, future, generation: int, pose) -> None:
        if generation != self._generation:
            return
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001 - surface middleware errors
            self._finish(generation, False, 'planner_send_error:%s' % error)
            return
        if handle is None or not handle.accepted:
            self._finish(generation, False, 'planner_goal_rejected')
            return
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda done, token=generation, goal_pose=pose: (
                self._on_path_result(done, token, goal_pose)
            )
        )

    def _on_path_result(self, future, generation: int, pose) -> None:
        if generation != self._generation:
            return
        try:
            wrapped = future.result()
        except Exception as error:  # noqa: BLE001
            self._finish(generation, False, 'planner_result_error:%s' % error)
            return
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self._finish(
                generation,
                False,
                'planner_failed_status:%s' % wrapped.status,
            )
            return
        path = wrapped.result.path.poses
        if self.path_safety_checker is not None and not self.path_safety_checker(
            path
        ):
            self._finish(generation, False, 'planned_path_unsafe')
            return
        self._send_navigate(pose, generation)

    def _send_navigate(self, pose: PoseStamped, generation: int) -> bool:
        request = NavigateToPose.Goal()
        request.pose = pose
        request.behavior_tree = ''
        future = self.navigate_client.send_goal_async(request)
        future.add_done_callback(
            lambda done, token=generation: self._on_nav_goal_response(
                done, token
            )
        )
        return True

    def _on_nav_goal_response(self, future, generation: int) -> None:
        if generation != self._generation:
            return
        try:
            handle = future.result()
        except Exception as error:  # noqa: BLE001
            self._finish(generation, False, 'navigate_send_error:%s' % error)
            return
        if handle is None or not handle.accepted:
            self._finish(generation, False, 'navigate_goal_rejected')
            return
        self._active_goal_handle = handle
        result_future = handle.get_result_async()
        result_future.add_done_callback(
            lambda done, token=generation: self._on_nav_result(done, token)
        )

    def _on_nav_result(self, future, generation: int) -> None:
        if generation != self._generation:
            return
        try:
            wrapped = future.result()
        except Exception as error:  # noqa: BLE001
            self._finish(generation, False, 'navigate_result_error:%s' % error)
            return
        if wrapped.status == GoalStatus.STATUS_SUCCEEDED:
            self._finish(generation, True, 'arrived')
            return
        self._finish(
            generation,
            False,
            'navigate_failed_status:%s' % wrapped.status,
        )
