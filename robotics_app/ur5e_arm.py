"""Moves the SIMULATED UR5e through ros2_control.

The UR5e runs as `mock_components/GenericSystem` hardware (from the official
ur_description package) under the standard `joint_trajectory_controller`.
This class:
  1. turns a Cartesian tool target into joint angles (ur5e_kinematics.py),
  2. sends a FollowJointTrajectory action goal to the controller,
  3. waits for the result, and cancels the motion if `abort_if()` becomes
     True (used to stop immediately when the part is lost).

The same class would drive a real UR5e through ur_robot_driver, which offers
the same FollowJointTrajectory action. No real robot is connected here.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import Callable

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from . import ur5e_kinematics as kin
from .pick_place_logic import MoveResult


class Ur5eArm:
    def __init__(self, node, action_name: str, home_joints: list[float], max_joint_speed: float,
                 min_move_time_s: float, stop_event: threading.Event, logger: logging.Logger):
        self.node = node
        self.home = list(home_joints)
        self.max_speed = max_joint_speed
        self.min_time = min_move_time_s
        self.stop_event = stop_event
        self.log = logger
        self._joints: dict[str, float] = {}
        self._lock = threading.Lock()
        group = ReentrantCallbackGroup()
        self._client = ActionClient(node, FollowJointTrajectory, action_name, callback_group=group)
        node.create_subscription(JointState, "/joint_states", self._on_joint_state, 10, callback_group=group)

    def _on_joint_state(self, msg: JointState) -> None:
        with self._lock:
            self._joints.update(zip(msg.name, msg.position))

    def current_joints(self) -> list[float] | None:
        with self._lock:
            if not all(n in self._joints for n in kin.JOINT_NAMES):
                return None
            return [self._joints[n] for n in kin.JOINT_NAMES]

    def wait_ready(self, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not self.stop_event.is_set():
            if self.current_joints() is not None and self._client.server_is_ready():
                return True
            time.sleep(0.2)
        return False

    # --- Arm protocol (used by PickPlaceSequencer) ------------------------ #
    def move_home(self) -> MoveResult:
        return self._move_joints(self.home)

    def move_joints(self, q: list[float]) -> MoveResult:
        """Joint-space move to q (already checked by manual_control.check_joints)."""
        return self._move_joints(list(q))

    def move_tool_to(self, xyz, yaw: float = 0.0,
                     abort_if: Callable[[], bool] | None = None) -> MoveResult:
        current = self.current_joints()
        if current is None:
            self.log.error("No joint states received - cannot plan")
            return MoveResult.FAILED
        target = kin.pose_matrix(tuple(xyz), kin.tool_down_rotation(yaw))
        q = kin.closest_solution(target, current)
        if q is None:
            self.log.error(f"No IK solution for tool position {tuple(round(v, 3) for v in xyz)}")
            return MoveResult.FAILED
        return self._move_joints(q, abort_if)

    # --- internals -------------------------------------------------------- #
    def _move_joints(self, q: list[float], abort_if: Callable[[], bool] | None = None) -> MoveResult:
        current = self.current_joints()
        if current is None:
            return MoveResult.FAILED
        biggest_step = max(abs(a - b) for a, b in zip(q, current))
        duration = max(self.min_time, biggest_step / self.max_speed)

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(kin.JOINT_NAMES)
        point = JointTrajectoryPoint()
        point.positions = [float(a) for a in q]
        point.velocities = [0.0] * 6
        point.time_from_start = Duration(sec=int(duration), nanosec=int((duration % 1) * 1e9))
        goal.trajectory.points = [point]

        handle = self._wait_future(self._client.send_goal_async(goal), 5.0)
        if handle is None or not handle.accepted:
            self.log.error("Trajectory goal was rejected or not answered")
            return MoveResult.FAILED

        result_future = handle.get_result_async()
        deadline = time.monotonic() + duration + 5.0
        while not result_future.done():
            if self.stop_event.is_set():
                handle.cancel_goal_async()
                return MoveResult.FAILED
            if abort_if is not None and abort_if():
                handle.cancel_goal_async()      # controller holds the current position
                self.log.warning("Motion cancelled by safety condition")
                return MoveResult.INTERRUPTED
            if time.monotonic() > deadline:
                handle.cancel_goal_async()
                self.log.error("Trajectory did not finish in time")
                return MoveResult.FAILED
            time.sleep(0.02)

        wrapped = result_future.result()
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED or wrapped.result.error_code != 0:
            self.log.error(f"Trajectory failed: status={wrapped.status} "
                           f"error_code={wrapped.result.error_code} {wrapped.result.error_string}")
            return MoveResult.FAILED
        if abort_if is not None and abort_if():
            return MoveResult.INTERRUPTED
        return MoveResult.OK

    def _wait_future(self, future, timeout_s: float):
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if self.stop_event.is_set() or time.monotonic() > deadline:
                return None
            time.sleep(0.01)
        return future.result()
