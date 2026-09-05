"""Ordered pose-path progress driven only by measured robot state."""

from __future__ import annotations

import math

from fastsim_plugin_mission.task.unisolver.arm.protocols import ArmKinematics, ArmMpcSession, ArmRealtimeMpc
from fastsim_plugin_mission.task.unisolver.arm.types import (
    ArmMpcStartRequest,
    ArmMpcStepRequest,
    FkRequest,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionPolicy
from fastsim_plugin_mission.task.unisolver.core.models import Pose


class PosePathExecution:
    """One bounded path lifetime; no simulator access or control authority.

    Each step produces one short reference segment. The host submits that segment
    through its public control service and captures new state before calling again.
    """

    def __init__(
        self, *, position_tolerance_m: float, orientation_tolerance_rad: float,
        terminal_joint_velocity_tolerance: float, max_steps: int, command_dt: float,
    ) -> None:
        if type(max_steps) is not int or max_steps < 1:
            raise ValueError("pose_path max_steps must be a positive integer")
        if any(isinstance(value, bool) or not math.isfinite(value) or value <= 0 for value in (
            position_tolerance_m, orientation_tolerance_rad, terminal_joint_velocity_tolerance, command_dt,
        )):
            raise ValueError("pose_path tolerances and command timestep must be finite and positive")
        self.position_tolerance_m = position_tolerance_m
        self.orientation_tolerance_rad = orientation_tolerance_rad
        self.terminal_joint_velocity_tolerance = terminal_joint_velocity_tolerance
        self.max_steps = max_steps
        self.command_dt = command_dt
        self.index = 0
        self.steps = 0
        self.done = False
        self._closed = False
        self._goals: tuple[Pose, ...] | None = None
        self._session: ArmMpcSession | None = None
        self._backend: object | None = None
        self._revision: int | None = None
        self._policy: CollisionPolicy | None = None

    def step(self, backend: object, request: PosePlanRequest) -> MotionPlanResult:
        if self._closed or self.done:
            raise RuntimeError("pose-path execution is terminal")
        if not isinstance(backend, ArmRealtimeMpc) or not isinstance(backend, ArmKinematics):
            raise TypeError("pose_path requires an arm backend with MPC and FK")
        if self.steps >= self.max_steps:
            raise RuntimeError("pose_path exhausted its max_steps without measured convergence")
        state = request.start_state
        if state.velocity is None:
            raise ValueError("pose_path requires measured joint velocity")
        if self._revision is not None and state.revision <= self._revision:
            raise ValueError("pose_path requires a newer measured state after every control segment")
        if self._goals is None:
            self._goals = request.goals
            self._backend = backend
            self._policy = request.collision_policy
        elif (
            self._goals != request.goals or self._backend is not backend
            or self._policy != request.collision_policy
        ):
            raise ValueError("pose_path cannot change its frozen world path or backend")
        self._revision = state.revision
        self.steps += 1
        measured = backend.solve_fk(FkRequest(state, robot_root=request.robot_root)).end_effector_pose
        if measured.frame_id != state.frame_id:
            raise ValueError("pose_path FK returned a different frame")
        while True:
            goal = self._goals[self.index]
            position_error = math.dist(measured.position, goal.position)
            dot = abs(sum(a * b for a, b in zip(measured.quaternion, goal.quaternion, strict=True)))
            rotation_error = 2.0 * math.acos(min(1.0, dot))
            reached = position_error <= self.position_tolerance_m and rotation_error <= self.orientation_tolerance_rad
            if not reached or self.index == len(self._goals) - 1:
                break
            self.index += 1
        self.done = reached and self.index == len(self._goals) - 1 and all(
            abs(value) <= self.terminal_joint_velocity_tolerance for value in state.velocity
        )
        positions: tuple[tuple[float, ...], ...]
        if self.done:
            positions = (state.position, state.position)
            dt = self.command_dt
        else:
            if self._session is None:
                self._session = backend.start_arm_mpc(ArmMpcStartRequest(
                    self._goals, state, collision_policy=request.collision_policy, robot_root=request.robot_root,
                ))
            if self._session.current_waypoint_index != self.index:
                self._session.advance(state, target_index=self.index, robot_root=request.robot_root)
            result = self._session.step(ArmMpcStepRequest(state, robot_root=request.robot_root))
            if not result.feasible or result.command is None:
                raise RuntimeError("pose_path MPC produced no feasible control command")
            command = result.command
            if (command.robot_id, command.frame_id, command.joint_names) != (
                state.robot_id, state.frame_id, state.joint_names,
            ):
                raise ValueError("pose_path MPC command differs from the observed control target")
            command_dt = result.command_dt
            if command_dt is None:
                raise ValueError("pose_path MPC omitted the control timestep")
            dt = command_dt
            commands = result.command_sequence or (command,)
            if any((item.robot_id, item.frame_id, item.joint_names) != (
                state.robot_id, state.frame_id, state.joint_names,
            ) for item in commands):
                raise ValueError("pose_path MPC command window changed control target")
            positions = (state.position, *(item.position for item in commands))
        return MotionPlanResult(
            status=PlanStatus.SUCCESS,
            trajectory=JointTrajectory(
                state.frame_id, state.joint_names, positions, dt=dt,
            ),
            position_error=position_error,
            rotation_error=rotation_error,
            diagnostics={
                "operation": "pose_path_mpc", "path_done": self.done, "waypoint_index": self.index,
                "waypoint_count": len(self._goals), "measured_position_error_m": position_error,
                "measured_orientation_error_rad": rotation_error, "control_steps": self.steps,
            },
        )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._session is not None:
            self._session.close()
