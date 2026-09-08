"""Native numerical adapter. Physical state and control remain outside it."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

from fastsim_plugin_mission.task.motions.models import RevoluteDoorMotion
from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.models import Transform
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyExecution, WholeBodyState

from .config import WholeBodyQPConfig


class WholeBodyQPBackend:
    descriptor = SolverDescriptor(
        "wholebody_qp", "0.2.0", frozenset({Capability.WHOLE_BODY_VELOCITY_QP}), thread_safe=False
    )

    def __init__(self, config: WholeBodyQPConfig) -> None:
        from fastsim_wholebody_qp import RobotModel

        if not isinstance(config, WholeBodyQPConfig):
            raise TypeError("wholebody_qp requires WholeBodyQPConfig")
        if config.alignment_tolerance_rad >= math.pi / 2:
            raise ValueError("wholebody alignment_tolerance_rad must be below pi/2 for door-axis tracking")
        self.config = config
        robot = RobotModel(Path(config.urdf_path), config.tool_frame)
        self._joint_names = tuple(robot.independent)
        if not robot.model.existFrame(config.reference_link):
            raise ValueError("reference_link is absent from the URDF")
        if set(config.held_joints) - set(self._joint_names):
            raise ValueError("held_joints contains unknown independent joints")
        for name, value in config.held_joint_targets.items():
            joint = robot.model.joints[robot.model.getJointId(name)]
            if (
                joint.nv != 1 or joint.nq not in (1, 2)
                or (joint.nq == 1 and not robot.model.lowerPositionLimit[joint.idx_q]
                    <= value <= robot.model.upperPositionLimit[joint.idx_q])
            ):
                raise ValueError(f"held joint target exceeds a scalar URDF limit: {name}")
        self._closed = False

    @property
    def joint_names(self) -> tuple[str, ...]:
        return self._joint_names

    def supports(self, capability: Capability) -> bool:
        return capability in self.descriptor.capabilities

    def start(self, motion: RevoluteDoorMotion) -> WholeBodyExecution:
        if self._closed:
            raise RuntimeError("wholebody backend is closed")
        return _Execution(self.config, motion)

    def close(self) -> None:
        self._closed = True


class _Execution:
    def __init__(self, config: WholeBodyQPConfig, motion: RevoluteDoorMotion) -> None:
        from fastsim_wholebody_qp import RobotModel

        self.config, self.motion = config, motion
        self.robot = RobotModel(Path(config.urdf_path), config.tool_frame)
        self.secondary_frame = (
            None if motion.secondary_ee is None else motion.secondary_ee.result.removeprefix("world_to_")
        )
        if self.secondary_frame == config.tool_frame:
            raise ValueError("the assisting hand must use a different tool frame")
        if self.secondary_frame is not None and not self.robot.model.existFrame(self.secondary_frame):
            raise ValueError("secondary pose result frame is absent from the URDF")
        self.secondary_goals: tuple[Transform, ...] = ()
        self.secondary_goal: Transform | None = None
        self.secondary_goal_index: int | None = None
        self.solver: Any = None
        self.solver_config: Any = None
        self.goal: Any = None
        self.command_q: Any = None
        self.hinge_in_tool: Any = None
        self.ee_in_door: Any = None
        self.closed = False

    def _opening_lookahead(self, hinge: Any, axis: Any, grasp_point: Any, tool_point: Any) -> float:
        """Bound the arc reference by geometry, model precision and joint rates."""
        import numpy as np

        radial = grasp_point - hinge.translation
        radial = radial - axis * np.dot(axis, radial)
        radius = float(np.linalg.norm(radial))
        if radius <= self.config.alignment_tolerance_m:
            raise RuntimeError("door grasp radius is unresolved at the model alignment precision")
        tangent = np.cross(axis, radial / radius)
        jacobian = self.robot.point_jacobian(self.robot.tool, tool_point)
        limits = np.zeros(self.robot.model.nv)
        for name in self.robot.independent:
            if name in self.config.held_joints:
                continue
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            preference = self.solver_config.joint_motion.get(name, self.solver_config.default_motion)
            limits[joint.idx_v] = min(preference.speed_limit, self.robot.model.velocityLimit[joint.idx_v])
        tangential_speed = float(np.abs(tangent @ jacobian) @ limits)
        if not np.isfinite(tangential_speed) or tangential_speed <= 0:
            raise RuntimeError("door grasp has no modeled tangential motion capability")
        # r * dtheta shrinks with a smaller door; large radii or slow joints
        # additionally reduce dtheta to respect the per-period speed envelope.
        return min(self.config.alignment_tolerance_rad, tangential_speed * self.config.dt / radius)

    def step(self, state: WholeBodyState) -> WholeBodyCommand:
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp import (
            AxialGraspTarget,
            CollisionPolicy,
            JointMotion,
            PointTarget,
            RevoluteMotion,
            RevolutePath,
            SolverConfig,
            WholeBodyQP,
        )

        if self.closed:
            raise RuntimeError("wholebody execution is closed")
        q = self.robot.configuration(state.positions)
        self.robot.update(q)
        root = state.world_from_model
        hinge = root.inverse() * state.hinge_pose
        door = root.inverse() * state.door_pose
        current = self.robot.pose(self.config.tool_frame)
        axis = root.rotation.T @ state.hinge_axis
        if not np.isclose(np.linalg.norm(axis), 1.0):
            raise ValueError("captured door axis must have unit length")
        if self.solver is None and self.secondary_frame is not None:
            if not state.secondary_goals:
                raise ValueError("secondary EE requires admitted and resolved pose candidates")
            current_secondary = root.act(self.robot.pose(self.secondary_frame).translation)
            self.secondary_goals = state.secondary_goals
            self.secondary_goal_index = min(
                range(len(self.secondary_goals)),
                key=lambda index: float(np.linalg.norm(
                    np.asarray(self.secondary_goals[index].position) - current_secondary
                )),
            )
            self.secondary_goal = self.secondary_goals[self.secondary_goal_index]
        if state.secondary_goals and state.secondary_goals != self.secondary_goals:
            raise ValueError("secondary EE pose candidates are frozen at Motion start")
        if self.solver is None:
            self.command_q = q.copy()
            self.hinge_in_tool = current.rotation.T @ axis
            self.ee_in_door = door.actInv(current.translation)
            self.solver_config = SolverConfig(
                dt=self.config.dt,
                safe_distance=self.config.safe_distance,
                activation_distance=self.config.activation_distance,
                max_iterations=self.config.max_iterations,
                joint_motion={key: JointMotion(**dict(value)) for key, value in self.config.joint_motion.items()},
                collision_policy=CollisionPolicy(self.config.excluded_frame_pairs),
            )
            self.solver = WholeBodyQP(
                self.robot,
                len(state.obstacles),
                config=self.solver_config,
            )
            self.solver.reset(posture=q)
            self.goal = RevoluteMotion(
                state.measured_angle,
                self.motion.door.target_angle_rad,
            )
        # The native detector owns completion and timestamp freshness. Its
        # fixed-lookahead return is unused: the reference below is adaptive.
        self.goal.update(state.measured_angle, state.timestamp)
        if float(axis @ (current.rotation @ self.hinge_in_tool)) < np.cos(self.config.alignment_tolerance_rad) - 1e-12:
            raise RuntimeError("door-axis inclination drift exceeds the model alignment tolerance")
        # Freeze this relation once. Re-capturing it every step would hide slip
        # and move the reference away from the physical door's measured motion.
        reference_point = door.act(self.ee_in_door)
        grasp_error = float(np.linalg.norm(current.translation - reference_point))
        if grasp_error > self.config.alignment_tolerance_m:
            raise RuntimeError(f"revolute_door captured EE/door position drifted: {grasp_error:.6f} m")
        secondary = self.secondary_goal
        secondary_error = (
            None
            if secondary is None
            else float(
                np.linalg.norm(
                    root.act(self.robot.pose(self.secondary_frame).translation) - np.asarray(secondary.position)
                )
            )
        )
        # A goal observation emits no new command. In particular, a last target
        # pose cannot be substituted for this physical joint-angle observation.
        if self.goal.done:
            return WholeBodyCommand(
                dict(state.positions), True, state.measured_angle, float("inf"), grasp_error, secondary_error,
                self.secondary_goal_index,
            )
        tracking = pin.difference(self.robot.model, q, self.command_q)
        for name in self.config.held_joints:
            tracking[self.robot.model.joints[self.robot.model.getJointId(name)].idx_v] = 0.0
        if np.max(np.abs(tracking)) > self.config.max_tracking_error_si:
            raise RuntimeError("wholebody command tracking error exceeds its configured bound")
        lookahead = self._opening_lookahead(
            hinge, axis,
            reference_point,
            current.translation,
        )
        remaining = self.motion.door.target_angle_rad - state.measured_angle
        delta = float(np.copysign(min(lookahead, abs(remaining)), remaining))
        path = RevolutePath(hinge.translation, axis, pin.SE3(current.rotation, reference_point))
        desired_ee = path.pose(delta)
        target = AxialGraspTarget(
            desired_ee.translation,
            axis,
            np.zeros(3),
            self.hinge_in_tool,
            self.config.alignment_tolerance_rad,
        )
        point_tasks = (
            ()
            if secondary is None
            else (
                PointTarget(
                    self.secondary_frame, root.inverse().act(np.asarray(secondary.position)), weight=2.0
                ),
            )
        )
        result = self.solver.step(
            q, target, state.obstacles, point_tasks=point_tasks, joint_targets=dict.fromkeys(self.config.held_joints)
        )
        if result.velocity is None:
            raise RuntimeError(f"wholebody QP rejected: {result.status}; closest pair={result.closest_pair}")
        # Retain the position reference under load. Reintegrating from measured
        # q every cycle can remove the servo error needed to sustain contact.
        next_q = pin.integrate(self.robot.model, self.command_q, result.velocity * self.config.dt)
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq == 1:
                next_q[joint.idx_q] = np.clip(
                    next_q[joint.idx_q],
                    self.robot.model.lowerPositionLimit[joint.idx_q],
                    self.robot.model.upperPositionLimit[joint.idx_q],
                )
        for name, value in self.config.held_joint_targets.items():
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq == 1:
                next_q[joint.idx_q] = value
            else:
                next_q[joint.idx_q:joint.idx_q + 2] = (math.cos(value), math.sin(value))
        self.command_q = next_q
        positions = self.robot.positions(next_q)
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq == 2:
                positions[name] += 2 * np.pi * round((state.positions[name] - positions[name]) / (2 * np.pi))
        return WholeBodyCommand(
            {name: positions[name] for name in self.robot.independent},
            False,
            state.measured_angle,
            result.minimum_distance,
            grasp_error,
            secondary_error,
            self.secondary_goal_index,
        )

    def close(self) -> None:
        self.closed = True
        self.solver = None
