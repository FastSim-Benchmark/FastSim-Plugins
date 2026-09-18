"""Mission-owned door task policy; the numerical backend sees only QP problems."""

from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

from fastsim_plugin_mission.task.motions.models import RevoluteDoorMotion
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.core.models import Transform
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyProblem, WholeBodyState


class RevoluteDoorExecution:
    def __init__(
        self,
        config: WholeBodyQPConfig,
        motion: RevoluteDoorMotion,
        robot: Any,
        solver: Any,
        solver_config: Any,
        initial_command_positions: Mapping[str, float] | None = None,
    ) -> None:
        from .obstacle_window import BaseObstacleWindow

        self._obstacle_window = BaseObstacleWindow()
        self.config, self.motion = config, motion
        self.robot = robot
        self._prepared_solver = solver
        self._prepared_solver_config = solver_config
        self.secondary_frame = motion.secondary_frame
        if self.secondary_frame == motion.ee:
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
        self._initial_command_positions = initial_command_positions
        self.hinge_in_tool: Any = None
        self.ee_in_door: Any = None
        self.closed = False
        self.started_at: float | None = None
        self._held_positions: dict[str, float] = {}
        self._passive_joints = tuple(
            name for name in robot.independent
            if robot.model.effortLimit[robot.model.joints[robot.model.getJointId(name)].idx_v] == 0.0
        )
        from .geometric_handoff import GeometricHandoff

        self.handoff = None if motion.handoff is None else GeometricHandoff(config, motion, robot)
        if self.handoff is not None:
            conflict = set(config.held_joints) & set(self.handoff.pull.open_joints)
            if conflict:
                raise ValueError(f"handoff targets conflict with configured locks: {sorted(conflict)}")

    def _opening_lookahead(
        self, hinge: Any, axis: Any, grasp_point: Any, tool_point: Any, frame: str | None = None
    ) -> float:
        """Bound the arc reference by geometry, model precision and joint rates."""
        import numpy as np

        radial = grasp_point - hinge.translation
        radial = radial - axis * np.dot(axis, radial)
        radius = float(np.linalg.norm(radial))
        if radius <= self.config.alignment_tolerance_m:
            raise RuntimeError("door grasp radius is unresolved at the model alignment precision")
        tangent = np.cross(axis, radial / radius)
        jacobian = self.robot.point_jacobian(
            self.robot.model.getFrameId(self.motion.ee if frame is None else frame), tool_point
        )
        limits = np.zeros(self.robot.model.nv)
        for name in self.robot.independent:
            if name in self._held_positions:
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
        try:
            result = self._step(state)
        except BaseException:
            self.close()
            raise
        if result.done:
            self.close()
        return result

    def _step(self, state: WholeBodyState) -> WholeBodyCommand:
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp import (
            AxialGraspTarget,
            PointTarget,
            RevoluteMotion,
            RevolutePath,
        )

        if self.closed:
            raise RuntimeError("wholebody execution is closed")
        q = self.robot.configuration(state.positions)
        self.robot.update(q)
        root = state.world_from_model
        hinge = root.inverse() * state.hinge_pose
        door = root.inverse() * state.door_pose
        current = self.robot.pose(self.motion.ee)
        local_tip = np.zeros(3) if self.handoff is None else np.array(self.handoff.pull.point)
        current_tip = current.act(local_tip)
        axis = root.rotation.T @ state.hinge_axis
        if not np.isclose(np.linalg.norm(axis), 1.0):
            raise ValueError("captured door axis must have unit length")
        if self.solver is None and self.secondary_frame is not None:
            if not state.secondary_goals:
                raise ValueError("secondary EE requires admitted and resolved pose candidates")
            current_secondary = root.act(
                self.robot.pose(self.secondary_frame).act(
                    np.zeros(3) if self.handoff is None else np.array(self.handoff.push.point)
                )
            )
            self.secondary_goals = state.secondary_goals
            self.secondary_goal_index = min(
                range(len(self.secondary_goals)),
                key=lambda index: float(
                    np.linalg.norm(np.asarray(self.secondary_goals[index].position) - current_secondary)
                ),
            )
            self.secondary_goal = self.secondary_goals[self.secondary_goal_index]
        if self.handoff is not None and not state.secondary_goals:
            raise ValueError("handoff requires refreshed attached pose candidates")
        if self.handoff is not None and state.secondary_goals:
            if len(state.secondary_goals) != len(self.secondary_goals):
                raise ValueError("attached pose candidate identity/count changed")
            assert self.secondary_goal_index is not None
            self.secondary_goal = state.secondary_goals[self.secondary_goal_index]
        if self.handoff is None and state.secondary_goals and state.secondary_goals != self.secondary_goals:
            raise ValueError("secondary EE pose candidates are frozen at Motion start")
        if self.solver is None:
            from .joint_policy import resolve_joint_policy
            initial = {n: float(state.positions[n]) for n in self.robot.independent}
            policy = resolve_joint_policy(initial, configured_locks=tuple(self.config.held_joints),
                                          free_joints=self.motion.free_joints,
                                          unspecified_joints=self.motion.unspecified_joints)
            self._held_positions = dict(policy.held_positions)
            if set(self._passive_joints) - self._held_positions.keys():
                raise ValueError("unactuated wholebody joints must remain held")
            self.started_at = state.timestamp
            self.command_q = (q.copy() if self._initial_command_positions is None else
                              self.robot.configuration(self._initial_command_positions))
            self.hinge_in_tool = current.rotation.T @ axis
            self.ee_in_door = door.actInv(current_tip)
            self.solver_config = self._prepared_solver_config
            self.solver = self._prepared_solver
            self.solver.reset(posture=q)
            self.goal = RevoluteMotion(
                state.measured_angle,
                self.motion.door.target_angle_rad,
            )
        # The native detector owns completion and timestamp freshness. Its
        # fixed-lookahead return is unused: the reference below is adaptive.
        self.goal.update(state.measured_angle, state.timestamp)
        if (self.handoff is None or self.handoff.phase == "pull") and float(
            axis @ (current.rotation @ self.hinge_in_tool)
        ) < np.cos(self.config.alignment_tolerance_rad) - 1e-12:
            raise RuntimeError("door-axis inclination drift exceeds the model alignment tolerance")
        # Freeze this relation once. Re-capturing it every step would hide slip
        # and move the reference away from the physical door's measured motion.
        reference_point = door.act(self.ee_in_door)
        grasp_error = float(np.linalg.norm(current_tip - reference_point))
        if (self.handoff is None or self.handoff.phase == "pull") and grasp_error > self.config.alignment_tolerance_m:
            raise RuntimeError(f"revolute_door captured EE/door position drifted: {grasp_error:.6f} m")
        secondary = self.secondary_goal
        secondary_error = (
            None
            if secondary is None
            else float(
                np.linalg.norm(
                    root.act(
                        self.robot.pose(self.secondary_frame).act(
                            np.zeros(3) if self.handoff is None else np.array(self.handoff.push.point)
                        )
                    )
                    - np.asarray(secondary.position)
                )
            )
        )
        # A goal observation emits no new command. In particular, a last target
        # pose cannot be substituted for this physical joint-angle observation.
        if self.goal.done:
            if self.handoff is not None:
                self.handoff.update(state, secondary, current, axis, hinge, 0.0)
            if self.handoff is not None and (
                self.handoff.phase != "push"
                or self.handoff.push_start_angle is None
                or abs(state.measured_angle - self.handoff.push_start_angle) < 0.005
            ):
                raise RuntimeError("door goal reached without geometric handoff and measured push progress")
            return WholeBodyCommand(
                dict(state.positions),
                True,
                state.measured_angle,
                float("inf"),
                grasp_error,
                secondary_error,
                self.secondary_goal_index,
                "pull" if self.handoff is None else self.handoff.phase,
            )
        tracking = pin.difference(self.robot.model, q, self.command_q)
        for name in self._held_positions:
            tracking[self.robot.model.joints[self.robot.model.getJointId(name)].idx_v] = 0.0
        if np.max(np.abs(tracking)) > self.config.max_tracking_error_si:
            raise RuntimeError("wholebody command tracking error exceeds its configured bound")
        lookahead_point, lookahead_frame = reference_point, None
        if self.handoff is not None and self.handoff.phase == "push":
            lookahead_frame = self.handoff.push.frame
            lookahead_point = self.robot.pose(lookahead_frame).act(np.array(self.handoff.push.point))
        lookahead = self._opening_lookahead(hinge, axis, lookahead_point, lookahead_point, lookahead_frame)
        if self.handoff is not None:
            from .geometric_handoff import smoothstep

            assert self.started_at is not None
            lookahead *= smoothstep(state.timestamp - self.started_at)
        remaining = self.motion.door.target_angle_rad - state.measured_angle
        delta = float(np.copysign(min(lookahead, abs(remaining)), remaining))
        path = RevolutePath(hinge.translation, axis, pin.SE3(current.rotation, reference_point))
        desired_ee = path.pose(delta)
        target = AxialGraspTarget(
            desired_ee.translation,
            axis,
            local_tip,
            self.hinge_in_tool,
            self.config.alignment_tolerance_rad,
        )
        point_tasks = (
            ()
            if secondary is None
            else (PointTarget(self.secondary_frame, root.inverse().act(np.asarray(secondary.position)), weight=2.0),)
        )
        obstacles = state.obstacles
        joint_targets: dict[str, float | None] = {}
        held_targets = dict(self._held_positions)
        # Passive linkages move under contact and cannot execute a return-to-
        # capture command. Freeze their measured coordinates for this solve;
        # the next capture supplies their actual geometry again.
        held_targets.update({name: state.positions[name] for name in self._passive_joints})
        if self.handoff is not None:
            hold, point_tasks, obstacles = self.handoff.update(state, secondary, current, axis, hinge, delta)
            if hold is not None:
                target = hold
            if self.handoff.phase != "pull":
                conflict = set(self.config.held_joints) & set(self.handoff.pull.open_joints)
                if conflict:
                    raise ValueError(f"handoff targets conflict with configured locks: {sorted(conflict)}")
                joint_targets.update(self.handoff.pull.open_joints)
                # Opening obeys the QP joint speed/acceleration constraints.
                # Do not overwrite its integrated result with an immediate jump.
                for name in self.handoff.pull.open_joints:
                    held_targets.pop(name, None)
                if self.handoff.phase == "push":
                    held_targets.update(self.handoff.pull.open_joints)
        obstacles = self._obstacle_window.select(obstacles, state.world_filter_center)
        joint_targets = {n: v for n, v in joint_targets.items() if n not in held_targets}
        result = self.solver.step(
            WholeBodyProblem(
                q=q,
                target=None,
                frame_targets={self.motion.ee: target},
                obstacles=obstacles,
                point_tasks=point_tasks,
                joint_targets=joint_targets,
                held_positions=held_targets,
            )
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
        for name, value in held_targets.items():
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq == 1:
                next_q[joint.idx_q] = value
            else:
                next_q[joint.idx_q : joint.idx_q + 2] = (math.cos(value), math.sin(value))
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
            "pull" if self.handoff is None else self.handoff.phase,
        )

    def close(self) -> None:
        self._obstacle_window.close()
        self.closed = True
        self.solver = None
        self._prepared_solver.close()
