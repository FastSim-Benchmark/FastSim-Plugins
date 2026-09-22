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
        *,
        external_release: bool = False,
    ) -> None:
        from .obstacle_window import BaseObstacleWindow

        self._obstacle_window = BaseObstacleWindow()
        self.config, self.motion = config, motion
        self.external_release = external_release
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
        self.diagnostics: dict[str, Any] = {}
        self._last_timestamp: float | None = None
        from .grasp_contact import GraspContactWitness

        self._contact_witness = GraspContactWitness(robot, motion.contact, config.alignment_tolerance_m)
        from .push_contact import PanelPushContact

        self.push_contact = (PanelPushContact(robot, motion.contact, config.alignment_tolerance_m)
                             if motion.contact.mode == "push" else None)
        self._held_positions: dict[str, float] = {}
        self._passive_joints = tuple(
            name for name in robot.independent
            if robot.model.effortLimit[robot.model.joints[robot.model.getJointId(name)].idx_v] == 0.0
        )
        from .geometric_handoff import GeometricHandoff

        self.handoff = None if motion.handoff is None else GeometricHandoff(config, motion, robot)
        if self.handoff is not None:
            conflict = set(config.held_joints) & set(self.handoff.pull.open_joints)
            if conflict and not external_release:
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
        model_positions = dict(state.positions)
        passive_limit_adjustments = {}
        joint_limit_roundoff_adjustments = {}
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq != 1:
                continue
            measured = state.positions[name]
            bounded = float(np.clip(measured, self.robot.model.lowerPositionLimit[joint.idx_q],
                                    self.robot.model.upperPositionLimit[joint.idx_q]))
            if bounded == measured:
                continue
            # Physics coordinates pass through float32 pose/joint transforms.
            # Use the same 32-ULP numerical budget as geometry alignment, not
            # the much larger physical-contact tolerance. Preserve raw evidence.
            roundoff = 32 * np.finfo(np.float32).eps * max(1., abs(bounded))
            if abs(bounded - measured) <= roundoff:
                model_positions[name] = bounded
                joint_limit_roundoff_adjustments[name] = {"measured": measured, "model": bounded}
                continue
            if name not in self._passive_joints:
                continue
            tolerance = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                         else self.config.alignment_tolerance_rad)
            if abs(bounded - measured) > tolerance:
                raise ValueError(f"passive joint exceeds model alignment tolerance at its limit: {name}")
            # Physics can report a passive closure just outside its tree limit.
            # Keep the observation intact and disclose the bounded model value;
            # both the QP state and its zero-velocity hold use that same value.
            model_positions[name] = bounded
            passive_limit_adjustments[name] = {"measured": measured, "model": bounded}
        q = self.robot.configuration(model_positions)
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
        contact_witness = self._contact_witness.observe(state.obstacles)
        pushing = self.push_contact is not None
        if not pushing and (self.handoff is None or self.handoff.phase == "pull") and float(
            axis @ (current.rotation @ self.hinge_in_tool)
        ) < np.cos(self.config.alignment_tolerance_rad) - 1e-12 and not contact_witness["retained"]:
            raise RuntimeError("door-axis inclination drift exceeds the model alignment tolerance")
        # Freeze this relation once. Re-capturing it every step would hide slip
        # and move the reference away from the physical door's measured motion.
        reference_point = door.act(self.ee_in_door)
        grasp_error = float(np.linalg.norm(current_tip - reference_point))
        if self.push_contact is not None:
            current_tip, reference_point = self.push_contact.observe(
                state.obstacles, hinge, axis, self.goal.direction,
            )
            local_tip = current.actInv(current_tip)
            grasp_error = float(np.linalg.norm(current_tip - reference_point))
        self.diagnostics = {
            "passive_limit_adjustments": passive_limit_adjustments,
            "joint_limit_roundoff_adjustments": joint_limit_roundoff_adjustments,
            "grasp_contact": contact_witness,
            "inclination_error_rad": float(np.arccos(np.clip(axis @ (current.rotation @ self.hinge_in_tool), -1, 1))),
            "sim_time_s": state.timestamp,
            "capture_interval_s": (None if self._last_timestamp is None else state.timestamp - self._last_timestamp),
            "integration_interval_s": self.config.dt,
            "grasp_error_door_xyz_m": (door.rotation.T @ (current_tip - reference_point)).tolist(),
        }
        self._last_timestamp = state.timestamp
        if self.push_contact is not None:
            self.diagnostics["push_contact"] = self.push_contact.diagnostics
        if not pushing and (self.handoff is None or self.handoff.phase == "pull"):
            if contact_witness["established"]:
                if not contact_witness["retained"]:
                    raise RuntimeError("revolute_door lost established opposing grasp contacts")
            elif grasp_error > self.config.alignment_tolerance_m:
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
                secondary_error = self.handoff.region_distance
            if self.handoff is not None and (
                self.handoff.phase != "push"
                or not self.handoff.retreat_complete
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
                ("push" if pushing else "pull") if self.handoff is None else self.handoff.stage,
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
        if not pushing and contact_witness["retained"]:
            # Rolling/compliant contact is not a welded TCP. Continue the arc
            # from the current supported grasp; keep ee_in_door frozen above
            # for honest drift diagnostics and reject loss of the original pair.
            reference_point = current_tip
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
        # A lock removes a coordinate from this QP's actuation. Under contact,
        # both active grippers and passive linkages can differ from their first
        # measurement. Predict zero velocity at the *current* geometry, rather
        # than relying on an unexecuted return-to-capture motion for avoidance.
        held_targets = {name: model_positions[name] for name in self._held_positions}
        if self.handoff is not None:
            hold, point_tasks, obstacles = self.handoff.update(state, secondary, current, axis, hinge, delta)
            self.diagnostics["assisting_approach_complete"] = self.handoff.approach_complete
            self.diagnostics["assisting_approach_error_m"] = self.handoff.approach_error
            self.diagnostics["assisting_inside_complete"] = self.handoff.inside_complete
            self.diagnostics["assisting_inside_error_m"] = self.handoff.inside_error
            self.diagnostics["assisting_inside_path_clear"] = self.handoff.inside_path_clear
            self.diagnostics["door_stationary"] = self.handoff.door_stationary
            self.diagnostics["helper_held_outside"] = self.handoff.hold_helper
            self.diagnostics["push_region_point_world_m"] = self.handoff.region_point.tolist()
            self.diagnostics["push_contact_frame"] = self.handoff.contact_frame
            self.diagnostics["release_joint_targets"] = dict(self.handoff.release_targets)
            self.diagnostics["release_joint_positions"] = {
                name: state.positions[name] for name in self.handoff.pull.open_joints
            }
            self.diagnostics["release_handle_clearance_m"] = self.handoff.handle_clearance
            self.diagnostics["release_other_clearance_m"] = self.handoff.release_clearance
            self.diagnostics["release_path_clear"] = self.handoff.release_path_clear
            self.diagnostics["release_pose_offset_m"] = (
                None if self.handoff.release_pose_offset is None else self.handoff.release_pose_offset.tolist()
            )
            self.diagnostics["primary_retreat_complete"] = self.handoff.retreat_complete
            self.diagnostics["primary_retreat_error_m"] = self.handoff.retreat_error
            secondary_error = self.handoff.region_distance
            if hold is not None:
                target = hold
            if self.handoff.phase != "pull":
                conflict = set(self.config.held_joints) & set(self.handoff.pull.open_joints)
                if conflict and not self.external_release:
                    raise ValueError(f"handoff targets conflict with configured locks: {sorted(conflict)}")
                if self.external_release:
                    # The host owns physical closure actuation between QP steps.
                    # Its fresh capture is the only source of the changed geometry.
                    held_targets.update({name: state.positions[name] for name in self.handoff.pull.open_joints})
                elif self.handoff.phase == "release":
                    joint_targets.update(self.handoff.release_targets)
                    for name in self.handoff.pull.open_joints:
                        if name in self.handoff.release_targets:
                            held_targets.pop(name, None)
                        else:
                            held_targets[name] = state.positions[name]
                else:
                    held_targets.update(self.handoff.release_positions)
        admitted = self._obstacle_window.select(obstacles, state.world_filter_center)
        required_geometry = {self.motion.contact.geometry}
        if self.motion.handoff is not None:
            required_geometry.add(self.motion.handoff.push_geometry)
        admitted_ids = {id(obstacle) for obstacle in admitted}
        obstacles = tuple(obstacle for obstacle in obstacles if id(obstacle) in admitted_ids
                          or obstacle.name.split("/", 1)[0] in required_geometry)
        joint_targets = {n: v for n, v in joint_targets.items() if n not in held_targets}
        frame_targets = {self.motion.ee: target}
        if self.handoff is not None and self.handoff.hold_helper:
            point_tasks = ()
            held_targets.update({name: model_positions[name] for name in self.handoff.push_branch_joints})
        if pushing:
            # A panel pusher controls a real finger witness, not a welded TCP
            # or an opposing grasp. The remaining arm posture is regularized
            # by the numerical solver's existing joint preferences.
            frame_targets = {}
            point_tasks = (*point_tasks, PointTarget(
                self.motion.ee, desired_ee.translation, local_point=local_tip, weight=2.0,
            ))
        if self.handoff is not None and self.handoff.entry_frame_target is not None:
            frame_targets[self.handoff.push.frame] = self.handoff.entry_frame_target
            point_tasks = ()
            if self.handoff.hold is not None:
                # Insertion is a separate arm-only stage. Keep the carrier
                # and pulling branch at their existing drive references so
                # helper motion cannot trade away an established grasp.
                held_targets.update({
                    name: model_positions[name] for name in self.robot.independent
                    if name not in self.handoff.push_branch_joints
                })
        result = self.solver.step(
            WholeBodyProblem(
                q=q,
                target=None,
                frame_targets=frame_targets,
                obstacles=obstacles,
                point_tasks=point_tasks,
                joint_targets=joint_targets,
                held_positions=held_targets,
            )
        )
        if result.velocity is None:
            raise RuntimeError(f"wholebody QP rejected: {result.status}; closest pair={result.closest_pair}")
        self.diagnostics.update({
            "primary_velocity_m_s": (
                self.robot.point_jacobian(self.robot.model.getFrameId(self.motion.ee), current_tip) @ result.velocity
            ).tolist(),
            "closest_pair": result.closest_pair,
        })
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
            independently_updated = name in self._passive_joints or (
                self.handoff is not None and name in self.handoff.pull.open_joints
                and (self.handoff.phase == "push" or (self.external_release and self.handoff.phase == "release"))
            )
            if not independently_updated:
                # A zero QP velocity retains the previously applied drive
                # reference, including its load-supporting servo offset.
                continue
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq == 1:
                next_q[joint.idx_q] = value
            else:
                next_q[joint.idx_q : joint.idx_q + 2] = (math.cos(value), math.sin(value))
        self.command_q = next_q
        command_data = self.robot.model.createData()
        pin.framesForwardKinematics(self.robot.model, command_data, next_q)
        command_tip = command_data.oMf[self.robot.model.getFrameId(self.motion.ee)].act(local_tip)
        self.diagnostics["command_tracking_door_xyz_m"] = (door.rotation.T @ (command_tip - current_tip)).tolist()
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
            ("push" if pushing else "pull") if self.handoff is None else self.handoff.stage,
        )

    def close(self) -> None:
        self._obstacle_window.close()
        self.closed = True
        self.solver = None
        self._prepared_solver.close()
