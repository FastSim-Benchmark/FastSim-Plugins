"""Mission-owned door task policy; the numerical backend sees only QP problems."""

from __future__ import annotations

import math
import time
from collections.abc import Mapping
from dataclasses import replace
from typing import Any

from fastsim_plugin_mission.task.motions.models import RevoluteDoorMotion
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.core.models import Transform
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyProblem, WholeBodyState


class DoorRevalidationRequired(Exception):
    """Numerical preflight finished; discard its old control observation."""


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
        planning_velocity_limits: Mapping[str, float] | None = None,
        revalidate_after_planning: bool = False,
        transfer_limits: Mapping[str, Mapping[str, float]] | None = None,
        transfer_duration_budget_s: float = 60.,
    ) -> None:
        from .obstacle_window import BaseObstacleWindow
        from .robot_obstacle_window import RobotObstacleWindow

        self._obstacle_window = BaseObstacleWindow()
        self._robot_obstacle_window = RobotObstacleWindow()
        self._revalidate_after_planning = revalidate_after_planning
        self.config, self.motion = config, motion
        self.external_release = external_release
        self.robot = robot
        self._prepared_solver = solver
        self._prepared_solver_config = solver_config
        self._planning_velocity_limits = dict(planning_velocity_limits or {})
        self._transfer_limits = transfer_limits
        self._transfer_duration_budget_s = transfer_duration_budget_s
        self._using_transfer_path = False
        self._transfer_tracker: Any = None
        self._transfer_tracker_path: Any = None
        self._planning_backend: Any = None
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
        self.grasp_rotation_in_door: Any = None
        self.closed = False
        self.started_at: float | None = None
        self.diagnostics: dict[str, Any] = {}
        self._last_timestamp: float | None = None
        self._last_angle: float | None = None
        self._single_angle_bias = 0.
        self._single_compliance_lead = 0.
        self._single_terminal_world: Any = None
        self._single_terminal_since: float | None = None
        self._single_terminal_low = self._single_terminal_high = 0.
        self._single_terminal_samples = 0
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
        from .serial_handoff import SerialDoorHandoff

        self.serial_handoff = motion.handoff is not None and motion.handoff.order == "release_then_enter"
        self.single_grasp_tracking = motion.handoff is None and motion.contact.mode == "grasp"
        self.rigid_grasp_tracking = self.serial_handoff or self.single_grasp_tracking
        self.handoff: Any = (None if motion.handoff is None else
                             (SerialDoorHandoff(config, motion, robot) if self.serial_handoff
                              else GeometricHandoff(config, motion, robot)))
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
        # Alignment tolerance bounds geometric approximation, not progress.
        # Rigid-grasp tracking uses the Motion's nominal lookahead;
        # the chord sagitta and joint-rate envelope additionally bound it.
        horizon = self.goal.lookahead if self.rigid_grasp_tracking else self.config.alignment_tolerance_rad
        if self.single_grasp_tracking:
            horizon += self._single_compliance_lead
            # Brake from measured angle differences, not backend-reported
            # velocities. One inverse tracking-gain horizon reduces the lead
            # as the physical door accelerates, without boosting reverse motion.
            rate = self.diagnostics.get("measured_angle_rate_rad_s")
            braking = 0. if rate is None else max(0., self.goal.direction*rate)/4.
            self.diagnostics["single_rate_braking_rad"] = min(horizon, braking)
            horizon = max(0., horizon-braking)
        curvature = math.acos(max(-1., 1.-self.config.alignment_tolerance_m/radius))
        return min(horizon, curvature, tangential_speed * self.config.dt / radius)

    def _update_grasp_progress_lead(
        self, hinge: Any, axis: Any, reference_point: Any, current_tip: Any, retained: bool,
    ) -> None:
        """Budget for measured angular grasp deflection without moving its anchor.

        The nominal arc lead can otherwise be consumed almost entirely by the
        supported tool/door offset. Only an established grasp may add one nominal
        lead of compensation; filtering and the existing geometric/rate envelope
        still constrain the reference. This is not a contact-force estimate.
        """
        import numpy as np

        reference = reference_point-hinge.translation
        actual = current_tip-hinge.translation
        reference -= axis*np.dot(axis, reference)
        actual -= axis*np.dot(axis, actual)
        if min(np.linalg.norm(reference), np.linalg.norm(actual)) <= self.config.alignment_tolerance_m:
            raise RuntimeError("door grasp radius is unresolved at the model alignment precision")
        deflection = math.atan2(float(axis @ np.cross(reference, actual)), float(reference @ actual))
        allowance = min(self.goal.lookahead, max(0., self.goal.direction*deflection)) if retained else 0.
        self._single_compliance_lead += -math.expm1(-4*self.config.dt)*(allowance-self._single_compliance_lead)
        self.diagnostics.update({"single_grasp_deflection_rad": deflection,
                                 "single_compliance_lead_rad": self._single_compliance_lead})

    def step(self, state: WholeBodyState) -> WholeBodyCommand:
        try:
            result = self._step(state)
        except DoorRevalidationRequired:
            # No live numerical step or command integration has occurred.
            # Keep policy evidence, then evaluate it against a fresh capture.
            raise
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
            self.grasp_rotation_in_door = door.rotation.T @ current.rotation
            self.solver_config = self._prepared_solver_config
            self.solver = self._prepared_solver
            self.solver.reset(posture=q)
            if self.serial_handoff:
                from ..unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
                from .bounded_frame_plan import BoundedFramePlanner

                # Numerical look-ahead owns a separate solver and geometry
                # workspace. Resetting it must not alter live velocity history,
                # warm starts, or the measured controller's posture reference.
                preferences = {name: dict(values) for name, values in self.config.joint_motion.items()}
                for name, speed in self._planning_velocity_limits.items():
                    preferences[name] = {**preferences.get(name, {}), "speed_limit": speed}
                planning_config = replace(self.config, joint_motion=preferences)
                self._planning_backend = WholeBodyQPBackend(planning_config)
                self.handoff.planner = BoundedFramePlanner(
                    self.robot, self._planning_backend.start(), planning_config,
                )
                self.handoff.held_positions = dict(self._held_positions)
                self.handoff.transfer_factory = self._timed_transfer
            self.goal = RevoluteMotion(
                state.measured_angle,
                self.motion.door.target_angle_rad,
                # Single-grasp progress has an explicit nominal arc budget;
                # geometry and joint-rate envelopes remain independent caps.
                lookahead=.03 if self.single_grasp_tracking else .015,
            )
        # The native detector owns completion and timestamp freshness. Its
        # fixed-lookahead return is unused: the reference below is adaptive.
        self.goal.update(state.measured_angle, state.timestamp)
        if self.serial_handoff:
            self.handoff.goal_tolerance = self.goal.tolerance
        contact_witness = self._contact_witness.observe(state.obstacles)
        pushing = self.push_contact is not None
        if not pushing and (self.handoff is None or self.handoff.phase in {"pull", "settle"}) and float(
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
            "measured_angle_rate_rad_s": (
                None if self._last_timestamp is None or self._last_angle is None
                else (state.measured_angle-self._last_angle)/(state.timestamp-self._last_timestamp)
            ),
            "integration_interval_s": self.config.dt,
            "grasp_error_door_xyz_m": (door.rotation.T @ (current_tip - reference_point)).tolist(),
        }
        self._last_timestamp = state.timestamp
        self._last_angle = state.measured_angle
        if self.push_contact is not None:
            self.diagnostics["push_contact"] = self.push_contact.diagnostics
        if not pushing and (self.handoff is None or self.handoff.phase in {"pull", "settle"}):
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
        if self.goal.done and not self.serial_handoff and not self.single_grasp_tracking:
            if self.handoff is not None:
                self.handoff.update(state, secondary, current, axis, hinge, 0.0)
                secondary_error = self.handoff.region_distance
            if self.handoff is not None and (
                self.handoff.phase not in {"push", "finish"}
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
        remaining = self.motion.door.target_angle_rad - state.measured_angle
        if self.single_grasp_tracking:
            within_goal = abs(remaining) <= self.goal.tolerance
            if not within_goal:
                self._single_terminal_world = None
                self._single_terminal_since = None
                self._single_terminal_samples = 0
            else:
                if self._single_terminal_world is None:
                    # Hold the measured physical tool pose while retaining the
                    # existing actuator preload through normal QP integration.
                    self._single_terminal_world = root*current
                radius = max(self.config.alignment_tolerance_m,
                             float(np.linalg.norm(np.cross(axis, reference_point-hinge.translation))))
                angular_room = .1*min(self.goal.tolerance, self.config.alignment_tolerance_rad,
                                      self.config.alignment_tolerance_m/radius)
                low = min(self._single_terminal_low, state.measured_angle)
                high = max(self._single_terminal_high, state.measured_angle)
                if self._single_terminal_since is None or high-low > angular_room:
                    self._single_terminal_since = state.timestamp
                    self._single_terminal_low = self._single_terminal_high = state.measured_angle
                    self._single_terminal_samples = 1
                else:
                    self._single_terminal_low, self._single_terminal_high = low, high
                    self._single_terminal_samples += 1
            self.diagnostics.update({
                "single_angle_error_rad": remaining,
                "single_angle_bias_rad": self._single_angle_bias,
                "single_terminal_hold": self._single_terminal_world is not None,
                "single_terminal_samples": self._single_terminal_samples,
            })
            if (self._single_terminal_since is not None and self._single_terminal_samples >= 3
                    and state.timestamp-self._single_terminal_since+1e-12 >= max(.5, 5*self.config.dt)):
                # The native angle detector is latched; completion here instead
                # requires this fresh, in-band, stationary observation window.
                return WholeBodyCommand(
                    self._command_positions(self.command_q, state), True, state.measured_angle,
                    float("inf"), grasp_error, secondary_error, self.secondary_goal_index, "pull",
                )
        lookahead_point, lookahead_frame = reference_point, None
        if self.single_grasp_tracking and self._single_terminal_world is None:
            self._update_grasp_progress_lead(
                hinge, axis, reference_point, current_tip,
                contact_witness["established"] and contact_witness["retained"],
            )
        if self.handoff is not None and self.handoff.phase == "push":
            lookahead_frame = self.handoff.push.frame
            lookahead_point = self.robot.pose(lookahead_frame).act(np.array(self.handoff.push.point))
        lookahead = (0. if self.single_grasp_tracking and self._single_terminal_world is not None else
                     self._opening_lookahead(hinge, axis, lookahead_point, lookahead_point, lookahead_frame))
        if self.handoff is not None or self.single_grasp_tracking:
            from .geometric_handoff import smoothstep

            assert self.started_at is not None
            startup_s = 2. if self.single_grasp_tracking else 1.
            lookahead *= smoothstep((state.timestamp-self.started_at)/startup_s)
        delta = float(np.copysign(min(lookahead, abs(remaining)), remaining))
        if self.single_grasp_tracking and self._single_terminal_world is None:
            # Learn only the bounded angular preload needed by an established
            # grasp. Conditional integration prevents windup during a saturated
            # approach. Fresh captures integrate one config.dt, never elapsed
            # planning/wall time; the original geometric/rate lead stays strict.
            self._single_angle_bias = float(np.clip(self._single_angle_bias, -lookahead, lookahead))
            requested = remaining+self._single_angle_bias
            if abs(requested) <= lookahead or remaining*requested < 0:
                self._single_angle_bias = float(np.clip(
                    self._single_angle_bias+min(1., 4*self.config.dt)*remaining, -lookahead, lookahead,
                ))
            delta = float(np.clip(remaining+self._single_angle_bias, -lookahead, lookahead))
            self.diagnostics.update({"single_angle_bias_rad": self._single_angle_bias,
                                     "single_angle_lead_rad": delta})
        if not pushing and contact_witness["retained"] and not self.rigid_grasp_tracking:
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
        if self.rigid_grasp_tracking:
            # A grasp starts with a measured door-relative transform. Tracking
            # that transform prevents a contact-supported TCP from creeping
            # across the handle when each observation is otherwise rebased.
            # This is a kinematic target, never a weld or simulated force.
            rotation = door.rotation @ self.grasp_rotation_in_door
            grasp_pose = pin.SE3(rotation, reference_point-rotation @ local_tip)
            target = RevolutePath(hinge.translation, axis, grasp_pose).pose(delta)
            if self.single_grasp_tracking and self._single_terminal_world is not None:
                target = root.inverse()*self._single_terminal_world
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
            policy_state = replace(state, positions=model_positions) if self.serial_handoff else state
            planning_runs = self.handoff.planner.planning_runs if self.serial_handoff else 0
            route_attempts = self.handoff.plan_attempts if self.serial_handoff else 0
            policy_started = time.perf_counter()
            hold, point_tasks, obstacles = self.handoff.update(policy_state, secondary, current, axis, hinge, delta)
            self.diagnostics["handoff_policy_wall_s"] = time.perf_counter()-policy_started
            if self.serial_handoff:
                assert self.motion.handoff is not None
                panel, = [item for item in state.obstacles if item.name == self.motion.handoff.push_geometry]
                self.diagnostics.update({
                    "transfer_horizon_s": self.handoff.predicted_duration_s,
                    "control_capture_interval_s": self.handoff.capture_interval_s,
                    "certified_motion_steps": self.handoff.certified_motion_steps,
                    "certified_release_steps": self.handoff.certified_release_steps,
                    "door_angular_speed_rad_s": float(np.linalg.norm(panel.angular_velocity)),
                    "door_angular_velocity_model_rad_s": panel.angular_velocity.tolist(),
                    "door_axis_speed_rad_s": float(axis@panel.angular_velocity),
                    "door_quiet": self.handoff.door_quiet,
                    "door_quiet_horizon_s": self.handoff.quiet_horizon_s,
                    "door_quiet_speed_limit_rad_s": self.handoff.quiet_speed_limit_rad_s,
                })
            if (self._revalidate_after_planning and self.serial_handoff
                    and (self.handoff.planner.planning_runs != planning_runs
                         or self.handoff.plan_attempts != route_attempts)):
                self.diagnostics["entry_plan_status"] = self.handoff.plan_status
                self.diagnostics["entry_plan_attempts"] = self.handoff.plan_attempts
                raise DoorRevalidationRequired()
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
            if self.serial_handoff:
                self.diagnostics["entry_plan_status"] = self.handoff.plan_status
                self.diagnostics["entry_plan_attempts"] = self.handoff.plan_attempts
                self.diagnostics["entry_certified_angle_rad"] = self.handoff.certified_angle
                if self.handoff.complete:
                    if (self.handoff.push_start_angle is None or not self.goal.done
                            or self.goal.direction * (state.measured_angle-self.handoff.push_start_angle)
                            < self.goal.tolerance):
                        raise RuntimeError("door completion requires measured progress after serial transfer")
                    return WholeBodyCommand(
                        dict(state.positions), True, state.measured_angle, float("inf"), grasp_error,
                        self.handoff.region_distance, self.secondary_goal_index, self.handoff.stage,
                    )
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
        if (self.serial_handoff and self.handoff.phase in {"withdraw", "enter"}
                and self.handoff.transfer_path is not None):
            # Execute the checked full-joint path with its common time law.
            # Re-solving a distant frame goal here would discard that path and
            # recreate an abrupt, dynamically unsynchronized whole-body step.
            path = self.handoff.transfer_path
            next_q = self.handoff.transfer_command_q
            if next_q is None:
                next_q = self.command_q.copy()
                for name in held_targets:
                    joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                    next_q[joint.idx_q:joint.idx_q+joint.nq] = q[joint.idx_q:joint.idx_q+joint.nq]
                failure = self.handoff.planner.validate_segment(
                    q, next_q, obstacles, {name: model_positions[name] for name in held_targets},
                    measured_start=True,
                )
                if failure is not None:
                    raise RuntimeError(f"timed transfer hold rejected: {failure}")
            else:
                from .feedback_joint_tracker import FeedbackJointTracker

                if self._transfer_tracker_path is not path:
                    if self._transfer_limits is None:
                        raise ValueError("serial transfer requires admitted velocity limits")
                    self._transfer_tracker = FeedbackJointTracker(
                        self.robot, self.config, self._transfer_limits["velocity"],
                        self.command_q, path.configurations[0],
                    )
                    self._transfer_tracker_path = path
                next_q = self._transfer_tracker.step(
                    next_q, q, {name: model_positions[name] for name in held_targets},
                    self.handoff.planner, obstacles,
                )
                self.diagnostics.update({
                    "feedback_command_error_si": self._transfer_tracker.last_command_error_si,
                    "feedback_velocity_scale": self._transfer_tracker.last_velocity_scale,
                    "feedback_tracking_scale": self._transfer_tracker.last_tracking_scale,
                    "feedback_reference_error_m": self._transfer_tracker.last_tracking_error_m,
                })
            self.command_q = next_q.copy()
            self._using_transfer_path = True
            self.diagnostics.update({
                "timed_path_sample": path.index,
                "timed_path_samples": path.sample_count,
                "timed_path_tracking_error_m": path.last_tracking_error_m,
                "collision_validation": "full_robot_sampled_segment",
            })
            return WholeBodyCommand(
                self._command_positions(next_q, state), False, state.measured_angle, float("inf"),
                grasp_error, secondary_error, self.secondary_goal_index, self.handoff.stage,
            )
        if self._using_transfer_path:
            # Reset velocity history once at the controller transition. Keep
            # the collision-checked actuator reference that supports the current
            # load; replacing it by measured q would drop that servo bias again.
            self.solver.reset(posture=q)
            self._using_transfer_path = False
            self._transfer_tracker = self._transfer_tracker_path = None
            self.diagnostics["controller_transition"] = "timed_path_to_contact_qp"
        admitted = (
            self._robot_obstacle_window.select(self.robot, obstacles, self.config.activation_distance)
            if self.rigid_grasp_tracking else self._obstacle_window.select(obstacles, state.world_filter_center)
        )
        required_geometry = {self.motion.contact.geometry}
        if self.motion.handoff is not None:
            required_geometry.add(self.motion.handoff.push_geometry)
        admitted_ids = {id(obstacle) for obstacle in admitted}
        obstacles = tuple(obstacle for obstacle in obstacles if id(obstacle) in admitted_ids
                          or obstacle.name.split("/", 1)[0] in required_geometry)
        joint_targets = {n: v for n, v in joint_targets.items() if n not in held_targets}
        frame_targets = {self.motion.ee: target}
        if self.serial_handoff:
            frame_targets.update(self.handoff.frame_targets)
        if self.handoff is not None and self.handoff.hold_helper and not self.serial_handoff:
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
        if self.serial_handoff and self.handoff.phase == "release" and not self.external_release:
            # A jaw command is one measured aperture increment, not a velocity
            # reference that may accumulate while the physical jaw is blocked.
            for name, target_position in self.handoff.release_targets.items():
                joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                measured = model_positions[name]
                next_q[joint.idx_q] = np.clip(
                    next_q[joint.idx_q], min(measured, target_position), max(measured, target_position),
                )
        for name, value in held_targets.items():
            independently_updated = name in self._passive_joints or (
                self.handoff is not None and name in self.handoff.pull.open_joints
                and (self.handoff.phase in {"withdraw", "enter", "contact", "push", "finish"}
                     or ((self.external_release or self.serial_handoff) and self.handoff.phase == "release"))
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
        return WholeBodyCommand(
            self._command_positions(next_q, state),
            False,
            state.measured_angle,
            result.minimum_distance,
            grasp_error,
            secondary_error,
            self.secondary_goal_index,
            ("push" if pushing else "pull") if self.handoff is None else self.handoff.stage,
        )

    def _timed_transfer(self, plan: Any) -> Any:
        from .timed_joint_path import TimedJointPath

        if self._transfer_limits is None:
            raise ValueError("serial transfer requires the robot's velocity, acceleration and jerk limits")
        return TimedJointPath(
            self.robot, plan, self._transfer_limits, self.config,
            max_duration_s=self._transfer_duration_budget_s,
        )

    def _command_positions(self, q: Any, state: WholeBodyState) -> dict[str, float]:
        positions = self.robot.positions(q)
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq == 2:
                positions[name] += 2*math.pi*round((state.positions[name]-positions[name])/(2*math.pi))
        return {name: positions[name] for name in self.robot.independent}

    def close(self) -> None:
        self._obstacle_window.close()
        self._robot_obstacle_window.close()
        if self.serial_handoff and self.handoff.planner is not None:
            self.handoff.planner.obstacle_window.close()
        if self._planning_backend is not None:
            self._planning_backend.close()
            self._planning_backend = None
        self.closed = True
        self.solver = None
        self._prepared_solver.close()
