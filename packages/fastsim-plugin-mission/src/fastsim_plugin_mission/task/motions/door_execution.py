"""Mission-owned door task policy; the numerical backend sees only QP problems."""

from __future__ import annotations

import math
import time
from collections.abc import Mapping
from copy import copy, deepcopy
from dataclasses import dataclass, replace
from typing import Any

from fastsim_plugin_mission.task.motions.models import RevoluteDoorMotion
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.core.models import Transform
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyProblem, WholeBodyState

from .serial_handoff import _SerialDoorQuietPause


class DoorRevalidationRequired(Exception):
    """Numerical preflight finished; discard its old control observation."""


@dataclass(frozen=True, slots=True)
class _EntryCommandTransaction:
    policy_checkpoint: Any
    tracker_checkpoint: Any
    tracker: Any
    path: Any
    previous_command_q: Any


@dataclass(frozen=True, slots=True)
class _DeferredDoorEntryCommand:
    timestamp: float
    phase_deadline_s: float
    tracking_deadline_s: float | None
    transaction: _EntryCommandTransaction
    diagnostics: dict[str, Any]
    phase: str = "enter"


@dataclass(frozen=True, slots=True)
class _PreparedDoorCommand:
    command: WholeBodyCommand
    positions: tuple[dict[str, float], dict[str, float], dict[str, float]]
    policy: Any
    timestamp: float
    angle: float
    angular_room: float
    permissions: dict[str, frozenset[str]]
    held_names: tuple[str, ...]
    inactive_names: tuple[str, ...]
    grasp_pairs: Any
    phase_deadline_s: float | None
    tracking_deadline_s: float | None
    diagnostics: dict[str, Any]
    entry_transaction: _EntryCommandTransaction | None = None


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
        self._release_opening: Any = None
        self._prepared_command: _PreparedDoorCommand | None = None
        self._entry_transaction: _EntryCommandTransaction | None = None
        self._failed_preflight_diagnostics: dict[str, Any] | None = None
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

    def _pull_grasp_lead_active(self) -> bool:
        return self.single_grasp_tracking or (
            self.serial_handoff and self.handoff is not None and self.handoff.phase == "pull"
        )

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
        if self._pull_grasp_lead_active():
            horizon += self._single_compliance_lead
            # Brake from measured angle differences, not backend-reported
            # velocities. One inverse tracking-gain horizon reduces the lead
            # as the physical door accelerates, without boosting reverse motion.
            rate = self.diagnostics.get("measured_angle_rate_rad_s")
            braking = 0. if rate is None else max(0., self.goal.direction*rate)/4.
            prefix = "single" if self.single_grasp_tracking else "serial_pull"
            self.diagnostics[f"{prefix}_rate_braking_rad"] = min(horizon, braking)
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
        prefix = "single" if self.single_grasp_tracking else "serial_pull"
        self.diagnostics.update({f"{prefix}_grasp_deflection_rad": deflection,
                                 f"{prefix}_compliance_lead_rad": self._single_compliance_lead})

    def step(self, state: WholeBodyState) -> WholeBodyCommand:
        if self._entry_transaction is not None:
            raise RuntimeError(
                "entry command requires an applied acknowledgment or zero-applied restoration before stepping",
            )
        self._prepared_command = None
        self._failed_preflight_diagnostics = None
        for name in ("handoff_state_pause", "prepared_command_source_sim_time_s", "prepared_command_revalidated",
                     "minimum_distance_source_sim_time_s", "validated_candidate_model_positions",
                     "validated_world_from_model_se3", "prepared_candidate_model_positions",
                     "prepared_nominal_model_positions", "prepared_previous_model_positions",
                     "prepared_world_from_model_se3"):
            self.diagnostics.pop(name, None)
        try:
            result = self._step(state)
        except (DoorRevalidationRequired, _SerialDoorQuietPause):
            # No live numerical step or command integration has occurred.
            # Keep policy evidence, then evaluate it against a fresh capture.
            raise
        except BaseException:
            self.close()
            raise
        if result.done:
            self.close()
        return result

    def _enable_entry_command_transactions(self) -> None:
        """Opt in only when the physical host owns successful body acknowledgments."""
        self.handoff._enable_entry_command_transactions()

    def _record_failed_preflight(
        self, state: WholeBodyState, model_positions: Mapping[str, float],
        issued_positions: Mapping[str, float], hinge: Any, axis: Any,
        secondary: Transform | None, error: RuntimeError, elapsed_s: float,
        *, planned: bool = True,
    ) -> None:
        """Retain this rejected planning input before task cleanup closes its solver."""
        import pinocchio as pin

        policy = self.handoff
        hold_failure = policy._measured_transfer_hold_failure
        policy._measured_transfer_hold_failure = None
        normal = None
        if secondary is not None:
            qw, qx, qy, qz = secondary.quaternion
            normal = (state.world_from_model.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
        self._failed_preflight_diagnostics = {
            **deepcopy(self.diagnostics),
            "preflight_failed": planned, "serial_policy_failed": True,
            "failure_type": type(error).__name__, "failure_message": str(error),
            "sim_time_s": state.timestamp, "handoff_phase": policy.phase,
            "raw_model_positions": dict(state.positions),
            "numerical_model_positions": dict(model_positions),
            "issued_model_positions": dict(issued_positions),
            "world_from_model_se3": state.world_from_model.homogeneous.tolist(),
            "hinge_model_se3": hinge.homogeneous.tolist(), "hinge_axis_model": axis.tolist(),
            "panel_normal_model": None if normal is None else normal.tolist(),
            "door_direction": policy.direction,
            "measured_angle_rad": state.measured_angle,
            "original_waiting_world_se3": (None if policy.waiting_world is None
                                           else policy.waiting_world.homogeneous.tolist()),
            "carrier_positions": dict(policy.carrier_positions),
            "release_drive_ready": policy.release_drive_ready,
            "release_unloading": policy.release_unloading,
            "release_reserve_opening": policy._release_reserve_opening,
            "release_reserve_pending": policy._release_reserve_pending,
            "release_clearance_opening": policy.release_clearance_opening,
            "raw_partial_release_clear": policy.raw_partial_release_clear,
            "withdrawal_strategy": policy.withdrawal_strategy,
            "wholebody_withdrawal_certified": policy.wholebody_withdrawal_certified,
            "release_handle_clearance_m": policy.handle_clearance,
            "release_other_clearance_m": policy.release_clearance,
            "release_progress_time_s": policy.release.progress_time,
            "release_progress_positions": dict(policy.release._progress_positions),
            "release_joint_targets": dict(policy.release_targets),
            "release_unload_progress_time_s": policy._release_unload_progress_time,
            "release_unload_goal_world_se3": (None if policy._release_unload_goal_world is None
                                            else policy._release_unload_goal_world.homogeneous.tolist()),
            "secondary_goal_world": (None if secondary is None else {
                "position": list(secondary.position), "quaternion": list(secondary.quaternion),
            }),
            "obstacles_model": [{"name": item.name, "pose_se3": item.pose.homogeneous.tolist(),
                "linear_velocity": item.linear_velocity.tolist(), "angular_velocity": item.angular_velocity.tolist(),
                "allowed_frames": sorted(item.allowed_frames)} for item in state.obstacles],
            "compound_attempts": deepcopy(policy.compound_attempts),
            "entry_route_proposal": deepcopy(policy.entry_route_proposal),
            "entry_plan_status": policy.plan_status,
            "handoff_policy_wall_s": elapsed_s,
        }
        self._failed_preflight_diagnostics.pop("measured_transfer_hold_failure", None)
        if hold_failure is not None and hold_failure["sim_time_s"] == state.timestamp:
            self._failed_preflight_diagnostics["measured_transfer_hold_failure"] = deepcopy(hold_failure)

    def _captured_model_positions(
        self, state: WholeBodyState,
    ) -> tuple[dict[str, float], dict[str, Any], dict[str, Any]]:
        """Keep the existing numerical admission separate from raw geometry."""
        import numpy as np

        model_positions = dict(state.positions)
        passive_limit_adjustments: dict[str, Any] = {}
        joint_limit_roundoff_adjustments: dict[str, Any] = {}
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq != 1:
                continue
            measured = state.positions[name]
            bounded = float(np.clip(measured, self.robot.model.lowerPositionLimit[joint.idx_q],
                                    self.robot.model.upperPositionLimit[joint.idx_q]))
            if bounded == measured:
                continue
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
            model_positions[name] = bounded
            passive_limit_adjustments[name] = {"measured": measured, "model": bounded}
        return model_positions, passive_limit_adjustments, joint_limit_roundoff_adjustments

    def _nominal_reference(self, q: Any, velocity: Any) -> Any:
        """Freeze one legal numerical prediction without changing raw or drives."""
        import numpy as np
        import pinocchio as pin

        nominal = self.robot.validate_configuration(
            pin.integrate(self.robot.model, q, velocity*self.config.dt),
        ).copy()
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq != 1:
                continue
            value = float(nominal[joint.idx_q])
            bounded = float(np.clip(value, self.robot.model.lowerPositionLimit[joint.idx_q],
                                    self.robot.model.upperPositionLimit[joint.idx_q]))
            roundoff = 32*np.finfo(np.float32).eps*max(1., abs(bounded))
            if abs(value-bounded) > roundoff:
                raise RuntimeError(f"wholebody nominal reference exceeds {name!r} model limits beyond roundoff")
            nominal[joint.idx_q] = bounded
        return nominal

    def _remember_prepared_command(self, state: WholeBodyState, command: WholeBodyCommand,
                                   candidate_q: Any, reference_q: Any, previous_q: Any,
                                   obstacles: Any, held: Mapping[str, float]) -> None:
        if not self.serial_handoff or command.done:
            return
        import numpy as np

        from .timed_joint_path import TimedJointPath

        policy = copy(self.handoff)
        policy.release = copy(policy.release)
        policy.release._progress_positions = dict(policy.release._progress_positions)
        policy._release_clearance_opening_positions = (
            None if policy._release_clearance_opening_positions is None
            else dict(policy._release_clearance_opening_positions)
        )
        policy.carrier_positions = dict(policy.carrier_positions)
        policy.held_positions = dict(policy.held_positions)
        policy.frame_targets = {name: pose.copy() for name, pose in policy.frame_targets.items()}
        policy._parking_window_poses = (
            None if policy._parking_window_poses is None
            else {name: pose.copy() for name, pose in policy._parking_window_poses.items()}
        )
        policy._parking_reference_world = (
            None if policy._parking_reference_world is None
            else {name: pose.copy() for name, pose in policy._parking_reference_world.items()}
        )
        policy.waypoints = [{name: pose.copy() for name, pose in goal.items()} for goal in policy.waypoints]
        policy.hold = None if policy.hold is None else policy.hold.copy()
        policy.withdrawal = None if policy.withdrawal is None else policy.withdrawal.copy()
        policy.entry_route = None if policy.entry_route is None else tuple(pose.copy() for pose in policy.entry_route)
        for name in ("waiting_world", "entry_waiting_world", "transfer_reference_world",
                     "_release_unload_start_world", "_release_unload_goal_world",
                     "_parking_goal_world", "_parking_anchor_world"):
            pose = getattr(policy, name)
            setattr(policy, name, None if pose is None else pose.copy())
        policy.region_point = policy.region_point.copy()
        policy.reference_world = state.world_from_model.copy()
        hinge = state.world_from_model.inverse()*state.hinge_pose
        point = state.world_from_model.actInv(policy.region_point)
        axis = state.world_from_model.rotation.T@state.hinge_axis
        radius = max(self.config.alignment_tolerance_m, float(np.linalg.norm(np.cross(axis, point-hinge.translation))))
        room = min(self.config.alignment_tolerance_rad, self.config.alignment_tolerance_m/radius)
        baseline = (policy._release_unload_progress_time if policy.release_unloading else policy.release.progress_time
                    ) if policy.phase == "release" else policy.last_progress
        deadline = (None if baseline is None or policy.phase == "finish"
                    else baseline+max(5., 100*self.config.dt))
        if self._entry_transaction is not None:
            deadline = self._entry_transaction.policy_checkpoint.deadline_s
        path = policy.transfer_path
        tracking_deadline = (path._waiting_since+path._tracking_timeout
                             if isinstance(path, TimedJointPath) and path._waiting_since is not None else None)
        positions = (self._command_positions(candidate_q, state), self._command_positions(reference_q, state),
                     self._command_positions(previous_q, state))
        self.diagnostics.update({
            "prepared_candidate_model_positions": dict(positions[0]),
            "prepared_nominal_model_positions": dict(positions[1]),
            "prepared_previous_model_positions": dict(positions[2]),
            "prepared_world_from_model_se3": state.world_from_model.homogeneous.tolist(),
        })
        self._prepared_command = _PreparedDoorCommand(
            command, positions,
            policy, state.timestamp, state.measured_angle, room,
            {item.name: frozenset(item.allowed_frames) for item in obstacles}, tuple(held),
            tuple(name for name in self._held_positions if name in held), self._contact_witness.pairs,
            deadline, tracking_deadline, dict(self.diagnostics),
            self._entry_transaction,
        )

    def _prepared_revalidation_positions(self) -> tuple[dict[str, float], dict[str, float], dict[str, float]] | None:
        """Expose detached C0 mappings for the host's physical-coordinate freeze."""
        prepared = self._prepared_command
        if prepared is None:
            return None
        return dict(prepared.positions[0]), dict(prepared.positions[1]), dict(prepared.positions[2])

    def _restore_deferred_entry_command(
        self, deferred: _DeferredDoorEntryCommand, state: WholeBodyState,
        previous_positions: Mapping[str, float],
    ) -> None:
        """Restore one zero-applied transaction after the host verified its ACK."""
        import numpy as np
        import pinocchio as pin

        prepared, transaction = self._prepared_command, deferred.transaction
        if (self.closed or prepared is None or prepared.entry_transaction is not transaction
                or self._entry_transaction is not transaction or self.handoff.phase != "enter"
                or self.handoff.transfer_path is not transaction.path
                or self._transfer_tracker is not transaction.tracker):
            raise RuntimeError("deferred entry command lost its original transaction")
        if state.timestamp != deferred.timestamp or state.timestamp > deferred.phase_deadline_s:
            raise RuntimeError("deferred entry command exceeded its original observation or deadline")
        if (set(previous_positions) != set(self.robot.independent)
                or any(not math.isfinite(value) for value in previous_positions.values())):
            raise ValueError("deferred entry requires complete finite previous applied coordinates")
        raw = self.robot.configuration(state.positions)
        try:
            model, _, _ = self._captured_model_positions(state)
            positions = dict(previous_positions)
            positions.update({name: model[name] for name in prepared.inactive_names})
            previous = self.robot.configuration(positions)
            tracking = pin.difference(self.robot.model, self.robot.configuration(model), previous)
            for name in self._held_positions:
                joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                tracking[joint.idx_v:joint.idx_v+joint.nv] = 0.
            if not np.isfinite(tracking).all() or np.max(np.abs(tracking)) > self.config.max_tracking_error_si:
                raise RuntimeError("deferred entry previous applied drive exceeds its tracking bound")
            policy = copy(prepared.policy)
            policy._release_search_positions = dict(state.positions)
            policy._rebase(state.world_from_model)
            hinge = state.world_from_model.inverse()*state.hinge_pose
            axis = state.world_from_model.rotation.T@state.hinge_axis
            obstacles = policy._without_grasp(tuple(
                replace(item, allowed_frames=prepared.permissions.get(item.name, frozenset()))
                for item in state.obstacles
            ))
            policy.check_transfer_command(
                state, raw, previous, hinge, axis, obstacles,
                reference_q=transaction.tracker_checkpoint.reference_q, previous_command_q=previous,
            )
            policy._check_parked_tool(state, hinge, axis, obstacles, measured_positions=state.positions)
            policy._check_parked_tool(state, hinge, axis, obstacles, measured_positions=positions)
            self.handoff._restore_unapplied_entry_command(transaction.policy_checkpoint, state.timestamp)
            transaction.tracker._restore_unapplied_command(transaction.tracker_checkpoint)
            self.command_q = previous.copy()
            self._prepared_command = self._entry_transaction = None
            self.diagnostics = {
                **deepcopy(deferred.diagnostics), "entry_cursor_restored": True,
                "timed_path_sample": transaction.path.index,
                "recovery_reference_model_positions": self._command_positions(
                    transaction.tracker_checkpoint.reference_q, state,
                ),
            }
        finally:
            self.robot.update(raw)

    def _acknowledge_entry_command(self) -> None:
        """Commit only after the host drained a successful all-frames body chunk."""
        transaction = self._entry_transaction
        if transaction is None:
            return
        if self._transfer_tracker is not transaction.tracker or self.handoff.transfer_path is not transaction.path:
            raise RuntimeError("entry acknowledgment changed its control transaction")
        self.handoff._acknowledge_entry_command(transaction.policy_checkpoint)
        transaction.tracker._acknowledge_command_checkpoint(transaction.tracker_checkpoint)
        self._entry_transaction = None

    def _revalidate_prepared_command(
        self, state: WholeBodyState, *, candidate_positions: Mapping[str, float],
        reference_positions: Mapping[str, float], previous_positions: Mapping[str, float],
    ) -> WholeBodyCommand | _DeferredDoorEntryCommand:
        """Check an unapplied retained command under a fresh capture, without stepping.

        The host converts the frozen physical targets into this capture's model
        chart. Only inactive coordinates synchronize to fresh numerical admission;
        all authored active targets and the original task/drive anchors remain.
        """
        import numpy as np
        import pinocchio as pin

        from .cartesian_frame_plan import validate_cartesian_path
        from .grasp_contact import GraspContactWitness
        from .push_region import DoorPushRegion

        prepared = self._prepared_command
        if self.closed or not self.serial_handoff or prepared is None:
            raise RuntimeError("serial command has no retained preparation")
        assert self.motion.handoff is not None
        raw_q = None
        defer_entry = False
        try:
            raw_q = self.robot.configuration(state.positions)
            if (not math.isfinite(state.timestamp) or state.timestamp < prepared.timestamp
                    or not math.isfinite(state.measured_angle)):
                raise ValueError("retained command requires a fresh finite observation")
            if state.timestamp-prepared.timestamp > max(5., 100*self.config.dt):
                raise RuntimeError("retained command exhausted its bounded unapplied interval")
            if prepared.phase_deadline_s is not None and state.timestamp > prepared.phase_deadline_s:
                raise RuntimeError("retained command exceeded its original phase progress deadline")
            if prepared.tracking_deadline_s is not None and state.timestamp >= prepared.tracking_deadline_s:
                raise RuntimeError("retained command exceeded its original path tracking deadline")
            if self.handoff.phase != prepared.policy.phase:
                raise RuntimeError("retained command phase changed")
            model, passive, roundoff = self._captured_model_positions(state)
            mappings = []
            for supplied in (candidate_positions, reference_positions, previous_positions):
                if (set(supplied) != set(self.robot.independent)
                        or any(not math.isfinite(value) for value in supplied.values())):
                    raise ValueError("retained command requires complete finite independent coordinates")
                positions = dict(supplied)
                positions.update({name: model[name] for name in prepared.inactive_names})
                mappings.append(positions)
            candidate, reference, previous = (self.robot.configuration(positions) for positions in mappings)
            model_q = self.robot.configuration(model)
            for target, label in ((previous, "previous drive"), (candidate, "candidate drive")):
                tracking = pin.difference(self.robot.model, model_q, target)
                for name in self._held_positions:
                    tracking[self.robot.model.joints[self.robot.model.getJointId(name)].idx_v] = 0.
                if np.max(np.abs(tracking)) > self.config.max_tracking_error_si:
                    raise RuntimeError(f"retained command {label} tracking error exceeds its configured bound")
            policy = copy(prepared.policy)
            policy.region = DoorPushRegion(self.config.alignment_tolerance_m)
            policy._release_search_positions = dict(state.positions)
            policy._rebase(state.world_from_model)
            policy._check_carrier(state)
            root = state.world_from_model
            hinge, door = root.inverse()*state.hinge_pose, root.inverse()*state.door_pose
            axis = root.rotation.T@state.hinge_axis
            if not np.isclose(np.linalg.norm(axis), 1.):
                raise ValueError("captured door axis must have unit length")
            if len(state.secondary_goals) != len(self.secondary_goals) or self.secondary_goal_index is None:
                raise ValueError("retained command attached pose candidate identity/count changed")
            goal = state.secondary_goals[self.secondary_goal_index]
            qw, qx, qy, qz = goal.quaternion
            normal = (root.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
            panel, = [item for item in state.obstacles if item.name == self.motion.handoff.push_geometry]
            self.robot.update(raw_q)
            selected = prepared.policy.contact_frame
            admitted = prepared.policy.admitted_frames
            _, surface = policy._contact(panel, normal, hinge, axis, policy.direction)
            if (policy.phase in {"contact", "push", "finish"}
                    and (selected not in policy.admitted_frames or not admitted <= policy.admitted_frames)):
                raise RuntimeError("retained command lost its admitted inside contact witness")
            radius = max(self.config.alignment_tolerance_m,
                         float(np.linalg.norm(np.cross(axis, surface-hinge.translation))))
            room = min(prepared.angular_room, self.config.alignment_tolerance_rad,
                       self.config.alignment_tolerance_m/radius)
            if abs(state.measured_angle-prepared.angle) > room:
                raise RuntimeError("retained command door moved beyond its prepared angle budget")
            if (policy.phase != "pull" and policy.certified_angle is not None
                    and abs(state.measured_angle-policy.certified_angle) > room):
                raise RuntimeError("retained command door moved beyond its original certificate")
            if (policy.stationary_angle is not None and policy.phase in {"settle", "release", "withdraw", "enter"}
                    and abs(state.measured_angle-policy.stationary_angle) > room):
                raise RuntimeError("retained command door moved beyond its stationary anchor")
            horizon = max(.2, 2*self.config.dt)
            if policy.phase in {"withdraw", "enter"}:
                horizon = max(horizon, policy.predicted_duration_s)
            angular_speed = float(np.linalg.norm(panel.angular_velocity))
            if not math.isfinite(angular_speed):
                raise ValueError("retained command requires finite captured door velocity")
            if (policy.phase in {"withdraw", "enter"}
                    or (policy.phase == "release" and policy.door_stationary)) and angular_speed*horizon > room:
                raise RuntimeError("retained command fresh door motion exceeds its quiet budget")
            if policy.phase in {"push", "finish"} and policy.direction*(
                self.motion.door.target_angle_rad-state.measured_angle
            ) < -policy.goal_tolerance:
                raise RuntimeError("retained command serial push overshot its door-angle tolerance")
            if policy.phase in {"pull", "settle"}:
                witness = GraspContactWitness(self.robot, self.motion.contact, self.config.alignment_tolerance_m)
                witness.pairs = prepared.grasp_pairs
                contact = witness.observe(state.obstacles)
                current = self.robot.pose(self.motion.ee)
                reference_point = door.act(self.ee_in_door)
                grasp_error = float(np.linalg.norm(current.act(np.array(policy.pull.point))-reference_point))
                if ((contact["established"] and not contact["retained"])
                        or (not contact["established"] and grasp_error > self.config.alignment_tolerance_m)):
                    raise RuntimeError("retained command lost its original grasp")
                if (float(axis@(current.rotation@self.hinge_in_tool))
                        < np.cos(self.config.alignment_tolerance_rad)-1e-12 and not contact["retained"]):
                    raise RuntimeError("retained command door-axis inclination drift exceeded tolerance")
            else:
                grasp_error = prepared.command.grasp_error_m
            obstacles = tuple(replace(item, allowed_frames=prepared.permissions.get(item.name, frozenset()))
                              for item in state.obstacles)
            if policy.primary_cleared:
                obstacles = policy._without_grasp(obstacles)
            held = {name: mappings[0][name] for name in prepared.held_names}
            held.update(policy.carrier_positions)
            # The frozen nominal reference predicts from its C0 legal
            # measurement; its carrier locks are independent of the original
            # physical hold still checked by both outgoing-drive gates below.
            nominal_held = {name: mappings[1][name] for name in prepared.held_names}
            steady = ({policy.push.frame: root.inverse()*policy.waiting_world}
                      if policy.phase in {"pull", "settle", "release", "withdraw"}
                      else {policy.pull.frame: policy.hold})
            nominal_obstacles = (policy._without_grasp(obstacles)
                                 if policy.release_unloading or policy._release_reserve_pending else obstacles)
            if policy.wholebody_withdrawal_certified and policy.phase in {"withdraw", "enter"}:
                failure = policy._transfer_command_failure(
                    state, raw_q, candidate, hinge, axis, obstacles,
                    reference_q=reference, previous_command_q=previous,
                )
                if failure is not None:
                    if (policy.phase == "enter" and prepared.entry_transaction is not None
                            and failure == "serial whole-body transfer command rejected: entry_steady_drive_reserve"):
                        defer_entry = True
                    else:
                        raise RuntimeError(failure)
            elif policy.release_unloading or policy._release_reserve_pending:
                if policy._release_reserve_pending:
                    policy._observe_release_reserve(state, obstacles)
                if policy.release_clearance_opening and not policy._release_unload_goal_reached(
                    state, measured_positions=state.positions,
                ):
                    raise RuntimeError("retained clearance opening lost its original unload goal")
                policy.check_release_unload_command(state, raw_q, reference, candidate, previous, obstacles)
            else:
                from .door_exit_routes import parked_tool_clear

                def parked(q: Any) -> str | None:
                    if not policy.retreat_complete:
                        return None
                    self.robot.update(q)
                    return None if parked_tool_clear(
                        self.robot, policy.pull.frame, policy.pull_body_geometry, self.robot.pose(policy.pull.frame),
                        policy._moving_door(obstacles), hinge, axis,
                        self.motion.door.target_angle_rad-state.measured_angle, self.config.safe_distance,
                        support_direction=policy.withdrawal,
                    ) else "parked_tool_path_uncertified"

                failure = validate_cartesian_path(
                    policy.planner, (raw_q, reference), nominal_obstacles, nominal_held,
                    steady_targets=steady, strict_tool_frames=policy._strict_tool_frames(), state_guard=parked,
                )
                if failure is not None:
                    raise RuntimeError(f"retained command fresh nominal reference rejected: {failure}")
                self.robot.update(raw_q)
                measured = {frame: self.robot.pose(frame) for frame in steady}
                self.robot.update(previous)
                drive_steady = {frame: self.robot.pose(frame)*measured[frame].inverse()*target
                                for frame, target in steady.items()}
                failure = validate_cartesian_path(
                    policy.planner, (previous, candidate), obstacles, held,
                    steady_targets=drive_steady, strict_tool_frames=policy._strict_tool_frames(), state_guard=parked,
                )
                if failure is not None:
                    raise RuntimeError(f"retained command fresh drive increment rejected: {failure}")
                failure = validate_cartesian_path(
                    policy.planner, (raw_q, candidate), obstacles, held, steady_targets={},
                    strict_tool_frames=policy._strict_tool_frames(), state_guard=parked,
                )
                if failure is not None:
                    raise RuntimeError(f"retained command fresh absolute geometry rejected: {failure}")
            if policy.retreat_complete:
                policy._check_parked_tool(state, hinge, axis, obstacles, measured_positions=state.positions)
                positions = dict(mappings[0])
                positions.update({name: state.positions[name] for name in self._passive_joints})
                policy._check_parked_tool(state, hinge, axis, obstacles, measured_positions=positions)
            if defer_entry:
                transaction = prepared.entry_transaction
                assert transaction is not None
                if transaction is not self._entry_transaction:
                    raise RuntimeError("retained entry command lost its unapplied transaction")
                # The soft result is emitted only after every original C1
                # guard, including the raw/passive parking checks, succeeded.
                return _DeferredDoorEntryCommand(
                    state.timestamp, transaction.policy_checkpoint.deadline_s, prepared.tracking_deadline_s,
                    transaction, {
                        "serial_entry_command_deferred": True, "sim_time_s": state.timestamp,
                        "handoff_phase": policy.phase, "reason": "entry_steady_drive_reserve",
                        "raw_model_positions": dict(state.positions), "numerical_model_positions": dict(model),
                        "previous_applied_model_positions": dict(mappings[2]),
                        "pending_candidate_model_positions": dict(mappings[0]),
                        "pending_reference_model_positions": dict(mappings[1]),
                        "world_from_model_se3": root.homogeneous.tolist(),
                        "original_left_hold_world_se3": (root*policy.hold).homogeneous.tolist(),
                        "phase_deadline_s": transaction.policy_checkpoint.deadline_s,
                    },
                )
            self.command_q = candidate.copy()
            interval = state.timestamp-prepared.timestamp
            self.diagnostics = {**prepared.diagnostics, "sim_time_s": state.timestamp,
                                "prepared_command_source_sim_time_s": prepared.timestamp,
                                "prepared_command_revalidated": True,
                                "capture_interval_s": interval,
                                "measured_angle_rate_rad_s": (
                                    None if interval <= 0 else (state.measured_angle-prepared.angle)/interval),
                                "passive_limit_adjustments": passive,
                                "joint_limit_roundoff_adjustments": roundoff,
                                "door_angular_speed_rad_s": angular_speed,
                                "release_joint_positions": {
                                    name: state.positions[name] for name in policy.pull.open_joints},
                                "minimum_distance_source_sim_time_s": prepared.timestamp}
            self.diagnostics.update({
                "validated_candidate_model_positions": self._command_positions(candidate, state),
                "validated_world_from_model_se3": state.world_from_model.homogeneous.tolist(),
            })
            return replace(prepared.command, positions=self._command_positions(candidate, state),
                           measured_angle=state.measured_angle, grasp_error_m=grasp_error)
        except BaseException:
            self._prepared_command = None
            raise
        finally:
            if raw_q is not None:
                self.robot.update(raw_q)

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
        model_positions, passive_limit_adjustments, joint_limit_roundoff_adjustments = (
            self._captured_model_positions(state)
        )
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
        if self.serial_handoff and self.command_q is None:
            raise RuntimeError("serial release requires the previous issued command reference")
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
        if self._pull_grasp_lead_active() and self._single_terminal_world is None:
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
            if self.serial_handoff:
                issued_positions = self.robot.positions(self.command_q)
                issued_positions.update({name: model_positions[name]
                                         for name in (*self._passive_joints, *self.handoff.pull.open_joints)})
                try:
                    hold, point_tasks, obstacles = self.handoff.update(
                        policy_state, secondary, current, axis, hinge, delta, measured_positions=state.positions,
                        issued_positions=issued_positions,
                    )
                except _SerialDoorQuietPause:
                    self.diagnostics.update({
                        "handoff_state_pause": True,
                        "handoff_phase": self.handoff.phase,
                        "door_stationary": self.handoff.door_stationary,
                        "door_quiet": self.handoff.door_quiet,
                        "door_quiet_horizon_s": self.handoff.quiet_horizon_s,
                        "door_quiet_speed_limit_rad_s": self.handoff.quiet_speed_limit_rad_s,
                        "control_capture_interval_s": self.handoff.capture_interval_s,
                        "collision_validation": "full_robot_sampled_segment",
                    })
                    raise
                except RuntimeError as error:
                    planned = (self.handoff.planner.planning_runs != planning_runs
                               or self.handoff.plan_attempts != route_attempts
                               or self.handoff._preflight_rejected)
                    self._record_failed_preflight(
                        state, model_positions, issued_positions, hinge, axis, secondary, error,
                        time.perf_counter()-policy_started, planned=planned,
                    )
                    raise
            else:
                hold, point_tasks, obstacles = self.handoff.update(policy_state, secondary, current, axis, hinge, delta)
            self.diagnostics["handoff_policy_wall_s"] = time.perf_counter()-policy_started
            if self.serial_handoff:
                assert self.motion.handoff is not None
                panel, = [item for item in state.obstacles if item.name == self.motion.handoff.push_geometry]
                self.diagnostics.update({
                    "compound_attempts": deepcopy(self.handoff.compound_attempts),
                    "entry_route_proposal": deepcopy(self.handoff.entry_route_proposal),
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
                self.handoff.note_planning_capture_held(state.timestamp)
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
                self.diagnostics["withdrawal_strategy"] = self.handoff.withdrawal_strategy
                self.diagnostics["wholebody_withdrawal_certified"] = self.handoff.wholebody_withdrawal_certified
                self.diagnostics["release_drive_ready"] = self.handoff.release_drive_ready
                self.diagnostics["release_unloading"] = self.handoff.release_unloading
                self.diagnostics["release_reserve_opening"] = self.handoff._release_reserve_opening
                self.diagnostics["release_reserve_pending"] = self.handoff._release_reserve_pending
                self.diagnostics["release_clearance_opening"] = self.handoff.release_clearance_opening
                self.diagnostics["raw_partial_release_clear"] = self.handoff.raw_partial_release_clear
                self.diagnostics["withdrawal_vector_model_m"] = (
                    None if self.handoff.withdrawal is None else self.handoff.withdrawal.tolist()
                )
                self.diagnostics["release_unload_start_world_se3"] = (
                    None if self.handoff._release_unload_start_world is None
                    else self.handoff._release_unload_start_world.homogeneous.tolist()
                )
                self.diagnostics["release_unload_goal_world_se3"] = (
                    None if self.handoff._release_unload_goal_world is None
                    else self.handoff._release_unload_goal_world.homogeneous.tolist()
                )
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
            if self.serial_handoff and self.handoff.phase in {"settle", "release", "withdraw", "enter"}:
                held_targets.update(self.handoff.carrier_positions)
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
            previous_command_q = self.command_q.copy()
            prepared_reference_q = q.copy() if next_q is None else next_q.copy()
            nominal_q = None
            if self.handoff.wholebody_withdrawal_certified:
                nominal_q = path.current_q if next_q is None else next_q.copy()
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
                command_guard = None
                guard_attempts: list[dict[str, Any]] = []
                if self.handoff.wholebody_withdrawal_certified and not self.handoff.carrier_positions:
                    raw_transfer_q = self.robot.configuration(state.positions)
                    nominal_transfer_q = next_q.copy()

                    def command_guard(candidate_q: Any) -> str | None:
                        attempt = {
                            "candidate_model_positions": self._command_positions(candidate_q, state),
                            "candidate_model_q": candidate_q.tolist(),
                            "reason": None, "returned": False,
                        }
                        guard_attempts.append(attempt)
                        failure: str | None = self.handoff._transfer_command_failure(
                            state, raw_transfer_q, candidate_q, hinge, axis, obstacles,
                            reference_q=nominal_transfer_q, previous_command_q=previous_command_q,
                        )
                        attempt.update(reason=failure, returned=True)
                        return failure

                feedback_started = time.perf_counter()
                if (self.handoff.phase == "enter" and self.handoff.wholebody_withdrawal_certified
                        and self.handoff._entry_command_checkpoint is not None):
                    policy_checkpoint = self.handoff._entry_command_checkpoint
                    previous_snapshot = previous_command_q.copy()
                    previous_snapshot.setflags(write=False)
                    self._entry_transaction = _EntryCommandTransaction(
                        policy_checkpoint, self._transfer_tracker._command_checkpoint(),
                        self._transfer_tracker, path, previous_snapshot,
                    )
                try:
                    next_q = self._transfer_tracker.step(
                        next_q, q, {name: model_positions[name] for name in held_targets},
                        self.handoff.planner, obstacles, command_guard=command_guard,
                    )
                except RuntimeError as error:
                    self._record_failed_preflight(
                        state, model_positions, issued_positions, hinge, axis, secondary, error,
                        self.diagnostics["handoff_policy_wall_s"], planned=False,
                    )
                    assert self._failed_preflight_diagnostics is not None
                    self._failed_preflight_diagnostics.update({
                        "serial_policy_failed": False, "serial_feedback_failed": True,
                        "feedback_nominal_model_positions": self._command_positions(next_q, state),
                        "feedback_previous_model_positions": self._command_positions(previous_command_q, state),
                        "feedback_guard_attempts": deepcopy(guard_attempts),
                        "feedback_final_guard_candidate_model_positions": (
                            None if not guard_attempts else deepcopy(guard_attempts[-1]["candidate_model_positions"])
                        ),
                        "feedback_command_wall_s": time.perf_counter()-feedback_started,
                        "timed_path_sample": path.index, "timed_path_samples": path.sample_count,
                    })
                    raise
                self.diagnostics.update({
                    "feedback_command_error_si": self._transfer_tracker.last_command_error_si,
                    "feedback_velocity_scale": self._transfer_tracker.last_velocity_scale,
                    "feedback_tracking_scale": self._transfer_tracker.last_tracking_scale,
                    "feedback_reference_error_m": self._transfer_tracker.last_tracking_error_m,
                })
            if self.handoff.carrier_positions:
                # Feedback synchronizes inactive coordinates to raw measured
                # geometry. Restore only the captured near-field carrier drive
                # reference, then check the complete measured recovery segment.
                positions = self.robot.positions(next_q)
                positions.update(self.handoff.carrier_positions)
                next_q = self.robot.configuration(positions)
            # All timed stages retain the raw measured geometry check. Entry
            # may move the carrier; clipping passive/limit-roundoff coordinates
            # for the numerical model must not hide their physical geometry.
            held = {name: model_positions[name] for name in held_targets}
            held.update(self.handoff.carrier_positions)
            raw_q = self.robot.configuration(state.positions)
            failure = self.handoff.planner.validate_segment(raw_q, next_q, obstacles, held, measured_start=True)
            if failure is not None:
                label = "carrier hold" if self.handoff.carrier_positions else "raw measured command"
                raise RuntimeError(f"timed transfer {label} rejected: {failure}")
            self.handoff.check_transfer_command(
                state, raw_q, next_q, hinge, axis, obstacles, reference_q=nominal_q,
                previous_command_q=previous_command_q if nominal_q is not None else None,
            )
            self._check_serial_parked_command(state, next_q, hinge, axis, obstacles, q)
            self.command_q = next_q.copy()
            self._using_transfer_path = True
            self.diagnostics.update({
                "timed_path_sample": path.index,
                "timed_path_samples": path.sample_count,
                "timed_path_tracking_error_m": path.last_tracking_error_m,
                "collision_validation": "full_robot_sampled_segment",
            })
            command = WholeBodyCommand(
                self._command_positions(next_q, state), False, state.measured_angle, float("inf"),
                grasp_error, secondary_error, self.secondary_goal_index, self.handoff.stage,
            )
            self._remember_prepared_command(state, command, next_q, prepared_reference_q, previous_command_q,
                                            obstacles, held)
            return command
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
        recovery_obstacles = tuple(obstacles)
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
        numerical_holds = dict(held_targets)
        if self.serial_handoff and self.handoff.carrier_positions:
            # Numerical locks predict no carrier motion from this legal
            # measurement. The independent physical assembly below keeps the
            # original carrier reference, rather than asking the QP to restore
            # it in one step through its gradual joint-limit approach envelope.
            numerical_holds.update({name: model_positions[name] for name in self.handoff.carrier_positions})
        result = self.solver.step(
            WholeBodyProblem(
                q=q,
                target=None,
                frame_targets=frame_targets,
                obstacles=obstacles,
                point_tasks=point_tasks,
                joint_targets=joint_targets,
                held_positions=numerical_holds,
            )
        )
        if result.velocity is None:
            raise RuntimeError(f"wholebody QP rejected: {result.status}; closest pair={result.closest_pair}")
        nominal_reference_q = (self._nominal_reference(q, result.velocity) if self.serial_handoff else
                               pin.integrate(self.robot.model, q, result.velocity*self.config.dt))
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
            independently_updated = independently_updated or (
                self.serial_handoff and self.handoff.phase in {"settle", "release", "withdraw", "enter"}
                and name in self.handoff.carrier_positions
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
        if self.serial_handoff:
            # The QP predicts from measured q while the drive reference may
            # retain load-supporting offsets. Validate the assembled command's
            # complete raw measured recovery against the captured scene even
            # after helper entry has released the shared carrier hold.
            raw_q = self.robot.configuration(state.positions)
            # An inactive axis retains its assembled drive reference, which
            # may include preload. Check that reference rather than silently
            # replacing it with the QP's measured zero-velocity coordinate.
            commanded = self.robot.positions(next_q)
            held = {name: commanded[name] for name in held_targets}
            held.update(self.handoff.carrier_positions)
            failure = self.handoff.planner.validate_segment(
                raw_q, next_q, recovery_obstacles, held, measured_start=True,
            )
            if failure is not None:
                label = "carrier command recovery" if self.handoff.carrier_positions else "raw measured command"
                raise RuntimeError(f"serial {label} rejected: {failure}")
            self.handoff.check_release_unload_command(
                state, raw_q, nominal_reference_q,
                next_q, self.command_q, recovery_obstacles,
            )
        self._check_serial_parked_command(state, next_q, hinge, axis, recovery_obstacles, q)
        previous_command_q = self.command_q.copy()
        self.command_q = next_q
        command_data = self.robot.model.createData()
        pin.framesForwardKinematics(self.robot.model, command_data, next_q)
        command_tip = command_data.oMf[self.robot.model.getFrameId(self.motion.ee)].act(local_tip)
        self.diagnostics["command_tracking_door_xyz_m"] = (door.rotation.T @ (command_tip - current_tip)).tolist()
        command = WholeBodyCommand(
            self._command_positions(next_q, state),
            False,
            state.measured_angle,
            result.minimum_distance,
            grasp_error,
            secondary_error,
            self.secondary_goal_index,
            ("push" if pushing else "pull") if self.handoff is None else self.handoff.stage,
        )
        self._remember_prepared_command(
            state, command, next_q, nominal_reference_q,
            previous_command_q, recovery_obstacles, held_targets,
        )
        return command

    def admit_physical_release(self, state: WholeBodyState, scene_catalog: Any,
                               requested: dict[str, float], duration_s: float) -> dict[str, float]:
        """Recheck opening at the physical subtransaction's own complete capture.

        Arm correction has already applied. Only this fresh robot/door/geometry
        state may authorize a jaw step; rejection replaces the outward reference
        with actual measured holds, including every declared jaw axis.
        """
        from itertools import product

        import numpy as np

        from .release_opening import ReleaseOpening

        if not self.serial_handoff or self.handoff is None:
            raise ValueError("physical release admission requires serial handoff")
        assert self.motion.handoff is not None
        policy = self.handoff
        if set(requested) != set(policy.pull.open_joints):
            raise ValueError("physical release must capture every declared jaw axis")
        holds = {name: float(state.positions[name]) for name in requested}
        self.diagnostics["release_opening_status"] = "captured_hold"
        self.diagnostics["release_opening_model_intervals"] = 0
        self.diagnostics["release_opening_refinement_count"] = 0
        clearance_opening = policy.release_unloading and policy.release_clearance_opening
        reserve_opening = (policy._release_reserve_pending and policy._release_reserve_opening
                           and not policy.release_unloading)
        strict_opening = clearance_opening or reserve_opening
        if (policy.primary_cleared or policy.phase != "release"
                or not policy.door_stationary or (policy.release_unloading and not clearance_opening)
                or (policy._release_reserve_pending and not reserve_opening)):
            return holds
        panel, = [item for item in state.obstacles if item.name == self.motion.handoff.push_geometry]
        panel.shape.computeLocalAABB()
        box = panel.shape.aabb_local
        hinge = state.world_from_model.inverse()*state.hinge_pose
        axis = state.world_from_model.rotation.T@state.hinge_axis
        radius = max(self.config.alignment_tolerance_m, max(
            float(np.linalg.norm(np.cross(axis, panel.pose.act(np.array(point))-hinge.translation)))
            for point in product(*zip(box.min_, box.max_, strict=True))
        ))
        angular_room = min(self.config.alignment_tolerance_rad, self.config.alignment_tolerance_m/radius)
        if (policy.certified_angle is None
                or abs(state.measured_angle-policy.certified_angle) > angular_room):
            self.diagnostics["release_opening_status"] = "door_drift"
            return holds
        if np.linalg.norm(panel.angular_velocity)*max(.2, 2*self.config.dt) > angular_room:
            self.diagnostics["release_opening_status"] = "fresh_door_motion"
            return holds
        if strict_opening:
            import pinocchio as pin

            from .cartesian_frame_plan import validate_cartesian_path

            if not math.isfinite(state.timestamp):
                raise ValueError("clearance opening requires a finite captured timestamp")
            progress_time = (policy._release_unload_progress_time
                             if clearance_opening else policy.release.progress_time)
            if (progress_time is None or state.timestamp < progress_time
                    or state.timestamp-progress_time > max(5., 100*self.config.dt)
                    or (clearance_opening
                        and not policy._release_unload_goal_reached(state, measured_positions=state.positions))):
                self.diagnostics["release_opening_status"] = "unload_goal_or_deadline"
                return holds
            raw_q = self.robot.configuration(state.positions)
            try:
                self.robot.update(raw_q)
                actual = state.world_from_model*self.robot.pose(policy.push.frame)
                if (np.linalg.norm(actual.translation-policy.waiting_world.translation)
                        > self.config.alignment_tolerance_m or np.linalg.norm(pin.log3(
                            policy.waiting_world.rotation.T@actual.rotation,
                        )) > self.config.alignment_tolerance_rad):
                    self.diagnostics["release_opening_status"] = "waiting_hold_drift"
                    return holds
                if reserve_opening:
                    actual = state.world_from_model*self.robot.pose(policy.pull.frame)
                    hold = None if policy.hold is None else policy.reference_world*policy.hold
                    if (hold is None
                            or np.linalg.norm(actual.translation-hold.translation)
                            > self.config.alignment_tolerance_m
                            or np.linalg.norm(pin.log3(hold.rotation.T@actual.rotation))
                            > self.config.alignment_tolerance_rad):
                        self.diagnostics["release_opening_status"] = "reserve_hold_drift"
                        return holds
                for name, value in policy.carrier_positions.items():
                    joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                    delta = state.positions[name]-value
                    if joint.nq == 2:
                        delta = math.atan2(math.sin(delta), math.cos(delta))
                    bound = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                             else self.config.alignment_tolerance_rad)
                    if not math.isfinite(delta) or abs(delta) > bound:
                        self.diagnostics["release_opening_status"] = "carrier_hold_drift"
                        return holds
                clean = policy._without_grasp(state.obstacles)
                model, _, _ = self._captured_model_positions(state)
                model_q = self.robot.configuration(model)
                failure = validate_cartesian_path(
                    policy.planner, (raw_q, model_q), clean, {}, steady_targets={},
                    strict_tool_frames=policy._strict_tool_frames(),
                )
                if failure is not None:
                    self.diagnostics["release_opening_status"] = "raw_clearance_lost"
                    return holds
                raw_reserve_ready = False
                if reserve_opening:
                    handle_gaps, other_gaps, _, _, _ = policy.release._measure_clearance(
                        state.positions, state.obstacles,
                    )
                    required = self.config.safe_distance+self.config.alignment_tolerance_m
                    raw_reserve_ready = bool(min(handle_gaps) >= required
                                             and (not other_gaps or min(other_gaps) >= required))
                driver = self._command_positions(self.command_q, state)
                driver.update({name: model[name] for name in self._held_positions})
                issued = self.robot.configuration(driver)
                tracking = pin.difference(self.robot.model, model_q, issued)
                for name in self._held_positions:
                    tracking[self.robot.model.joints[self.robot.model.getJointId(name)].idx_v] = 0.
                if np.max(np.abs(tracking)) > self.config.max_tracking_error_si:
                    self.diagnostics["release_opening_status"] = "drive_tracking_lost"
                    return holds
                failure = validate_cartesian_path(
                    policy.planner, (raw_q, issued), clean, {}, steady_targets={},
                    strict_tool_frames=policy._strict_tool_frames(),
                )
                if failure is None:
                    if policy._issued_release_handle_ready(issued, state.obstacles):
                        self.diagnostics["release_opening_status"] = "drive_already_clear"
                        return holds
                elif validate_cartesian_path(
                    policy.planner, (raw_q, issued), state.obstacles, {}, steady_targets={},
                    strict_tool_frames=policy._strict_tool_frames(),
                ) is not None:
                    self.diagnostics["release_opening_status"] = "drive_reference_invalid"
                    return holds
                if raw_reserve_ready:
                    self.diagnostics["release_opening_status"] = "raw_reserve_already_clear"
                    return holds
            finally:
                self.robot.update(raw_q)
        targets = {}
        for name, value in requested.items():
            current = holds[name]
            direction = policy.release._directions[name]
            remaining = direction*(min(value, policy.pull.open_joints[name]) - current) if direction > 0 else (
                direction*(max(value, policy.pull.open_joints[name])-current))
            if remaining > 1e-9:
                # Keep each physical linkage increment small even while grasp
                # contact remains. Opening can move a loaded door before the
                # next capture; the complete closure/sweep proof and original
                # door-angle budget still decide admission and continuation.
                increment = min(policy.release._physical_opening_step(name), remaining)
                targets[name] = current+direction*increment
        if not targets:
            return holds
        if self._release_opening is None:
            self._release_opening = ReleaseOpening(
                self.config, self.robot, policy.pull, self.motion.contact.geometry, scene_catalog,
                self._passive_joints,
            )
        opening = self._release_opening
        closures = tuple(item for item in scene_catalog.point_closures if item.entity_id == opening.owner)
        if closures != opening.closure_signature:
            raise ValueError("captured release point-closure topology changed")
        admitted = (opening.admit(state.positions, targets, state.obstacles, duration_s, retain_grasp_contact=False)
                    if strict_opening else opening.admit(state.positions, targets, state.obstacles, duration_s))
        self.diagnostics.update({
            "release_opening_status": opening.status,
            "release_opening_minimum_clearance_m": opening.minimum_clearance_m,
            "release_opening_model_intervals": opening.sample_count,
            "release_opening_refinement_count": opening.refinement_count,
            "release_opening_duration_s": duration_s,
        })
        if not admitted:
            policy.release.required_other_clearance = self.config.safe_distance+2*self.config.alignment_tolerance_m
            return holds
        policy.release.required_other_clearance = self.config.safe_distance+self.config.alignment_tolerance_m
        if not all(np.isfinite(value) for value in targets.values()):
            raise ValueError("release admission returned a nonfinite opening")
        return {**holds, **targets}

    def _timed_transfer(self, plan: Any) -> Any:
        from .timed_joint_path import TimedJointPath

        if self._transfer_limits is None:
            raise ValueError("serial transfer requires the robot's velocity, acceleration and jerk limits")
        return TimedJointPath(
            self.robot, plan, self._transfer_limits, self.config,
            max_duration_s=self._transfer_duration_budget_s,
        )

    def _check_serial_parked_command(self, state: WholeBodyState, command_q: Any,
                                    hinge: Any, axis: Any, obstacles: Any, model_q: Any) -> None:
        if not self.serial_handoff or not self.handoff.retreat_complete:
            return
        # Inactive closure coordinates remain physical measurements even when
        # a bounded numerical model value was needed by the motion solver.
        positions = self.robot.positions(command_q)
        positions.update({name: state.positions[name] for name in self._passive_joints})
        try:
            self.handoff._check_parked_tool(state, hinge, axis, obstacles, measured_positions=positions)
        finally:
            self.robot.update(model_q)

    def _command_positions(self, q: Any, state: WholeBodyState) -> dict[str, float]:
        positions = self.robot.positions(q)
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq == 2:
                positions[name] += 2*math.pi*round((state.positions[name]-positions[name])/(2*math.pi))
        return {name: positions[name] for name in self.robot.independent}

    def close(self) -> None:
        if self.serial_handoff:
            self.handoff._release_route_proposal_pending = False
        self._prepared_command = None
        self._entry_transaction = None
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
