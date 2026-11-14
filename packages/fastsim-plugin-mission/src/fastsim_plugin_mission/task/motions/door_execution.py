"""Mission-owned door task policy; the numerical backend sees only QP problems."""

from __future__ import annotations

import copy as _basic_copy_module
import copyreg as _basic_copyreg
import inspect as _basic_inspect
import math
import time
from collections.abc import Callable, Mapping
from copy import copy, deepcopy
from dataclasses import dataclass, replace
from types import MappingProxyType, MethodType
from typing import Any

from fastsim_plugin_mission.task.motions.models import RevoluteDoorMotion
from fastsim_plugin_mission.task.unisolver import wholebody as _basic_window_dto
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.core.models import Transform
from fastsim_plugin_mission.task.unisolver.wholebody import (
    WholeBodyCommand,
    WholeBodyProblem,
    WholeBodyReferenceFrame,
    WholeBodyReferenceWindow,
    WholeBodyState,
)

from . import bounded_frame_plan as _basic_frame_plan
from . import door_exit_routes as _basic_exit_routes
from . import feedback_joint_tracker as _basic_window_feedback
from . import reference_window as _basic_window_math
from . import serial_handoff as _basic_window_serial
from . import timed_joint_path as _basic_window_timed
from .serial_handoff import _NominalTransferGuardReceipt, _SerialDoorQuietPause


class DoorRevalidationRequired(Exception):
    """Numerical preflight finished; discard its old control observation."""


@dataclass(frozen=True, slots=True)
class _SingleDoorCommandCheckpoint:
    owner: Any
    values: dict[str, Any]
    velocity: Any


@dataclass(frozen=True, slots=True)
class _EntryCommandTransaction:
    policy_checkpoint: Any
    tracker_checkpoint: Any
    tracker: Any
    path: Any
    previous_command_q: Any


@dataclass(frozen=True, slots=True)
class _ReferenceWindowTransaction:
    policy: Any
    path: Any
    path_preview: Any
    tracker: Any
    tracker_proposal: Any
    previous_command_q: Any
    candidate_q: Any
    reference_q: Any
    window: WholeBodyReferenceWindow
    phase_deadline_s: float


@dataclass(frozen=True, slots=True)
class _DeferredDoorEntryCommand:
    timestamp: float
    phase_deadline_s: float
    tracking_deadline_s: float | None
    transaction: _EntryCommandTransaction | _ReferenceWindowTransaction
    diagnostics: dict[str, Any]
    phase: str = "enter"
    reference_window: WholeBodyReferenceWindow | None = None


@dataclass(frozen=True, slots=True)
class _UnsubmittedDoorEntryCommand(_DeferredDoorEntryCommand):
    """A checked C0 budget rejection has never reached SDK submission."""

    origin: str = "C0"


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


@dataclass(frozen=True, slots=True)
class _DeferredDoorQuietCommand:
    """All retained guards passed except the current door-velocity budget."""

    prepared: _PreparedDoorCommand
    command: WholeBodyCommand
    timestamp: float
    phase_deadline_s: float
    tracking_deadline_s: float | None
    phase: str
    diagnostics: dict[str, Any]


@dataclass(frozen=True, slots=True)
class _ReleaseObservationReference:
    owner: Any
    policy: Any
    timestamp: float
    root: Any
    positions: Mapping[str, float]
    command_q: Any


class _FreshReleaseReferenceStopTargets(dict[str, float]):
    """This fresh budget stop must replace the preceding applied jaw reference."""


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
        from .door_execution_mode import door_execution_config

        config = door_execution_config(config, motion, external_release=external_release)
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
        self._applied_grasp_drive_reference: Any = None
        self._release_observation_reference: Any = None
        self._release_observation_command_q: Any = None
        self._applied_grasp_drive_command_q: Any = None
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
        self._full_terminal_feedback = None
        from .grasp_contact import GraspContactWitness

        self._contact_witness = GraspContactWitness(robot, motion.contact, config.alignment_tolerance_m)
        from .push_contact import PanelPushContact

        self.push_contact = (PanelPushContact(robot, motion.contact, config.alignment_tolerance_m)
                             if motion.contact.mode == "push" else None)
        self._push_retreat: Any = None
        self._held_positions: dict[str, float] = {}
        self._owned_joint_ids: tuple[str, ...] | None = None
        self._captured_hold_sources: Mapping[str, float] = MappingProxyType({})
        self._owned_captured_hold_positions: Mapping[str, float] = MappingProxyType({})
        self._owned_hold_planar_joints: tuple[str, ...] = ()
        self._owned_hold_to_physical: Callable[[Mapping[str, float]], dict[str, float]] | None = None
        self._owned_hold_to_model: Callable[[Mapping[str, float]], dict[str, float]] | None = None
        self._owned_hold_resolved = False
        self._release_opening: Any = None
        self._prepared_command: _PreparedDoorCommand | None = None
        self._entry_transaction: _EntryCommandTransaction | None = None
        self._reference_window_transaction: _ReferenceWindowTransaction | None = None
        self._reference_window_configuration: Any = None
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
        self._entry_reference_period_s: float | None = None
        self._legacy_entry_reference_period_s: float | None = None
        if self.handoff is not None:
            conflict = set(config.held_joints) & set(self.handoff.pull.open_joints)
            if conflict and not external_release:
                raise ValueError(f"handoff targets conflict with configured locks: {sorted(conflict)}")

    def _bind_owned_captured_holds(
        self, *, owned_joint_ids: tuple[str, ...], captured_hold_positions: Mapping[str, float],
        planar_joint_ids: tuple[str, ...] = (),
        to_physical: Callable[[Mapping[str, float]], dict[str, float]] | None = None,
        to_model: Callable[[Mapping[str, float]], dict[str, float]] | None = None,
    ) -> None:
        """Bind this physical SDK grant and its same-C0 Motion configuration once."""
        if (self._owned_joint_ids is not None or self.started_at is not None or self.closed
                or not self.serial_handoff):
            raise RuntimeError("owned captured holds require one idle physical serial Motion")
        names = set(self.robot.independent)
        if (type(owned_joint_ids) is not tuple or not owned_joint_ids
                or len(set(owned_joint_ids)) != len(owned_joint_ids)
                or any(type(name) is not str or name not in names for name in owned_joint_ids)
                or not set(self.motion.free_joints) <= set(owned_joint_ids)):
            raise ValueError("physical serial free joints require the complete exact SDK owned axes")
        if (type(planar_joint_ids) is not tuple or len(planar_joint_ids) not in (0, 3)
                or len(set(planar_joint_ids)) != len(planar_joint_ids)
                or not set(planar_joint_ids) <= names or (to_physical is None) != (to_model is None)
                or (to_physical is not None and (not callable(to_physical) or not callable(to_model)))
                or (planar_joint_ids and (to_physical is None or to_model is None))):
            raise ValueError("captured planar holds require their original physical/model converters")
        if planar_joint_ids:
            from .joint_policy import resolve_joint_policy, solver_joint_masks

            policy = resolve_joint_policy(
                dict.fromkeys(self.robot.independent, 0.), configured_locks=tuple(self.config.held_joints),
                free_joints=self.motion.free_joints, unspecified_joints=self.motion.unspecified_joints,
            )
            # The existing physical/model contract cannot represent a rotated
            # partial XY lock with independent diagonal solver masks.
            anchor = getattr(getattr(to_physical, "__self__", None), "_planar_mapping", None)
            if anchor is not None:
                solver_joint_masks(policy, base_joints=planar_joint_ids, base_yaw=anchor.anchor[2])
        if (set(captured_hold_positions)-names
                or any(isinstance(value, bool) or not isinstance(value, (int, float))
                       or not math.isfinite(value) for value in captured_hold_positions.values())):
            raise ValueError("captured holds require complete finite named Motion latch values")
        self._owned_joint_ids = owned_joint_ids
        self._captured_hold_sources = MappingProxyType(dict(captured_hold_positions))
        self._owned_hold_planar_joints = planar_joint_ids
        self._owned_hold_to_physical, self._owned_hold_to_model = to_physical, to_model

    def _resolve_owned_captured_holds(self, initial: Mapping[str, float]) -> None:
        """Include omission holds, retaining the Host's authoritative same-C0 locks."""
        if self._owned_joint_ids is None:
            return
        if self._owned_hold_resolved or set(self._captured_hold_sources)-self._held_positions.keys():
            raise RuntimeError("owned captured holds lost their original resolved Motion policy")
        self._held_positions.update(self._captured_hold_sources)
        values = {**initial, **self._held_positions}
        opened = set(self.handoff.pull.open_joints) | set(self.handoff.push.open_joints)
        selected = tuple(name for name in self._owned_joint_ids
                         if name in self._held_positions and name not in self._passive_joints and name not in opened)
        physical = (self._owned_hold_to_physical(values)
                    if set(selected).intersection(self._owned_hold_planar_joints)
                    and self._owned_hold_to_physical is not None else values)
        self._owned_captured_hold_positions = MappingProxyType({
            name: physical[name] for name in selected
        })
        self._owned_hold_resolved = True
        self.handoff._bind_owned_captured_holds(
            owned_joint_ids=self._owned_joint_ids, captured_hold_positions=self._held_positions,
            canonicalize_positions=self._canonicalize_owned_captured_holds,
        )

    def _canonicalize_owned_captured_holds(self, positions: Mapping[str, float]) -> dict[str, float]:
        """Canonicalize proposal targets only; raw measured geometry remains independent."""
        values = dict(positions)
        holds = self._owned_captured_hold_positions
        if not holds:
            return values
        if not set(holds).intersection(self._owned_hold_planar_joints):
            values.update(holds)
            return values
        anchor = getattr(getattr(self._owned_hold_to_physical, "__self__", None), "_planar_mapping", None)
        if anchor is not None:
            from .joint_policy import resolve_joint_policy, solver_joint_masks

            policy = resolve_joint_policy(
                values, configured_locks=tuple(self.config.held_joints), free_joints=self.motion.free_joints,
                unspecified_joints=self.motion.unspecified_joints,
            )
            solver_joint_masks(policy, base_joints=self._owned_hold_planar_joints, base_yaw=anchor.anchor[2])
        physical = values if self._owned_hold_to_physical is None else self._owned_hold_to_physical(values)
        physical.update(holds)
        model = physical if self._owned_hold_to_model is None else self._owned_hold_to_model(physical)
        changed = set(holds)
        if changed.intersection(self._owned_hold_planar_joints):
            changed.update(self._owned_hold_planar_joints)
        values.update({name: model[name] for name in changed})
        return values

    def _canonicalize_owned_captured_hold_q(self, q: Any) -> Any:
        if not self._owned_captured_hold_positions:
            return q
        return self.robot.configuration(self._canonicalize_owned_captured_holds(self.robot.positions(q)))

    def _synchronize_unowned_geometry(self, q: Any, measured: Mapping[str, float]) -> Any:
        """Keep uncommanded proposal geometry fresh before its complete guards."""
        if self._owned_joint_ids is None:
            return q
        positions = self.robot.positions(q)
        positions.update({name: measured[name] for name in self._proposal_inactive_names(self.robot.independent)})
        return self.robot.configuration(self._canonicalize_owned_captured_holds(positions))

    def _canonicalize_proposal_holds(
        self, held: Mapping[str, float], measured: Mapping[str, float],
    ) -> dict[str, float]:
        """Normalize completed hold merges before numerical or geometric admission."""
        result = dict(held)
        if self._owned_joint_ids is None:
            return result
        result.update({name: measured[name] for name in self._proposal_inactive_names(result)})
        canonical = self._canonicalize_owned_captured_holds(measured)
        result.update({name: canonical[name] for name in self._owned_captured_hold_positions})
        return result

    def _proposal_inactive_names(self, names: Any) -> tuple[str, ...]:
        return tuple(name for name in names if self._owned_joint_ids is None or name not in self._owned_joint_ids)

    def _owned_hold_authority(self) -> tuple[Any, ...]:
        if self._owned_joint_ids is None:
            return (None,)
        def function(value: Any) -> Any:
            return getattr(value, "__self__", None), getattr(value, "__func__", value)
        tracker = self._transfer_tracker
        tracker_binding = ((self._owned_joint_ids, tuple(sorted(self._owned_captured_hold_positions.items())),
                            function(self._canonicalize_owned_captured_holds)) if tracker is None else (
            getattr(tracker, "_owned_joint_ids", None),
            tuple(sorted(getattr(tracker, "_owned_captured_hold_positions", {}).items())),
            function(getattr(tracker, "_owned_hold_canonicalizer", None)),
        ))
        serial_binding = (getattr(self.handoff, "_owned_joint_ids", None),
                          tuple(sorted(getattr(self.handoff, "_owned_captured_hold_positions", {}).items())),
                          function(getattr(self.handoff, "_owned_hold_canonicalizer", None)))
        return (self._owned_joint_ids, tuple(sorted(self._captured_hold_sources.items())),
                tuple(sorted(self._owned_captured_hold_positions.items())), self._owned_hold_planar_joints,
                self._owned_hold_resolved, function(self._owned_hold_to_physical),
                function(self._owned_hold_to_model), tracker_binding, serial_binding)

    def _owned_hold_basic_authority(self) -> bool:
        """Only the literal scalar path can attest reuse without a chart callback."""
        if self._owned_joint_ids is None:
            return True
        original = dict(_BASIC_EXECUTION_FUNCTIONS)
        callback = getattr(self.handoff, "_owned_hold_canonicalizer", None)
        tracker = self._transfer_tracker
        if tracker is not None:
            tracker_callback = getattr(tracker, "_owned_hold_canonicalizer", None)
            if (getattr(tracker, "_owned_joint_ids", None) != self._owned_joint_ids
                    or type(getattr(tracker, "_owned_captured_hold_positions", None)) is not MappingProxyType
                    or tuple(sorted(tracker._owned_captured_hold_positions.items()))
                    != tuple(sorted(self._owned_captured_hold_positions.items()))
                    or type(tracker_callback) is not MethodType or tracker_callback.__self__ is not self
                    or tracker_callback.__func__ is not original["_canonicalize_owned_captured_holds"]):
                return False
        return bool(
            type(self._owned_joint_ids) is tuple
            and all(type(name) is str for name in self._owned_joint_ids)
            and type(self._owned_captured_hold_positions) is MappingProxyType
            and type(self._captured_hold_sources) is MappingProxyType
            and getattr(self.handoff, "_owned_joint_ids", None) == self._owned_joint_ids
            and type(getattr(self.handoff, "_owned_captured_hold_positions", None)) is MappingProxyType
            and tuple(sorted(self.handoff._owned_captured_hold_positions.items()))
            == tuple(sorted(self._owned_captured_hold_positions.items()))
            and self._owned_hold_resolved
            and not set(self._owned_captured_hold_positions).intersection(self._owned_hold_planar_joints)
            and all(type(name) is str and type(value) in (float, int) and math.isfinite(value)
                    and self.robot.model.joints[self.robot.model.getJointId(name)].nq == 1
                    for name, value in self._owned_captured_hold_positions.items())
            and all(getattr(getattr(self, name), "__func__", None) is function
                    for name, function in _BASIC_EXECUTION_FUNCTIONS)
            and type(callback) is MethodType and callback.__self__ is self
            and callback.__func__ is original["_canonicalize_owned_captured_holds"]
        )

    def _canonicalize_owned_physical_holds(self, positions: Mapping[str, float]) -> dict[str, float]:
        """Preserve the physical latch literal after the model's angular round trip."""
        return {**positions, **self._owned_captured_hold_positions}

    def _pull_grasp_lead_active(self) -> bool:
        return self.single_grasp_tracking or (
            self.serial_handoff and self.handoff is not None and self.handoff.phase == "pull"
        )

    def _opening_reference_cap(
        self, hinge: Any, axis: Any, grasp_point: Any, tool_point: Any, frame: str | None = None
    ) -> float:
        """Pure geometric/joint-rate arc envelope, independent of a control law."""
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
        curvature = math.acos(max(-1., 1.-self.config.alignment_tolerance_m/radius))
        return min(curvature, tangential_speed * self.config.dt / radius)

    def _opening_lookahead(
        self, hinge: Any, axis: Any, grasp_point: Any, tool_point: Any, frame: str | None = None
    ) -> float:
        """Preserve the legacy position-led reference and measured-rate braking."""
        cap = self._opening_reference_cap(hinge, axis, grasp_point, tool_point, frame)
        # Alignment tolerance bounds geometric approximation, not progress.
        # Rigid-grasp tracking uses the Motion's nominal lookahead;
        # the chord sagitta and joint-rate envelope additionally bound it.
        horizon = self.goal.lookahead if self.rigid_grasp_tracking else self.config.alignment_tolerance_rad
        if self.single_grasp_tracking:
            from .grasp_progress import grasp_progress_scale

            scale = grasp_progress_scale(
                self.diagnostics["single_transverse_error_m"],
                self.diagnostics["inclination_error_rad"],
                self.config.alignment_tolerance_m,
                self.config.alignment_tolerance_rad,
                tangential_error_m=self.diagnostics["single_tangential_error_m"],
            )
            self.diagnostics["single_progress_scale"] = scale
            # Slow new arc progress, not the bounded preload supporting the
            # current grasp. Scaling their sum can move the reference behind
            # the measured tool and cancel advancement far from the goal.
            horizon *= scale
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
        return min(horizon, cap)

    def _active_hand_phase_diagnostics(self) -> None:
        if self.motion.active_hand_speed_rad_s is None:
            return
        phase = self.handoff.phase
        self.diagnostics["active_hand_reference"] = {
            "phase": phase,
            "requested_angular_rate_rad_s": self.goal.direction*self.motion.active_hand_speed_rad_s,
            "feedforward_angular_rate_rad_s": 0.,
            "measured_angular_rate_rad_s": self.diagnostics.get("measured_angle_rate_rad_s"),
            "capture_interval_s": self.diagnostics.get("capture_interval_s"),
            "integration_interval_s": self.config.dt,
            "suppression": "pending_numerical_target" if phase in {"pull", "push"} else f"phase_{phase}",
        }

    def _active_hand_targets(
        self, state: WholeBodyState, hinge: Any, axis: Any,
        frame_targets: dict[str, Any], point_tasks: tuple[Any, ...],
    ) -> tuple[dict[str, Any], tuple[Any, ...]]:
        """Add one hinge derivative after policy transitions, at the QP boundary.

        All inputs are already in this capture's frozen model chart. No future
        angle, elapsed planning time or unacknowledged joint state is integrated.
        Geometry and independent command admission continue to use bare SE3s.
        """
        if self.motion.active_hand_speed_rad_s is None:
            return frame_targets, point_tasks
        import numpy as np
        from fastsim_wholebody_qp import PoseTarget

        from .geometric_handoff import smoothstep

        self._active_hand_phase_diagnostics()
        diagnostic = self.diagnostics["active_hand_reference"]
        phase = self.handoff.phase
        if phase not in {"pull", "push"}:
            return frame_targets, point_tasks
        if phase == "pull":
            frame = self.motion.ee
            pose = frame_targets[frame]
            point = pose.translation
            tool_point = self.robot.pose(frame).translation
        else:
            frame = self.handoff.push.frame
            tasks = [task for task in point_tasks if task.frame == frame]
            if len(tasks) != 1:
                raise RuntimeError("active push reference requires exactly one measured contact point target")
            task, = tasks
            point = task.point
            tool_point = self.robot.pose(frame).act(task.local_point)
        envelope = self._opening_reference_cap(hinge, axis, point, tool_point, frame)/self.config.dt
        remaining = self.goal.direction*(self.motion.door.target_angle_rad-state.measured_angle)
        goal_cap = 0. if remaining <= self.goal.tolerance else 4.*remaining
        assert self.started_at is not None
        entered_at = self.started_at if self.handoff.stage_started is None else self.handoff.stage_started
        startup = smoothstep((state.timestamp-entered_at)/1.)
        rate = self.goal.direction*min(self.motion.active_hand_speed_rad_s, envelope, goal_cap)*startup
        omega = axis*rate
        velocity = np.cross(omega, point-hinge.translation)
        diagnostic.update({
            "feedforward_angular_rate_rad_s": rate,
            "geometry_rate_cap_rad_s": envelope,
            "goal_rate_cap_rad_s": goal_cap,
            "startup_scale": startup,
            "phase_entered_sim_time_s": entered_at,
            "frame": frame,
            "point_model_m": point.tolist(),
            "current_point_model_m": tool_point.tolist(),
            "linear_velocity_model_m_s": velocity.tolist(),
            "angular_velocity_model_rad_s": omega.tolist(),
            "suppression": "goal_band" if goal_cap == 0 else "startup" if startup == 0 else None,
        })
        if phase == "pull":
            return {**frame_targets, frame: PoseTarget(pose, np.r_[velocity, omega])}, point_tasks
        return frame_targets, tuple(replace(item, velocity=velocity) if item is task else item
                                    for item in point_tasks)

    def _active_hand_result_diagnostics(self, hinge: Any, axis: Any, velocity: Any) -> None:
        """Distinguish the QP's achieved tangent from its requested derivative."""
        import numpy as np

        reference = self.diagnostics.get("active_hand_reference")
        if reference is None or reference.get("phase") not in {"pull", "push"}:
            return
        point = np.asarray(reference["current_point_model_m"], dtype=float)
        tangent = np.cross(axis, point-hinge.translation)
        squared_radius = float(tangent@tangent)
        frame = self.robot.model.getFrameId(reference["frame"])
        actual = self.robot.point_jacobian(frame, point)@velocity
        requested = reference["feedforward_angular_rate_rad_s"]
        achieved = None if squared_radius <= 1e-24 else float(actual@tangent)/squared_radius
        reference.update({
            "numerical_point_velocity_model_m_s": actual.tolist(),
            "numerical_tangential_angular_rate_rad_s": achieved,
            "numerical_to_requested_rate_ratio": (
                None if achieved is None or abs(requested) <= 1e-12 else achieved/requested
            ),
        })

    def _update_grasp_progress_lead(
        self, hinge: Any, axis: Any, reference_point: Any, current_tip: Any, retained: bool,
    ) -> None:
        """Budget for measured angular grasp deflection without moving its anchor.

        The nominal arc lead can otherwise be consumed almost entirely by the
        supported tool/door offset. An established single grasp may compensate
        within the existing geometric/rate envelope independently of its nominal
        progress speed. Serial pulling retains its nominal-lead allowance.
        Filtering and the final total-reference cap still apply. This is not a
        contact-force estimate.
        """
        import numpy as np

        reference = reference_point-hinge.translation
        actual = current_tip-hinge.translation
        reference -= axis*np.dot(axis, reference)
        actual -= axis*np.dot(axis, actual)
        if min(np.linalg.norm(reference), np.linalg.norm(actual)) <= self.config.alignment_tolerance_m:
            raise RuntimeError("door grasp radius is unresolved at the model alignment precision")
        deflection = math.atan2(float(axis @ np.cross(reference, actual)), float(reference @ actual))
        allowance = 0.
        if retained:
            limit = (self._opening_reference_cap(hinge, axis, reference_point, current_tip)
                     if self.single_grasp_tracking else self.goal.lookahead)
            allowance = min(limit, max(0., self.goal.direction*deflection))
        self._single_compliance_lead += -math.expm1(-4*self.config.dt)*(allowance-self._single_compliance_lead)
        prefix = "single" if self.single_grasp_tracking else "serial_pull"
        self.diagnostics.update({f"{prefix}_grasp_deflection_rad": deflection,
                                 f"{prefix}_compliance_lead_rad": self._single_compliance_lead})

    def _checkpoint_single_command(self) -> _SingleDoorCommandCheckpoint | None:
        if self.closed or not self.single_grasp_tracking or self.solver is None:
            return None
        names = (
            "command_q", "goal", "_last_timestamp", "_last_angle", "_single_angle_bias",
            "_single_compliance_lead", "_single_terminal_world", "_single_terminal_since",
            "_single_terminal_low", "_single_terminal_high", "_single_terminal_samples",
        )
        return _SingleDoorCommandCheckpoint(
            self, {name: copy(getattr(self, name)) for name in names},
            self.solver.checkpoint_command_history(),
        )

    def _restore_single_command(self, checkpoint: _SingleDoorCommandCheckpoint) -> None:
        """Undo an unpublished proposal or a drained, rejected zero-applied command."""
        if checkpoint.owner is not self or self.closed or not self.single_grasp_tracking:
            raise RuntimeError("single door command checkpoint lost its execution owner")
        self.solver.restore_command_history(checkpoint.velocity)
        for name, value in checkpoint.values.items():
            setattr(self, name, copy(value))

    def step(
        self, state: WholeBodyState, *, close_on_done: bool = True,
    ) -> WholeBodyCommand | _UnsubmittedDoorEntryCommand:
        # A pipelined host may need to confirm completion from an observation
        # after its in-flight predecessor has ended. It owns close() in finally
        # and retains the unpublished completion checkpoint until then.
        if self._reference_window_transaction is not None:
            raise RuntimeError("reference window requires its actual application result before stepping")
        if self._entry_transaction is not None:
            raise RuntimeError(
                "entry command requires an applied acknowledgment or zero-applied restoration before stepping",
            )
        self._prepared_command = None
        self._failed_preflight_diagnostics = None
        for name in ("release_observation", "release_observation_waiting", "handoff_state_pause",
                     "prepared_command_source_sim_time_s", "prepared_command_revalidated",
                     "minimum_distance_source_sim_time_s", "validated_candidate_model_positions",
                     "validated_world_from_model_se3", "prepared_candidate_model_positions",
                     "prepared_nominal_model_positions", "prepared_previous_model_positions",
                     "prepared_world_from_model_se3"):
            self.diagnostics.pop(name, None)
        for name in ("transfer_basic_guard_checks", "transfer_basic_guard_reuses", "transfer_basic_scope_enabled",
                     "c1_collision_points"):
            self.diagnostics.pop(name, None)
        scope = None
        try:
            scope = self._basic_segment_scope(state)
            result = self._step(state, **({} if scope is None else {"_segment_check": scope.check}))
        except (DoorRevalidationRequired, _SerialDoorQuietPause):
            # No live numerical step or command integration has occurred.
            # Keep policy evidence, then evaluate it against a fresh capture.
            raise
        except BaseException:
            self.close()
            raise
        finally:
            self._applied_grasp_drive_reference = None
            self._applied_grasp_drive_command_q = None
            self._release_observation_reference = None
            self._release_observation_command_q = None
            if scope is not None:
                self.diagnostics.update({"transfer_basic_guard_checks": scope.checks,
                                         "transfer_basic_guard_reuses": scope.reuses,
                                         "transfer_basic_scope_enabled": scope.trusted})
                scope.close()
        if isinstance(result, _UnsubmittedDoorEntryCommand):
            return result
        if result.done and close_on_done:
            self.close()
        return result

    def _transfer_guard_inputs(
        self, policy: Any, state: WholeBodyState, raw: Any, end: Any, reference: Any, previous: Any,
        hinge: Any, axis: Any, obstacles: Any, model_positions: Any, held_targets: Any, *,
        path: Any, owner: Any, _nominal_only: bool = False, _owned_authority: Any = None,
    ) -> tuple[Any, ...] | None:
        """Snapshot one explicit worker's exact guard inputs; never policy history."""
        import numpy as np

        if _nominal_only:
            canonical = raw.copy()
            for name in policy._body_holds(self.robot.positions(raw)):
                joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                section = slice(joint.idx_q, joint.idx_q+joint.nq)
                canonical[section] = end[section]
            end = canonical
        from .cartesian_frame_plan import validate_cartesian_path
        from .door_exit_routes import parked_tool_clear

        window_withdrawal = bool(
            _nominal_only and policy.phase == "withdraw"
            and self._reference_window_configuration is not None
            and policy._reference_window_configuration is self._reference_window_configuration
            and policy._reference_window_preview is not None
            and policy._reference_window_preview.owner is path
        )
        if ((policy.phase != "enter" and not window_withdrawal) or not policy.wholebody_withdrawal_certified
                or policy.carrier_positions or policy._carrier_measured_positions
                or reference is None or previous is None
                or (_owned_authority is None and not self._owned_hold_basic_authority())):
            return None

        def array(value: Any) -> Any:
            if value is None:
                return None
            values = np.asarray(value)
            return values.shape, values.dtype.str, values.tobytes()

        def pose(value: Any) -> Any:
            return None if value is None else array(value.homogeneous)

        # Shapes are owned immutable captured resources during this
        # synchronous step. FK and native derived AABB caches may change,
        # never their topology. This receipt cannot escape this worker.
        geometries = tuple(
            (item.name, item.geometry, item.parentJoint, item.parentFrame, pose(item.placement))
            for item in self.robot.geometry.geometryObjects
        )
        scene = tuple(
            (id(item), item.name, id(item.shape), pose(item.pose),
             array(item.linear_velocity), array(item.angular_velocity), frozenset(item.allowed_frames))
            for item in obstacles
        )
        config, planner = policy.config, policy.planner
        check = policy._transfer_command_failure

        def function(value: Any) -> Any:
            return getattr(value, "__func__", value), getattr(value, "__self__", None)

        subset = tuple(
            (id(item), item.name, item.geometry, item.parentJoint, item.parentFrame, pose(item.placement))
            for item in policy.pull_body_geometry
        )
        return (
            owner, id(state), state.timestamp, state.measured_angle, tuple(sorted(state.positions.items())),
            pose(state.world_from_model), pose(hinge), array(axis),
            array(raw), array(end), array(reference), array(previous),
            id(policy), policy.phase, policy.retreat_complete, policy._parking_pending,
            tuple(sorted(policy.held_positions.items())), tuple(policy.motion.free_joints),
            self._owned_hold_authority() if _owned_authority is None else _owned_authority,
            tuple(sorted((name, model_positions[name]) for name in held_targets)),
            tuple(sorted(policy._body_holds(self.robot.positions(raw)).items())),
            tuple((frame, pose(target))
                  for frame, target in sorted(policy._steady_transfer_targets(state).items())),
            pose(policy.reference_world), array(policy.withdrawal), tuple(policy.swept_obstacle_names),
            policy.motion.door.target_angle_rad, policy._strict_tool_frames(),
            id(config), config.safe_distance, config.alignment_tolerance_m, config.alignment_tolerance_rad,
            tuple(config.held_joints), tuple(config.excluded_frame_pairs),
            id(planner), id(planner.config), planner.max_collision_samples,
            id(self.robot.model), array(self.robot.model.lowerPositionLimit),
            array(self.robot.model.upperPositionLimit), tuple(self.robot.independent),
            id(self.robot.geometry), geometries, scene, function(check),
            tuple(id(item) for item in policy.pull_body_geometry),
            policy.pull.frame, policy.push.frame, planner.collision_joint_step,
            function(policy._transfer_nominal_failure), validate_cartesian_path, parked_tool_clear,
            function(planner.validate_segment), tuple(planner.frames), tuple(planner.self_pairs),
            function(policy._body_holds), function(policy._steady_transfer_targets),
            function(policy._strict_tool_frames), function(policy._moving_door),
            function(policy._entry_full_reference_failure), function(policy._transfer_parked_guard),
            array(policy._entry_full_reference_q), policy._entry_geometry_reference_mode,
            planner.config.safe_distance, planner.config.alignment_tolerance_m,
            planner.config.alignment_tolerance_rad, subset,
        )


    def _c1_guard_owner_authority(
        self, policy: Any, prepared: _PreparedDoorCommand, state: WholeBodyState,
        raw: Any, end: Any, reference: Any, previous: Any, hinge: Any, axis: Any,
        obstacles: Any, model: Any, held: Any, owner: Any,
    ) -> tuple[Any, ...] | None:
        """Admit only the current copied policy, owned facts and original call chain."""
        import numpy as np

        from . import cartesian_frame_plan as cartesian

        if (type(policy) is not _C1_SERIAL_TYPE
                or any(_basic_inspect.getattr_static(_C1_SERIAL_TYPE, name) is not original
                       for name, original in _C1_SERIAL_PROTOCOL)):
            return None
        callback = policy._owned_hold_canonicalizer
        if self._owned_joint_ids is None:
            if (policy._owned_joint_ids is not None
                    or type(policy._owned_captured_hold_positions) is not MappingProxyType
                    or policy._owned_captured_hold_positions or callback is not None):
                return None
            hold_authority: tuple[Any, ...] = (None,)
        else:
            holds = self._owned_captured_hold_positions
            copied_ids, copied_holds = policy._owned_joint_ids, policy._owned_captured_hold_positions
            if (type(self._owned_joint_ids) is not tuple or type(holds) is not MappingProxyType
                    or type(self._captured_hold_sources) is not MappingProxyType or not self._owned_hold_resolved
                    or set(holds).intersection(self._owned_hold_planar_joints)
                    or type(copied_ids) is not tuple or any(type(name) is not str for name in copied_ids)
                    or copied_ids != self._owned_joint_ids or type(copied_holds) is not MappingProxyType
                    or any(type(name) is not str or type(value) not in (float, int) or not math.isfinite(value)
                           for name, value in copied_holds.items())
                    or tuple(sorted(copied_holds.items())) != tuple(sorted(holds.items()))
                    or type(callback) is not MethodType or callback.__self__ is not self
                    or callback.__func__ is not dict(_BASIC_EXECUTION_FUNCTIONS)["_canonicalize_owned_captured_holds"]
                    or any(type(name) is not str or type(value) not in (float, int) or not math.isfinite(value)
                           or self.robot.model.joints[self.robot.model.getJointId(name)].nq != 1
                           for name, value in holds.items())):
                return None
            hold_authority = (self._owned_joint_ids, tuple(sorted(self._captured_hold_sources.items())),
                              tuple(sorted(holds.items())), self._owned_hold_planar_joints,
                              self._owned_hold_resolved, callback.__self__, callback.__func__)
        if (self._prepared_command is not prepared or owner[0] is not prepared or owner[1] is not policy
                or policy is prepared.policy or policy is self.handoff
                or type(self) is not RevoluteDoorExecution or type(policy) is not _C1_SERIAL_TYPE
                or _basic_window_serial.SerialDoorHandoff is not _C1_SERIAL_TYPE
                or not policy._entry_command_transactions or policy.planner.robot is not self.robot
                or any(type(q) is not np.ndarray for q in (raw, end, reference, previous))
                or type(state) is not WholeBodyState or type(obstacles) is not tuple
                or type(policy.held_positions) is not dict or type(policy.config) is not WholeBodyQPConfig
                or any(getattr(module, name) is not original
                       for module, name, original in _BASIC_WINDOW_MODULES
                       if module is _basic_window_dto)
                or any(_basic_inspect.getattr_static(kind, name) is not original
                       for kind, name, original in _BASIC_WINDOW_METHODS if kind is WholeBodyState)
                or any(getattr(getattr(self, name), "__func__", None) is not original
                       for name, original in _C1_CONTEXT_FUNCTIONS)
                or any(getattr(getattr(self, name), "__func__", None) is not original
                       for name, original in _BASIC_EXECUTION_FUNCTIONS)
                or _basic_frame_plan._BasicSegmentScope is not _C1_NATIVE_SCOPE
                or any(getattr(_C1_NATIVE_SCOPE, name) is not original
                       for name, original in _C1_NATIVE_SCOPE_FUNCTIONS)
                or any(getattr(getattr(policy, name), "__func__", None) is not original
                       for name, original in _C1_SERIAL_FUNCTIONS)
                or vars(_basic_window_serial)["partial"] is not _C1_PARTIAL
                or _NominalTransferGuardReceipt is not _C1_RECEIPT
                or _basic_window_serial._NominalTransferGuardReceipt is not _C1_RECEIPT
                or any(_basic_inspect.getattr_static(_C1_RECEIPT, name) is not original
                       for name, original in _C1_RECEIPT_FUNCTIONS)
                or (cartesian.validate_cartesian_path, cartesian._checked_path)
                != cartesian._BASIC_CARTESIAN_FUNCTIONS
                or any(getattr(cartesian, name) is not original
                       for name, original in cartesian._BASIC_CARTESIAN_HELPERS)
                or any(getattr(module, name) is not original
                       for module, name, original in _BASIC_PARKED_FUNCTIONS)):
            return None
        return hold_authority

    def _c1_nominal_guard_inputs(
        self, policy: Any, prepared: _PreparedDoorCommand, state: WholeBodyState,
        raw: Any, end: Any, reference: Any, previous: Any, hinge: Any, axis: Any,
        obstacles: Any, model: Any, held: Any, owner: Any,
    ) -> tuple[Any, ...] | None:
        """Admit native read-only authority for this C1's nominal subcheck only."""
        hold_authority = self._c1_guard_owner_authority(
            policy, prepared, state, raw, end, reference, previous, hinge, axis, obstacles, model, held, owner,
        )
        if hold_authority is None:
            return None
        # Borrow only the existing native/Robot/Planner ownership admission.
        # Never call check(), create a basic PASS, or share a C0 segment scope.
        authority = _C1_NATIVE_SCOPE(policy.planner, state, enabled=True)
        try:
            native = authority._inputs()
        finally:
            authority.close()
        if native is None:
            return None
        obstacle_type, pin, shapes = native[-3:]
        registered = _basic_frame_plan._BASIC_NATIVE_OWNER
        assert registered is not None
        validate = next(original for kind, name, original in registered[4]
                        if kind is obstacle_type and name == "validate")
        if not all(type(item) is obstacle_type and type(item.pose) is pin.SE3 and type(item.shape) in shapes
                   and getattr(item.validate, "__func__", None) is validate for item in obstacles):
            return None
        return self._transfer_guard_inputs(
            policy, state, raw, end, reference, previous, hinge, axis, obstacles, model, held,
            path=policy.transfer_path, owner=(owner, native), _nominal_only=True, _owned_authority=hold_authority,
        )

    def _c1_collision_guard_inputs(
        self, policy: Any, prepared: _PreparedDoorCommand, state: WholeBodyState,
        raw: Any, end: Any, reference: Any, previous: Any, hinge: Any, axis: Any,
        obstacles: Any, model: Any, held: Any, samples: Any, owner: Any, *, native: Any, scope: Any,
    ) -> tuple[Any, ...] | None:
        """Complement this point scope's own native snapshot with fresh C1 facts."""
        import numpy as np

        if (type(samples) is not tuple or not 2 <= len(samples) <= 16
                or any(type(q) is not np.ndarray for _, q in samples)
                or _basic_frame_plan._BasicCollisionPointScope is not _C1_COLLISION_SCOPE
                or any(_basic_inspect.getattr_static(_C1_COLLISION_SCOPE, name) is not original
                       for name, original in _C1_COLLISION_SCOPE_FUNCTIONS)
                or type(scope) is not _C1_COLLISION_SCOPE or scope.planner is not policy.planner
                or scope.state is not state or native is None or scope._native_context_in_progress is not native):
            return None
        authority = self._c1_guard_owner_authority(
            policy, prepared, state, raw, end, reference, previous, hinge, axis, obstacles, model, held, owner,
        )
        if (authority is None or policy.carrier_positions or policy._carrier_measured_positions
                or not policy.wholebody_withdrawal_certified):
            return None
        if (policy.phase not in {"withdraw", "enter"} or self._reference_window_configuration is None
                or policy._reference_window_configuration is not self._reference_window_configuration):
            return None

        def array(q: Any) -> Any:
            if q is None:
                return None
            values = np.asarray(q)
            return values.shape, values.dtype.str, values.tobytes()

        def pose(value: Any) -> Any:
            return None if value is None else array(value.homogeneous)

        config = policy.config
        return (
            owner, id(state), state.timestamp, state.measured_angle, tuple(sorted(state.positions.items())),
            pose(state.world_from_model), pose(hinge), array(axis), authority,
            array(raw), array(end), array(reference), array(previous), tuple(sorted(model.items())),
            tuple(sorted(held.items())), tuple((time_s, array(q)) for time_s, q in samples),
            id(policy), policy.phase, policy.retreat_complete, policy._parking_pending,
            tuple(sorted(policy.held_positions.items())), tuple(policy.motion.free_joints),
            tuple(sorted(policy._body_holds(self.robot.positions(raw)).items())),
            tuple((frame, pose(target)) for frame, target in sorted(policy._steady_transfer_targets(state).items())),
            pose(policy.reference_world), array(policy.withdrawal), tuple(policy.swept_obstacle_names),
            policy.motion.door.target_angle_rad, policy._strict_tool_frames(),
            id(config), config.dt, config.max_tracking_error_si, tuple(config.held_joints),
            tuple(config.excluded_frame_pairs), array(policy._entry_full_reference_q),
            policy._entry_geometry_reference_mode, policy.pull.frame, policy.push.frame,
            tuple((id(item), item.name, item.geometry, item.parentJoint, item.parentFrame, pose(item.placement))
                  for item in policy.pull_body_geometry),
        )

    def _basic_segment_scope(self, state: WholeBodyState) -> Any:
        from . import cartesian_frame_plan as cartesian
        from . import feedback_joint_tracker as feedback
        from . import serial_handoff as serial
        from . import timed_joint_path as timed
        from .bounded_frame_plan import _BasicSegmentScope

        # Planar-held proposals use a live chart conversion and always run all
        # original guards. Literal scalar holds retain the existing scope.
        if not self._owned_hold_basic_authority():
            return None
        if (type(self) is not RevoluteDoorExecution or not self.serial_handoff
                or type(self.handoff) is not serial.SerialDoorHandoff
                or not self.handoff._entry_command_transactions
                or self.handoff.phase != "enter" or not self.handoff.wholebody_withdrawal_certified
                or self.handoff.carrier_positions or self.handoff._carrier_measured_positions
                or type(self.handoff.transfer_path) is not timed.TimedJointPath):
            return None
        policy, path = self.handoff, self.handoff.transfer_path
        hold_authority = self._owned_hold_authority()
        windowed = self._reference_window_configuration is not None
        configurations = path.configurations
        if windowed:
            import numpy as np

            # Timing owns these arrays for its entire active path; this worker
            # only uses original methods that read them. Check that ownership
            # once, then bind the exact currently used targets on each lookup.
            if (type(configurations) is not tuple or not 1 <= len(configurations) <= 4096
                    or any(type(q) is not np.ndarray or q.flags.writeable for q in configurations)):
                return None

        def owner_check() -> bool:
            tracker = self._transfer_tracker
            tracker_known = (self._transfer_tracker_path is not path or tracker is None
                             or (type(tracker) is feedback.FeedbackJointTracker
                                 and (getattr(tracker.step, "__func__", None),
                                      getattr(tracker._step, "__func__", None)) == feedback._BASIC_FEEDBACK_FUNCTIONS))
            return bool(tracker_known and
                self.handoff is policy and policy.phase == "enter" and policy.transfer_path is path
                and self._owned_hold_basic_authority() and self._owned_hold_authority() == hold_authority
                and not policy.carrier_positions and not policy._carrier_measured_positions
                and all(getattr(getattr(policy, name), "__func__", None) is original
                        for name, original in serial._BASIC_SERIAL_FUNCTIONS)
                and (getattr(path.advance, "__func__", None), getattr(path._advance, "__func__", None))
                == timed._BASIC_TIMED_FUNCTIONS
                and (feedback.FeedbackJointTracker.step, feedback.FeedbackJointTracker._step)
                == feedback._BASIC_FEEDBACK_FUNCTIONS
                and (cartesian.validate_cartesian_path, cartesian._checked_path)
                == cartesian._BASIC_CARTESIAN_FUNCTIONS
                and all(getattr(cartesian, name) is original for name, original in cartesian._BASIC_CARTESIAN_HELPERS)
                and all(getattr(module, name) is original for module, name, original in _BASIC_PARKED_FUNCTIONS)
                and all(getattr(getattr(self, name), "__func__", None) is original
                        for name, original in _BASIC_EXECUTION_FUNCTIONS)
                and (not windowed or (
                    _basic_window_authority is _BASIC_WINDOW_AUTHORITY
                    and _basic_window_authority(self, policy, path, tracker, state)
                    and path.configurations is configurations
                ))
            )

        def window_context() -> tuple[Any, ...] | None:
            import numpy as np

            if not owner_check():
                return None
            assert self._transfer_limits is not None

            def array(q: Any) -> Any:
                if q is None:
                    return None
                values = np.asarray(q)
                return values.shape, values.dtype.str, values.tobytes()

            configuration = self._reference_window_configuration
            preview = policy._reference_window_preview
            pending = (None if preview is None else (
                id(preview), id(preview.owner), preview.basis_timestamp_s, preview.duration_s,
                array(preview.start_q), array(preview.target_q), array(preview.full_reference_q),
                preview.index_before, preview.index_after, preview.complete_after,
            ))
            return (
                id(state), state.timestamp, tuple(sorted(state.positions.items())),
                id(configuration), configuration.frame_period_s, configuration.duration_s, configuration.intervals,
                id(self.config), self.config.dt, self.config.max_tracking_error_si,
                tuple((kind, tuple(sorted(values.items()))) for kind, values in sorted(self._transfer_limits.items())),
                id(path), id(configurations), path.sample_count, path.index, path.complete,
                path._dt, path._reference_period_s, path._activation_time_s, path._geometry_step_m,
                array(path.current_q), array(path.full_reference_q),
                array(configurations[min(path.index+1, path.sample_count)]),
                array(policy._entry_full_reference_q), array(policy.transfer_command_q), pending,
                tuple(sorted(policy.held_positions.items())), tuple(policy.motion.free_joints),
                tuple(policy.config.held_joints), policy._entry_geometry_reference_mode,
                self._owned_hold_authority(),
            )
        if not owner_check():
            return None
        return _BasicSegmentScope(policy.planner, state, enabled=True, owner_check=owner_check,
                                  owner_context=window_context if windowed else None)

    def _enable_entry_command_transactions(self) -> None:
        """Opt in only when the physical host owns successful body acknowledgments."""
        self.handoff._enable_entry_command_transactions()
        self.handoff._enable_release_drive_preparation()

    def _enable_reference_windows(self, *, frame_period_s: float, max_window_s: float) -> None:
        """Enable the explicit physical-host, bounded multi-frame contract."""
        from .reference_window import _ReferenceWindowConfiguration

        if (not self.serial_handoff or not self.handoff._entry_command_transactions
                or self.started_at is not None or self._reference_window_configuration is not None):
            raise RuntimeError("reference windows require the idle physical serial host")
        configuration = _ReferenceWindowConfiguration.create(frame_period_s, max_window_s, self.config.dt)
        self._reference_window_configuration = configuration
        self.handoff._reference_window_configuration = configuration

    def _window_samples(self, previous: Any, candidate: Any) -> Any:
        from .reference_window import _interpolate_reference_window

        positions = self.robot.positions(previous)
        candidate_positions = self.robot.positions(candidate)
        positions.update({name: candidate_positions[name] for name in self._proposal_inactive_names(
            self.handoff._body_holds(candidate_positions),
        )})
        previous = self.robot.configuration(positions)
        samples = _interpolate_reference_window(self.robot, previous, candidate, self._reference_window_configuration)
        if not self._owned_captured_hold_positions:
            return samples
        canonical = []
        for index, (time_s, q) in enumerate(samples):
            target = q if index == 0 else self._canonicalize_owned_captured_hold_q(q)
            target.setflags(write=False)
            canonical.append((time_s, target))
        return tuple(canonical)

    def _stage_reference_window(self, state: WholeBodyState, path: Any, checkpoint: Any,
                                previous: Any, candidate: Any, reference: Any) -> WholeBodyReferenceWindow:
        if self._reference_window_transaction is not None:
            raise RuntimeError("reference window already has an unapplied proposal")
        samples = self._window_samples(previous, candidate)
        window = WholeBodyReferenceWindow(
            state.timestamp, tuple(WholeBodyReferenceFrame(time_s, self._command_positions(frame_q, state))
                                   for time_s, frame_q in samples),
        )
        preview = self.handoff._reference_window_preview
        if preview is None or preview.owner is not path:
            raise RuntimeError("reference window lost its path proposal")
        proposal = self._transfer_tracker._stage_reference_window(checkpoint)
        previous_snapshot, candidate_snapshot, reference_snapshot = previous.copy(), candidate.copy(), reference.copy()
        for q in (previous_snapshot, candidate_snapshot, reference_snapshot):
            q.setflags(write=False)
        self._reference_window_transaction = _ReferenceWindowTransaction(
            self.handoff, path, preview, self._transfer_tracker, proposal,
            previous_snapshot, candidate_snapshot, reference_snapshot, window,
            self.handoff.last_progress+max(5., 100*self.config.dt),
        )
        return window

    def _can_defer_unsubmitted_reference_window(self, error: RuntimeError, attempts: list[dict[str, Any]]) -> bool:
        from .feedback_joint_tracker import _FeedbackAdmissionBudgetExhausted

        reserve = "serial whole-body transfer command rejected: entry_steady_drive_reserve"
        if not isinstance(error, _FeedbackAdmissionBudgetExhausted):
            return False
        return bool(
            type(error) is _FeedbackAdmissionBudgetExhausted and error.reason == reserve
            and error.admission_attempts == 10 and len(attempts) == 10
            and self.handoff.phase == "enter" and self.handoff._reference_window_preview is not None
            and all({"candidate_model_q", "candidate_model_positions", "reason", "returned"} <= set(row)
                    and row["returned"] is True for row in attempts)
            and attempts[0]["reason"] in {reserve, "serial reference window physical geometry step"}
            and attempts[1]["reason"] is None
            and all(row["reason"] == reserve for row in attempts[2:])
        )

    def _acknowledge_reference_window(self) -> None:
        """Commit once, only after the host proves complete SDK application."""
        import numpy as np
        import pinocchio as pin

        transaction = self._reference_window_transaction
        if (transaction is None or transaction.policy is not self.handoff
                or transaction.path is not self.handoff.transfer_path
                or transaction.tracker is not self._transfer_tracker
                or self.handoff._reference_window_preview is not transaction.path_preview):
            raise RuntimeError("reference window lost its owner before acknowledgment")
        transaction.path._validate_reference_window(transaction.path_preview)
        transaction.tracker._validate_reference_window(transaction.tracker_proposal)
        transaction.path._commit_reference_window(transaction.path_preview)
        transaction.tracker._commit_reference_window(transaction.tracker_proposal)
        self.command_q = transaction.candidate_q.copy()
        increment = pin.difference(self.robot.model, transaction.previous_command_q, transaction.candidate_q)
        for name in self.handoff._body_holds(self.robot.positions(transaction.candidate_q)):
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            increment[joint.idx_v:joint.idx_v+joint.nv] = 0.
        self.handoff._acknowledge_reference_window(
            transaction.path_preview, command_advanced=bool(np.max(np.abs(increment), initial=0.) > 1e-12),
        )
        self._reference_window_transaction = None

    def _restore_unapplied_reference_window(self, state: WholeBodyState,
                                          previous_positions: Mapping[str, float]) -> None:
        """The host may call this only after proving that no frame applied."""
        import numpy as np

        transaction = self._reference_window_transaction
        prepared = self._prepared_command
        if (transaction is None or prepared is None or self.handoff is not transaction.policy
                or self.handoff.transfer_path is not transaction.path
                or self._transfer_tracker is not transaction.tracker
                or state.timestamp < transaction.path_preview.basis_timestamp_s
                or state.timestamp > transaction.phase_deadline_s):
            raise RuntimeError("unapplied reference window lost its owner or original deadline")
        if (set(previous_positions) != set(self.robot.independent)
                or any(not math.isfinite(value) for value in previous_positions.values())):
            raise ValueError("unapplied reference window requires the complete actual ACK")
        expected = self.robot.positions(transaction.previous_command_q)
        # Literal physical comparison belongs to the host's scoped ACK
        # ledger. Repeating a C0 model comparison after a root rebase would
        # reject a legal conversion. Compare model values with the Host's
        # numeric round-trip budget; its real physical ACK remains authority.
        if np.array_equal(state.world_from_model.homogeneous, prepared.policy.reference_world.homogeneous):
            for name in set(expected)-set(prepared.inactive_names):
                if not math.isclose(previous_positions[name], expected[name], rel_tol=0., abs_tol=1e-12):
                    raise RuntimeError("unapplied reference window actual ACK changed")
        # This is restoration authority, not a new command or fabricated ACK.
        # Revalidate the original zero increment under this real observation.
        original_prepared = self._prepared_command
        self._revalidate_prepared_command(
            state, candidate_positions=previous_positions,
            reference_positions=prepared.positions[1], previous_positions=previous_positions,
            reference_window=WholeBodyReferenceWindow(
                transaction.window.basis_timestamp_s,
                tuple(WholeBodyReferenceFrame(frame.time_from_start_s, dict(previous_positions))
                      for frame in transaction.window.frames),
            ), _restoring_window=True,
        )
        self._prepared_command = original_prepared
        transaction.path._restore_reference_window(transaction.path_preview, zero_applied=True)
        transaction.tracker._restore_reference_window(transaction.tracker_proposal)
        self.handoff._restore_reference_window(transaction.path_preview, state.timestamp)
        self.command_q = self.robot.configuration(previous_positions)
        self._reference_window_transaction = None
        self._prepared_command = None

    def _set_entry_reference_period(
        self, period_s: float, *, legacy_reference_period_s: float | None = None,
    ) -> None:
        """Select a new playback grid independently of its retained certificate grid."""
        legacy = period_s if legacy_reference_period_s is None else legacy_reference_period_s
        if (any(isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) for value in (period_s, legacy))
                or not self.config.dt <= period_s <= legacy <= 2*self.config.dt):
            raise ValueError("entry reference periods must be finite with dt <= playback <= legacy <= twice dt")
        if (not self.serial_handoff or self._entry_reference_period_s is not None
                or self.started_at is not None or self.handoff.transfer_path is not None
                or self.handoff.entry_transfer_path is not None):
            raise RuntimeError("entry reference period must be selected once before serial planning")
        self._entry_reference_period_s = float(period_s)
        self._legacy_entry_reference_period_s = float(legacy)
        self.handoff._entry_transfer_factory = self._timed_entry_transfer
        self.handoff._exit_transfer_factory = self._timed_exit_transfer

    def _requires_grasp_drive_reference(self) -> bool:
        return bool(self.serial_handoff and self.handoff._release_drive_preparation_enabled
                    and self.handoff.phase == "settle")

    def _capture_applied_command_reference(self, state: WholeBodyState, positions: Mapping[str, float]) -> None:
        """Accept the host's scoped, literal SDK reference for this C0 only."""
        import numpy as np

        if not (self.serial_handoff and self.handoff._release_drive_preparation_enabled
                and self.handoff.phase in {"pull", "settle"}):
            raise RuntimeError("applied grasp drive reference requires physical pulling or settling")
        if self.command_q is None:
            raise RuntimeError("applied grasp drive reference requires its initialized command")
        if (set(positions) != set(self.robot.independent) or not math.isfinite(state.timestamp)
                or any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                       for value in positions.values())):
            raise ValueError("applied grasp drive reference requires complete finite independent positions")
        root = np.asarray(state.world_from_model.homogeneous, dtype=float).copy()
        root.setflags(write=False)
        self._applied_grasp_drive_reference = state.timestamp, root, dict(positions)
        self._applied_grasp_drive_command_q = self.command_q.copy()

    def _capture_release_observation_reference(self, state: WholeBodyState, positions: Mapping[str, float]) -> None:
        """Bind a fresh applied reference solely for command-free release observation."""
        import numpy as np

        if (not self.serial_handoff or not self.handoff._release_drive_preparation_enabled
                or self.handoff.phase != "release" or self.handoff.primary_cleared
                or self.handoff.release_unloading or self.handoff._release_reserve_pending
                or self.command_q is None):
            raise RuntimeError("release observation requires its initialized ordinary physical release")
        if (set(positions) != set(self.robot.independent) or not math.isfinite(state.timestamp)
                or any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                       for value in positions.values())):
            raise ValueError("release observation requires complete finite independent positions")
        root = np.asarray(state.world_from_model.homogeneous, dtype=float).copy()
        root.setflags(write=False)
        self._release_observation_command_q = self.command_q.copy()
        self._release_observation_command_q.setflags(write=False)
        self._release_observation_reference = _ReleaseObservationReference(
            self, self.handoff, state.timestamp, root, MappingProxyType(dict(positions)),
            self._release_observation_command_q,
        )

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
            "grasp_drive_preparing": policy._grasp_drive_preparing,
            "grasp_drive_release_transition": policy._grasp_drive_release_transition,
            "grasp_drive_ready": policy.grasp_drive_ready,
            "grasp_drive_limit_recovery": {
                "observed_sim_time_s": policy._grasp_drive_limit_recovery_observed_s,
                "joints": {name: {"measured": measured, "model": model, "lower": low, "upper": high}
                           for name, measured, model, low, high in policy._grasp_drive_limit_recovery},
            } if policy._grasp_drive_limit_recovery else None,
            "grasp_drive_bias_position_m": policy.grasp_drive_bias_position_m,
            "grasp_drive_bias_rotation_rad": policy.grasp_drive_bias_rotation_rad,
            "grasp_drive_bias_geometry_m": policy.grasp_drive_bias_geometry_m,
            "grasp_drive_bias_observed_sim_time_s": policy.grasp_drive_bias_observed_s,
            "grasp_drive_ready_observed_sim_time_s": policy.grasp_drive_ready_observed_s,
            "grasp_drive_window_start_s": (None if policy._grasp_drive_window is None
                                           else policy._grasp_drive_window.started_s),
            "grasp_drive_window_samples": (0 if policy._grasp_drive_window is None
                                           else policy._grasp_drive_window.samples),
            "grasp_drive_window_span_s": (0. if policy._grasp_drive_window is None else
                policy._grasp_drive_window.last_s-policy._grasp_drive_window.started_s),
            "grasp_drive_original_hold_world_se3": (
                None if policy.hold is None or policy.reference_world is None else
                (policy.reference_world*policy.hold).homogeneous.tolist()
            ),
            "carrier_positions": dict(policy.carrier_positions),
            "carrier_measured_positions": dict(policy._carrier_measured_positions),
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
        policy._carrier_measured_positions = dict(policy._carrier_measured_positions)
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
        policy._entry_full_reference_q = (
            None if policy._entry_full_reference_q is None else policy._entry_full_reference_q.copy()
        )
        if policy._entry_full_reference_q is not None:
            policy._entry_full_reference_q.setflags(write=False)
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
        if policy._release_drive_preparation_enabled and policy.phase in {"settle", "release"}:
            assert self.motion.handoff is not None
            panel, = [item for item in obstacles if item.name == self.motion.handoff.push_geometry]
            room = policy._door_angular_room(panel, hinge, axis)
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
            self._proposal_inactive_names(self.robot.independent if self._owned_joint_ids is not None else
                                          (name for name in self._held_positions if name in held)),
            self._contact_witness.pairs,
            deadline, tracking_deadline, dict(self.diagnostics),
            self._entry_transaction,
        )

    def _prepared_revalidation_positions(self) -> tuple[dict[str, float], dict[str, float], dict[str, float]] | None:
        """Expose detached C0 mappings for the host's physical-coordinate freeze."""
        prepared = self._prepared_command
        if prepared is None:
            return None
        return dict(prepared.positions[0]), dict(prepared.positions[1]), dict(prepared.positions[2])

    def _can_defer_unsubmitted_entry(self, error: RuntimeError, attempts: list[dict[str, Any]]) -> bool:
        """Recognize only owned, fully checked soft C0 admission exhaustion."""
        from .feedback_joint_tracker import _FeedbackAdmissionBudgetExhausted

        reserve = "serial whole-body transfer command rejected: entry_steady_drive_reserve"
        cap = "serial whole-body transfer command rejected: entry_drive_geometry_step"
        transaction = self._entry_transaction
        if not isinstance(error, _FeedbackAdmissionBudgetExhausted):
            return False
        return bool(
            type(error) is _FeedbackAdmissionBudgetExhausted
            and error.admission_attempts == 10 and error.reason == reserve
            and self.serial_handoff and self.handoff.phase == "enter"
            and self.handoff.wholebody_withdrawal_certified and not self.handoff.carrier_positions
            and transaction is not None
            and transaction.policy_checkpoint is self.handoff._entry_command_checkpoint
            and transaction.path is self.handoff.transfer_path
            and transaction.tracker is self._transfer_tracker
            and len(attempts) == 10
            and all({"candidate_model_q", "candidate_model_positions", "reason", "returned"} <= set(row)
                    and row["returned"] is True for row in attempts)
            and attempts[0]["reason"] in {reserve, cap} and attempts[1]["reason"] is None
            and all(row["reason"] == reserve for row in attempts[2:])
        )

    def _restore_deferred_entry_command(
        self, deferred: _DeferredDoorEntryCommand, state: WholeBodyState,
        previous_positions: Mapping[str, float],
    ) -> None:
        """Restore one zero-applied transaction after the host verified its ACK."""
        import numpy as np
        import pinocchio as pin

        prepared, transaction = self._prepared_command, deferred.transaction
        if not isinstance(transaction, _EntryCommandTransaction):
            raise RuntimeError("reference windows require their dedicated zero-application restoration")
        if (self.closed or prepared is None or prepared.entry_transaction is not transaction
                or self._entry_transaction is not transaction or self.handoff.phase != "enter"
                or self.handoff.transfer_path is not transaction.path
                or self._transfer_tracker is not transaction.tracker):
            raise RuntimeError("deferred entry command lost its original transaction")
        if state.timestamp != deferred.timestamp or state.timestamp > deferred.phase_deadline_s:
            raise RuntimeError("deferred entry command exceeded its original observation or deadline")
        if deferred.tracking_deadline_s is not None and state.timestamp >= deferred.tracking_deadline_s:
            raise RuntimeError("joint path tracking timeout")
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
        if self._reference_window_transaction is not None:
            raise RuntimeError("reference window requires its dedicated acknowledgment")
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
        reference_window: WholeBodyReferenceWindow | None = None, _restoring_window: bool = False,
    ) -> WholeBodyCommand | _DeferredDoorEntryCommand | _DeferredDoorQuietCommand:
        """Check an unapplied retained command under a fresh capture, without stepping.

        The host converts the frozen physical targets into this capture's model
        chart. Only inactive coordinates synchronize to fresh numerical admission;
        all authored active targets and the original task/drive anchors remain.
        """
        for name in ("transfer_basic_guard_checks", "transfer_basic_guard_reuses", "transfer_basic_scope_enabled",
                     "c1_collision_points"):
            self.diagnostics.pop(name, None)
        import numpy as np
        import pinocchio as pin

        from .cartesian_frame_plan import validate_cartesian_path
        from .grasp_contact import GraspContactWitness
        from .push_region import DoorPushRegion

        prepared = self._prepared_command
        if self.closed or not self.serial_handoff or prepared is None:
            raise RuntimeError("serial command has no retained preparation")
        self.diagnostics.pop("transfer_guard_reused", None)
        self.diagnostics.pop("transfer_nominal_guard_checks", None)
        self.diagnostics.pop("transfer_nominal_guard_reuses", None)
        self.diagnostics.pop("c1_collision_points", None)
        assert self.motion.handoff is not None
        raw_q = None
        collision_scope = None
        collision_attempted = False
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
            for index, supplied in enumerate((candidate_positions, reference_positions, previous_positions)):
                if (set(supplied) != set(self.robot.independent)
                        or any(not math.isfinite(value) for value in supplied.values())):
                    raise ValueError("retained command requires complete finite independent coordinates")
                positions = dict(supplied)
                positions.update({name: model[name] for name in prepared.inactive_names})
                if index != 2:
                    canonical = self._canonicalize_owned_captured_holds(positions)
                    if any(not math.isclose(canonical[name], positions[name], rel_tol=0., abs_tol=1e-12)
                           for name in canonical):
                        raise RuntimeError("retained command changed an owned captured hold")
                mappings.append(positions)
            candidate, reference, previous = (self.robot.configuration(positions) for positions in mappings)
            frozen_window = prepared.command.reference_window
            if (reference_window is None) != (frozen_window is None):
                raise RuntimeError("retained reference window disappeared or changed command mode")
            fresh_window = None
            window_samples = None
            if reference_window is not None:
                assert frozen_window is not None
                if (reference_window.basis_timestamp_s != frozen_window.basis_timestamp_s
                        or tuple(frame.time_from_start_s for frame in reference_window.frames)
                        != tuple(frame.time_from_start_s for frame in frozen_window.frames)):
                    raise RuntimeError("retained reference window timing changed")
                frames = []
                samples = []
                for index, frame in enumerate(reference_window.frames):
                    if (set(frame.positions) != set(self.robot.independent)
                            or any(not math.isfinite(value) for value in frame.positions.values())):
                        raise ValueError("retained reference window requires complete finite model coordinates")
                    positions = dict(frame.positions)
                    positions.update({name: model[name] for name in prepared.inactive_names})
                    canonical = positions if index == 0 else self._canonicalize_owned_captured_holds(positions)
                    if any(not math.isclose(canonical[name], positions[name], rel_tol=0., abs_tol=1e-12)
                           for name in canonical):
                        raise RuntimeError("retained window changed an owned captured hold")
                    frames.append(WholeBodyReferenceFrame(frame.time_from_start_s, positions))
                    samples.append((frame.time_from_start_s, self.robot.configuration(positions)))
                # The host freezes literal physical coordinates before a
                # chart conversion. Model round trips need the same numeric
                # comparison budget as the Host; the submitted physical frames
                # remain its original literals, including every inner frame.
                if not _restoring_window and np.array_equal(
                    state.world_from_model.homogeneous, prepared.policy.reference_world.homogeneous,
                ):
                    for frozen, fresh in zip(frozen_window.frames, frames, strict=True):
                        if any(not math.isclose(frozen.positions[name], fresh.positions[name],
                                                rel_tol=0., abs_tol=1e-12)
                               for name in set(self.robot.independent)-set(prepared.inactive_names)):
                            raise RuntimeError("retained reference window active frame changed")
                if (not np.array_equal(samples[0][1], previous)
                        or not np.array_equal(samples[-1][1], candidate)):
                    raise RuntimeError("retained reference window endpoint or actual ACK changed")
                fresh_window = WholeBodyReferenceWindow(reference_window.basis_timestamp_s, tuple(frames))
                window_samples = tuple(samples)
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
            if policy._release_drive_preparation_enabled and policy.phase in {"settle", "release"}:
                room = min(prepared.angular_room, policy._door_angular_room(panel, hinge, axis))
            if abs(state.measured_angle-prepared.angle) > room:
                raise RuntimeError("retained command door moved beyond its prepared angle budget")
            if (policy.phase in {"settle", "release", "withdraw", "enter"} and policy.certified_angle is not None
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
            quiet_motion = angular_speed*horizon
            if policy.phase == "release" and policy.certified_angle is not None:
                used, predicted = policy._release_angle_budget(state, panel)
                quiet_motion = used+predicted
            quiet_exceeded = (policy.phase in {"withdraw", "enter"}
                    or (policy.phase == "release" and policy.door_stationary)
                    or (policy._release_drive_preparation_enabled and policy.phase == "settle"
                        and policy.door_stationary)) and quiet_motion > room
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
            held = self._canonicalize_proposal_holds(held, model)
            # The frozen nominal reference predicts from its C0 legal
            # measurement; its carrier locks are independent of the original
            # physical hold still checked by both outgoing-drive gates below.
            nominal_held = {name: mappings[1][name] for name in prepared.held_names}
            steady = ({policy.push.frame: root.inverse()*policy.waiting_world}
                      if policy.phase in {"pull", "settle", "release", "withdraw"}
                      else {policy.pull.frame: policy.hold})
            nominal_obstacles = (policy._without_grasp(obstacles)
                                 if policy.release_unloading or policy._release_reserve_pending else obstacles)
            fresh_full_positions = None
            if policy.wholebody_withdrawal_certified and policy.phase in {"withdraw", "enter"}:
                segment_options = {}
                if window_samples is not None:
                    collision_attempted = True
                    collision_owner = prepared, policy, object()

                    def collision_context(native: Any) -> tuple[Any, ...] | None:
                        if any(getattr(getattr(self, name), "__func__", None) is not original
                               for name, original in _C1_CONTEXT_FUNCTIONS):
                            return None
                        return self._c1_collision_guard_inputs(
                            policy, prepared, state, raw_q, candidate, reference, previous,
                            hinge, axis, obstacles, model, held, window_samples, collision_owner,
                            native=native, scope=collision_scope,
                        )

                    collision_known = (
                        _basic_frame_plan._BasicCollisionPointScope is _C1_COLLISION_SCOPE
                        and all(_basic_inspect.getattr_static(_C1_COLLISION_SCOPE, name) is original
                                for name, original in _C1_COLLISION_SCOPE_FUNCTIONS)
                    )
                    if (collision_known and self._c1_guard_owner_authority(
                        policy, prepared, state, raw_q, candidate, reference, previous,
                        hinge, axis, obstacles, model, held, collision_owner,
                    ) is not None):
                        collision_scope = _C1_COLLISION_SCOPE(
                            policy.planner, state, enabled=True, owner_context=collision_context,
                        )
                        segment_options = {"_segment_check": collision_scope.check}
                if policy._entry_geometry_reference_mode and policy._entry_full_reference_q is not None:
                    fresh_full_positions = self.robot.positions(policy._entry_full_reference_q)
                    fresh_full_positions.update(policy._body_holds(model))
                failure = policy._entry_full_reference_failure(
                    replace(state, positions=model), raw_q, hinge, axis, obstacles, **segment_options,
                )
                if failure is not None:
                    raise RuntimeError(failure)
                if window_samples is not None:
                    assert self._transfer_limits is not None
                    receipt_known = (
                        _NominalTransferGuardReceipt is _C1_RECEIPT
                        and _basic_window_serial._NominalTransferGuardReceipt is _C1_RECEIPT
                        and all(_basic_inspect.getattr_static(_C1_RECEIPT, name) is original
                                for name, original in _C1_RECEIPT_FUNCTIONS)
                    )
                    nominal_receipt = _C1_RECEIPT() if receipt_known else None
                    nominal_owner = prepared, policy, object()

                    def nominal_context(frame_q: Any) -> tuple[Any, ...] | None:
                        if any(getattr(getattr(self, name), "__func__", None) is not original
                               for name, original in _C1_CONTEXT_FUNCTIONS):
                            return None
                        return self._c1_nominal_guard_inputs(
                            policy, prepared, state, raw_q, frame_q, reference, previous,
                            hinge, axis, obstacles, model, held, nominal_owner,
                        )

                    try:
                        failure = policy._reference_window_failure(
                            state, raw_q, window_samples, hinge, axis, obstacles,
                            reference_q=reference, previous_command_q=previous,
                            velocity_limits=self._transfer_limits["velocity"],
                            _nominal_receipt=nominal_receipt, _nominal_context=nominal_context,
                            **segment_options,
                        )
                    finally:
                        if nominal_receipt is not None:
                            nominal_receipt.context = None
                else:
                    failure = policy._transfer_command_failure(
                        state, raw_q, candidate, hinge, axis, obstacles,
                        reference_q=reference, previous_command_q=previous,
                    )
                if failure is not None:
                    if (policy.phase == "enter"
                            and (prepared.entry_transaction is not None or window_samples is not None)
                            and failure == "serial whole-body transfer command rejected: entry_steady_drive_reserve"):
                        defer_entry = True
                    else:
                        raise RuntimeError(failure)
            elif policy._release_drive_preparation_enabled and (
                policy.phase == "settle" or policy._grasp_drive_release_transition
            ):
                failure = policy._grasp_drive_failure(state, raw_q, reference, candidate, previous, obstacles)
                if failure is not None:
                    raise RuntimeError(f"retained grasp drive preparation rejected: {failure}")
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
            if quiet_exceeded:
                if _restoring_window:
                    raise RuntimeError("retained command fresh door motion exceeds its quiet budget")
                # A second rejection is not a quiet-only retry. In particular,
                # do not restore an entry transaction while retaining this C0.
                if defer_entry:
                    raise RuntimeError("retained command quiet and entry reserve budgets both failed")
                deadline = prepared.timestamp+max(5., 100*self.config.dt)
                if prepared.phase_deadline_s is not None:
                    deadline = min(deadline, prepared.phase_deadline_s)
                return _DeferredDoorQuietCommand(
                    prepared, replace(prepared.command, positions=self._command_positions(candidate, state),
                                      measured_angle=state.measured_angle, grasp_error_m=grasp_error,
                                      reference_window=fresh_window),
                    state.timestamp, deadline, prepared.tracking_deadline_s, policy.phase,
                    {"reason": "retained_door_quiet_budget", "sim_time_s": state.timestamp,
                     "door_angular_speed_rad_s": angular_speed, "quiet_horizon_s": horizon,
                     "quiet_angular_room_rad": room, "prepared_command_source_sim_time_s": prepared.timestamp,
                     "phase_deadline_s": deadline, "tracking_deadline_s": prepared.tracking_deadline_s},
                )
            if defer_entry:
                if fresh_window is not None:
                    window_transaction = self._reference_window_transaction
                    if window_transaction is None or window_transaction.path is not self.handoff.transfer_path:
                        raise RuntimeError("retained reference window lost its unapplied owner")
                    return _DeferredDoorEntryCommand(
                        state.timestamp, window_transaction.phase_deadline_s, prepared.tracking_deadline_s,
                        window_transaction, {"serial_entry_command_deferred": True, "sim_time_s": state.timestamp,
                                      "handoff_phase": policy.phase, "reason": "entry_steady_drive_reserve",
                                      "reference_window_zero_application_required": True,
                                      "phase_deadline_s": window_transaction.phase_deadline_s},
                        reference_window=fresh_window,
                    )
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
                        **({} if fresh_full_positions is None else {
                            "entry_full_reference_model_positions": dict(fresh_full_positions),
                        }),
                    },
                )
            if fresh_window is None:
                self.command_q = candidate.copy()
            interval = state.timestamp-prepared.timestamp
            self.diagnostics = {**prepared.diagnostics, "sim_time_s": state.timestamp,
                                "transfer_guard_reused": False,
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
            self.diagnostics.pop("transfer_nominal_guard_checks", None)
            self.diagnostics.pop("transfer_nominal_guard_reuses", None)
            for name in ("transfer_basic_guard_checks", "transfer_basic_guard_reuses", "transfer_basic_scope_enabled"):
                self.diagnostics.pop(name, None)
            self.diagnostics.update({
                "validated_candidate_model_positions": self._command_positions(candidate, state),
                "validated_world_from_model_se3": state.world_from_model.homogeneous.tolist(),
            })
            if fresh_full_positions is not None:
                self.diagnostics["entry_full_reference_model_positions"] = dict(fresh_full_positions)
            return replace(prepared.command, positions=self._command_positions(candidate, state),
                           measured_angle=state.measured_angle, grasp_error_m=grasp_error,
                           reference_window=fresh_window)
        except BaseException:
            self._prepared_command = None
            raise
        finally:
            self.diagnostics.pop("c1_collision_points", None)
            if collision_attempted:
                self.diagnostics["c1_collision_points"] = {
                    "enabled": collision_scope.trusted if collision_scope is not None else False,
                    "point_checks": collision_scope.checks if collision_scope is not None else 0,
                    "point_reuses": collision_scope.reuses if collision_scope is not None else 0,
                    "authority_wall_s": collision_scope.authority_wall_s if collision_scope is not None else 0.0,
                    "collision_wall_s": collision_scope.collision_wall_s if collision_scope is not None else 0.0,
                }
            if collision_scope is not None:
                collision_scope.close()
            if raw_q is not None:
                self.robot.update(raw_q)

    def _step(self, state: WholeBodyState, *, _segment_check: Any = None
              ) -> WholeBodyCommand | _UnsubmittedDoorEntryCommand:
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
        self.diagnostics.pop("c1_collision_points", None)
        self.diagnostics.pop("transfer_guard_reused", None)
        self.diagnostics.pop("transfer_nominal_guard_checks", None)
        self.diagnostics.pop("transfer_nominal_guard_reuses", None)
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
            self._resolve_owned_captured_holds(initial)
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
            from .single_grasp_acceptance import SINGLE_GRASP_ANGLE_TOLERANCE
            self.goal = RevoluteMotion(
                state.measured_angle,
                self.motion.door.target_angle_rad,
                # Single-grasp progress has an explicit nominal arc budget;
                # geometry and joint-rate envelopes remain independent caps.
                lookahead=.03 if self.single_grasp_tracking else .015,
                tolerance=SINGLE_GRASP_ANGLE_TOLERANCE if self.single_grasp_tracking else .005,
            )
        # The native detector owns completion and timestamp freshness. Its
        # fixed-lookahead return is unused: the reference below is adaptive.
        self.goal.update(state.measured_angle, state.timestamp)
        if self._push_retreat is not None and abs(
            state.measured_angle - self.motion.door.target_angle_rad
        ) > self.goal.tolerance:
            raise RuntimeError("door moved outside its goal tolerance during push retreat")
        if self.serial_handoff:
            self.handoff.goal_tolerance = self.goal.tolerance
        contact_witness = self._contact_witness.observe(state.obstacles)
        pushing = self.push_contact is not None
        # Freeze this relation once. Re-capturing it every step would hide slip
        # and move the reference away from the physical door's measured motion.
        reference_point = door.act(self.ee_in_door)
        grasp_error = float(np.linalg.norm(current_tip - reference_point))
        if self.push_contact is not None:
            if self.goal.done and self.handoff is None and not self.serial_handoff:
                # A freshly measured completed push issues no further command.
                # The panel may separate at its stop; still check penetration,
                # admitted geometry and the direction of unilateral contact.
                current_tip, reference_point = self.push_contact.observe(
                    state.obstacles, hinge, axis, self.goal.direction, require_contact=False,
                )
            else:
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
        self._active_hand_phase_diagnostics()
        if self.single_grasp_tracking:
            tangent = np.cross(axis, reference_point-hinge.translation)
            radius = float(np.linalg.norm(tangent))
            if radius > self.config.alignment_tolerance_m:
                tangent /= radius
                error = current_tip-reference_point
                transverse = error-tangent*float(tangent @ error)
                self.diagnostics["single_transverse_error_m"] = float(np.linalg.norm(transverse))
                self.diagnostics["single_tangential_error_m"] = abs(float(tangent @ error))
            else:
                # An already reached goal can hold without an arc direction.
                # Existing reference validation rejects unresolved advancement.
                self.diagnostics["single_transverse_error_m"] = None
                self.diagnostics["single_tangential_error_m"] = None
        self._last_timestamp = state.timestamp
        self._last_angle = state.measured_angle
        if self.push_contact is not None:
            self.diagnostics["push_contact"] = self.push_contact.diagnostics
        if not pushing and (self.handoff is None or self.handoff.phase in {"pull", "settle"}):
            from .single_grasp_acceptance import validate_grasp_observation
            validate_grasp_observation(contact_witness,
                float(axis @ (current.rotation @ self.hinge_in_tool)), grasp_error, self.config)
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
            retreat_done = True
            if self.motion.push_retreat_distance_m:
                from .push_retreat import PushRetreat

                if self._push_retreat is None:
                    panel, = [item for item in state.obstacles if item.name == self.motion.contact.geometry]
                    inward = root.rotation @ panel.pose.rotation @ self.push_contact.side
                    self._push_retreat = PushRetreat(root * current, inward, self.motion.push_retreat_distance_m)
                retreat_done = self._push_retreat.reached(
                    root * current, position_tolerance=self.config.alignment_tolerance_m,
                    rotation_tolerance=self.config.alignment_tolerance_rad,
                )
                self.diagnostics["push_retreat"] = {
                    "distance_m": self.motion.push_retreat_distance_m,
                    "position_error_m": self._push_retreat.position_error,
                    "rotation_error_rad": self._push_retreat.rotation_error,
                    "target_world_se3": self._push_retreat.world_goal.homogeneous.tolist(),
                    "complete": retreat_done,
                }
            if retreat_done:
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
            from .single_grasp_acceptance import TerminalWindow, update_terminal_window
            within_goal = abs(remaining) <= self.goal.tolerance
            if not within_goal:
                self._single_terminal_world = None
            elif self._single_terminal_world is None:
                self._single_terminal_world = root*current
            radius = float(np.linalg.norm(np.cross(axis, reference_point-hinge.translation)))
            terminal, terminal_done = update_terminal_window(
                TerminalWindow(self._single_terminal_since, self._single_terminal_low,
                               self._single_terminal_high, self._single_terminal_samples),
                timestamp=state.timestamp, angle=state.measured_angle,
                target=self.motion.door.target_angle_rad, tolerance=self.goal.tolerance,
                radius=radius, config=self.config)
            self._single_terminal_since = terminal.since
            self._single_terminal_low, self._single_terminal_high = terminal.low, terminal.high
            self._single_terminal_samples = terminal.samples
            self.diagnostics.update({
                "single_angle_error_rad": remaining,
                "single_angle_bias_rad": self._single_angle_bias,
                "single_terminal_hold": self._single_terminal_world is not None,
                "single_terminal_samples": self._single_terminal_samples,
            })
            if terminal_done:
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
        if self.motion.active_hand_speed_rad_s is not None:
            # Position feedback accounts only for the bounded grasp preload.
            # The requested arc velocity is supplied separately; retaining the
            # old nominal lead here would command that velocity a second time.
            lookahead = 0.
            if self.handoff.phase == "pull":
                cap = self._opening_reference_cap(hinge, axis, lookahead_point, lookahead_point, lookahead_frame)
                lookahead = min(cap, self._single_compliance_lead)
        elif self._push_retreat is not None:
            lookahead = 0.
        else:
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
        if self._full_terminal_feedback is not None:
            # Once inside the shared angle band, retain the original stable
            # tool hold. Chasing the exact centre moves an already acceptable
            # grasp while the stationary window is trying to establish itself.
            feedback_active = self._single_terminal_world is None
            self.diagnostics['full_terminal_feedback_active'] = feedback_active
            if feedback_active:
                target = root.inverse()*self._full_terminal_feedback.target(state, root*current)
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
        proposal_positions = self._canonicalize_owned_captured_holds(model_positions)
        held_targets = {name: proposal_positions[name] for name in self._held_positions}
        if self.handoff is not None:
            policy_state = replace(state, positions=model_positions) if self.serial_handoff else state
            planning_runs = self.handoff.planner.planning_runs if self.serial_handoff else 0
            route_attempts = self.handoff.plan_attempts if self.serial_handoff else 0
            policy_started = time.perf_counter()
            if self.serial_handoff:
                applied = None
                requires_grasp_reference = self._requires_grasp_drive_reference()
                accepts_carrier_reference = self.handoff.phase == "pull"
                accepts_release_observation = (self.handoff.phase == "release"
                    and self.handoff._release_drive_preparation_enabled and not self.handoff.primary_cleared
                    and not self.handoff.release_unloading and not self.handoff._release_reserve_pending)
                release_observation = self._release_observation_reference
                if release_observation is not None and (
                    type(release_observation) is not _ReleaseObservationReference
                    or release_observation.owner is not self or release_observation.policy is not self.handoff
                    or not accepts_release_observation or type(release_observation.positions) is not MappingProxyType
                    or release_observation.command_q is not self._release_observation_command_q
                    or release_observation.timestamp != state.timestamp
                    or not np.array_equal(release_observation.root, state.world_from_model.homogeneous)
                    or not np.array_equal(self.command_q, release_observation.command_q)
                ):
                    raise RuntimeError("release observation requires its same-capture applied reference")
                if (requires_grasp_reference
                        or (accepts_carrier_reference and self._applied_grasp_drive_reference is not None)):
                    applied = self._applied_grasp_drive_reference
                    if (applied is None or applied[0] != state.timestamp
                            or not np.array_equal(applied[1], state.world_from_model.homogeneous)
                            or not np.array_equal(self.command_q, self._applied_grasp_drive_command_q)):
                        raise RuntimeError(
                            "physical carrier or settling requires its same-capture applied drive reference",
                        )
                    issued_positions = dict(applied[2])
                elif release_observation is not None:
                    issued_positions = dict(release_observation.positions)
                else:
                    issued_positions = self.robot.positions(self.command_q)
                issued_positions.update({name: model_positions[name] for name in self._proposal_inactive_names(
                    (*self._passive_joints, *self.handoff.pull.open_joints),
                )})
                pause_policy = self.handoff
                pause_positions = dict(issued_positions)
                pause_command = self.command_q.copy()

                def admit_held_pause(captured: WholeBodyState) -> bool:
                    return bool(
                        applied is not None and self._applied_grasp_drive_reference is applied
                        and requires_grasp_reference and self.handoff is pause_policy
                        and self._requires_grasp_drive_reference()
                        and captured.timestamp == state.timestamp == applied[0]
                        and np.array_equal(captured.world_from_model.homogeneous, applied[1])
                        and pause_policy._issued_positions == pause_positions
                        and np.array_equal(self.command_q, pause_command)
                    )

                def admit_carrier_capture(captured: WholeBodyState) -> bool:
                    return bool(
                        applied is not None and self._applied_grasp_drive_reference is applied
                        and accepts_carrier_reference and self.handoff is pause_policy and pause_policy.phase == "pull"
                        and pause_policy._release_drive_preparation_enabled
                        and captured.timestamp == state.timestamp == applied[0]
                        and np.array_equal(captured.world_from_model.homogeneous, applied[1])
                        and pause_policy._issued_positions == pause_positions
                        and np.array_equal(self.command_q, pause_command)
                    )

                def admit_release_observation(captured: WholeBodyState) -> bool:
                    return bool(
                        release_observation is not None
                        and self._release_observation_reference is release_observation
                        and accepts_release_observation and self.handoff is pause_policy
                        and pause_policy.phase == "release" and not pause_policy.primary_cleared
                        and not pause_policy.release_unloading and not pause_policy._release_reserve_pending
                        and captured.timestamp == state.timestamp == release_observation.timestamp
                        and np.array_equal(captured.world_from_model.homogeneous, release_observation.root)
                        and pause_policy._issued_positions == pause_positions
                        and np.array_equal(self.command_q, pause_command)
                    )

                pause_policy._release_observation_admission = (
                    admit_release_observation
                    if release_observation is not None and accepts_release_observation else None
                )
                pause_policy._grasp_drive_pause_admission = (
                    admit_held_pause if applied is not None and requires_grasp_reference else None
                )
                pause_policy._carrier_capture_admission = (
                    admit_carrier_capture if applied is not None and accepts_carrier_reference else None
                )
                try:
                    from .serial_handoff import _BASIC_SERIAL_FUNCTIONS

                    serial_originals = dict(_BASIC_SERIAL_FUNCTIONS)
                    scoped_update = (_segment_check is not None
                                     and getattr(self.handoff.update, "__func__", None) is serial_originals["update"]
                                     and getattr(self.handoff._update_with_segment_check, "__func__", None)
                                     is serial_originals["_update_with_segment_check"])
                    update = self.handoff._update_with_segment_check if scoped_update else self.handoff.update
                    hold, point_tasks, obstacles = update(
                        policy_state, secondary, current, axis, hinge, delta, measured_positions=state.positions,
                        issued_positions=issued_positions,
                        **({"_segment_check": _segment_check} if scoped_update else {}),
                    )
                except _SerialDoorQuietPause:
                    self._active_hand_phase_diagnostics()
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
                    self.diagnostics["release_observation_waiting"] = self.handoff._release_observation_waiting
                    if self.handoff._release_observation_waiting:
                        self.diagnostics["release_observation"] = {
                            "observed_sim_time_s": state.timestamp,
                            "joints": {name: {"measured": measured, "model": model, "lower": low, "upper": high}
                                       for name, measured, model, low, high
                                       in self.handoff._release_observation_limits},
                        }
                    if self.handoff._grasp_drive_held_quiet_waiting:
                        window = self.handoff._grasp_drive_window
                        self.diagnostics.update({
                            "grasp_drive_held_quiet_waiting": True,
                            "grasp_drive_ready": self.handoff.grasp_drive_ready,
                            "grasp_drive_ready_observed_sim_time_s": self.handoff.grasp_drive_ready_observed_s,
                            "grasp_drive_window_start_s": None if window is None else window.started_s,
                            "grasp_drive_window_samples": 0 if window is None else window.samples,
                            "grasp_drive_window_span_s": 0. if window is None else window.last_s-window.started_s,
                            "grasp_drive_bias_position_m": self.handoff.grasp_drive_bias_position_m,
                            "grasp_drive_bias_rotation_rad": self.handoff.grasp_drive_bias_rotation_rad,
                            "grasp_drive_bias_geometry_m": self.handoff.grasp_drive_bias_geometry_m,
                            "grasp_drive_bias_observed_sim_time_s": self.handoff.grasp_drive_bias_observed_s,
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
                finally:
                    pause_policy._grasp_drive_pause_admission = None
                    pause_policy._carrier_capture_admission = None
                    pause_policy._release_observation_admission = None
            else:
                hold, point_tasks, obstacles = self.handoff.update(policy_state, secondary, current, axis, hinge, delta)
            self.diagnostics["handoff_policy_wall_s"] = time.perf_counter()-policy_started
            self._active_hand_phase_diagnostics()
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
                    "carrier_positions": dict(self.handoff.carrier_positions),
                    "carrier_measured_positions": dict(self.handoff._carrier_measured_positions),
                })
            if (self._revalidate_after_planning and self.serial_handoff
                    and (self.handoff.planner.planning_runs != planning_runs
                         or self.handoff.plan_attempts != route_attempts)):
                self.diagnostics["entry_plan_status"] = self.handoff.plan_status
                self.diagnostics["entry_plan_attempts"] = self.handoff.plan_attempts
                self.diagnostics["entry_certified_angle_rad"] = self.handoff.certified_angle
                self.diagnostics["release_compound_capture_time_s"] = self.handoff._release_compound_capture_time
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
                self.diagnostics.update({
                    "grasp_drive_preparing": self.handoff._grasp_drive_preparing,
                    "grasp_drive_release_transition": self.handoff._grasp_drive_release_transition,
                    "grasp_drive_ready": self.handoff.grasp_drive_ready,
                    "grasp_drive_bias_position_m": self.handoff.grasp_drive_bias_position_m,
                    "grasp_drive_limit_recovery": {
                        "observed_sim_time_s": self.handoff._grasp_drive_limit_recovery_observed_s,
                        "joints": {name: {"measured": measured, "model": model, "lower": low, "upper": high}
                                   for name, measured, model, low, high in self.handoff._grasp_drive_limit_recovery},
                    } if self.handoff._grasp_drive_limit_recovery else None,
                    "grasp_drive_bias_rotation_rad": self.handoff.grasp_drive_bias_rotation_rad,
                    "grasp_drive_bias_geometry_m": self.handoff.grasp_drive_bias_geometry_m,
                    "grasp_drive_bias_observed_sim_time_s": self.handoff.grasp_drive_bias_observed_s,
                    "grasp_drive_ready_observed_sim_time_s": self.handoff.grasp_drive_ready_observed_s,
                    "grasp_drive_window_start_s": (None if self.handoff._grasp_drive_window is None
                                                   else self.handoff._grasp_drive_window.started_s),
                    "grasp_drive_window_samples": (0 if self.handoff._grasp_drive_window is None
                                                   else self.handoff._grasp_drive_window.samples),
                    "grasp_drive_window_span_s": (0. if self.handoff._grasp_drive_window is None else
                        self.handoff._grasp_drive_window.last_s-self.handoff._grasp_drive_window.started_s),
                    "grasp_drive_original_hold_world_se3": (
                        None if self.handoff.hold is None or self.handoff.reference_world is None else
                        (self.handoff.reference_world*self.handoff.hold).homogeneous.tolist()),
                })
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
        held_targets = self._canonicalize_proposal_holds(held_targets, model_positions)
        if (self.serial_handoff and self.handoff.phase in {"withdraw", "enter"}
                and self.handoff.transfer_path is not None):
            # Execute the checked full-joint path with its common time law.
            # Re-solving a distant frame goal here would discard that path and
            # recreate an abrupt, dynamically unsynchronized whole-body step.
            path = self.handoff.transfer_path
            from .timed_joint_path import TimedJointPath

            if isinstance(path, TimedJointPath):
                self.diagnostics.update({
                    "timed_path_reference_period_s": path._reference_period_s,
                    "timed_path_legacy_reference_period_s": path._legacy_reference_period_s,
                    "timed_path_duration_s": path._reference_duration_s,
                    "timed_path_activation_s": path._activation_time_s,
                })
            transfer_guard_receipt: tuple[Any, ...] | None = None
            nominal_guard_receipt = _NominalTransferGuardReceipt()
            self.diagnostics["transfer_guard_reused"] = False

            guard_owner = object()

            def transfer_guard_inputs(raw: Any, end: Any, reference: Any, previous: Any, *,
                                      _nominal_only: bool = False) -> tuple[Any, ...] | None:
                if any(getattr(getattr(self, name), "__func__", None) is not original
                       for name, original in _C1_CONTEXT_FUNCTIONS):
                    return None
                return self._transfer_guard_inputs(
                    self.handoff, state, raw, end, reference, previous, hinge, axis, obstacles,
                    model_positions, held_targets, path=path, owner=guard_owner, _nominal_only=_nominal_only,
                )

            def nominal_guard_inputs(raw: Any, end: Any, reference: Any, previous: Any) -> tuple[Any, ...] | None:
                return transfer_guard_inputs(raw, end, reference, previous, _nominal_only=True)

            next_q = self.handoff.transfer_command_q
            if next_q is not None:
                next_q = self._synchronize_unowned_geometry(next_q, model_positions)
            previous_command_q = self.command_q.copy()
            prepared_reference_q = (self._synchronize_unowned_geometry(q.copy(), model_positions)
                                    if next_q is None else next_q.copy())
            nominal_q = None
            if self.handoff.wholebody_withdrawal_certified:
                nominal_q = (self._canonicalize_owned_captured_hold_q(path.current_q)
                             if next_q is None else next_q.copy())
            windowed = (self._reference_window_configuration is not None
                        and self.handoff._reference_window_preview is not None
                        and self.handoff.wholebody_withdrawal_certified
                        and self.handoff.phase in {"withdraw", "enter"}
                        and not self.handoff.carrier_positions)
            window_tracker_checkpoint = None
            if next_q is None:
                next_q = self.command_q.copy()
                for name in self._proposal_inactive_names(held_targets):
                    joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                    next_q[joint.idx_q:joint.idx_q+joint.nq] = q[joint.idx_q:joint.idx_q+joint.nq]
                next_q = self._synchronize_unowned_geometry(next_q, model_positions)
                failure = self.handoff.planner.validate_segment(
                    q, next_q, obstacles, dict(held_targets),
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
                    if self._owned_joint_ids is not None:
                        self._transfer_tracker._bind_owned_captured_holds(
                            owned_joint_ids=self._owned_joint_ids,
                            captured_hold_positions={name: self._held_positions[name]
                                                     for name in self._owned_captured_hold_positions},
                            canonicalize_positions=self._canonicalize_owned_captured_holds,
                        )
                    if ((self.handoff.phase == "enter" or windowed) and self.handoff.wholebody_withdrawal_certified
                            and not self.handoff.carrier_positions):
                        self._transfer_tracker._enable_reference_remainder()
                        self._transfer_tracker._enable_geometry_proposal(
                            self.config.alignment_tolerance_m*(self._reference_window_configuration.intervals
                                                               if windowed else 1),
                        )
                    self._transfer_tracker_path = path
                command_guard = None
                guard_attempts: list[dict[str, Any]] = []
                if self.handoff.wholebody_withdrawal_certified and not self.handoff.carrier_positions:
                    raw_transfer_q = self.robot.configuration(state.positions)
                    nominal_transfer_q = next_q.copy()

                    def command_guard(candidate_q: Any) -> str | None:
                        nonlocal transfer_guard_receipt
                        transfer_guard_receipt = None
                        inputs = transfer_guard_inputs(
                            raw_transfer_q, candidate_q, nominal_transfer_q, previous_command_q,
                        )
                        attempt = {
                            "candidate_model_positions": self._command_positions(candidate_q, state),
                            "candidate_model_q": candidate_q.tolist(),
                            "reason": None, "returned": False,
                        }
                        guard_attempts.append(attempt)
                        failure: str | None
                        try:
                            if windowed:
                                assert self._transfer_limits is not None
                                samples = self._window_samples(previous_command_q, candidate_q)
                                failure = self.handoff._reference_window_failure(
                                    state, raw_transfer_q, samples, hinge, axis, obstacles,
                                    reference_q=nominal_transfer_q, previous_command_q=samples[0][1],
                                    velocity_limits=self._transfer_limits["velocity"],
                                    _nominal_receipt=nominal_guard_receipt,
                                    _nominal_context=lambda frame_q: nominal_guard_inputs(
                                        raw_transfer_q, frame_q, nominal_transfer_q, previous_command_q,
                                    ),
                                    **({} if _segment_check is None else {"_segment_check": _segment_check}),
                                )
                            else:
                                failure = self.handoff._transfer_command_failure(
                                    state, raw_transfer_q, candidate_q, hinge, axis, obstacles,
                                    reference_q=nominal_transfer_q, previous_command_q=previous_command_q,
                                    **({} if _segment_check is None else {"_segment_check": _segment_check}),
                                    _nominal_receipt=nominal_guard_receipt,
                                    _nominal_context=lambda: nominal_guard_inputs(
                                        raw_transfer_q, candidate_q, nominal_transfer_q, previous_command_q,
                                    ),
                                )
                        finally:
                            self.diagnostics.update({
                                "transfer_nominal_guard_checks": nominal_guard_receipt.checks,
                                "transfer_nominal_guard_reuses": nominal_guard_receipt.reuses,
                            })
                        attempt.update(reason=failure, returned=True)
                        if failure is None and inputs == transfer_guard_inputs(
                            raw_transfer_q, candidate_q, nominal_transfer_q, previous_command_q,
                        ):
                            transfer_guard_receipt = inputs
                        return failure

                feedback_started = time.perf_counter()
                if windowed:
                    window_tracker_checkpoint = self._transfer_tracker._command_checkpoint()
                elif (self.handoff.phase == "enter" and self.handoff.wholebody_withdrawal_certified
                        and self.handoff._entry_command_checkpoint is not None):
                    policy_checkpoint = self.handoff._entry_command_checkpoint
                    previous_snapshot = previous_command_q.copy()
                    previous_snapshot.setflags(write=False)
                    self._entry_transaction = _EntryCommandTransaction(
                        policy_checkpoint, self._transfer_tracker._command_checkpoint(),
                        self._transfer_tracker, path, previous_snapshot,
                    )
                feedback_invoked = False
                try:
                    if self.handoff._entry_geometry_reference_mode or windowed:
                        full = self.handoff._entry_full_reference_q

                        def full_nominal_inputs(checked_full: Any, checked_held: Any) -> tuple[Any, ...] | None:
                            raw = self.robot.configuration(state.positions)
                            if (nominal_q is None
                                    or checked_held != self.handoff._body_holds(self.robot.positions(raw))):
                                return None
                            positions = self.robot.positions(next_q)
                            positions.update({name: proposal_positions[name] for name in checked_held})
                            if not np.array_equal(checked_full, self.robot.configuration(positions)):
                                return None
                            return nominal_guard_inputs(raw, q, next_q, previous_command_q)

                        full_failure = self.handoff._entry_full_reference_failure(
                            replace(state, positions=model_positions), self.robot.configuration(state.positions),
                            hinge, axis, obstacles, _nominal_receipt=nominal_guard_receipt,
                            _full_nominal_context=full_nominal_inputs,
                            **({} if _segment_check is None else {"_segment_check": _segment_check}),
                        )
                        if full_failure is not None:
                            raise RuntimeError(full_failure)
                        assert full is not None
                        self.diagnostics["entry_full_reference_model_positions"] = self._command_positions(full, state)
                    feedback_invoked = True
                    from .feedback_joint_tracker import _BASIC_FEEDBACK_FUNCTIONS

                    scoped = (_segment_check is not None and type(self._transfer_tracker) is FeedbackJointTracker
                              and (getattr(self._transfer_tracker.step, "__func__", None),
                                   getattr(self._transfer_tracker._step, "__func__", None))
                              == _BASIC_FEEDBACK_FUNCTIONS)
                    track = self._transfer_tracker._step if scoped else self._transfer_tracker.step
                    next_q = track(
                        next_q, q, dict(held_targets),
                        self.handoff.planner, obstacles, command_guard=command_guard,
                        **({"_segment_check": _segment_check} if scoped else {}),
                    )
                except RuntimeError as error:
                    self._record_failed_preflight(
                        state, model_positions, issued_positions, hinge, axis, secondary, error,
                        self.diagnostics["handoff_policy_wall_s"], planned=False,
                    )
                    assert self._failed_preflight_diagnostics is not None
                    self._failed_preflight_diagnostics.update({
                        "serial_policy_failed": False, "serial_feedback_failed": feedback_invoked,
                        "serial_entry_full_reference_failed": not feedback_invoked,
                        "feedback_nominal_model_positions": self._command_positions(next_q, state),
                        "feedback_previous_model_positions": self._command_positions(previous_command_q, state),
                        "feedback_guard_attempts": deepcopy(guard_attempts),
                        "feedback_final_guard_candidate_model_positions": (
                            None if not guard_attempts else deepcopy(guard_attempts[-1]["candidate_model_positions"])
                        ),
                        "feedback_command_wall_s": time.perf_counter()-feedback_started,
                        "timed_path_sample": path.index, "timed_path_samples": path.sample_count,
                    })
                    if (windowed and window_tracker_checkpoint is not None
                            and self._can_defer_unsubmitted_reference_window(error, guard_attempts)):
                        zero_q = self.robot.validate_configuration(guard_attempts[1]["candidate_model_q"]).copy()
                        window = self._stage_reference_window(
                            state, path, window_tracker_checkpoint, previous_command_q, zero_q, next_q,
                        )
                        pending = self._reference_window_transaction
                        assert pending is not None
                        self.diagnostics = {
                            **deepcopy(self._failed_preflight_diagnostics),
                            "serial_feedback_failed": False, "serial_entry_command_deferred": True,
                            "feedback_admission_paused": True, "origin": "C0", "never_submitted": True,
                            "reason": "entry_steady_drive_reserve", "phase_deadline_s": pending.phase_deadline_s,
                        }
                        self._failed_preflight_diagnostics = None
                        hold = WholeBodyCommand(
                            self._command_positions(zero_q, state), False, state.measured_angle, float("inf"),
                            grasp_error, secondary_error, self.secondary_goal_index, "enter", reference_window=window,
                        )
                        self._remember_prepared_command(
                            state, hold, zero_q, next_q, previous_command_q, obstacles,
                            dict(held_targets),
                        )
                        assert self._prepared_command is not None
                        return _UnsubmittedDoorEntryCommand(
                            state.timestamp, pending.phase_deadline_s, self._prepared_command.tracking_deadline_s,
                            pending, deepcopy(self.diagnostics), reference_window=window,
                        )
                    if self._can_defer_unsubmitted_entry(error, guard_attempts):
                        transaction = self._entry_transaction
                        assert transaction is not None
                        zero_q = self.robot.validate_configuration(guard_attempts[1]["candidate_model_q"]).copy()
                        self.diagnostics = {
                            **deepcopy(self._failed_preflight_diagnostics),
                            "serial_feedback_failed": False, "serial_entry_command_deferred": True,
                            "feedback_admission_paused": True, "origin": "C0", "never_submitted": True,
                            "reason": "entry_steady_drive_reserve",
                            "phase_deadline_s": transaction.policy_checkpoint.deadline_s,
                            "tracking_deadline_s": (
                                None if path._waiting_since is None else path._waiting_since+path._tracking_timeout
                            ),
                            "original_left_hold_world_se3": (
                                state.world_from_model*self.handoff.hold
                            ).homogeneous.tolist(),
                        }
                        self._failed_preflight_diagnostics = None
                        # This descriptor freezes restoration authority only;
                        # the host handles the typed result before progress or
                        # SDK submission. No candidate or tracker history commits.
                        hold = WholeBodyCommand(
                            self._command_positions(zero_q, state), False, state.measured_angle,
                            float("inf"), grasp_error, secondary_error, self.secondary_goal_index, "enter",
                        )
                        self._remember_prepared_command(
                            state, hold, zero_q, next_q, previous_command_q, obstacles,
                            dict(held_targets),
                        )
                        assert self._prepared_command is not None
                        return _UnsubmittedDoorEntryCommand(
                            state.timestamp, transaction.policy_checkpoint.deadline_s,
                            self._prepared_command.tracking_deadline_s, transaction, deepcopy(self.diagnostics),
                        )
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
            held = dict(held_targets)
            held.update(self.handoff.carrier_positions)
            held = self._canonicalize_proposal_holds(held, model_positions)
            raw_q = self.robot.configuration(state.positions)
            validate = self.handoff.planner.validate_segment if _segment_check is None else _segment_check
            failure = validate(raw_q, next_q, obstacles, held, measured_start=True)
            if failure is not None:
                label = "carrier hold" if self.handoff.carrier_positions else "raw measured command"
                raise RuntimeError(f"timed transfer {label} rejected: {failure}")
            reused = transfer_guard_receipt is not None and transfer_guard_receipt == transfer_guard_inputs(
                raw_q, next_q, nominal_q, previous_command_q if nominal_q is not None else None,
            )
            self.diagnostics["transfer_guard_reused"] = reused
            if not reused:
                if windowed:
                    assert self._transfer_limits is not None
                    samples = self._window_samples(previous_command_q, next_q)
                    failure = self.handoff._reference_window_failure(
                        state, raw_q, samples, hinge, axis, obstacles, reference_q=nominal_q,
                        previous_command_q=samples[0][1], velocity_limits=self._transfer_limits["velocity"],
                        _nominal_receipt=nominal_guard_receipt,
                        _nominal_context=lambda frame_q: nominal_guard_inputs(
                            raw_q, frame_q, nominal_q, previous_command_q,
                        ),
                    )
                    if failure is not None:
                        raise RuntimeError(failure)
                else:
                    self.handoff.check_transfer_command(
                        state, raw_q, next_q, hinge, axis, obstacles, reference_q=nominal_q,
                        previous_command_q=previous_command_q if nominal_q is not None else None,
                    )
            self._check_serial_parked_command(state, next_q, hinge, axis, obstacles, q)
            if not windowed:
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
            if windowed:
                if window_tracker_checkpoint is None:
                    raise RuntimeError("reference window has no single feedback transaction")
                window = self._stage_reference_window(
                    state, path, window_tracker_checkpoint, previous_command_q, next_q, prepared_reference_q,
                )
                command = replace(command, reference_window=window)
                preview = self.handoff._reference_window_preview
                self.diagnostics.update({"reference_window_frames": len(window.frames),
                                         "reference_window_duration_s": window.frames[-1].time_from_start_s,
                                         "reference_window_basis_timestamp_s": window.basis_timestamp_s,
                                         "reference_window_proposed_sample": preview.index_after})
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
            if self._push_retreat is not None:
                frame_targets = {self.motion.ee: root.inverse() * self._push_retreat.world_goal}
                point_tasks = ()
            else:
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
        held_targets = self._canonicalize_proposal_holds(held_targets, model_positions)
        numerical_holds = dict(held_targets)
        if self.serial_handoff and self.handoff.carrier_positions:
            # Numerical locks predict no carrier motion from this legal
            # measurement. The independent physical assembly below keeps the
            # original carrier reference, rather than asking the QP to restore
            # it in one step through its gradual joint-limit approach envelope.
            numerical_holds.update({name: model_positions[name] for name in self.handoff.carrier_positions})
        numerical_holds = self._canonicalize_proposal_holds(numerical_holds, model_positions)
        if self.motion.active_hand_speed_rad_s is not None and self.handoff.phase in {"pull", "push"}:
            # Policy/geometry checks may use the same mutable FK workspace.
            # Rebind the already normalized measured configuration, rather
            # than inferring the envelope from a planner's last trial pose.
            self.robot.update(q)
        numerical_frame_targets, numerical_point_tasks = self._active_hand_targets(
            state, hinge, axis, frame_targets, point_tasks,
        )
        result = self.solver.step(
            WholeBodyProblem(
                q=q,
                target=None,
                frame_targets=numerical_frame_targets,
                obstacles=obstacles,
                point_tasks=numerical_point_tasks,
                joint_targets=joint_targets,
                held_positions=numerical_holds,
            )
        )
        if result.velocity is None:
            raise RuntimeError(f"wholebody QP rejected: {result.status}; closest pair={result.closest_pair}")
        self._active_hand_result_diagnostics(hinge, axis, result.velocity)
        nominal_reference_q = (self._nominal_reference(q, result.velocity) if self.serial_handoff else
                               pin.integrate(self.robot.model, q, result.velocity*self.config.dt))
        if self.serial_handoff:
            nominal_reference_q = self._synchronize_unowned_geometry(nominal_reference_q, model_positions)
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
        next_q = self._synchronize_unowned_geometry(
            self._canonicalize_owned_captured_hold_q(next_q), model_positions,
        )
        if self.serial_handoff and (self.handoff._grasp_drive_preparing
                                    or self.handoff._grasp_drive_release_transition):
            preparation_started = time.perf_counter()
            try:
                next_q = self._prepare_grasp_drive_command(
                    state, nominal_reference_q, next_q, recovery_obstacles,
                )
            except RuntimeError as error:
                self._record_failed_preflight(
                    state, model_positions, issued_positions,
                    hinge, axis, secondary, error, time.perf_counter()-preparation_started, planned=False,
                )
                assert self._failed_preflight_diagnostics is not None
                self._failed_preflight_diagnostics["serial_policy_failed"] = False
                self._failed_preflight_diagnostics["grasp_drive_preparation_failed"] = True
                raise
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

    def _prepare_grasp_drive_command(self, state: WholeBodyState, reference_q: Any,
                                     qp_command_q: Any, obstacles: Any) -> Any:
        """Integrate the guarded QP step from the applied pull-chain reference."""
        import numpy as np
        import pinocchio as pin

        policy = self.handoff
        applied = self._applied_grasp_drive_reference
        if (not policy._release_drive_preparation_enabled or policy._issued_positions is None
                or policy.phase not in {"settle", "release"}
                or (policy.phase == "release" and not policy._grasp_drive_release_transition)
                or applied is None or applied[0] != state.timestamp
                or not np.array_equal(applied[1], state.world_from_model.homogeneous)):
            raise RuntimeError("grasp drive preparation requires its scoped applied reference")
        previous = self.robot.configuration(policy._issued_positions)
        raw = self.robot.configuration(state.positions)
        writable = (set(self.motion.free_joints)-set(self.config.held_joints)
                    -set(self._held_positions)-set(policy.carrier_positions))
        branch = []
        joint_id = self.robot.model.frames[self.robot.model.getFrameId(policy.pull.frame)].parentJoint
        while joint_id:
            name = self.robot.model.names[joint_id]
            if name in writable and name in self.robot.independent:
                branch.append(name)
            joint_id = self.robot.model.parents[joint_id]
        if not branch:
            raise RuntimeError("grasp drive preparation has no writable pull-chain joints")
        base = qp_command_q.copy()
        # These axes are not in the body SDK transaction. Predict their current
        # legal captured values, rather than an unissued head or jaw recovery.
        inactive = set(self._proposal_inactive_names(policy._body_holds(self.robot.positions(reference_q))))
        inactive.difference_update(policy.carrier_positions)
        for name in inactive:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            base[joint.idx_q:joint.idx_q+joint.nq] = reference_q[joint.idx_q:joint.idx_q+joint.nq]
        checked_previous = previous.copy()
        for name in inactive:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            checked_previous[joint.idx_q:joint.idx_q+joint.nq] = reference_q[joint.idx_q:joint.idx_q+joint.nq]
        # Keep the existing validator's strict-limit roundoff semantics. An
        # invalid applied reference cannot be repaired by a projected proposal.
        previous_failure = policy.planner.joint_limit_status(checked_previous)
        if previous_failure is not None:
            raise RuntimeError(f"grasp drive previous command rejected: {previous_failure}")
        qp_increment = pin.difference(self.robot.model, raw, reference_q)
        correction = np.zeros(self.robot.model.nv)
        scale = 1.
        error = pin.difference(self.robot.model, raw, previous)
        for name in branch:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            base[joint.idx_q:joint.idx_q+joint.nq] = previous[joint.idx_q:joint.idx_q+joint.nq]
            # A held grasp can require a nonzero servo offset under load.
            # Preserve that applied offset when the QP asks for no motion.
            correction[joint.idx_v] = qp_increment[joint.idx_v]
            speed = self._planning_velocity_limits.get(name)
            if speed is None or not math.isfinite(speed) or speed <= 0.:
                raise ValueError("grasp drive preparation requires admitted pull-chain velocity limits")
            increment = float(correction[joint.idx_v])
            if not math.isfinite(increment):
                raise RuntimeError("grasp drive preparation produced a nonfinite increment")
            if joint.nq == 1 and increment:
                index = joint.idx_q
                bound = float(self.robot.model.upperPositionLimit[index] if increment > 0.
                              else self.robot.model.lowerPositionLimit[index])
                if math.isfinite(bound):
                    position = float(previous[index])
                    room = math.copysign(1., increment)*(bound-position)
                    roundoff = 4*math.ulp(max(1., abs(bound), abs(position)))
                    fraction = min(1., max(0., room-roundoff)/abs(increment))
                    increment *= fraction
                    correction[joint.idx_v] = increment
            if increment:
                roundoff = 4*math.ulp(max(1., abs(float(previous[joint.idx_q])), self.config.max_tracking_error_si))
                margin = max(0., self.config.max_tracking_error_si
                             -math.copysign(1., increment)*error[joint.idx_v]-roundoff)
                scale = min(scale, speed*self.config.dt/abs(increment), margin/abs(increment),
                            max(0., self.config.max_tracking_error_si-roundoff)/abs(increment))
        self.diagnostics["grasp_drive_nominal_model_positions"] = self._command_positions(reference_q, state)
        self.diagnostics["grasp_drive_applied_model_positions"] = dict(policy._issued_positions)
        try:
            candidate = pin.integrate(self.robot.model, base, correction*scale)
            self.diagnostics["grasp_drive_candidate_model_positions"] = self._command_positions(candidate, state)
            failure = policy._grasp_drive_failure(state, raw, reference_q, candidate, previous, obstacles)
            if failure is not None:
                previous_failure = policy._grasp_drive_failure(state, raw, reference_q, previous, previous, obstacles)
                if previous_failure is not None:
                    raise RuntimeError(f"grasp drive previous command rejected: {previous_failure}")
                for exponent in range(1, 9):
                    candidate = pin.integrate(self.robot.model, base, correction*(scale*2.**-exponent))
                    self.diagnostics["grasp_drive_candidate_model_positions"] = self._command_positions(
                        candidate, state,
                    )
                    failure = policy._grasp_drive_failure(state, raw, reference_q, candidate, previous, obstacles)
                    if failure is None:
                        break
                else:
                    raise RuntimeError(f"grasp drive preparation admission budget exhausted: {failure}")
            self.diagnostics["grasp_drive_candidate_model_positions"] = self._command_positions(candidate, state)
            return candidate
        finally:
            self.robot.update(raw)

    def _admit_physical_release_reference(self, state: WholeBodyState, scene_catalog: Any,
                                          requested: dict[str, float], duration_s: float, *,
                                          previous_positions: Mapping[str, float]) -> dict[str, float]:
        """Keep an acknowledged opening drive only after the same raw-anchored proofs."""
        return self._admit_physical_release(state, scene_catalog, requested, duration_s,
                                            previous_positions=previous_positions)

    def admit_physical_release(self, state: WholeBodyState, scene_catalog: Any,
                               requested: dict[str, float], duration_s: float) -> dict[str, float]:
        """Recheck opening at the physical subtransaction's own complete capture.

        Arm correction has already applied. Only this fresh robot/door/geometry
        state may authorize a jaw step; rejection replaces the outward reference
        with actual measured holds, including every declared jaw axis.
        """
        return self._admit_physical_release(state, scene_catalog, requested, duration_s)

    def _admit_physical_release(self, state: WholeBodyState, scene_catalog: Any,
                                requested: dict[str, float], duration_s: float, *,
                                previous_positions: Mapping[str, float] | None = None) -> dict[str, float]:
        import numpy as np

        from .release_opening import ReleaseOpening

        if not self.serial_handoff or self.handoff is None:
            raise ValueError("physical release admission requires serial handoff")
        assert self.motion.handoff is not None
        policy = self.handoff
        if set(requested) != set(policy.pull.open_joints):
            raise ValueError("physical release must capture every declared jaw axis")
        holds = {name: float(state.positions[name]) for name in requested}
        self.diagnostics["release_reference_mode"] = (
            "captured_stop_or_mixed" if previous_positions is not None else "captured_start"
        )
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
        hinge = state.world_from_model.inverse()*state.hinge_pose
        axis = state.world_from_model.rotation.T@state.hinge_axis
        angular_room = policy._door_angular_room(panel, hinge, axis)
        if (policy.certified_angle is None
                or abs(state.measured_angle-policy.certified_angle) > angular_room):
            self.diagnostics["release_opening_status"] = "door_drift"
            return holds
        if np.linalg.norm(panel.angular_velocity)*max(.2, 2*self.config.dt) > angular_room:
            self.diagnostics["release_opening_status"] = "fresh_door_motion"
            return holds
        used, predicted = policy._release_angle_budget(state, panel)
        if used+predicted > angular_room:
            self.diagnostics["release_opening_status"] = "remaining_door_angle_budget"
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
                for name, value in policy._carrier_observation_targets().items():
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
                driver.update({name: model[name] for name in self._proposal_inactive_names(self._held_positions)})
                driver = self._canonicalize_owned_captured_holds(driver)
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
        result = {**holds, **targets}
        continuous = previous_positions is not None and all(
            not math.isclose(value, holds[name], rel_tol=0., abs_tol=1e-12) for name, value in result.items()
        )
        if continuous:
            assert previous_positions is not None
            if (set(previous_positions) != set(result)
                    or any(isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                           for value in previous_positions.values())):
                raise ValueError("release acknowledged reference requires its complete finite jaw layout")
            for name, value in previous_positions.items():
                joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                if (joint.nq != 1 or not self.robot.model.lowerPositionLimit[joint.idx_q] <= value
                        <= self.robot.model.upperPositionLimit[joint.idx_q]):
                    raise ValueError("release acknowledged reference exceeds its scalar model limit")
            bounded = {}
            for name, end in result.items():
                direction = policy.release._directions[name]
                current, previous = holds[name], previous_positions[name]
                cap = policy.release._physical_opening_step(name)
                upper = min(direction*end, direction*current+cap, direction*previous+cap)
                bounded_end = direction*upper
                if (not upper > direction*current or upper < direction*previous
                        or math.isclose(bounded_end, current, rel_tol=0., abs_tol=1e-12)):
                    # No new opening can satisfy both original caps. Preserve
                    # intentional captured-stop semantics for the entire group;
                    # only a real subsequent ACK may replace its old reference.
                    self.diagnostics["release_reference_mode"] = "captured_reference_budget_hold"
                    return _FreshReleaseReferenceStopTargets(holds)
                bounded[name] = bounded_end
            targets = result = bounded
        if self._release_opening is None:
            self._release_opening = ReleaseOpening(
                self.config, self.robot, policy.pull, self.motion.contact.geometry, scene_catalog,
                self._passive_joints,
            )
        opening = self._release_opening
        closures = tuple(item for item in scene_catalog.point_closures if item.entity_id == opening.owner)
        if closures != opening.closure_signature:
            raise ValueError("captured release point-closure topology changed")
        if continuous:
            admitted = opening._admit_reference_path(
                state.positions, previous_positions, result, state.obstacles, duration_s,
                retain_grasp_contact=not strict_opening,
            )
        else:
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
            if continuous and opening._reference_path_index > 0:
                raise RuntimeError(f"release acknowledged reference path rejected: {opening.status}")
            policy.release.required_other_clearance = self.config.safe_distance+2*self.config.alignment_tolerance_m
            return holds
        if continuous:
            assert previous_positions is not None
            for name, end in result.items():
                current, previous = holds[name], previous_positions[name]
                direction = policy.release._directions[name]
                cap = policy.release._physical_opening_step(name)
                if direction > 0:
                    valid = current < end <= current+cap and previous <= end <= previous+cap
                else:
                    valid = current-cap <= end < current and previous-cap <= end <= previous
                if not valid:
                    raise RuntimeError(f"release acknowledged reference direction or step budget rejected: {name}")
            self.diagnostics.update({"release_reference_mode": "acknowledged_opening",
                                     "release_reference_model_intervals": opening.sample_count,
                                     "release_reference_refinement_count": opening.refinement_count})
        policy.release.required_other_clearance = self.config.safe_distance+self.config.alignment_tolerance_m
        if not all(np.isfinite(value) for value in targets.values()):
            raise ValueError("release admission returned a nonfinite opening")
        return result

    def _timed_transfer(self, plan: Any) -> Any:
        from .timed_joint_path import TimedJointPath

        if self._transfer_limits is None:
            raise ValueError("serial transfer requires the robot's velocity, acceleration and jerk limits")
        return TimedJointPath(
            self.robot, plan, self._transfer_limits, self.config,
            max_duration_s=self._transfer_duration_budget_s,
        )

    def _timed_entry_transfer(self, plan: Any) -> Any:
        from .timed_joint_path import TimedJointPath

        if self._transfer_limits is None or self._entry_reference_period_s is None:
            raise ValueError("entry timing requires its host-selected period and complete joint limits")
        return TimedJointPath._with_continuous_reference(
            self.robot, plan, self._transfer_limits, self.config,
            reference_period_s=self._entry_reference_period_s,
            legacy_reference_period_s=self._legacy_entry_reference_period_s,
            max_duration_s=self._transfer_duration_budget_s,
        )

    def _timed_exit_transfer(self, plan: Any) -> Any:
        from .timed_joint_path import TimedJointPath

        if self._transfer_limits is None:
            raise ValueError("exit timing requires complete joint limits")
        return TimedJointPath._with_continuous_reference(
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
        transaction = self._reference_window_transaction
        if transaction is not None:
            transaction.path._invalidate_reference_window(transaction.path_preview)
            transaction.tracker._invalidate_reference_window(transaction.tracker_proposal)
            self._reference_window_transaction = None
        elif self.serial_handoff and self.handoff._reference_window_preview is not None:
            preview = self.handoff._reference_window_preview
            preview.owner._invalidate_reference_window(preview)
        if self.serial_handoff:
            self.handoff._reference_window_preview = self.handoff._reference_window_progress = None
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


_BASIC_EXECUTION_FUNCTIONS = tuple((name, getattr(RevoluteDoorExecution, name)) for name in
                                   ("step", "_step", "_basic_segment_scope", "_canonicalize_owned_captured_holds",
                                    "_opening_reference_cap", "_opening_lookahead", "_pull_grasp_lead_active",
                                    "_update_grasp_progress_lead", "_active_hand_targets",
                                    "_active_hand_result_diagnostics", "_active_hand_phase_diagnostics",
                                    "_canonicalize_owned_captured_hold_q", "_proposal_inactive_names",
                                    "_owned_hold_basic_authority", "_owned_hold_authority",
                                    "_synchronize_unowned_geometry", "_canonicalize_proposal_holds",
                                    "_transfer_guard_inputs", "_c1_nominal_guard_inputs", "_c1_guard_owner_authority",
                                    "_c1_collision_guard_inputs"))

_C1_CONTEXT_FUNCTIONS = tuple((name, getattr(RevoluteDoorExecution, name)) for name in
                              ("_transfer_guard_inputs", "_c1_nominal_guard_inputs", "_c1_guard_owner_authority",
                                    "_c1_collision_guard_inputs"))
_C1_SERIAL_TYPE = _basic_window_serial.SerialDoorHandoff
_C1_SERIAL_PROTOCOL = tuple((name, _basic_inspect.getattr_static(_C1_SERIAL_TYPE, name)) for name in
                            ("__getattribute__", "__setattr__"))
_C1_SERIAL_FUNCTIONS = tuple((name, getattr(_C1_SERIAL_TYPE, name)) for name in (
    "_reference_window_failure", "_transfer_command_failure", "_transfer_nominal_failure",
    "_body_holds", "_owned_hold_positions", "_steady_transfer_targets", "_strict_tool_frames",
    "_moving_door", "_transfer_parked_guard", "_entry_full_reference_failure",
    "_carrier_observation_targets", "_check_carrier",
))
_C1_PARTIAL = vars(_basic_window_serial)["partial"]
_C1_RECEIPT = _NominalTransferGuardReceipt
_C1_RECEIPT_FUNCTIONS = tuple((name, _basic_inspect.getattr_static(_C1_RECEIPT, name)) for name in
                              ("__init__", "__new__", "__getattribute__", "__setattr__", "context", "checks", "reuses"))
_C1_NATIVE_SCOPE = _basic_frame_plan._BasicSegmentScope
_C1_NATIVE_SCOPE_FUNCTIONS = tuple((name, getattr(_C1_NATIVE_SCOPE, name)) for name in
                                  ("__init__", "_inputs", "close", "check", "_check"))
_C1_COLLISION_SCOPE = _basic_frame_plan._BasicCollisionPointScope
_C1_COLLISION_SCOPE_FUNCTIONS = tuple(
    (name, _basic_inspect.getattr_static(_C1_COLLISION_SCOPE, name))
    for name, _original in _basic_frame_plan._BASIC_COLLISION_POINT_FUNCTIONS
)

_BASIC_PARKED_FUNCTIONS = tuple((_basic_exit_routes, name, getattr(_basic_exit_routes, name)) for name in
                               ("parked_tool_clear", "_local_bounds", "_bounds_corners", "_corners", "_axis",
                                "_future_support", "_future_radius"))


# These tables admit the actual synchronous window implementation, not an
# arbitrary callback with the same signature. No numerical provider is imported
# for registration. Native Robot/Planner/shape authority remains in the scope.
_BASIC_WINDOW_METHODS = tuple(
    (owner, name, _basic_inspect.getattr_static(owner, name))
    for owner, names in (
        (RevoluteDoorExecution, ("_window_samples", "_stage_reference_window", "_command_positions",
                                "_canonicalize_owned_captured_holds", "_canonicalize_owned_captured_hold_q",
                                "_proposal_inactive_names", "_owned_hold_basic_authority", "_owned_hold_authority",
                                "_synchronize_unowned_geometry", "_canonicalize_proposal_holds")),
        (_basic_window_serial.SerialDoorHandoff, (
            "_reference_window_failure", "_entry_reference_ready", "_transfer_holds",
            "_check_measured_transfer_hold", "_check_parked_tool",
        )),
        (_basic_window_timed.TimedJointPath, (
            "_preview_reference_window", "_require_no_reference_window", "_enable_geometry_reference_steps",
            "_commit_observed_reference_completion", "_validate_reference_window", "_commit_reference_window",
            "current_q", "full_reference_q",
        )),
        (_basic_window_feedback.FeedbackJointTracker, (
            "__init__", "_reference", "_command_checkpoint", "_stage_reference_window",
            "_enable_reference_remainder", "_enable_geometry_proposal", "command_q", "reference_q",
        )),
        (_basic_window_math._ReferenceWindowConfiguration, (
            "__getattribute__", "__setattr__", "__new__", "frame_period_s", "duration_s", "intervals",
        )),
        (_basic_window_dto.WholeBodyState, ("__getattribute__", "positions", "world_from_model", "timestamp")),
        *((owner, ("__init__", "__post_init__")) for owner in (
            WholeBodyReferenceFrame, WholeBodyReferenceWindow, WholeBodyCommand,
        )),
        *((owner, ("__init__",)) for owner in (
            _basic_window_timed._TimedCommandCheckpoint, _basic_window_timed._TimedReferencePreview,
            _basic_window_feedback._FeedbackCommandCheckpoint, _basic_window_feedback._FeedbackWindowProposal,
            _NominalTransferGuardReceipt,
        )),
    )
    for name in names
)
_BASIC_WINDOW_MODULES = tuple(
    (module, name, getattr(module, name))
    for module, names in (
        (_basic_window_math, ("_interpolate_reference_window", "_ReferenceWindowConfiguration")),
        (_basic_window_timed, ("TimedJointPath", "_TimedCommandCheckpoint", "_TimedReferencePreview")),
        (_basic_window_feedback, ("FeedbackJointTracker", "_FeedbackCommandCheckpoint", "_FeedbackWindowProposal")),
        (_basic_window_serial, ("SerialDoorHandoff", "_NominalTransferGuardReceipt", "partial")),
        (_basic_window_dto, ("WholeBodyCommand", "WholeBodyReferenceFrame", "WholeBodyReferenceWindow",
                            "WholeBodyState", "_reference_window_scalar", "MappingProxyType")),
        (_basic_copy_module, ("copy", "_reconstruct")),
        (_basic_copyreg, ("__newobj__",)),
        (_basic_inspect, ("getattr_static",)),
    )
    for name in names
)
_BASIC_WINDOW_COPY_TABLES = (vars(_basic_copy_module).get("_copy_dispatch"),
                             vars(_basic_copy_module).get("dispatch_table"))
_BASIC_WINDOW_COPY_HOOKS = tuple(
    (owner, name, _basic_inspect.getattr_static(owner, name, None))
    for owner in (_basic_window_timed.TimedJointPath,)
    for name in ("__copy__", "__reduce_ex__", "__reduce__", "__getstate__", "__setstate__",
                 "__new__", "__getattribute__", "__setattr__")
)


def _basic_window_authority(execution: Any, policy: Any, path: Any, tracker: Any, state: Any) -> bool:
    """Recognize this worker's closed, read-only window call chain."""
    import sys

    import numpy as np

    if any(getattr(module, name, None) is not original for module, name, original in _BASIC_WINDOW_MODULES):
        return False
    if (WholeBodyCommand is not _basic_window_dto.WholeBodyCommand
            or WholeBodyReferenceFrame is not _basic_window_dto.WholeBodyReferenceFrame
            or WholeBodyReferenceWindow is not _basic_window_dto.WholeBodyReferenceWindow
            or WholeBodyState is not _basic_window_dto.WholeBodyState
            or _NominalTransferGuardReceipt is not _basic_window_serial._NominalTransferGuardReceipt):
        return False
    instances = {RevoluteDoorExecution: execution, _basic_window_serial.SerialDoorHandoff: policy,
                 _basic_window_timed.TimedJointPath: path, _basic_window_feedback.FeedbackJointTracker: tracker}
    for owner, name, original in _BASIC_WINDOW_METHODS:
        if _basic_inspect.getattr_static(owner, name, None) is not original:
            return False
        instance = instances.get(owner)
        if instance is not None and _basic_inspect.getattr_static(instance, name, None) is not original:
            return False
    pin = sys.modules.get("pinocchio")
    configuration = execution._reference_window_configuration
    if (pin is None or type(state) is not WholeBodyState or type(state.world_from_model) is not pin.SE3
            or type(configuration) is not _basic_window_math._ReferenceWindowConfiguration
            or policy._reference_window_configuration is not configuration
            or type(configuration.frame_period_s) is not float or type(configuration.duration_s) is not float
            or type(configuration.intervals) is not int):
        return False

    def coordinates(values: Any) -> bool:
        return (type(values) in (dict, MappingProxyType)
                and all(type(name) is str and type(value) in (float, int) for name, value in values.items()))

    if not all(coordinates(values) for values in (state.positions, policy.held_positions,
                                                 policy.carrier_positions, policy._carrier_measured_positions,
                                                 execution._held_positions,
                                                 execution._owned_captured_hold_positions,
                                                 execution._captured_hold_sources,
                                                 policy._owned_captured_hold_positions)):
        return False
    if not execution._owned_hold_basic_authority():
        return False
    if (type(execution._transfer_limits) is not dict
            or any(type(name) is not str or not coordinates(values)
                   for name, values in execution._transfer_limits.items())):
        return False
    dispatch, registry = _BASIC_WINDOW_COPY_TABLES
    if (vars(_basic_copy_module).get("_copy_dispatch") is not dispatch
            or vars(_basic_copy_module).get("dispatch_table") is not registry
            or _basic_copyreg.dispatch_table is not registry or type(dispatch) is not dict or type(registry) is not dict
            or type(path) in dispatch or type(path) in registry or type(vars(path)) is not dict):
        return False
    for owner, name, original in _BASIC_WINDOW_COPY_HOOKS:
        if (_basic_inspect.getattr_static(owner, name, None) is not original or name in vars(path)):
            return False

    def plain(q: Any) -> bool:
        return q is None or (type(q) is np.ndarray and q.shape == (execution.robot.model.nq,)
                             and q.dtype == np.dtype(float))

    if not all(plain(q) for q in (path._current_q, path._full_reference_q, policy._entry_full_reference_q,
                                 policy.transfer_command_q, execution.command_q)):
        return False
    if tracker is not None and (type(tracker) is not _basic_window_feedback.FeedbackJointTracker
                               or not coordinates(tracker._owned_captured_hold_positions)
                               or not all(plain(q) for q in (tracker._command_q, tracker._reference_q,
                                                            tracker._consumed_reference_q))):
        return False
    preview = policy._reference_window_preview
    return bool(preview is None or (type(preview) is _basic_window_timed._TimedReferencePreview
                                    and preview.owner is path
                                    and all(plain(q) for q in (preview.start_q, preview.target_q,
                                                              preview.full_reference_q))))


_BASIC_WINDOW_AUTHORITY = _basic_window_authority
