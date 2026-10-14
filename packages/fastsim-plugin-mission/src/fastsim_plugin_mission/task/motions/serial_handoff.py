"""Serial contact transfer with measured gates and bounded numerical admission.

This policy owns the task stages. Geometry proposes routes, the numerical planner
checks the full robot, and transfer executes its timed joint path with fresh checks.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace
from itertools import product
from typing import Any


class _SerialDoorQuietPause(Exception):
    """A checked transfer retains the applied drive without advancing its path."""

    def __init__(self, phase: str, timestamp: float, phase_deadline_s: float,
                 tracking_deadline_s: float | None) -> None:
        super().__init__("released door is waiting for its original quiet window")
        self.phase = phase
        self.timestamp = timestamp
        self.phase_deadline_s = phase_deadline_s
        self.tracking_deadline_s = tracking_deadline_s


@dataclass(frozen=True, slots=True)
class _EntryCommandCheckpoint:
    owner: Any
    path: Any
    path_checkpoint: Any
    timestamp: float
    last_progress: float
    best_error: float
    deadline_s: float


class SerialDoorHandoff:
    def __init__(self, config: Any, motion: Any, robot: Any) -> None:
        import numpy as np

        from .incremental_release import IncrementalRelease
        from .push_region import DoorPushRegion

        self.config, self.motion, self.robot = config, motion, robot
        spec = motion.handoff
        self.pull, self.push = config.effectors[spec.pull_effector], config.effectors[spec.push_effector]
        if self.pull.frame != motion.ee or self.push.frame != motion.secondary_frame:
            raise ValueError("handoff effector frames do not match the motion")
        if set(self.pull.contact_frames) != set(motion.contact.robot_frames):
            raise ValueError("pull contact frames do not match the established grasp")
        if set(self.pull.contact_frames) & set(self.push.contact_frames):
            raise ValueError("handoff contact frames must be disjoint")
        if not self.pull.open_joints or set(self.pull.open_joints) & set(self.push.open_joints):
            raise ValueError("handoff requires independent release joints")
        self.release = IncrementalRelease(config, motion, robot, self.pull)
        self.release._physical_opening_fraction = .0625
        self.region = DoorPushRegion(config.alignment_tolerance_m)
        self.push_body_geometry = self._tool_geometry(self.push.frame)
        self.pull_body_geometry = self._tool_geometry(self.pull.frame)
        for preset, geometry in ((self.pull, self.pull_body_geometry), (self.push, self.push_body_geometry)):
            frames = {robot.model.frames[item.parentFrame].name for item in geometry}
            if not set(preset.contact_frames) <= frames:
                raise ValueError("handoff contact geometry must belong to its declared tool subtree")
        self.phase = "pull"
        self.started: float | None = None
        self.last_time: float | None = None
        self._previous_capture_planned = False
        self._previous_capture_holding_plan = False
        self._release_planning_capture = False
        self._pending_held_release_plan: tuple[float, tuple[tuple[str, float], ...]] | None = None
        self._release_planning_credit_marker: tuple[tuple[str, float], ...] | None = None
        self._pending_held_transfer_plan: tuple[float, str] | None = None
        self.waiting_world: Any = None
        self.reference_world: Any = None
        self.hold: Any = None
        self._measured_transfer_hold_failure: dict[str, Any] | None = None
        self.frame_targets: dict[str, Any] = {}
        self.planner: Any = None
        self.transfer_factory: Any = None
        self.transfer_path: Any = None
        self.entry_transfer_path: Any = None
        self.transfer_command_q: Any = None
        self.transfer_reference_world: Any = None
        self.held_positions: dict[str, float] = {}
        # The ordinary branch holds the carrier until measured withdrawal.
        # A complete checked whole-body alternative can free authored axes
        # while preserving the waiting tool's physical world pose.
        self.carrier_joints = self._shared_ancestors()
        self.carrier_positions: dict[str, float] = {}
        self.withdrawal_strategy = "carrier_held"
        self.wholebody_withdrawal_certified = False
        self._body_withdrawal_path: Any = None
        # Native capture binds the authoritative rigid door descendants here.
        # The two declared bodies also permit SDK-free geometric unit scenes.
        self.swept_obstacle_names = (motion.handoff.push_geometry, motion.contact.geometry)
        self.waypoints: list[dict[str, Any]] = []
        self.entry_route: Any = None
        self.entry_route_proposal: dict[str, Any] | None = None
        self.entry_revalidated = False
        self.certificate: Any = None
        self.certified_angle: float | None = None
        self.last_attempt_angle: float | None = None
        self.last_attempt_positions: Any = None
        self.withdrawal: Any = None
        self._release_exit_failure: Any = None
        self._release_search_positions: Any = None
        self._issued_positions: Any = None
        self._release_compound_capture_time: float | None = None
        self._release_route_proposal_pending = False
        self._preflight_rejected = False
        self.release_drive_ready = False
        self.raw_partial_release_clear = False
        self.release_unloading = False
        self.release_clearance_opening = False
        self._release_clearance_opening_positions: dict[str, float] | None = None
        self._release_reserve_pending = False
        self._release_reserve_opening = False
        self._release_unload_goal_world: Any = None
        self._release_unload_start_world: Any = None
        self._release_unload_direction_world: Any = None
        self._release_unload_progress_time: float | None = None
        self._release_unload_progress_distance = 0.
        self.withdrawal_started = False
        self.withdrawal_plan_pending = False
        self.retreat_complete = False
        self.retreat_error: float | None = None
        self._parking_pending = False
        self._parking_goal_world: Any = None
        self._parking_reference_world: dict[str, Any] | None = None
        self._parking_anchor_world: Any = None
        self._parking_deadline_s: float | None = None
        self._parking_window_start_s: float | None = None
        self._parking_window_poses: dict[str, Any] | None = None
        self._parking_window_samples = 0
        self._parking_last_observation_s: float | None = None
        self._entry_command_checkpoint: _EntryCommandCheckpoint | None = None
        self._entry_deferred_deadline_s: float | None = None
        self._entry_command_transactions = False
        self.push_start_angle: float | None = None
        self.primary_cleared = False
        self.release_positions: dict[str, float] = {}
        self.release_targets: dict[str, float] = {}
        self.release_pose_offset: Any = None
        self.handle_clearance: float | None = None
        self.release_clearance: float | None = None
        self.release_path_clear = False
        self.hold_helper = True
        self.approach_complete = True
        self.approach_error: float | None = None
        self.inside_complete = False
        self.inside_error: float | None = None
        self.inside_path_clear: bool | None = None
        self.entry_frame_target: Any = None
        self.region_distance: float | None = None
        self.region_point: Any = np.zeros(3)
        self.contact_frame: str | None = None
        self.door_stationary = False
        self.door_quiet = False
        self.quiet_horizon_s = 0.
        self.quiet_speed_limit_rad_s = 0.
        self.stationary_since: float | None = None
        self.stationary_angle: float | None = None
        self.stage_started: float | None = None
        self.last_progress: float | None = None
        self.best_error = float("inf")
        self.plan_status = "not_checked"
        self.plan_attempts = 0
        self.compound_attempts: list[dict[str, Any]] = []
        self._compound_exit_candidate: int | None = None
        self.complete = False
        self.direction = 1
        self.goal_tolerance = .005
        self.predicted_duration_s = 0.
        self.certified_motion_steps = 0
        self.certified_release_steps = 0
        self.capture_interval_s = config.dt
        self.entry_waiting_world: Any = None
        self.admitted_frames: frozenset[str] = frozenset()
        self.progress_angle: float | None = None

    @property
    def stage(self) -> str:
        return self.phase

    def _tool_geometry(self, frame: str) -> tuple[Any, ...]:
        parent = self.robot.model.frames[self.robot.model.getFrameId(frame)].parentJoint
        result = []
        for geometry in self.robot.geometry.geometryObjects:
            joint = geometry.parentJoint
            while joint and joint != parent:
                joint = self.robot.model.parents[joint]
            if joint == parent:
                result.append(geometry)
        if not result:
            raise ValueError("handoff tool requires collision geometry")
        return tuple(result)

    def _points(self, geometries: Any) -> Any:
        import numpy as np

        points: list[Any] = []
        for geometry in geometries:
            geometry.geometry.computeLocalAABB()
            box = geometry.geometry.aabb_local
            pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
            points.extend(pose.act(np.array(corner)) for corner in product(*zip(box.min_, box.max_, strict=True)))
        return np.asarray(points)

    def _transition(self, phase: str, time: float) -> None:
        self.phase, self.stage_started, self.last_progress = phase, time, time
        self._entry_command_checkpoint = None
        self._entry_deferred_deadline_s = None
        self._reset_parking()
        if phase != "release":
            self.release_clearance_opening = False
            self._release_route_proposal_pending = False
        self.best_error = float("inf")
        if phase in {"pull", "enter", "contact", "push", "finish"}:
            self.carrier_positions.clear()

    def _shared_ancestors(self) -> tuple[str, ...]:
        model = self.robot.model

        def ancestors(frame: str) -> set[int]:
            joint = model.frames[model.getFrameId(frame)].parentJoint
            result = set()
            while joint:
                result.add(joint)
                joint = model.parents[joint]
            return result

        common = ancestors(self.pull.frame) & ancestors(self.push.frame)
        return tuple(name for name in self.robot.independent if model.getJointId(name) in common)

    def _check_carrier(self, state: Any) -> None:
        for name, target in self.carrier_positions.items():
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            error = float(state.positions[name]) - target
            if joint.nq == 2:
                error = math.atan2(math.sin(error), math.cos(error))
            tolerance = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                         else self.config.alignment_tolerance_rad)
            if not math.isfinite(error) or abs(error) > tolerance:
                raise RuntimeError(f"serial handoff shared carrier drift exceeded tolerance: {name}")

    def _transfer_holds(self, state: Any, *, carrier: bool | None = None) -> dict[str, float]:
        # Plan from the full measured state with zero carrier velocity. The
        # enclosing controller restores the captured native carrier reference
        # through its separately checked, bounded tracking correction.
        if carrier is None:
            carrier = (self.phase in {"settle", "release", "withdraw"}
                       and not (self.phase == "withdraw" and self.wholebody_withdrawal_certified))
        names = (*self.held_positions, *(self.carrier_joints if carrier else ()))
        return {name: state.positions[name] for name in names}

    def _moving_door(self, obstacles: Any) -> tuple[Any, ...]:
        names = tuple(self.swept_obstacle_names)
        if not names or len(set(names)) != len(names):
            raise ValueError("serial handoff requires unique captured moving-door geometry names")
        indexed = {item.name: item for item in obstacles}
        if len(indexed) != len(tuple(obstacles)) or any(name not in indexed for name in names):
            raise ValueError("serial handoff captured moving-door collision geometry is incomplete")
        return tuple(indexed[name] for name in names)

    def _exit_routes(self, state: Any, panel: Any, hinge: Any, axis: Any, obstacles: Any,
                     *, parking_margin: float = 0.) -> Any:
        from .door_exit_routes import exit_routes

        handle, = [item for item in obstacles if item.name == self.motion.contact.geometry]
        return exit_routes(
            self.robot, self.pull.frame, self.pull_body_geometry, handle, panel, hinge, axis,
            self.motion.door.target_angle_rad-state.measured_angle,
            self.config.safe_distance+self.config.alignment_tolerance_m+parking_margin,
            moving_geometry=self._moving_door(obstacles),
        )

    def _entry_exits(self, state: Any, panel: Any, hinge: Any, axis: Any, obstacles: Any) -> Any:
        """Prefer four parking candidates with 5 cm extra geometric clearance.

        Preserve the four ordinary proposals as bounded alternatives. The
        shared numerical budget limits the total attempts across both groups.
        """
        import numpy as np

        candidates = (*self._exit_routes(state, panel, hinge, axis, obstacles, parking_margin=.05)[:4],
                      *self._exit_routes(state, panel, hinge, axis, obstacles)[:4])
        unique: list[Any] = []
        for route in candidates:
            if not any(np.allclose(route[-1].homogeneous, previous[-1].homogeneous, rtol=0., atol=1e-9)
                       for previous in unique):
                unique.append(route)
        return tuple(unique)

    def _without_grasp(self, obstacles: Any) -> tuple[Any, ...]:
        frames = frozenset(self.robot.model.frames[item.parentFrame].name for item in self.pull_body_geometry)
        return tuple(replace(item, allowed_frames=item.allowed_frames-frames)
                     if item.name == self.motion.contact.geometry else item for item in obstacles)

    def _check_parked_tool(self, state: Any, hinge: Any, axis: Any, obstacles: Any,
                           *, measured_positions: Any = None) -> None:
        from .door_exit_routes import parked_tool_clear

        # Completion tolerance certifies frame arrival, not the actual passive
        # fingers or the later door arc. Use every current measured coordinate;
        # the support hint supplies only a separating direction, never a pose.
        q = self.robot.configuration(state.positions)
        raw = state.positions if measured_positions is None else measured_positions
        try:
            self.robot.update(self.robot.configuration(raw))
            measured = self.robot.pose(self.pull.frame)
            if not parked_tool_clear(
                self.robot, self.pull.frame, self.pull_body_geometry, measured,
                self._moving_door(obstacles), hinge, axis,
                self.motion.door.target_angle_rad-state.measured_angle, self.config.safe_distance,
                support_direction=self.withdrawal,
            ):
                self.complete = False
                raise RuntimeError("serial handoff measured parked tool is uncertified for the remaining door sweep")
        finally:
            self.robot.update(q)

    def _same_failed_release_search(self, state: Any, obstacles: Any) -> bool:
        """Reuse a rejection only while its measured inputs remain nearby.

        This never admits a path. Geometry and physical opening admission still
        run on every capture; a new measured jaw configuration renews the search.
        """
        import numpy as np
        import pinocchio as pin

        if self._release_exit_failure is None:
            return False
        angle, positions, root, waiting, withdrawal, previous = self._release_exit_failure
        measured = state.positions if self._release_search_positions is None else self._release_search_positions
        def same_pose(first: Any, second: Any) -> bool:
            if first is None or second is None:
                return first is second
            return bool(np.linalg.norm(first.translation-second.translation) <= self.config.alignment_tolerance_m*.25
                        and np.linalg.norm(pin.log3(first.rotation.T@second.rotation))
                        <= self.config.alignment_tolerance_rad*.25)

        if not same_pose(root, state.world_from_model) or not same_pose(waiting, self.waiting_world):
            return False
        if withdrawal is None or self.withdrawal is None:
            if withdrawal is not self.withdrawal:
                return False
        elif np.linalg.norm(withdrawal-self.withdrawal) > self.config.alignment_tolerance_m*.25:
            return False
        if abs(state.measured_angle-angle) > self.config.alignment_tolerance_rad*.25:
            return False
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            change = float(measured[name])-positions[name]
            if joint.nq == 2:
                change = math.atan2(math.sin(change), math.cos(change))
            tolerance = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                         else self.config.alignment_tolerance_rad)
            if not math.isfinite(change) or abs(change) > tolerance*.25:
                return False
        if tuple(item.name for item in obstacles) != tuple(item[0] for item in previous):
            return False
        window = max(.2, 2*self.config.dt)
        for obstacle, (_, shape, pose, linear, angular, allowed) in zip(obstacles, previous, strict=True):
            if (obstacle.shape is not shape or obstacle.allowed_frames != allowed
                    or not same_pose(pose, obstacle.pose)
                    or np.linalg.norm(obstacle.linear_velocity-linear)*window > self.config.alignment_tolerance_m*.25
                    or np.linalg.norm(obstacle.angular_velocity-angular)*window
                    > self.config.alignment_tolerance_rad*.25):
                return False
        return True

    def _release_exit(self, state: Any, panel: Any, hinge: Any, axis: Any,
                      current: Any, waiting: Any, obstacles: Any,
                      *, normal: Any = None, direction: Any = None) -> Any:
        from .door_entry_routes import route_clear
        from .door_exit_routes import parked_tool_clear

        angle = self.motion.door.target_angle_rad-state.measured_angle
        clearance = self.config.safe_distance+self.config.alignment_tolerance_m
        if self.withdrawal is not None:
            endpoint = current.copy()
            endpoint.translation += self.withdrawal
            route = (endpoint,)
            # Keep the full-robot admitted direction while its actual partial
            # aperture still certifies the corridor and future parking arc.
            # A geometrically shorter, numerically rejected ray must not steal
            # this reference on the next release capture.
            if (parked_tool_clear(self.robot, self.pull.frame, self.pull_body_geometry, endpoint,
                                  self._moving_door(obstacles), hinge, axis, angle, clearance)
                    and route_clear(self.robot, self.pull.frame, self.pull_body_geometry, route,
                                    obstacles, self.config.safe_distance)):
                self._release_exit_failure = None
                return route
        if self._same_failed_release_search(state, obstacles):
            return None
        alternatives = self._exit_routes(state, panel, hinge, axis, obstacles)[:4]
        q = self.robot.configuration(state.positions)
        held = {**self._transfer_holds(state), **{name: state.positions[name] for name in self.pull.open_joints}}
        planned = False
        try:
            for route in alternatives:
                if not route_clear(self.robot, self.pull.frame, self.pull_body_geometry, route,
                                   obstacles, self.config.safe_distance):
                    continue
                planned = True
                plan = self.planner.plan(q, ({self.pull.frame: route[-1], self.push.frame: waiting},), obstacles, held)
                self.plan_status = "release_exit_"+plan.status
                if plan.success:
                    self._release_exit_failure = None
                    return route
            if normal is not None and direction is not None:
                route = self._plan_body_transfer(state, panel, normal, hinge, axis, direction, waiting, obstacles)
                if route is not None:
                    self._release_exit_failure = None
                    self.withdrawal_strategy = "whole_body"
                    return route
            if planned:
                measured = state.positions if self._release_search_positions is None else self._release_search_positions
                self._release_exit_failure = (
                    state.measured_angle, {name: float(measured[name]) for name in self.robot.independent},
                    state.world_from_model.copy(), None if self.waiting_world is None else self.waiting_world.copy(),
                    None if self.withdrawal is None else self.withdrawal.copy(),
                    tuple((item.name, item.shape, item.pose.copy(), item.linear_velocity.copy(),
                           item.angular_velocity.copy(), item.allowed_frames) for item in obstacles),
                )
            return None
        finally:
            self.robot.update(q)
            if planned:
                self.planner.execution.reset(posture=q)

    def _rebase(self, world_from_model: Any) -> None:
        """Keep admitted physical targets fixed when the model frame changes."""
        import numpy as np
        import pinocchio as pin

        if self.transfer_reference_world is not None:
            difference = world_from_model.inverse()*self.transfer_reference_world
            if (np.linalg.norm(difference.translation) > self.config.alignment_tolerance_m
                    or np.linalg.norm(pin.log3(difference.rotation)) > self.config.alignment_tolerance_rad):
                raise RuntimeError("timed transfer model reference changed; replanning is required")
        if self.reference_world is not None:
            change = world_from_model.inverse()*self.reference_world
            if self.hold is not None:
                self.hold = change*self.hold
            if self.withdrawal is not None:
                self.withdrawal = change.rotation@self.withdrawal
            if self.entry_route is not None:
                self.entry_route = tuple(change*pose for pose in self.entry_route)
            self.waypoints = [{frame: change*pose for frame, pose in goals.items()} for goals in self.waypoints]
        self.reference_world = world_from_model.copy()

    def _time_plan(self, plan: Any) -> Any:
        if not plan.success:
            raise RuntimeError("a rejected transfer prefix cannot be timed for execution")
        if self.transfer_factory is None:
            raise RuntimeError("serial handoff requires a timed transfer factory")
        return self.transfer_factory(plan)

    def _body_holds(self, positions: Any) -> dict[str, float]:
        # Only the author's explicitly free coordinates may enter this branch.
        # Configured locks and physical inactive closure coordinates stay held.
        free = set(self.motion.free_joints)-set(self.config.held_joints)-set(self.held_positions)
        return {name: positions[name] for name in self.robot.independent if name not in free}

    def _strict_tool_frames(self) -> tuple[str, ...]:
        return tuple(sorted({self.robot.model.frames[item.parentFrame].name
                             for item in (*self.pull_body_geometry, *self.push_body_geometry)}))

    def _steady_transfer_targets(self, state: Any) -> dict[str, Any]:
        if self.phase == "withdraw":
            targets = {self.push.frame: state.world_from_model.inverse()*self.waiting_world}
            if self._parking_pending:
                targets[self.pull.frame] = state.world_from_model.inverse()*self._parking_goal_world
            elif self.retreat_complete:
                targets[self.pull.frame] = self.hold
            return targets
        return {self.pull.frame: self.hold}

    def _check_measured_transfer_hold(self, state: Any) -> None:
        import numpy as np
        import pinocchio as pin

        self._measured_transfer_hold_failure = None
        if not self.wholebody_withdrawal_certified or self.phase not in {"withdraw", "enter"}:
            return
        q = self.robot.configuration(state.positions)
        try:
            self.robot.update(self.robot.configuration(self._release_search_positions))
            for frame, target in self._steady_transfer_targets(state).items():
                actual = self.robot.pose(frame)
                if (np.linalg.norm(actual.translation-target.translation) > self.config.alignment_tolerance_m
                        or np.linalg.norm(pin.log3(target.rotation.T@actual.rotation))
                        > self.config.alignment_tolerance_rad):
                    position = float(np.linalg.norm(actual.translation-target.translation))
                    rotation = float(np.linalg.norm(pin.log3(target.rotation.T@actual.rotation)))
                    self._measured_transfer_hold_failure = {
                        "source": "measured_transfer_hold", "sim_time_s": state.timestamp, "frame": frame,
                        "target_model_se3": target.homogeneous.tolist(),
                        "target_world_se3": (state.world_from_model*target).homogeneous.tolist(),
                        "actual_model_se3": actual.homogeneous.tolist(),
                        "actual_world_se3": (state.world_from_model*actual).homogeneous.tolist(),
                        "position_residual_m": position if math.isfinite(position) else None,
                        "rotation_residual_rad": rotation if math.isfinite(rotation) else None,
                        "position_residual_finite": math.isfinite(position),
                        "rotation_residual_finite": math.isfinite(rotation),
                        "position_limit_m": self.config.alignment_tolerance_m,
                        "rotation_limit_rad": self.config.alignment_tolerance_rad,
                    }
                    raise RuntimeError(f"serial whole-body transfer measured world hold exceeded tolerance: {frame}")
        finally:
            self.robot.update(q)

    def check_transfer_command(self, state: Any, start_q: Any, end_q: Any,
                               hinge: Any, axis: Any, obstacles: Any, *,
                               reference_q: Any = None, previous_command_q: Any = None) -> None:
        """Reject before publication unless every transfer command segment passes."""
        failure = self._transfer_command_failure(
            state, start_q, end_q, hinge, axis, obstacles, reference_q=reference_q,
            previous_command_q=previous_command_q,
        )
        if failure is not None:
            raise RuntimeError(failure)

    def _transfer_command_failure(self, state: Any, start_q: Any, end_q: Any,
                                  hinge: Any, axis: Any, obstacles: Any, *,
                                  reference_q: Any = None, previous_command_q: Any = None) -> str | None:
        """Check nominal holds, absolute geometry and new drive displacement.

        Existing drive preload is not the measured tool pose. Its change is
        budgeted relative to the previous issued target and this raw capture;
        measured and nominal world holds retain their original tolerances.
        This local setpoint budget does not predict physical servo response.
        """
        from .cartesian_frame_plan import validate_cartesian_path
        from .door_exit_routes import parked_tool_clear

        if not self.wholebody_withdrawal_certified or self.phase not in {"withdraw", "enter"}:
            return None

        def parked(q: Any) -> str | None:
            self.robot.update(q)
            return None if parked_tool_clear(
                self.robot, self.pull.frame, self.pull_body_geometry, self.robot.pose(self.pull.frame),
                self._moving_door(obstacles), hinge, axis,
                self.motion.door.target_angle_rad-state.measured_angle, self.config.safe_distance,
                support_direction=self.withdrawal,
            ) else "parked_tool_path_uncertified"

        held = self._body_holds(self.robot.positions(start_q))
        steady = self._steady_transfer_targets(state)
        frames = self._strict_tool_frames()
        guard = parked if self.phase == "enter" or self.retreat_complete or self._parking_pending else None
        try:
            if (reference_q is None) != (previous_command_q is None):
                raise ValueError("serial transfer requires both nominal and previous drive references")
            if reference_q is not None:
                command_positions = self.robot.positions(end_q)

                def synchronized(q: Any) -> Any:
                    positions = self.robot.positions(q)
                    # Use the submitted legal held coordinates for references;
                    # raw first-segment geometry and held recovery stay checked.
                    positions.update({name: command_positions[name] for name in held})
                    return self.robot.configuration(positions)

                reference = synchronized(reference_q)
                previous = synchronized(previous_command_q)
                failure = validate_cartesian_path(
                    self.planner, (start_q, reference), obstacles, held, steady_targets=steady,
                    strict_tool_frames=frames, state_guard=guard,
                )
                if failure is not None:
                    return f"serial whole-body transfer reference rejected: {failure}"
                self.robot.update(start_q)
                measured = {frame: self.robot.pose(frame).copy() for frame in steady}
                self.robot.update(previous)
                drive_targets = {frame: self.robot.pose(frame)*measured[frame].inverse()*target
                                 for frame, target in steady.items()}
                failure = validate_cartesian_path(
                    self.planner, (previous, end_q), obstacles, held, steady_targets=drive_targets,
                    strict_tool_frames=frames, state_guard=guard,
                )
                if failure is not None:
                    return f"serial whole-body transfer command rejected: {failure} (previous drive segment)"
            failure = validate_cartesian_path(
                self.planner, (start_q, end_q), obstacles, held,
                steady_targets=steady if reference_q is None else {}, strict_tool_frames=frames, state_guard=guard,
            )
            if failure is not None:
                return f"serial whole-body transfer command rejected: {failure} (raw absolute segment)"
            if self.phase == "enter" and reference_q is not None:
                import numpy as np
                import pinocchio as pin

                displacement = pin.difference(self.robot.model, previous, end_q)
                increments = np.asarray([displacement[self.robot.model.joints[self.robot.model.getJointId(name)].idx_v]
                                         for name in self.robot.independent if name not in held])
                if not np.isfinite(increments).all():
                    return "serial whole-body transfer command rejected: nonfinite_entry_drive_increment"
                if np.max(np.abs(increments), initial=0.) > 1e-12:
                    self.robot.update(end_q)
                    proposed = self.robot.pose(self.pull.frame)
                    actual, target = measured[self.pull.frame], steady[self.pull.frame]
                    drive = drive_targets[self.pull.frame]
                    before = np.asarray([np.linalg.norm(actual.translation-target.translation),
                                         np.linalg.norm(pin.log3(target.rotation.T@actual.rotation))])
                    after = np.asarray([np.linalg.norm(proposed.translation-drive.translation),
                                        np.linalg.norm(pin.log3(drive.rotation.T@proposed.rotation))])
                    if not np.isfinite(before).all() or not np.isfinite(after).all():
                        return "serial whole-body transfer command rejected: nonfinite_entry_steady_drive_residual"
                    quarter = .25*np.asarray([self.config.alignment_tolerance_m,
                                             self.config.alignment_tolerance_rad])
                    scale = max(1., *(float(np.max(np.abs(pose.translation)))
                                     for pose in (actual, target, drive, proposed)))
                    roundoff = 64*np.finfo(float).eps*np.asarray([scale, max(1., before[1], after[1])])
                    outside = before > quarter
                    admitted = np.all(after <= np.where(outside, before+roundoff, quarter))
                    if (not admitted or (np.any(outside)
                                         and not np.any(outside & (after < before-roundoff)))):
                        return "serial whole-body transfer command rejected: entry_steady_drive_reserve"
            if self.phase == "withdraw" and not self.retreat_complete and reference_q is not None:
                import numpy as np
                import pinocchio as pin

                displacement = pin.difference(self.robot.model, previous, end_q)
                increments = np.asarray([displacement[self.robot.model.joints[self.robot.model.getJointId(name)].idx_v]
                                         for name in self.robot.independent if name not in held])
                if not np.isfinite(increments).all():
                    return "serial whole-body transfer command rejected: nonfinite_withdrawal_drive_increment"
                # A new body setpoint retains the release endpoint reserve.
                # An unchanged preload still needs every original 2 mm guard;
                # this current-capture margin does not predict passive drift.
                if (np.max(np.abs(increments), initial=0.) > 1e-12
                        and not self._issued_release_handle_ready(end_q, obstacles)):
                    return "serial whole-body transfer command rejected: withdrawal_issued_handle_reserve"
            return None
        finally:
            self.robot.update(start_q)

    def _compound_attempt(self, stage: str, index: int, goals: Any, state: Any) -> dict[str, Any]:
        attempt = {
            "stage": stage, "candidate_index": index,
            "exit_candidate_index": self._compound_exit_candidate,
            "sim_time_s": state.timestamp,
            "goals_model_se3s": [
                {name: pose.homogeneous.tolist() for name, pose in targets.items()} for targets in goals
            ],
            "plan_status": None, "status": "not_checked",
        }
        self.compound_attempts.append(attempt)
        return attempt

    def _cartesian_plan(self, q: Any, goals: Any, obstacles: Any, held: Any, steady: Any,
                        *, state: Any = None, hinge: Any = None, axis: Any = None,
                        attempt: dict[str, Any] | None = None) -> Any:
        import numpy as np
        import pinocchio as pin

        from ...trajectory import TrajectoryError
        from .cartesian_frame_plan import checked_cartesian_plan, validate_cartesian_path
        from .door_exit_routes import parked_tool_clear

        def nominal_guard(candidate: Any) -> str | None:
            self.robot.update(candidate)
            # Keep reference interpolation inside a smaller holding budget;
            # measured and motor-command admission retain their original limits.
            for frame, target in steady.items():
                measured = self.robot.pose(frame)
                position = float(np.linalg.norm(measured.translation-target.translation))
                rotation = float(np.linalg.norm(pin.log3(target.rotation.T@measured.rotation)))
                if (not math.isfinite(position) or not math.isfinite(rotation)
                        or position > .25*self.config.alignment_tolerance_m
                        or rotation > .25*self.config.alignment_tolerance_rad):
                    return f"nominal_steady_frame_pose:{frame}"
            if state is None:
                return None
            return None if parked_tool_clear(
                self.robot, self.pull.frame, self.pull_body_geometry, self.robot.pose(self.pull.frame),
                self._moving_door(obstacles), hinge, axis,
                self.motion.door.target_angle_rad-state.measured_angle, self.config.safe_distance,
                support_direction=self.withdrawal,
            ) else "parked_tool_path_uncertified"

        guard = nominal_guard if steady or state is not None else None
        options = dict(steady_targets=steady, strict_tool_frames=self._strict_tool_frames(), state_guard=guard)
        plan = checked_cartesian_plan(self.planner, q, goals, obstacles, held, **options)
        self.plan_status = "cartesian_"+plan.status
        if attempt is not None:
            attempt.update(plan_status=plan.status, status=plan.status, steps=plan.steps,
                           completed_segments=plan.completed_segments,
                           max_position_residual_m=(plan.max_position_residual_m
                                                    if math.isfinite(plan.max_position_residual_m) else None),
                           max_rotation_residual_rad=(plan.max_rotation_residual_rad
                                                     if math.isfinite(plan.max_rotation_residual_rad) else None))
        if not plan.success:
            return None
        try:
            timed = self._time_plan(plan)
        except TrajectoryError as error:
            if error.code != "BUDGET_EXCEEDED":
                raise
            self.plan_status = "cartesian_timing_budget_exceeded"
            if attempt is not None:
                attempt["status"] = "timing_budget_exceeded"
            return None
        timed_callback_count = 0

        def timed_guard(candidate: Any) -> str | None:
            nonlocal timed_callback_count
            index = timed_callback_count
            timed_callback_count += 1
            reason = nominal_guard(candidate)
            if attempt is not None and reason is not None and reason.startswith("nominal_steady_frame_pose:"):
                frame = reason.removeprefix("nominal_steady_frame_pose:")
                target, actual = steady[frame], self.robot.pose(frame)
                position = float(np.linalg.norm(actual.translation-target.translation))
                rotation = float(np.linalg.norm(pin.log3(target.rotation.T@actual.rotation)))
                # This is the actual final checker callback, not a timed knot
                # or an earlier rejected simplification probe's sample index.
                attempt["timed_state_guard_failure"] = {
                    "source": "timed_state_guard", "callback_index_zero_based": index,
                    "candidate_model_q": candidate.tolist(), "frame": frame,
                    "position_residual_m": position if math.isfinite(position) else None,
                    "rotation_residual_rad": rotation if math.isfinite(rotation) else None,
                    "position_residual_finite": math.isfinite(position),
                    "rotation_residual_finite": math.isfinite(rotation),
                    "quarter_position_limit_m": .25*self.config.alignment_tolerance_m,
                    "quarter_rotation_limit_rad": .25*self.config.alignment_tolerance_rad,
                    "target_model_se3": target.homogeneous.tolist(),
                }
            return reason

        timed_options = {**options, "state_guard": timed_guard if guard is not None else None}
        failure = validate_cartesian_path(self.planner, timed.configurations, obstacles, held, **timed_options)
        if failure is not None:
            self.plan_status = "timed_cartesian_"+failure
            if attempt is not None:
                attempt["status"] = "timed_"+failure
            return None
        if attempt is not None:
            attempt.update(timed_sample_count=timed.sample_count,
                           timed_duration_s=timed.sample_count*self.config.dt)
        return plan, timed

    def _body_entry(self, state: Any, panel: Any, normal: Any, hinge: Any, axis: Any,
                    direction: float, q: Any, obstacles: Any, *, parked_hold: Any = None) -> Any:
        self.robot.update(q)
        parked = self.robot.pose(self.pull.frame).copy() if parked_hold is None else parked_hold.copy()
        held = self._body_holds(self.robot.positions(q))
        routes = self._clear_entry_routes(panel, normal, hinge, axis, direction, obstacles)[:4]
        if not routes:
            self.plan_status = "body_entry_no_clear_route"
        for index, route in enumerate(routes):
            goals = tuple({self.pull.frame: parked, self.push.frame: pose} for pose in route)
            candidate = self._cartesian_plan(
                q, goals,
                obstacles, held, {self.pull.frame: parked}, state=state, hinge=hinge, axis=axis,
                attempt=self._compound_attempt("body_entry", index, goals, state),
            )
            if candidate is not None:
                return candidate, route
        return None

    def _entry_start_recovery(self, state: Any, raw_q: Any, legal_q: Any, hold: Any,
                              hinge: Any, axis: Any, obstacles: Any) -> str | None:
        """Admit the controller's numerical model without changing its raw seed."""
        import numpy as np

        from .cartesian_frame_plan import validate_cartesian_path
        from .door_exit_routes import parked_tool_clear

        raw, legal = self.robot.positions(raw_q), self.robot.positions(legal_q)
        for name in self.robot.independent:
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if joint.nq != 1:
                if raw[name] != legal[name]:
                    return f"start_model_coordinate_changed:{name}"
                continue
            low = self.robot.model.lowerPositionLimit[joint.idx_q]
            high = self.robot.model.upperPositionLimit[joint.idx_q]
            if not low <= legal[name] <= high:
                return f"start_model_joint_limit:{name}"
            if raw[name] == legal[name]:
                continue
            if legal[name] != min(high, max(low, raw[name])):
                return f"start_model_projection_mismatch:{name}"
            roundoff = 32*np.finfo(np.float32).eps*max(1., abs(legal[name]))
            error = abs(raw[name]-legal[name])
            if error <= roundoff:
                continue
            # Only the existing inactive passive-limit model allowance can
            # exceed roundoff. An active joint never gains a physical tolerance
            # as a new clipping or IK-seed budget.
            tolerance = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                         else self.config.alignment_tolerance_rad)
            if self.robot.model.effortLimit[joint.idx_v] != 0. or error > tolerance:
                return f"start_model_roundoff_exceeded:{name}"

        def parked(q: Any) -> str | None:
            self.robot.update(q)
            return None if parked_tool_clear(
                self.robot, self.pull.frame, self.pull_body_geometry, self.robot.pose(self.pull.frame),
                self._moving_door(obstacles), hinge, axis,
                self.motion.door.target_angle_rad-state.measured_angle, self.config.safe_distance,
                support_direction=self.withdrawal,
            ) else "parked_tool_recovery_uncertified"

        return validate_cartesian_path(
            self.planner, (raw_q, legal_q), self._without_grasp(obstacles), self._body_holds(legal),
            steady_targets={self.pull.frame: hold,
                            self.push.frame: state.world_from_model.inverse()*self.waiting_world},
            strict_tool_frames=self._strict_tool_frames(), state_guard=parked,
        )

    def _plan_body_transfer(self, state: Any, panel: Any, normal: Any, hinge: Any, axis: Any,
                            direction: float, waiting: Any, obstacles: Any, *, exits: Any = None) -> Any:
        """Admit withdrawal and its entry continuation before freeing the carrier.

        This bounded alternative uses the same raw branch and public kinematics
        while holding the waiting tool's complete world pose. No rejected prefix
        changes a physical hold or becomes an executable reference.
        """
        import numpy as np

        from .door_entry_routes import route_clear
        from .door_exit_routes import _shorter_parked_exit, parked_tool_clear

        self.compound_attempts = []
        self._compound_exit_candidate = None
        self.inside_path_clear = False
        self.plan_status = "body_transfer_no_clear_exit_route"
        raw = state.positions if self._release_search_positions is None else self._release_search_positions
        held = self._body_holds(raw)
        if not set(self.carrier_joints)-set(held):
            return None
        q = self.robot.configuration(raw)
        previous_withdrawal = self.withdrawal
        try:
            self.robot.update(q)
            routes = self._exit_routes(state, panel, hinge, axis, obstacles)[:4] if exits is None else exits
            pending = [(index, route, False) for index, route in enumerate(routes)]
            numeric_runs = 0
            while pending:
                # A shorter geometric alternative shares the original four
                # numerical exit attempts; explicitly supplied routes retain
                # their caller-owned search budget and ordering.
                if exits is None and numeric_runs >= 4:
                    break
                index, route, shortening = pending.pop(0)
                self._compound_exit_candidate = index
                self.robot.update(q)
                refinement: dict[str, Any] | None = None
                if shortening:
                    original_endpoint = route[-1]
                    shorter = _shorter_parked_exit(
                        self.robot, self.pull.frame, self.pull_body_geometry, original_endpoint,
                        self._moving_door(obstacles), hinge, axis,
                        self.motion.door.target_angle_rad-state.measured_angle,
                        self.config.safe_distance+self.config.alignment_tolerance_m,
                    )
                    if shorter is None:
                        continue
                    route, checks = shorter
                    start = self.robot.pose(self.pull.frame).translation
                    fraction = float(np.linalg.norm(route[-1].translation-start)
                                     / np.linalg.norm(original_endpoint.translation-start))
                    refinement = {
                        "parked_geometry_checks": checks, "length_fraction": fraction,
                        "original_goal_model_se3": original_endpoint.homogeneous.tolist(),
                    }
                if not route_clear(self.robot, self.pull.frame, self.pull_body_geometry, route,
                                   obstacles, self.config.safe_distance):
                    continue
                goals = ({self.pull.frame: route[-1], self.push.frame: waiting},)
                attempt = self._compound_attempt("body_exit", index, goals, state)
                attempt["exit_variant"] = "original" if refinement is None else "sweep_shortened"
                if refinement is not None:
                    attempt["exit_refinement"] = refinement
                numeric_runs += 1
                candidate = self._cartesian_plan(
                    q, goals,
                    obstacles, held, {self.push.frame: waiting},
                    attempt=attempt,
                )
                if candidate is None:
                    if (exits is None and not shortening and numeric_runs < 4
                            and self.plan_status == "cartesian_cartesian_ik_rejected"):
                        # Defer geometry work as well as IK until every original
                        # branch has run, and only use its unspent numeric budget.
                        pending.append((index, route, True))
                    continue
                plan, timed = candidate
                self.robot.update(plan.configurations[-1])
                retreat = self.robot.pose(self.pull.frame).copy()
                if not parked_tool_clear(
                    self.robot, self.pull.frame, self.pull_body_geometry, retreat,
                    self._moving_door(obstacles), hinge, axis,
                    self.motion.door.target_angle_rad-state.measured_angle,
                    self.config.safe_distance+self.config.alignment_tolerance_m,
                ):
                    self.plan_status = "cartesian_exit_parking_uncertified"
                    attempt["status"] = "exit_parking_uncertified"
                    continue
                self.robot.update(q)
                self.withdrawal = retreat.translation-self.robot.pose(self.pull.frame).translation
                entry = self._body_entry(state, panel, normal, hinge, axis, direction,
                                         plan.configurations[-1], obstacles)
                if entry is None:
                    continue
                (certificate, entry_timed), entry_route = entry
                self.certificate = certificate
                self._body_withdrawal_path = timed
                self.entry_transfer_path = entry_timed
                self.entry_route = tuple(pose.copy() for pose in entry_route)
                self.inside_path_clear = True
                self.certified_motion_steps = timed.sample_count+entry_timed.sample_count
                self.certified_release_steps = 0
                self._release_compound_capture_time = state.timestamp
                self._refresh_horizon()
                return (retreat,)
            return None
        finally:
            self._compound_exit_candidate = None
            self.withdrawal = previous_withdrawal
            self.robot.update(q)

    def _issued_release_handle_ready(self, q: Any, obstacles: Any) -> bool:
        """Use the same issued endpoint reserve at preparation and jaw admission."""
        import pinocchio as pin
        from fastsim_wholebody_qp.model import distance

        handles = tuple(item for item in obstacles if item.name == self.motion.contact.geometry)
        if len(handles) != 1:
            raise ValueError("serial release requires exactly one captured handle geometry")
        handle = handles[0]
        data = self.robot.model.createData()
        pin.forwardKinematics(self.robot.model, data, self.robot.validate_configuration(q))
        alignment_reserve = 2. if self.phase == "release" and self.withdrawal_strategy == "whole_body" else 1.
        required = self.config.safe_distance+alignment_reserve*self.config.alignment_tolerance_m
        for geometry in self.pull_body_geometry:
            pose = data.oMi[geometry.parentJoint]*geometry.placement
            gap = float(distance(geometry.geometry, pose, handle.shape, handle.pose)[0])
            if not math.isfinite(gap):
                raise RuntimeError("serial release issued handle readiness distance is not finite")
            if gap < required:
                return False
        return True

    def _release_references_clear(self, state: Any, obstacles: Any) -> bool:
        """Keep physical clearance separate from an issued grasp preload."""
        from .cartesian_frame_plan import validate_cartesian_path

        if self._issued_positions is None:
            return True  # State-only policy evaluation has no motor reference.
        raw = self.robot.configuration(self._release_search_positions)
        model = self.robot.configuration(state.positions)
        issued = self.robot.configuration(self._issued_positions)
        names = set(self._body_holds(state.positions)) | set(self.carrier_joints)
        frames = self._strict_tool_frames()
        try:
            failure = validate_cartesian_path(
                self.planner, (raw, model), self._without_grasp(obstacles),
                {name: state.positions[name] for name in names},
                steady_targets={self.push.frame: state.world_from_model.inverse()*self.waiting_world},
                strict_tool_frames=frames,
            )
            if failure is not None:
                raise RuntimeError(f"serial release measured clearance invalidated: {failure}")
            held = {name: self._issued_positions[name] for name in names}
            failure = validate_cartesian_path(self.planner, (raw, issued), self._without_grasp(obstacles), held,
                                              steady_targets={}, strict_tool_frames=frames)
            if failure is None:
                return self._issued_release_handle_ready(issued, obstacles)
            # Only the existing grasp permission can justify an uncleared
            # drive reference. Other scene/self/limit failures remain fatal.
            permitted = validate_cartesian_path(self.planner, (raw, issued), obstacles, held,
                                                steady_targets={}, strict_tool_frames=frames)
            if permitted is not None:
                raise RuntimeError(f"serial release issued reference invalidated: {permitted}")
            return False
        finally:
            self.robot.update(model)

    def _measured_pull_world(self, state: Any) -> Any:
        try:
            self.robot.update(self.robot.configuration(self._release_search_positions))
            return state.world_from_model*self.robot.pose(self.pull.frame)
        finally:
            self.robot.update(self.robot.configuration(state.positions))

    def _start_release_unload(self, state: Any, current: Any, obstacles: Any, *, angular_room: float) -> None:
        import numpy as np

        from .cartesian_frame_plan import validate_cartesian_path

        if self.release_unloading or self._release_unload_goal_world is not None:
            raise RuntimeError("serial release preload already has its fixed world goal")
        if (not math.isfinite(state.timestamp) or self.release.progress_time is None
                or not math.isfinite(self.release.progress_time)
                or state.timestamp < self.release.progress_time
                or state.timestamp-self.release.progress_time > max(5., 100*self.config.dt)):
            raise RuntimeError("serial handoff gradual release stalled")
        if (not math.isfinite(angular_room) or angular_room <= 0 or not self.door_stationary or not self.door_quiet
                or self.certified_angle is None or not math.isfinite(self.certified_angle)
                or not math.isfinite(state.measured_angle)
                or abs(state.measured_angle-self.certified_angle) > angular_room):
            raise RuntimeError("serial release local unloading requires its original quiet angle budget")
        panel, = [item for item in obstacles if item.name == self.motion.handoff.push_geometry]
        speed = float(np.linalg.norm(panel.angular_velocity))
        if not math.isfinite(speed) or speed*max(.2, 2*self.config.dt) > angular_room:
            raise RuntimeError("serial release local unloading requires a quiet captured door")
        raw_positions = self._release_search_positions
        raw = replace(state, positions=raw_positions)
        self._check_carrier(raw)
        raw_q = self.robot.configuration(raw_positions)
        model_q = self.robot.configuration(state.positions)
        names = set(self._body_holds(state.positions)) | set(self.carrier_joints)
        clean = self._without_grasp(obstacles)
        try:
            failure = validate_cartesian_path(
                self.planner, (raw_q, model_q), clean, {name: state.positions[name] for name in names},
                steady_targets={self.push.frame: state.world_from_model.inverse()*self.waiting_world},
                strict_tool_frames=self._strict_tool_frames(),
            )
            if failure is not None:
                raise RuntimeError(f"serial release local unloading measured state invalidated: {failure}")
        finally:
            self.robot.update(model_q)
        withdrawal = np.asarray(self.withdrawal, dtype=float)
        if withdrawal.shape != (3,) or not np.all(np.isfinite(withdrawal)):
            raise ValueError("serial release preload requires a finite withdrawal 3-vector")
        length = float(np.linalg.norm(withdrawal))
        if not math.isfinite(length) or length <= 1e-12:
            raise RuntimeError("serial release preload requires a nonzero checked withdrawal direction")
        distance = min(length, self.config.safe_distance+self.config.alignment_tolerance_m)
        start_world = self._measured_pull_world(state)
        direction_world = state.world_from_model.rotation@withdrawal/length
        goal_world = start_world.copy()
        goal_world.translation += direction_world*distance
        remaining = state.world_from_model.rotation.T@(goal_world.translation-start_world.translation)
        _, _, _, clear = self.release._measure_withdrawal(raw_positions, clean, remaining)
        if not clear:
            raise RuntimeError("serial release local unloading tool ray is uncertified")
        self._release_unload_start_world = start_world
        self._release_unload_direction_world = direction_world
        self._release_unload_goal_world = goal_world
        self.release_unloading = True
        self._release_route_proposal_pending = False
        self._release_reserve_pending = False
        self._release_reserve_opening = False
        self.release_clearance_opening = False
        self._release_clearance_opening_positions = None
        self.release_drive_ready = False
        self._release_unload_progress_time = None
        self.release_targets = {name: state.positions[name] for name in self.pull.open_joints}
        self.hold = state.world_from_model.inverse()*self._release_unload_goal_world
        self.frame_targets = {self.pull.frame: self.hold,
                              self.push.frame: state.world_from_model.inverse()*self.waiting_world}
        self.plan_status = "release_unloading_preload"

    def _release_unload_goal_reached(self, state: Any, *, measured_positions: Any = None) -> bool:
        """Check the fixed world goal using this capture's complete actual FK."""
        import numpy as np
        import pinocchio as pin

        goal = self._release_unload_goal_world
        if goal is None:
            return False
        original = self.robot.configuration(state.positions)
        raw = state.positions if measured_positions is None else measured_positions
        try:
            self.robot.update(self.robot.configuration(raw))
            actual = state.world_from_model*self.robot.pose(self.pull.frame)
            return bool(np.linalg.norm(actual.translation-goal.translation) <= self.config.alignment_tolerance_m
                        and np.linalg.norm(pin.log3(goal.rotation.T@actual.rotation))
                        <= self.config.alignment_tolerance_rad)
        finally:
            self.robot.update(original)

    def _fresh_release_compound(self, state: Any, panel: Any, normal: Any, hinge: Any,
                                axis: Any, direction: float, current: Any, waiting: Any,
                                obstacles: Any) -> Any:
        if self.withdrawal_strategy == "whole_body":
            route = self._plan_body_transfer(state, panel, normal, hinge, axis, direction, waiting, obstacles)
            if route is None:
                self._preflight_rejected = True
                raise RuntimeError(f"serial release preload exit rejected: {self.plan_status}")
            self.withdrawal = route[-1].translation-current.translation
            return route
        if not self._plan_entry(state, panel, normal, hinge, axis, direction, current.copy(), obstacles):
            self._preflight_rejected = True
            raise RuntimeError(f"serial release preload exit rejected: {self.plan_status}")
        retreat = current.copy()
        retreat.translation += self.withdrawal
        return (retreat,)

    def _observe_release_reserve(self, state: Any, obstacles: Any) -> None:
        """Observe current whole-tool gaps without advancing release history."""
        import numpy as np
        import pinocchio as pin
        handle, other, _, _, actual = self.release._measure_clearance(self._release_search_positions, obstacles)
        self.handle_clearance = min(handle)
        self.release_clearance = min(other) if other else None
        self.raw_partial_release_clear = False  # Instant gaps do not certify a complete exit.
        self.release_path_clear = False
        if (self.handle_clearance < self.config.safe_distance
                or (self.release_clearance is not None and self.release_clearance < self.config.safe_distance)):
            raise RuntimeError("serial release measured reserve clearance invalidated")
        if (self.hold is None
                or np.linalg.norm(actual.translation-self.hold.translation) > self.config.alignment_tolerance_m
                or np.linalg.norm(pin.log3(self.hold.rotation.T@actual.rotation))
                > self.config.alignment_tolerance_rad):
            raise RuntimeError("serial release reserve lost its original hand hold")

    def _raw_release_reserve_ready(self) -> bool:
        required = self.config.safe_distance+self.config.alignment_tolerance_m
        return bool(self.handle_clearance is not None and self.handle_clearance >= required
                    and (self.release_clearance is None or self.release_clearance >= required))

    def _request_release_reserve(self, state: Any, waiting: Any) -> None:
        """Keep the original holds while requesting one separately checked jaw step."""
        import numpy as np
        self._release_reserve_opening = bool(self.door_stationary and self.door_quiet)
        self.release_targets = {name: state.positions[name] for name in self.pull.open_joints}
        if self._release_reserve_opening:
            raw = replace(state, positions=self._release_search_positions)
            targets = self.release._next_opening_targets(raw)
            if not targets:
                raise RuntimeError("serial release reserve opening exhausted its authored jaw range")
            self.release_targets.update(targets)
        self.release_pose_offset = np.zeros(3)
        self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
        self.plan_status = "release_reserve_opening" if self._release_reserve_opening else "release_reserve_waiting"

    def _continue_release_unload(self, state: Any, panel: Any, normal: Any, hinge: Any,
                                 axis: Any, direction: float, current: Any, waiting: Any,
                                 obstacles: Any) -> Any:
        import numpy as np

        self.release_targets = {name: state.positions[name] for name in self.pull.open_joints}
        current_world = self._measured_pull_world(state)
        # Unloading follows one fixed nearby goal. A long exit ray can exhaust
        # its geometric budget without invalidating this bounded local motion;
        # the complete transfer still needs a fresh compound plan when ready.
        remaining = state.world_from_model.rotation.T@(
            self._release_unload_goal_world.translation-current_world.translation)
        raw_state = replace(state, positions=self._release_search_positions)
        clear = self.release._update_unloading(raw_state, obstacles, remaining)
        self.handle_clearance, self.release_clearance = self.release.handle_clearance, self.release.other_clearance
        self.raw_partial_release_clear = clear
        if not clear:
            self.release_path_clear = False
            raise RuntimeError("serial release measured withdrawal clearance invalidated during unloading")
        self.release_drive_ready = self._release_references_clear(state, obstacles)
        initial_error = float(np.linalg.norm(self._release_unload_goal_world.translation
                                             - self._release_unload_start_world.translation))
        distance = initial_error-float(np.linalg.norm(self._release_unload_goal_world.translation
                                                      - current_world.translation))
        # Credit the real preceding wrist step before selecting jaw recovery.
        # Once that substage has started, only measured opening renews its clock.
        if (self._release_clearance_opening_positions is None
                and distance-self._release_unload_progress_distance > self.config.alignment_tolerance_m*.25*.25):
            self._release_unload_progress_distance = distance
            self._release_unload_progress_time = state.timestamp
        positions = self._release_clearance_opening_positions
        if positions is not None:
            # A previously admitted opening can finish while this capture
            # pauses new requests for goal/quiet recovery. Observe it first.
            for name, limit in self.pull.open_joints.items():
                measured, previous = float(raw_state.positions[name]), positions[name]
                opening_direction = self.release._directions[name]
                if (opening_direction*(limit-previous) > 0
                        and opening_direction*(measured-previous) > self.release._physical_opening_step(name)*.25):
                    positions[name] = measured
                    self._release_unload_progress_time = state.timestamp
        self.release_clearance_opening = bool(
            self.door_stationary and self.door_quiet and not self.release_drive_ready
            and self._release_unload_goal_reached(state, measured_positions=raw_state.positions)
        )
        if self.release_clearance_opening and positions is None:
            self._release_clearance_opening_positions = {
                name: float(raw_state.positions[name]) for name in self.pull.open_joints}
        # The deciding capture may have spent time planning and was discarded
        # by the host. Start this clock only on a later command-bearing capture.
        if self._release_unload_progress_time is None:
            self._release_unload_progress_time = state.timestamp
        if self.release_drive_ready and self.door_stationary:
            route = self._fresh_release_compound(state, panel, normal, hinge, axis, direction,
                                                 current, waiting, self._without_grasp(obstacles))
            self.release_unloading = False
            self.release_clearance_opening = False
            return route
        if state.timestamp-self._release_unload_progress_time > max(5., 100*self.config.dt):
            raise RuntimeError("serial release preload unloading stalled")
        if self.release_clearance_opening:
            targets = self.release._next_opening_targets(raw_state)
            if not targets:
                raise RuntimeError("serial release clearance opening exhausted its authored jaw range")
            self.release_targets = {**self.release_targets, **targets}
        self.hold = (state.world_from_model.inverse()*self._release_unload_goal_world
                     if self.door_stationary else current.copy())
        self.release_pose_offset = self.hold.translation-current.translation
        self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
        self.plan_status = ("release_unloading_clearance_opening" if self.release_clearance_opening
                            else "release_unloading_preload")
        return None

    def check_release_unload_command(self, state: Any, raw_q: Any, reference_q: Any,
                                      command_q: Any, previous_q: Any, obstacles: Any) -> None:
        """Admit a small physical retreat while retaining the prior grasp drive."""
        from .cartesian_frame_plan import validate_cartesian_path

        if not (self.release_unloading or self._release_reserve_pending):
            return
        names = set(self._body_holds(state.positions)) | set(self.carrier_joints)
        frames = self._strict_tool_frames()
        steady = {self.push.frame: state.world_from_model.inverse()*self.waiting_world}
        if self._release_reserve_pending:
            steady[self.pull.frame] = self.hold
        try:
            positions = self.robot.positions(reference_q)
            positions.update(self.carrier_positions)
            reference = self.robot.configuration(positions)
            failure = validate_cartesian_path(
                self.planner, (raw_q, reference), self._without_grasp(obstacles),
                {name: positions[name] for name in names}, steady_targets=steady, strict_tool_frames=frames,
            )
            if failure is not None:
                raise RuntimeError(f"serial release unloading reference rejected: {failure}")
            self.robot.update(raw_q)
            actual = {frame: self.robot.pose(frame).copy() for frame in steady}
            commanded = self.robot.positions(command_q)
            held = {name: commanded[name] for name in names}
            previous_positions = self.robot.positions(previous_q)
            previous_positions.update(held)
            previous = self.robot.configuration(previous_positions)
            self.robot.update(previous)
            drive_targets = {frame: self.robot.pose(frame)*actual[frame].inverse()*target
                             for frame, target in steady.items()}
            for start, targets in ((previous, drive_targets), (raw_q, {})):
                failure = validate_cartesian_path(self.planner, (start, command_q), obstacles, held,
                                                  steady_targets=targets, strict_tool_frames=frames)
                if failure is not None:
                    raise RuntimeError(f"serial release unloading command rejected: {failure}")
        finally:
            self.robot.update(raw_q)

    def _entry_parked_path_clear(self, configurations: Any, state: Any,
                                 hinge: Any, axis: Any, obstacles: Any) -> bool:
        """Check each retained model sample against the remaining door arc.

        A successful frame endpoint does not certify the released hand's
        intermediate posture. This is a bounded sampled model check; fresh
        physical observations must still recheck the actual passive geometry.
        """
        from .door_exit_routes import parked_tool_clear

        if not configurations or len(configurations) > 4097:
            raise ValueError("serial entry parking requires a bounded nonempty configuration path")
        q = self.robot.configuration(state.positions)
        try:
            moving = self._moving_door(obstacles)
            for candidate in configurations:
                self.robot.update(candidate)
                if not parked_tool_clear(
                    self.robot, self.pull.frame, self.pull_body_geometry, self.robot.pose(self.pull.frame),
                    moving, hinge, axis, self.motion.door.target_angle_rad-state.measured_angle,
                    self.config.safe_distance, support_direction=self.withdrawal,
                ):
                    return False
            return True
        finally:
            self.robot.update(q)

    def _entry_targets(self, start: Any, route: Any) -> tuple[Any, ...]:
        """Bound simultaneous pose continuation to 5 cm / 0.05 rad segments.

        A distant helper goal can move the weighted parked-hand objective far
        from its reference before both endpoints converge. Ordered short goals
        reduce that transient; the whole path still needs parking admission.
        The numerical planner retains one total step budget across all goals.
        """
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp.model import valid_pose

        if not valid_pose(start) or not route or any(not valid_pose(pose) for pose in route):
            raise ValueError("serial entry continuation requires finite nonempty SE3 targets")
        previous = start
        targets: list[Any] = []
        for pose in route:
            displacement = pose.translation-previous.translation
            rotation = pin.log3(previous.rotation.T@pose.rotation)
            count = max(1, math.ceil(float(np.linalg.norm(displacement))/.05),
                        math.ceil(float(np.linalg.norm(rotation))/.05))
            if len(targets)+count > 600:
                raise ValueError("serial entry continuation target budget exceeded")
            targets.extend(pin.SE3(previous.rotation@pin.exp3(rotation*(step/count)),
                                   previous.translation+displacement*(step/count))
                           for step in range(1, count+1))
            previous = pose
        return tuple(targets)

    def _refresh_horizon(self) -> None:
        horizon = (self.certified_motion_steps+self.certified_release_steps)*self.capture_interval_s
        if horizon > self.predicted_duration_s+1e-12:
            self._reset_stationary()
        self.predicted_duration_s = horizon

    def _reset_stationary(self) -> None:
        self.stationary_since = self.stationary_angle = None
        self.door_stationary = self.door_quiet = False

    def _stationary(self, state: Any, panel: Any, radius: float) -> None:
        import numpy as np

        window = max(.2, 2 * self.config.dt)
        # Held/contact phases observe a short feedback window. Only the released
        # transfer projects measured velocity over the unsupported travel time;
        # a still-held door cannot certify its future unrestrained motion.
        horizon = (max(window, self.predicted_duration_s)
                   if self.phase in {"withdraw", "enter"} else window)
        angular_room = min(self.config.alignment_tolerance_rad, self.config.alignment_tolerance_m / radius)
        self.quiet_horizon_s = horizon
        self.quiet_speed_limit_rad_s = angular_room/horizon
        quiet = np.linalg.norm(panel.angular_velocity) * horizon <= angular_room
        self.door_quiet = bool(quiet)
        if (not quiet or self.stationary_angle is None
                or abs(state.measured_angle - self.stationary_angle) > angular_room):
            self.stationary_since, self.stationary_angle = state.timestamp, state.measured_angle
            self.door_stationary = False
            return
        self.door_stationary = state.timestamp - self.stationary_since >= window

    def _pause_released_transfer(self, state: Any, hinge: Any, axis: Any, obstacles: Any,
                                 panel: Any, angular_room: float) -> None:
        """Observe quietness without advancing a path or issuing a replacement hold."""
        import numpy as np
        import pinocchio as pin

        if not self.primary_cleared or not self.wholebody_withdrawal_certified:
            raise RuntimeError("released door moved during checked transfer")
        remaining_room = angular_room-abs(state.measured_angle-self.certified_angle)
        speed = float(np.linalg.norm(panel.angular_velocity))
        if not math.isfinite(speed) or speed*max(.2, 2*self.config.dt) > remaining_room:
            message = ("released door moved during checked withdrawal" if self.phase == "withdraw"
                       else "released door moved before inside contact")
            raise RuntimeError(message)
        if self.transfer_path is None or self._issued_positions is None or self.last_progress is None:
            raise RuntimeError("serial transfer pause requires its path and applied drive reference")
        deadline = self.last_progress + max(5., 100*self.config.dt)
        if state.timestamp > deadline:
            raise RuntimeError(f"serial handoff {self.phase} stalled before its measured waypoint")
        path = self.transfer_path
        tracking_deadline = (None if path._waiting_since is None
                             else path._waiting_since + path._tracking_timeout)
        if tracking_deadline is not None and state.timestamp >= tracking_deadline:
            raise RuntimeError("joint path tracking timeout")
        raw_q = self.robot.configuration(self._release_search_positions)
        previous_positions = dict(self._issued_positions)
        # Uncommanded coordinates describe this capture's geometry. Authored
        # free axes retain their applied drive even when configured as held.
        inactive = set(self._body_holds(state.positions))-set(self.motion.free_joints)
        previous_positions.update({name: state.positions[name] for name in inactive})
        previous = self.robot.configuration(previous_positions)
        tracking = pin.difference(self.robot.model, raw_q, previous)
        for name in self._body_holds(self._release_search_positions):
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            tracking[joint.idx_v:joint.idx_v+joint.nv] = 0.
        if np.max(np.abs(tracking)) > self.config.max_tracking_error_si:
            raise RuntimeError("serial transfer retained drive tracking error exceeds its configured bound")
        self.check_transfer_command(
            state, raw_q, previous, hinge, axis, obstacles,
            reference_q=path.current_q, previous_command_q=previous,
        )
        # A state-only pause is not a numerical rollout and earns no clock credit.
        self._previous_capture_planned = self._previous_capture_holding_plan = False
        self._release_planning_capture = False
        raise _SerialDoorQuietPause(self.phase, state.timestamp, deadline, tracking_deadline)

    def _contact(self, panel: Any, normal: Any, hinge: Any, axis: Any, direction: float) -> tuple[Any, Any]:
        import coal
        import numpy as np
        from fastsim_wholebody_qp.model import transform

        contacts = []
        admitted: dict[str, bool] = {}
        for geometry in self.push_body_geometry:
            frame = self.robot.model.frames[geometry.parentFrame].name
            if frame not in self.push.contact_frames:
                continue
            pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
            result, request = coal.DistanceResult(), coal.DistanceRequest()
            request.enable_signed_distance = True
            gap = float(coal.distance(geometry.geometry, transform(pose), panel.shape,
                                      transform(panel.pose), request, result))
            if not np.isfinite(gap):
                raise RuntimeError("helper panel distance is not finite")
            if gap < -self.config.alignment_tolerance_m:
                raise RuntimeError("helper penetrated panel beyond model tolerance")
            witness = np.asarray(result.getNearestPoint1()).copy()
            surface = self.region.closest(panel, normal, witness, hinge, axis, direction)
            inside = float((witness-surface) @ normal) >= -self.config.alignment_tolerance_m
            admitted[frame] = admitted.get(frame, True) and inside
            contacts.append((float(np.linalg.norm(witness-surface)), frame, witness, surface))
        if not contacts:
            raise ValueError("push effector has no declared collision contact")
        self.admitted_frames = frozenset(frame for frame, inside in admitted.items() if inside)
        # Prefer the same admitted witness before and after a phase change.
        # An enter capture can finish its timed path and establish contact in
        # this update, so its nearest inadmissible finger cannot be reused.
        eligible = [item for item in contacts if item[1] in self.admitted_frames]
        if not eligible and self.phase in {"contact", "push", "finish"}:
            raise RuntimeError("helper has no admitted inside contact frame")
        self.region_distance, self.contact_frame, tip, surface = min(eligible or contacts, key=lambda item: item[0])
        return tip, surface

    def _clear_entry_routes(self, panel: Any, normal: Any, hinge: Any, axis: Any,
                            direction: float, obstacles: Any) -> Any:
        import numpy as np

        from .door_entry_routes import entry_routes, route_clear

        center = self.robot.pose(self.push.frame).translation
        footprint = 2*float(np.max(np.linalg.norm(self._points(self.push_body_geometry)-center, axis=1)))
        route_margin = max(self.config.alignment_tolerance_m, footprint*.05)
        primary = self.config.safe_distance+route_margin
        fallback = self.config.safe_distance+self.config.alignment_tolerance_m
        contact_geometry = tuple(
            geometry for geometry in self.push_body_geometry
            if self.robot.model.frames[geometry.parentFrame].name in self.push.contact_frames
        )
        obstacles = tuple(obstacles)

        def propose(margin: float) -> tuple[Any, Any]:
            routes = entry_routes(self.robot, self.push.frame, self.push_body_geometry, panel,
                                  self.region, normal, hinge, axis, direction, margin,
                                  contact_geometry=contact_geometry)
            clear = tuple(route for route in routes if route_clear(
                self.robot, self.push.frame, self.push_body_geometry, route, obstacles, self.config.safe_distance
            ))
            return routes, clear

        routes, clear = propose(primary)
        self.entry_route_proposal = {
            "primary_margin_m": primary, "primary_proposal_count": len(routes),
            "primary_clear_count": len(clear), "selected_margin_m": primary,
            "selected_proposal_count": len(routes), "selected_clear_count": len(clear),
            "fallback_used": False,
        }
        if not clear and fallback < primary:
            routes, clear = propose(fallback)
            self.entry_route_proposal.update(
                selected_margin_m=fallback, selected_proposal_count=len(routes), selected_clear_count=len(clear),
                fallback_used=True,
            )
        return clear

    def _plan_entry(self, state: Any, panel: Any, normal: Any, hinge: Any, axis: Any,
                    direction: float, hold: Any, obstacles: Any) -> bool:
        from .door_entry_routes import route_clear

        if self.planner is None:
            raise RuntimeError("serial handoff requires a full-robot numerical planner")
        self.plan_attempts += 1
        self.inside_path_clear = False
        self.plan_status = "no_clear_tool_route"
        q = self.robot.configuration(state.positions)
        if self.retreat_complete and self.withdrawal_strategy == "whole_body":
            self.compound_attempts = []
            self._compound_exit_candidate = None
            raw_q = self.robot.configuration(state.positions if self._release_search_positions is None
                                            else self._release_search_positions)
            try:
                failure = self._entry_start_recovery(state, raw_q, q, hold, hinge, axis, obstacles)
                if failure is not None:
                    self.plan_status = "cartesian_entry_start_recovery_"+failure
                    return False
                entry = self._body_entry(state, panel, normal, hinge, axis, direction, q, obstacles, parked_hold=hold)
                if entry is None:
                    return False
                (self.certificate, self.entry_transfer_path), route = entry
                self.entry_route = tuple(pose.copy() for pose in route)
                self.transfer_reference_world = state.world_from_model.copy()
                self.certified_angle = state.measured_angle
                self.inside_path_clear = True
                self.certified_motion_steps = self.entry_transfer_path.sample_count
                self.certified_release_steps = 0
                self._refresh_horizon()
                return True
            finally:
                self.robot.update(q)
        held = self._transfer_holds(state, carrier=True)
        entry_held = self._transfer_holds(state, carrier=False)
        runs = 0

        def plan(start: Any, goals: Any, holds: Any) -> Any:
            nonlocal runs
            if runs >= 20:
                self.plan_status = "numerical_plan_budget"
                self.last_attempt_angle = state.measured_angle
                self.last_attempt_positions = q.copy()
                return None
            runs += 1
            return self.planner.plan(start, goals, obstacles, holds)

        try:
            # Before releasing, also check carrier/arm feasibility of withdrawal
            # and insertion from its endpoint. Fingers retain their existing
            # grasp exemption only for this kinematic preflight. Actual opened
            # finger geometry must separately pass IncrementalRelease's sweep.
            self.robot.update(q)
            routes = self._clear_entry_routes(panel, normal, hinge, axis, direction, obstacles)
            if not routes:
                self.last_attempt_angle = state.measured_angle
                self.last_attempt_positions = q.copy()
                return False
            exits = ((hold.copy(),),) if self.retreat_complete else self._entry_exits(
                state, panel, hinge, axis, obstacles
            )
            if not exits:
                self.plan_status = "no_clear_exit_route"
            for exit_route in exits:
                start, withdrawal_plan = q, None
                retreat = exit_route[-1]
                self.robot.update(q)
                if not self.retreat_complete:
                    if not route_clear(self.robot, self.pull.frame, self.pull_body_geometry, exit_route,
                                       obstacles, self.config.safe_distance):
                        continue
                    waiting = state.world_from_model.inverse() * self.waiting_world
                    preflight = plan(q, ({self.pull.frame: retreat, self.push.frame: waiting},), held)
                    if preflight is None:
                        return False
                    if not preflight.success:
                        self.plan_status = "withdrawal_"+preflight.status
                        continue
                    start = preflight.configurations[-1]
                    withdrawal_plan = preflight
                # One twenty-run budget covers withdrawals, ordinary entries
                # and any short-goal renewal of an unsafe parked-hand path.
                for route in (routes if self.retreat_complete else routes[:4]):
                    admitted = None
                    for refined in (False, True):
                        self.robot.update(start)
                        targets = self._entry_targets(self.robot.pose(self.push.frame), route) if refined else route
                        self.certificate = plan(
                            start, tuple({self.pull.frame: retreat, self.push.frame: pose} for pose in targets),
                            {n: self.robot.positions(start)[n] for n in entry_held},
                        )
                        if self.certificate is None:
                            return False
                        self.plan_status = self.certificate.status
                        if not self.certificate.success:
                            break
                        entry_timed = self._time_plan(self.certificate)
                        if (not self._entry_parked_path_clear(self.certificate.configurations, state,
                                                             hinge, axis, obstacles)
                                or not self._entry_parked_path_clear(entry_timed.configurations, state,
                                                                    hinge, axis, obstacles)):
                            self.plan_status = "parked_tool_path_uncertified"
                            continue
                        admitted = targets, entry_timed
                        break
                    if admitted is not None:
                        targets, entry_timed = admitted
                        withdrawal_steps = (0 if withdrawal_plan is None else
                                            self._time_plan(withdrawal_plan).sample_count)
                        if not self.retreat_complete:
                            self.robot.update(q)
                            self.withdrawal = retreat.translation-self.robot.pose(self.pull.frame).translation
                        self.entry_transfer_path = entry_timed
                        self.transfer_reference_world = state.world_from_model.copy()
                        self.entry_route = tuple(pose.copy() for pose in targets)
                        self.certified_angle = state.measured_angle
                        self.inside_path_clear = True
                        # Include a full-range request sequence at the serial
                        # physical-admission cap in the estimated no-support
                        # horizon; fresh measured quiet checks remain separate.
                        increments = []
                        for name, value in self.pull.open_joints.items():
                            increments.append(math.ceil(abs(value-state.positions[name])
                                                        / self.release._physical_opening_step(name)))
                        self.certified_motion_steps = entry_timed.sample_count+withdrawal_steps
                        self.certified_release_steps = max(increments) if not self.retreat_complete else 0
                        self._release_compound_capture_time = state.timestamp
                        self._refresh_horizon()
                        return True
            self.last_attempt_angle = state.measured_angle
            self.last_attempt_positions = q.copy()
            return False
        finally:
            self.robot.update(q)
            self.planner.execution.reset(posture=q)

    def _reset_parking_window(self) -> None:
        self._parking_window_start_s = None
        self._parking_window_poses = None
        self._parking_window_samples = 0

    def _reset_parking(self) -> None:
        self._parking_pending = False
        self._parking_goal_world = self._parking_anchor_world = None
        self._parking_reference_world = None
        self._parking_deadline_s = self._parking_last_observation_s = None
        self._reset_parking_window()

    def _observe_parking(self, state: Any, obstacles: Any) -> Any:
        """Observe a final reference's physical convergence without renewing its deadline."""
        import numpy as np
        import pinocchio as pin

        if self._issued_positions is None:
            raise RuntimeError("serial withdrawal parking requires its current issued drive reference")
        if (self._parking_deadline_s is None or not math.isfinite(state.timestamp)
                or state.timestamp > self._parking_deadline_s):
            raise RuntimeError("serial handoff withdrawal parking stalled before physical convergence")
        if self._parking_last_observation_s is not None and state.timestamp < self._parking_last_observation_s:
            raise ValueError("serial withdrawal parking requires fresh observations")
        model_q = self.robot.configuration(state.positions)
        raw_q = self.robot.configuration(self._release_search_positions)
        previous_positions = dict(self._issued_positions)
        inactive = set(self._body_holds(state.positions))-set(self.motion.free_joints)
        previous_positions.update({name: state.positions[name] for name in inactive})
        previous = self.robot.configuration(previous_positions)
        hinge = state.world_from_model.inverse()*state.hinge_pose
        axis = state.world_from_model.rotation.T@state.hinge_axis
        try:
            tracking = pin.difference(self.robot.model, raw_q, previous)
            for name in self._body_holds(state.positions):
                joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                tracking[joint.idx_v:joint.idx_v+joint.nv] = 0.
            if not np.all(np.isfinite(tracking)) or np.max(np.abs(tracking)) > self.config.max_tracking_error_si:
                raise RuntimeError("serial withdrawal parking issued tracking error exceeds its configured bound")
            self._check_measured_transfer_hold(state)
            self._check_parked_tool(state, hinge, axis, obstacles,
                                    measured_positions=self._release_search_positions)
            self.check_transfer_command(
                state, raw_q, previous, hinge, axis, obstacles,
                reference_q=self.transfer_command_q, previous_command_q=previous,
            )
            frames = (self.pull.frame, self.push.frame)
            self.robot.update(raw_q)
            actual = {frame: state.world_from_model*self.robot.pose(frame) for frame in frames}
            if self._parking_reference_world is None:
                raise RuntimeError("serial withdrawal parking requires its fixed terminal nominal reference")
            if not self.door_quiet or not self.door_stationary:
                self._reset_parking_window()
                return None
            tolerance_m, tolerance_rad = .25*self.config.alignment_tolerance_m, .25*self.config.alignment_tolerance_rad

            def within(first: Any, second: Any) -> bool:
                position = float(np.linalg.norm(first.translation-second.translation))
                rotation = float(np.linalg.norm(pin.log3(first.rotation.T@second.rotation)))
                if not math.isfinite(position) or not math.isfinite(rotation):
                    raise RuntimeError("serial withdrawal parking received a nonfinite wrist residual")
                return bool(position <= tolerance_m and rotation <= tolerance_rad)

            if not all(within(actual[frame], self._parking_reference_world[frame]) for frame in frames):
                self._reset_parking_window()
                self._parking_last_observation_s = state.timestamp
                return None
            if state.timestamp == self._parking_last_observation_s:
                return None
            self._parking_last_observation_s = state.timestamp
            if (self._parking_window_poses is None
                    or not all(within(actual[frame], self._parking_window_poses[frame]) for frame in frames)):
                self._parking_window_poses = {frame: pose.copy() for frame, pose in actual.items()}
                self._parking_window_start_s = state.timestamp
                self._parking_window_samples = 1
                return None
            self._parking_window_samples += 1
            assert self._parking_window_start_s is not None
            if (self._parking_window_samples >= 3
                    and state.timestamp-self._parking_window_start_s >= max(.2, 2*self.config.dt)):
                return actual[self.pull.frame].copy()
            return None
        finally:
            self.robot.update(model_q)

    def _entry_reference_ready(self, state: Any) -> bool:
        """Pace a certified entry by actual parked-hand and current-reference tracking."""
        import numpy as np
        import pinocchio as pin

        if self.phase != "enter" or not self.wholebody_withdrawal_certified:
            return True
        assert self.transfer_path is not None
        model_q = self.robot.configuration(state.positions)
        raw = self.robot.configuration(self._release_search_positions)
        positions = self.robot.positions(self.transfer_path.current_q)
        positions.update(self._transfer_holds(state))
        current = self.robot.configuration(positions)
        try:
            self.robot.update(raw)
            actual = self.robot.pose(self.pull.frame)
            position = float(np.linalg.norm(actual.translation-self.hold.translation))
            rotation = float(np.linalg.norm(pin.log3(self.hold.rotation.T@actual.rotation)))
            geometry = float(self.planner.geometry_deviation(raw, current))
            if not all(math.isfinite(value) and value >= 0. for value in (position, rotation, geometry)):
                raise RuntimeError("serial entry received a nonfinite measured reference residual")
            if position > self.config.alignment_tolerance_m or rotation > self.config.alignment_tolerance_rad:
                self._check_measured_transfer_hold(state)
            return bool(position <= .25*self.config.alignment_tolerance_m
                        and rotation <= .25*self.config.alignment_tolerance_rad
                        and geometry <= .25*self.config.alignment_tolerance_m)
        finally:
            self.robot.update(model_q)

    def _enable_entry_command_transactions(self) -> None:
        self._entry_command_transactions = True

    def _checkpoint_entry_command(self, timestamp: float) -> None:
        if (not self._entry_command_transactions or self.phase != "enter"
                or not self.wholebody_withdrawal_certified):
            return
        if self._entry_command_checkpoint is not None:
            raise RuntimeError("serial entry command transaction awaits application or discard")
        if self.transfer_path is None or self.last_progress is None:
            raise RuntimeError("serial entry command requires its current path and progress clock")
        deadline = self.last_progress+max(5., 100*self.config.dt)
        if self._entry_deferred_deadline_s is not None:
            deadline = min(deadline, self._entry_deferred_deadline_s)
        if (not math.isfinite(timestamp) or not math.isfinite(deadline)
                or (self._entry_deferred_deadline_s is not None and timestamp > deadline)):
            raise RuntimeError("serial handoff entry deferred command exhausted its original progress deadline")
        self._entry_command_checkpoint = _EntryCommandCheckpoint(
            self, self.transfer_path, self.transfer_path._command_checkpoint(), timestamp,
            self.last_progress, self.best_error, deadline,
        )

    def _restore_unapplied_entry_command(self, checkpoint: _EntryCommandCheckpoint, timestamp: float) -> None:
        if (not isinstance(checkpoint, _EntryCommandCheckpoint) or checkpoint.owner is not self
                or self._entry_command_checkpoint is not checkpoint or self.phase != "enter"
                or self.transfer_path is not checkpoint.path):
            raise ValueError("serial entry checkpoint is not the current command transaction")
        if not math.isfinite(timestamp) or timestamp < checkpoint.timestamp or timestamp > checkpoint.deadline_s:
            raise RuntimeError("serial handoff entry deferred command exhausted its original progress deadline")
        checkpoint.path._restore_unapplied_command(checkpoint.path_checkpoint)
        self.last_progress, self.best_error = checkpoint.last_progress, checkpoint.best_error
        self._entry_deferred_deadline_s = (
            checkpoint.deadline_s if self._entry_deferred_deadline_s is None
            else min(self._entry_deferred_deadline_s, checkpoint.deadline_s)
        )
        self.transfer_command_q = None
        self._entry_command_checkpoint = None

    def _acknowledge_entry_command(self, checkpoint: _EntryCommandCheckpoint) -> None:
        if (not isinstance(checkpoint, _EntryCommandCheckpoint) or checkpoint.owner is not self
                or self._entry_command_checkpoint is not checkpoint or self.phase != "enter"
                or self.transfer_path is not checkpoint.path):
            raise ValueError("serial entry checkpoint is not the current command transaction")
        checkpoint.path._acknowledge_command_checkpoint(checkpoint.path_checkpoint)
        self._entry_command_checkpoint = None
        self._entry_deferred_deadline_s = None

    def _follow(self, state: Any, obstacles: tuple[Any, ...]) -> dict[str, Any]:
        import numpy as np
        import pinocchio as pin

        if not self.waypoints:
            return {}
        if self.transfer_path is None:
            raise RuntimeError("serial transfer requires its checked timed joint path")
        self._checkpoint_entry_command(state.timestamp)
        q = self.robot.configuration(state.positions)
        previous = self.transfer_path.current_q.copy()
        allow_advance = self._entry_reference_ready(state)
        advance_options = ({"allow_advance": allow_advance}
                           if self.phase == "enter" and self.wholebody_withdrawal_certified else {})
        self.transfer_command_q = self.transfer_path.advance(
            q, obstacles, self._transfer_holds(state), self.planner, state.timestamp,
            **advance_options,
        )
        self.robot.update(q)
        goals = self.waypoints[-1]
        errors = [(np.linalg.norm(self.robot.pose(frame).translation - pose.translation),
                   np.linalg.norm(pin.log3(self.robot.pose(frame).rotation.T @ pose.rotation)))
                  for frame, pose in goals.items()]
        score = max(max(p / self.config.alignment_tolerance_m,
                        r / self.config.alignment_tolerance_rad) for p, r in errors)
        start_parking = (self.phase == "withdraw" and self.withdrawal_strategy == "whole_body"
                         and self.wholebody_withdrawal_certified and not self.retreat_complete
                         and self.transfer_path.complete and score <= 1)
        if allow_advance and not self._parking_pending and not start_parking and np.linalg.norm(
            pin.difference(self.robot.model, previous, self.transfer_command_q),
        ) > 1e-12:
            self.last_progress = state.timestamp
        if allow_advance and not self._parking_pending and not start_parking and score < self.best_error - .1:
            self.best_error, self.last_progress = score, state.timestamp
        parking_ready = True
        if start_parking or self._parking_pending:
            if not self._parking_pending:
                if self._issued_positions is None or self.last_progress is None:
                    raise RuntimeError("serial withdrawal parking requires its current issued drive reference")
                self._parking_pending = True
                try:
                    self.robot.update(self.transfer_command_q)
                    self._parking_reference_world = {
                        frame: state.world_from_model*self.robot.pose(frame)
                        for frame in (self.pull.frame, self.push.frame)
                    }
                    self._parking_goal_world = self._parking_reference_world[self.pull.frame].copy()
                finally:
                    self.robot.update(q)
                self._parking_deadline_s = self.last_progress+max(5., 100*self.config.dt)
            anchor = self._observe_parking(state, obstacles)
            parking_ready = anchor is not None and self.transfer_path.complete and score <= 1
            if parking_ready:
                self._parking_anchor_world = anchor
                self._parking_pending = False
        if allow_advance and self.transfer_path.complete and score <= 1 and parking_ready:
            checkpoint = self._entry_command_checkpoint
            if checkpoint is not None:
                if checkpoint.path_checkpoint.index != self.transfer_path.index:
                    raise RuntimeError("serial entry cannot discard an advanced unapplied reference")
                checkpoint.path._discard_command_checkpoint(checkpoint.path_checkpoint)
                self._entry_command_checkpoint = None
            self.waypoints.clear()
            self.transfer_command_q = None
            self.best_error = float("inf")
            if self._parking_anchor_world is None:
                self.last_progress = state.timestamp
            return {}
        if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
            raise RuntimeError(f"serial handoff {self.phase} stalled before its measured waypoint")
        # These immediate poses are diagnostic references. Execution submits the
        # checked joint sample itself, never a new solve toward a distant SE3.
        try:
            self.robot.update(self.transfer_command_q)
            return {frame: self.robot.pose(frame).copy() for frame in goals}
        finally:
            self.robot.update(q)

    def update(self, state: Any, goal: Any, current: Any, axis: Any, hinge: Any, delta: float,
               *, measured_positions: Any = None, issued_positions: Any = None) -> tuple[Any, Any, Any]:
        self._preflight_rejected = False
        attempts = self.plan_attempts
        runs = self.planner.planning_runs if self.planner is not None else 0
        phase = self.phase
        result = self._update(state, goal, current, axis, hinge, delta,
                              measured_positions=measured_positions, issued_positions=issued_positions)
        # The next capture follows a planning-only observation, not a physical
        # command. Its interval must not become the duration of every future
        # command. Freshness, actual door drift and phase deadlines still apply.
        self._previous_capture_planned = (
            self.plan_attempts != attempts
            or (self.planner is not None and self.planner.planning_runs != runs)
        )
        self._previous_capture_holding_plan = (
            phase == "settle" and self.planner is not None and self.planner.planning_runs != runs
        )
        self._release_planning_capture = (
            phase == self.phase == "release" and self.planner is not None and self.planner.planning_runs != runs
        )
        return result

    def note_planning_capture_held(self, timestamp: float) -> None:
        """Record the host's discarded control capture, never a solver-only guess.

        The enclosing execution calls this immediately before revalidation,
        where no live solve or new command from this capture has run. Only a
        release-stage numerical rollout can defer its mechanical progress clock.
        """
        if not math.isfinite(timestamp) or timestamp != self.last_time:
            raise ValueError("held planning requires the current capture timestamp")
        if self._release_planning_capture and self.phase == "release":
            marker = (*tuple(sorted(self.release._progress_positions.items())),
                      ("__release_unload_progress", self._release_unload_progress_distance))
            self._pending_held_release_plan = timestamp, marker
            if (self._release_compound_capture_time == timestamp and self.inside_path_clear
                    and self.certificate is not None and self.certificate.success and self.withdrawal is not None):
                # This host discarded the successful planning capture. Retain
                # only a direction proposal while current jaw geometry changes;
                # no old joint path becomes an execution certificate here.
                self._release_route_proposal_pending = True
        if self.phase in {"withdraw", "enter"} and self._previous_capture_planned:
            self._pending_held_transfer_plan = timestamp, self.phase

    def _update(self, state: Any, goal: Any, current: Any, axis: Any, hinge: Any, delta: float,
                *, measured_positions: Any = None, issued_positions: Any = None) -> tuple[Any, Any, Any]:
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp import PointTarget, RevolutePath

        self.transfer_command_q = None
        self._measured_transfer_hold_failure = None
        self._release_reserve_opening = False
        if self.last_time is not None and state.timestamp <= self.last_time:
            raise ValueError("serial handoff requires fresh measured states")
        transfer_plan = self._pending_held_transfer_plan
        self._pending_held_transfer_plan = None
        if (not self._parking_pending and transfer_plan is not None and transfer_plan == (self.last_time, self.phase)
                and self.last_progress is not None):
            self.last_progress += state.timestamp-transfer_plan[0]
        pending = self._pending_held_release_plan
        self._pending_held_release_plan = None
        if (pending is not None and self.phase == "release" and self.last_time == pending[0]
                and self.release.progress_time is not None and pending[1] != self._release_planning_credit_marker):
            # Account a confirmed command-free planning interval once per real
            # jaw-progress marker. Repeated searches without measured progress
            # still exhaust the ordinary mechanical stall deadline.
            self.release.progress_time += state.timestamp-pending[0]
            if self._release_unload_progress_time is not None:
                self._release_unload_progress_time += state.timestamp-pending[0]
            self._release_planning_credit_marker = pending[1]
        if (self.last_time is not None and self._previous_capture_holding_plan
                and self.phase in {"pull", "settle"} and self.last_progress is not None):
            # No resumed pulling command ran during this interval. Preserve the
            # outstanding physical progress budget across the held rollout;
            # drift, speed, carrier and capture freshness checks remain active.
            self.last_progress += state.timestamp-self.last_time
        if self.last_time is not None and not self._previous_capture_planned:
            interval = state.timestamp-self.last_time
            if interval > self.capture_interval_s and not math.isclose(
                interval, self.capture_interval_s, rel_tol=1e-9, abs_tol=1e-12
            ):
                self.capture_interval_s = interval
                self._refresh_horizon()
        self.last_time = state.timestamp
        self._release_search_positions = state.positions if measured_positions is None else measured_positions
        # SDK state-only callers have no actuator history. Physical execution
        # supplies its previous issued reference explicitly on every capture.
        self._issued_positions = issued_positions
        root = state.world_from_model
        self._rebase(root)
        if self.phase in {"settle", "release", "withdraw"}:
            self._check_carrier(state)
        self._check_measured_transfer_hold(state)
        if self.retreat_complete or self._parking_pending:
            # Refresh on every captured state, including waiting, renewed entry
            # and full-body pushing. A passive finger or carrier can drift even
            # when the old frame target and parking certificate are unchanged.
            self._check_parked_tool(state, hinge, axis, state.obstacles, measured_positions=measured_positions)
        if self.started is None:
            self.started = self.stage_started = self.last_progress = state.timestamp
            self.waiting_world = root * self.robot.pose(self.push.frame)
            self.direction = 1 if self.motion.door.target_angle_rad >= state.measured_angle else -1
            self.progress_angle = state.measured_angle
        waiting = root.inverse() * self.waiting_world
        self.approach_error = float(np.linalg.norm(self.robot.pose(self.push.frame).translation - waiting.translation))
        panel, = [item for item in state.obstacles if item.name == self.motion.handoff.push_geometry]
        qw, qx, qy, qz = goal.quaternion
        normal = (root.inverse().rotation @ pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
        direction = self.direction
        tip, surface = self._contact(panel, normal, hinge, axis, direction)
        assert self.region_distance is not None
        region_distance = self.region_distance
        self.region_point = root.act(surface)
        radius = max(self.config.alignment_tolerance_m,
                     float(np.linalg.norm(np.cross(axis, surface-hinge.translation))))
        angular_room = min(self.config.alignment_tolerance_rad, self.config.alignment_tolerance_m/radius)
        self._stationary(state, panel, radius)
        obstacles = tuple(state.obstacles)
        if self.primary_cleared:
            obstacles = self._without_grasp(obstacles)
        tasks: tuple[Any, ...] = ()
        self.frame_targets = {self.push.frame: waiting}
        self.hold_helper = self.phase in {"pull", "settle", "release", "withdraw"}
        if self.phase == "pull":
            travel = (float("inf") if self.last_attempt_angle is None else
                      abs(state.measured_angle-self.last_attempt_angle)*radius)
            if travel >= max(self.config.safe_distance, self.config.alignment_tolerance_m):
                self.plan_attempts += 1
                routes = self._clear_entry_routes(panel, normal, hinge, axis, direction, obstacles)
                self.last_attempt_angle = state.measured_angle
                self.last_attempt_positions = self.robot.configuration(state.positions)
                self.inside_path_clear = False
                self.plan_status = "holding_before_preflight" if routes else "no_clear_tool_route"
                if routes:
                    # Stop pulling before the expensive numerical search. The
                    # next captures must observe the physical hold and stillness
                    # before any complete transfer certificate is requested.
                    self.hold = current.copy()
                    self.carrier_positions = {name: state.positions[name] for name in self.carrier_joints}
                    self.certificate = None
                    self.certified_angle = None
                    self._transition("settle", state.timestamp)
                    self._reset_stationary()
                    self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                    return self.hold, (), obstacles
            if self.phase == "pull":
                if direction*(state.measured_angle-self.progress_angle) > self.goal_tolerance:
                    self.progress_angle, self.last_progress = state.measured_angle, state.timestamp
                if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                    raise RuntimeError("serial pull stalled before an executable transfer was found")
                return None, (), obstacles
        if self.phase == "settle":
            needs_plan = (self.certified_angle is None
                          or abs(state.measured_angle-self.certified_angle)*radius > self.config.alignment_tolerance_m)
            if needs_plan and self.door_stationary:
                if not self._plan_entry(state, panel, normal, hinge, axis, direction, self.hold, obstacles):
                    self.hold = None
                    self._transition("pull", state.timestamp)
                    return None, (), obstacles
                # A model rollout does not supply a new physical observation.
                # Retain the previous hold through the required recapture.
                self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                return self.hold, (), obstacles
            if needs_plan:
                if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                    raise RuntimeError("serial handoff door did not settle before preflight")
                self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                return self.hold, (), obstacles
            if self.door_stationary:
                release_state = state if measured_positions is None else replace(state, positions=measured_positions)
                self.release.start(release_state)
                self._release_route_proposal_pending = False
                self._release_reserve_pending = False
                self._release_exit_failure = None
                self._release_planning_credit_marker = None
                self._transition("release", state.timestamp)
            elif state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                raise RuntimeError("serial handoff door did not settle before release")
        if self.phase == "release":
            if self.certified_angle is None or abs(state.measured_angle-self.certified_angle) > angular_room:
                raise RuntimeError("door moved beyond the checked release clearance")
            # A newly applied jaw command can make real progress after the last
            # capture's deadline. Observe raw drivers before declaring a stall
            # or spending time searching for another full-robot exit.
            self.release.observe_progress(state, measured_positions=measured_positions)
            if not self.release_unloading and state.timestamp-self.release.progress_time > max(5., 100*self.config.dt):
                raise RuntimeError("serial handoff gradual release stalled")
            if self.release_unloading:
                available_exit = self._continue_release_unload(
                    state, panel, normal, hinge, axis, direction, current, waiting, obstacles,
                )
                if available_exit is None:
                    self.release_path_clear = False
                    return self.hold, (), obstacles
                released = True
                self.raw_partial_release_clear = self.release_path_clear = True
            elif self._release_reserve_pending:
                self._observe_release_reserve(state, obstacles)
                self.release_drive_ready = self._release_references_clear(state, obstacles)
                if (not self.door_stationary or not self.door_quiet
                        or (not self.release_drive_ready and not self._raw_release_reserve_ready())):
                    self._request_release_reserve(state, waiting)
                    return self.hold, (), obstacles
                if (self._release_route_proposal_pending and self.withdrawal_strategy == "whole_body"
                        and self._issued_positions is not None and not self.release_drive_ready):
                    self._start_release_unload(state, current, obstacles, angular_room=angular_room)
                    return self.hold, (), obstacles
                # The current jaw is different from the deciding capture.
                # Require the original complete fresh compound and raw ray;
                # an instantaneous reserve cannot release the carrier or hand.
                available_exit = self._fresh_release_compound(
                    state, panel, normal, hinge, axis, direction, current, waiting, self._without_grasp(obstacles),
                )
                raw = replace(state, positions=self._release_search_positions)
                released = self.release._update(raw, obstacles, self.withdrawal, completion_progress=False)
                self.handle_clearance, self.release_clearance = (
                    self.release.handle_clearance, self.release.other_clearance,
                )
                self.raw_partial_release_clear = released
                if not released:
                    raise RuntimeError("serial release measured reserve withdrawal clearance invalidated")
                if not self.release_drive_ready:
                    self._start_release_unload(state, current, obstacles, angular_room=angular_room)
                    return self.hold, (), obstacles
                self._release_reserve_pending = False
                self.release_path_clear = True
            elif not self.door_stationary:
                # Hold the measured aperture until fresh short-window evidence
                # is quiet; never reuse a previous outward jaw command here.
                self.release_targets = {n: state.positions[n] for n in self.pull.open_joints}
                self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                return self.hold, (), obstacles
            else:
                # Reconsider all exit directions with this measured partial jaw.
                release_obstacles = self._without_grasp(obstacles)
                if self._release_route_proposal_pending:
                    if self.withdrawal is None:
                        raise RuntimeError("serial release lost its retained direction proposal")
                    retreat = current.copy()
                    retreat.translation += self.withdrawal
                    available_exit = (retreat,)
                else:
                    available_exit = self._release_exit(state, panel, hinge, axis, current, waiting, release_obstacles,
                                                        normal=normal, direction=direction)
                if available_exit is not None:
                    self.withdrawal = available_exit[-1].translation-current.translation
                if self.withdrawal is None:
                    raise RuntimeError("serial release has no preflight withdrawal reference")
                release_state = state if measured_positions is None else replace(state, positions=measured_positions)
                # Local tool clearance is not completed transfer progress.
                # Keep the release deadline tied to observed opening while the
                # complete withdrawal/entry compound remains unavailable.
                released = self.release._update(
                    release_state, obstacles, self.withdrawal, completion_progress=False,
                ) and available_exit is not None
                self.release_targets = dict(self.release.targets)
                self.release_pose_offset = self.release.pose_offset
                self.handle_clearance = self.release.handle_clearance
                self.release_clearance = self.release.other_clearance
                self.raw_partial_release_clear = self.release.path_clear and available_exit is not None
                self.release_path_clear = False
                if self.release_pose_offset is not None and np.linalg.norm(self.release_pose_offset) > 0:
                    self.hold = current.copy()
                    self.hold.translation += self.release_pose_offset
                if released:
                    self.release_drive_ready = self._release_references_clear(state, obstacles)
                    if (self._release_route_proposal_pending and not self.release_drive_ready
                            and not self._raw_release_reserve_ready()):
                        self._release_reserve_pending = True
                        self._request_release_reserve(state, waiting)
                        return self.hold, (), obstacles
                    if (self._release_route_proposal_pending and self.withdrawal_strategy == "whole_body"
                            and self._issued_positions is not None and not self.release_drive_ready
                            and self.door_quiet and self._raw_release_reserve_ready()):
                        self._start_release_unload(state, current, obstacles, angular_room=angular_room)
                        return self.hold, (), obstacles
                    if self._release_compound_capture_time != state.timestamp:
                        available_exit = self._fresh_release_compound(
                            state, panel, normal, hinge, axis, direction, current, waiting, release_obstacles,
                        )
                        handle, other, _, clear = self.release._measure_withdrawal(
                            self._release_search_positions, obstacles, self.withdrawal,
                        )
                        self.release.handle_clearance, self.release.other_clearance = handle, other
                        self.release.path_clear = self.raw_partial_release_clear = clear
                        self.handle_clearance, self.release_clearance = handle, other
                        if not clear:
                            raise RuntimeError("serial release fresh withdrawal clearance invalidated")
                    self._release_route_proposal_pending = False
                    if not self.release_drive_ready:
                        if not self._raw_release_reserve_ready():
                            self._release_reserve_pending = True
                            self._request_release_reserve(state, waiting)
                            return self.hold, (), obstacles
                        self._start_release_unload(state, current, obstacles, angular_room=angular_room)
                        return self.hold, (), obstacles
                    self.release_path_clear = self.raw_partial_release_clear
            if released:
                self.release_targets = {}
                self.release_positions = {n: state.positions[n] for n in self.pull.open_joints}
                # Measured release already certifies whole-tool clearance.
                # Restore handle avoidance before planning or executing any
                # retreat; a drifting handle must not regain its exemption.
                self.primary_cleared = True
                obstacles = self._without_grasp(obstacles)
                retreat = current.copy()
                retreat.translation += self.withdrawal
                goals = {self.pull.frame: retreat, self.push.frame: waiting}
                self.waypoints = [goals]
                self._transition("withdraw", state.timestamp)
                # Clearance changes the physical constraint. Discard all held
                # stillness evidence even when the remaining horizon shrinks.
                # Keep both tools at the measured safe poses before retreating.
                self.hold = current.copy()
                self.withdrawal_started = False
                self.withdrawal_plan_pending = True
                self._reset_stationary()
                self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                return self.hold, (), obstacles
        if self.phase == "withdraw":
            # Check the old certificate before following or generating a new
            # path; a stopped but displaced door cannot refresh away its drift.
            if self.certified_angle is None or abs(state.measured_angle-self.certified_angle) > angular_room:
                raise RuntimeError("released door moved beyond the checked entry clearance")
            if self.withdrawal_plan_pending:
                # The previous capture first held the measured jaw aperture.
                # Plan against this new open-tool state, then require another
                # fresh capture before any physical waypoint can be executed.
                if self.withdrawal_strategy == "whole_body":
                    route = self._plan_body_transfer(
                        state, panel, normal, hinge, axis, direction, waiting, obstacles,
                    )
                    if route is None:
                        raise RuntimeError(f"serial handoff whole-body withdrawal rejected: {self.plan_status}")
                    self.transfer_path = self._body_withdrawal_path
                    self.waypoints = [{self.pull.frame: route[-1], self.push.frame: waiting}]
                    self.withdrawal = route[-1].translation-current.translation
                    self.carrier_positions.clear()
                    self.wholebody_withdrawal_certified = True
                else:
                    certificate = self.planner.plan(self.robot.configuration(state.positions), tuple(self.waypoints),
                                                    obstacles, self._transfer_holds(state))
                    if not certificate.success:
                        raise RuntimeError(f"serial handoff withdrawal rejected: {certificate.status}")
                    self.transfer_path = self._time_plan(certificate)
                self.transfer_reference_world = state.world_from_model.copy()
                if self.entry_transfer_path is None:
                    raise RuntimeError("serial withdrawal requires the timed entry certificate")
                self.certified_motion_steps = self.entry_transfer_path.sample_count+self.transfer_path.sample_count
                self.certified_release_steps = 0
                self._refresh_horizon()
                self.withdrawal_plan_pending = False
                self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                return self.hold, (), obstacles
            if (self.primary_cleared and self.wholebody_withdrawal_certified
                    and (not self.door_quiet or not self.door_stationary)):
                if self._parking_pending:
                    self._reset_parking_window()
                self._pause_released_transfer(state, hinge, axis, obstacles, panel, angular_room)
            if not self.retreat_complete and not self.withdrawal_started:
                if not self.door_stationary:
                    self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                    if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                        raise RuntimeError("released door did not settle before checked withdrawal")
                    return self.hold, (), obstacles
                self.withdrawal_started = True
            if self.withdrawal_started and not self.door_quiet:
                raise RuntimeError("released door moved during checked withdrawal")
            self.frame_targets = self._follow(state, obstacles)
            self.retreat_error = (None if not self.waypoints else float(np.linalg.norm(
                current.translation-self.waypoints[-1][self.pull.frame].translation)))
            if self.waypoints:
                return self.frame_targets[self.pull.frame], (), obstacles
            if not self.retreat_complete:
                self._check_parked_tool(state, hinge, axis, obstacles, measured_positions=measured_positions)
                self.retreat_complete = True
                self.hold = (current.copy() if self._parking_anchor_world is None
                             else state.world_from_model.inverse()*self._parking_anchor_world)
            self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
            if not self.entry_revalidated:
                if not self._plan_entry(state, panel, normal, hinge, axis, direction, self.hold, obstacles):
                    raise RuntimeError(f"serial handoff entry invalidated after withdrawal: {self.plan_status}")
                self.entry_revalidated = True
                # Preflight consumes this capture. Do not advance an unsent
                # timed reference before the host obtains a fresh submission.
                return self.hold, (), obstacles
            if abs(state.measured_angle-self.certified_angle) > angular_room:
                raise RuntimeError("released door moved beyond the checked entry clearance")
            # A longer measured-state plan resets the stillness window. Keep
            # both hands at their safe waiting poses until fresh observations
            # certify that new horizon, without replanning every waiting tick.
            if not self.door_stationary:
                if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                    raise RuntimeError("released door did not settle before checked entry")
                return self.hold, (), obstacles
            self.waypoints = [{self.pull.frame: self.hold, self.push.frame: pose} for pose in self.entry_route]
            self.transfer_path = self.entry_transfer_path
            self._transition("enter", state.timestamp)
        if self.phase == "enter":
            if abs(state.measured_angle-self.certified_angle) > angular_room:
                raise RuntimeError("released door moved before inside contact")
            if (self.primary_cleared and self.wholebody_withdrawal_certified
                    and (not self.door_quiet or not self.door_stationary)):
                self._pause_released_transfer(state, hinge, axis, obstacles, panel, angular_room)
            if not self.door_quiet:
                raise RuntimeError("released door moved before inside contact")
            if not self.door_stationary:
                if self.entry_waiting_world is None:
                    self.entry_waiting_world = root*self.robot.pose(self.push.frame)
                self.frame_targets = {self.pull.frame: self.hold,
                                      self.push.frame: root.inverse()*self.entry_waiting_world}
                if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                    raise RuntimeError("released door did not settle during checked entry")
                return self.hold, (), obstacles
            self.entry_waiting_world = None
            self.frame_targets = self._follow(state, obstacles)
            if self.waypoints:
                return self.hold, (), obstacles
            self.inside_complete = True
            self.transfer_path = None
            self.transfer_command_q = None
            self._transition("contact", state.timestamp)
        if self.phase in {"contact", "push", "finish"}:
            # A finger can slide within the visible region. Palm/wrist and the
            # released hand retain ordinary obstacle avoidance.
            if self.contact_frame not in self.admitted_frames:
                raise RuntimeError("helper has no admitted inside contact frame")
            inward = float((tip-surface) @ normal) >= -self.config.alignment_tolerance_m
            if not inward:
                raise RuntimeError("helper contact approached the outside of the panel")
            obstacles = tuple(replace(item, allowed_frames=item.allowed_frames | self.admitted_frames)
                              if item.name == panel.name else item for item in obstacles)
            self.frame_targets = {self.pull.frame: self.hold}
            self.hold_helper = False
            near = self.region_distance <= self.config.alignment_tolerance_m
            if self.phase == "contact" and near:
                self.push_start_angle = state.measured_angle
                self._transition("push", state.timestamp)
            angle_error = self.motion.door.target_angle_rad-state.measured_angle
            if self.phase in {"push", "finish"} and direction*angle_error < -self.goal_tolerance:
                self.complete = False
                raise RuntimeError("serial push overshot its measured door-angle tolerance")
            if self.phase == "push" and abs(angle_error) <= self.goal_tolerance:
                self._transition("finish", state.timestamp)
                self._reset_stationary()
                self.complete = False
            if self.phase == "finish" and abs(angle_error) > self.goal_tolerance:
                self.complete = False
                self._transition("push", state.timestamp)
            if self.phase == "push":
                if direction*(state.measured_angle-self.progress_angle) > self.goal_tolerance:
                    self.progress_angle, self.last_progress = state.measured_angle, state.timestamp
                if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                    raise RuntimeError("serial push lost contact or stopped moving the door")
            desired = surface
            if self.phase == "push":
                desired = RevolutePath(hinge.translation, axis, pin.SE3(np.eye(3), surface)).pose(delta).translation
            if self.phase == "finish":
                self.complete = self.door_stationary and near and abs(angle_error) <= self.goal_tolerance
            local = self.robot.pose(self.push.frame).actInv(tip)
            tasks = (PointTarget(self.push.frame, desired, local_point=local, weight=2.0),)
            if region_distance < self.best_error-self.config.alignment_tolerance_m:
                self.best_error, self.last_progress = region_distance, state.timestamp
            if self.phase == "contact" and state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                raise RuntimeError("serial handoff failed to establish a measured inside contact")
        return self.hold, tasks, obstacles
