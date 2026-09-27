"""Serial contact transfer with measured gates and bounded numerical admission.

This policy owns the task stages. Geometry proposes routes, the numerical planner
checks the full robot, and transfer executes its timed joint path with fresh checks.
"""
from __future__ import annotations

import math
from dataclasses import replace
from itertools import product
from typing import Any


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
        self.waiting_world: Any = None
        self.reference_world: Any = None
        self.hold: Any = None
        self.frame_targets: dict[str, Any] = {}
        self.planner: Any = None
        self.transfer_factory: Any = None
        self.transfer_path: Any = None
        self.entry_transfer_path: Any = None
        self.transfer_command_q: Any = None
        self.transfer_reference_world: Any = None
        self.held_positions: dict[str, float] = {}
        self.waypoints: list[dict[str, Any]] = []
        self.entry_route: Any = None
        self.entry_revalidated = False
        self.certificate: Any = None
        self.certified_angle: float | None = None
        self.last_attempt_angle: float | None = None
        self.last_attempt_positions: Any = None
        self.withdrawal: Any = None
        self.withdrawal_started = False
        self.withdrawal_plan_pending = False
        self.retreat_complete = False
        self.retreat_error: float | None = None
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
        self.best_error = float("inf")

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

    def _withdrawal(self, obstacles: Any, normal: Any) -> Any:
        import numpy as np

        handle, = [item for item in obstacles if item.name == self.motion.contact.geometry]
        handle.shape.computeLocalAABB()
        box = handle.shape.aabb_local
        handle_min = min(float(handle.pose.act(np.array(corner)) @ normal)
                         for corner in product(*zip(box.min_, box.max_, strict=True)))
        distance = max(0., float(np.max(self._points(self.pull_body_geometry) @ normal))-handle_min)
        return -normal * (distance+self.config.safe_distance+self.config.alignment_tolerance_m)

    def _plan_entry(self, state: Any, panel: Any, normal: Any, hinge: Any, axis: Any,
                    direction: float, hold: Any, obstacles: Any) -> bool:
        import numpy as np

        from .door_entry_routes import entry_routes, route_clear

        if self.planner is None:
            raise RuntimeError("serial handoff requires a full-robot numerical planner")
        center = self.robot.pose(self.push.frame).translation
        footprint = 2*float(np.max(np.linalg.norm(self._points(self.push_body_geometry)-center, axis=1)))
        route_margin = max(self.config.alignment_tolerance_m, footprint*.05)
        routes = entry_routes(self.robot, self.push.frame, self.push_body_geometry, panel,
                              self.region, normal, hinge, axis, direction,
                              self.config.safe_distance + route_margin,
                              contact_geometry=tuple(
                                  geometry for geometry in self.push_body_geometry
                                  if self.robot.model.frames[geometry.parentFrame].name in self.push.contact_frames
                              ))
        self.plan_attempts += 1
        self.inside_path_clear = False
        self.plan_status = "no_clear_tool_route"
        q = self.robot.configuration(state.positions)
        held = {name: state.positions[name] for name in self.held_positions}
        try:
            # Before releasing, also check carrier/arm feasibility of withdrawal
            # and insertion from its endpoint. Fingers retain their existing
            # grasp exemption only for this kinematic preflight. Actual opened
            # finger geometry must separately pass IncrementalRelease's sweep.
            start = q
            retreat = hold.copy()
            withdrawal_plan = None
            if not self.retreat_complete:
                self.withdrawal = self._withdrawal(obstacles, normal)
                retreat.translation += self.withdrawal
            for route in routes:
                self.robot.update(q)
                if not route_clear(self.robot, self.push.frame, self.push_body_geometry, route,
                                   obstacles, self.config.safe_distance):
                    continue
                if not self.retreat_complete:
                    waiting = state.world_from_model.inverse() * self.waiting_world
                    preflight = self.planner.plan(q, ({self.pull.frame: retreat, self.push.frame: waiting},),
                                                 obstacles, held)
                    if not preflight.success:
                        self.plan_status = "withdrawal_"+preflight.status
                        break
                    start = preflight.configurations[-1]
                    withdrawal_plan = preflight
                self.certificate = self.planner.plan(
                    start, tuple({self.pull.frame: retreat, self.push.frame: pose} for pose in route),
                    obstacles, {n: self.robot.positions(start)[n] for n in held},
                )
                self.plan_status = self.certificate.status
                if self.certificate.success:
                    entry_timed = self._time_plan(self.certificate)
                    withdrawal_steps = (0 if withdrawal_plan is None else
                                        self._time_plan(withdrawal_plan).sample_count)
                    self.entry_transfer_path = entry_timed
                    self.transfer_reference_world = state.world_from_model.copy()
                    self.entry_route = tuple(pose.copy() for pose in route)
                    self.certified_angle = state.measured_angle
                    self.inside_path_clear = True
                    # Include the slowest possible commanded jaw increment
                    # sequence in the no-support travel horizon.
                    increments = []
                    for name, value in self.pull.open_joints.items():
                        joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                        tolerance = (self.config.alignment_tolerance_m if joint.shortname().startswith("JointModelP")
                                     else self.config.alignment_tolerance_rad)
                        increments.append(math.ceil(abs(value-state.positions[name]) / (tolerance*.25)))
                    self.certified_motion_steps = entry_timed.sample_count+withdrawal_steps
                    self.certified_release_steps = max(increments) if not self.retreat_complete else 0
                    self._refresh_horizon()
                    return True
            self.last_attempt_angle = state.measured_angle
            self.last_attempt_positions = q.copy()
            return False
        finally:
            self.robot.update(q)
            self.planner.execution.reset(posture=q)

    def _follow(self, state: Any, obstacles: tuple[Any, ...]) -> dict[str, Any]:
        import numpy as np
        import pinocchio as pin

        if not self.waypoints:
            return {}
        if self.transfer_path is None:
            raise RuntimeError("serial transfer requires its checked timed joint path")
        q = self.robot.configuration(state.positions)
        previous = self.transfer_path.current_q.copy()
        self.transfer_command_q = self.transfer_path.advance(
            q, obstacles, {n: state.positions[n] for n in self.held_positions}, self.planner, state.timestamp,
        )
        self.robot.update(q)
        if np.linalg.norm(pin.difference(self.robot.model, previous, self.transfer_command_q)) > 1e-12:
            self.last_progress = state.timestamp
        goals = self.waypoints[-1]
        errors = [(np.linalg.norm(self.robot.pose(frame).translation - pose.translation),
                   np.linalg.norm(pin.log3(self.robot.pose(frame).rotation.T @ pose.rotation)))
                  for frame, pose in goals.items()]
        score = max(max(p / self.config.alignment_tolerance_m,
                        r / self.config.alignment_tolerance_rad) for p, r in errors)
        if score < self.best_error - .1:
            self.best_error, self.last_progress = score, state.timestamp
        if self.transfer_path.complete and score <= 1:
            self.waypoints.clear()
            self.transfer_command_q = None
            self.best_error = float("inf")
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

    def update(self, state: Any, goal: Any, current: Any, axis: Any, hinge: Any, delta: float) -> tuple[Any, Any, Any]:
        attempts = self.plan_attempts
        runs = self.planner.planning_runs if self.planner is not None else 0
        result = self._update(state, goal, current, axis, hinge, delta)
        # The next capture follows a planning-only observation, not a physical
        # command. Its interval must not become the duration of every future
        # command. Freshness, actual door drift and phase deadlines still apply.
        self._previous_capture_planned = (
            self.plan_attempts != attempts
            or (self.planner is not None and self.planner.planning_runs != runs)
        )
        return result

    def _update(self, state: Any, goal: Any, current: Any, axis: Any, hinge: Any, delta: float) -> tuple[Any, Any, Any]:
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp import PointTarget, RevolutePath

        self.transfer_command_q = None
        if self.last_time is not None and state.timestamp <= self.last_time:
            raise ValueError("serial handoff requires fresh measured states")
        if self.last_time is not None and not self._previous_capture_planned:
            interval = state.timestamp-self.last_time
            if interval > self.capture_interval_s and not math.isclose(
                interval, self.capture_interval_s, rel_tol=1e-9, abs_tol=1e-12
            ):
                self.capture_interval_s = interval
                self._refresh_horizon()
        self.last_time = state.timestamp
        root = state.world_from_model
        self._rebase(root)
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
            obstacles = tuple(replace(item, allowed_frames=item.allowed_frames-frozenset(self.pull.contact_frames))
                              if item.name == self.motion.contact.geometry else item for item in obstacles)
        tasks: tuple[Any, ...] = ()
        self.frame_targets = {self.push.frame: waiting}
        self.hold_helper = self.phase in {"pull", "settle", "release", "withdraw"}
        if self.phase == "pull":
            travel = (float("inf") if self.last_attempt_angle is None else
                      abs(state.measured_angle-self.last_attempt_angle)*radius)
            if (travel >= max(self.config.safe_distance, self.config.alignment_tolerance_m)
                    and self._plan_entry(state, panel, normal, hinge, axis, direction, current.copy(), obstacles)):
                self.hold = current.copy()
                self._transition("settle", state.timestamp)
            if self.phase == "pull":
                if direction*(state.measured_angle-self.progress_angle) > self.goal_tolerance:
                    self.progress_angle, self.last_progress = state.measured_angle, state.timestamp
                if state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                    raise RuntimeError("serial pull stalled before an executable transfer was found")
                return None, (), obstacles
        if self.phase == "settle":
            drift = abs(state.measured_angle-self.certified_angle)*radius
            if (drift > self.config.alignment_tolerance_m
                    and not self._plan_entry(state, panel, normal, hinge, axis, direction, self.hold, obstacles)):
                self.hold = None
                self._transition("pull", state.timestamp)
                return None, (), obstacles
            if self.door_stationary:
                self.release.start(state)
                self._transition("release", state.timestamp)
            elif state.timestamp-self.last_progress > max(5., 100*self.config.dt):
                raise RuntimeError("serial handoff door did not settle before release")
        if self.phase == "release":
            if self.certified_angle is None or abs(state.measured_angle-self.certified_angle) > angular_room:
                raise RuntimeError("door moved beyond the checked release clearance")
            if state.timestamp-self.release.progress_time > max(5., 100*self.config.dt):
                raise RuntimeError("serial handoff gradual release stalled")
            if not self.door_stationary:
                # Hold the measured aperture until fresh short-window evidence
                # is quiet; never reuse a previous outward jaw command here.
                self.release_targets = {n: state.positions[n] for n in self.pull.open_joints}
                self.frame_targets = {self.pull.frame: self.hold, self.push.frame: waiting}
                return self.hold, (), obstacles
            released = self.release.update(state, obstacles, self.withdrawal)
            self.release_targets = dict(self.release.targets)
            self.release_pose_offset = self.release.pose_offset
            self.handle_clearance, self.release_clearance = self.release.handle_clearance, self.release.other_clearance
            self.release_path_clear = self.release.path_clear
            if self.release_pose_offset is not None and np.linalg.norm(self.release_pose_offset) > 0:
                self.hold = current.copy()
                self.hold.translation += self.release_pose_offset
            if released:
                self.release_targets = {}
                self.release_positions = {n: state.positions[n] for n in self.pull.open_joints}
                # Measured release already certifies whole-tool clearance.
                # Restore handle avoidance before planning or executing any
                # retreat; a drifting handle must not regain its exemption.
                self.primary_cleared = True
                obstacles = tuple(
                    replace(item, allowed_frames=item.allowed_frames-frozenset(self.pull.contact_frames))
                    if item.name == self.motion.contact.geometry else item for item in obstacles
                )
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
                certificate = self.planner.plan(self.robot.configuration(state.positions), tuple(self.waypoints),
                                                obstacles, {n: state.positions[n] for n in self.held_positions})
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
                self.retreat_complete = True
                self.hold = current.copy()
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
            if (not self.door_quiet
                    or abs(state.measured_angle-self.certified_angle) > angular_room):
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
