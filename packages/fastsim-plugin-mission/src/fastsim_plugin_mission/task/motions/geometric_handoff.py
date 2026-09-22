"""Mission-side geometric handoff. No force observations or simulator imports."""

from __future__ import annotations

from dataclasses import replace
from typing import Any

# Keep release and withdrawal slow. Normal panel advance is admitted only after
# the measured pulling hand has cleared its checked withdrawal path.
_TRANSFER_TIME_SCALE = 4.0


def smoothstep(value: float) -> float:
    u = min(1.0, max(0.0, value))
    return u**3 * (10 + u * (-15 + 6 * u))


class GeometricHandoff:
    def __init__(self, config: Any, motion: Any, robot: Any) -> None:
        import numpy as np

        self.config, self.motion, self.robot = config, motion, robot
        spec = motion.handoff
        self.release_then_enter = spec.order == "release_then_enter"
        self.hold_helper = False
        self.stationary_since: float | None = None
        self.door_stationary = False
        try:
            self.pull = config.effectors[spec.pull_effector]
            self.push = config.effectors[spec.push_effector]
        except KeyError as error:
            raise ValueError(f"unknown handoff effector preset: {error.args[0]}") from error
        if self.pull.frame != motion.ee or self.push.frame != motion.secondary_frame:
            raise ValueError("handoff preset frames must match the primary tool and secondary result")
        if set(self.pull.contact_frames) != set(motion.contact.robot_frames):
            raise ValueError("primary contact frames must match the pull effector preset")
        if set(self.pull.contact_frames) & set(self.push.contact_frames):
            raise ValueError("pull and push contact frames must be disjoint")
        if not self.pull.open_joints or set(self.pull.open_joints) & set(self.push.open_joints):
            raise ValueError("handoff requires independent primary gripper release joints")
        for effector in (self.pull, self.push):
            for name in (effector.frame, *effector.contact_frames):
                if not robot.model.existFrame(name):
                    raise ValueError(f"effector frame absent from robot: {name}")
            for name, value in effector.open_joints.items():
                if name not in robot.independent:
                    raise ValueError(f"effector joint absent from robot: {name}")
                joint = robot.model.joints[robot.model.getJointId(name)]
                if (
                    joint.nq != 1
                    or not robot.model.lowerPositionLimit[joint.idx_q]
                    <= value
                    <= robot.model.upperPositionLimit[joint.idx_q]
                ):
                    raise ValueError(f"invalid effector opening target: {name}")
        pull_parent = robot.model.frames[robot.model.getFrameId(self.pull.frame)].parentJoint
        push_parent = robot.model.frames[robot.model.getFrameId(self.push.frame)].parentJoint
        shared_ancestors = {0}
        joint = pull_parent
        while joint:
            shared_ancestors.add(joint)
            joint = robot.model.parents[joint]
        branch = set()
        joint = push_parent
        while joint not in shared_ancestors:
            branch.add(robot.model.names[joint])
            joint = robot.model.parents[joint]
        self.push_branch_joints = frozenset(branch)
        hand_geometry = []
        for geometry in robot.geometry.geometryObjects:
            joint = geometry.parentJoint
            while joint and joint != push_parent:
                joint = robot.model.parents[joint]
            if joint == push_parent:
                hand_geometry.append(geometry)
        self.push_body_geometry = tuple(hand_geometry)
        self.phase = "pull"
        self.velocity = np.zeros(3)
        self.last_time = None
        self.started = None
        self.hold: Any = None
        self.retreat_origin: Any = None
        self.retreat_delta: Any = None
        self.retreat_complete = False
        self.retreat_error: float | None = None
        self.progress_retreat_error: float | None = None
        self.progress_angle = None
        self.progress_time = None
        self.push_start_angle = None
        self.primary_cleared = False
        self.release_tolerances: dict[str, float] = {}
        self.release_targets: dict[str, float] = {}
        self.release_positions: dict[str, float] = {}
        self.release_progress_positions: dict[str, float] = {}
        self.release_directions: dict[str, float] = {}
        self.handle_clearance: float | None = None
        self.release_clearance: float | None = None
        self.release_path_clear = False
        self.release_pose_offset: Any = None
        # Release-first starts with an upstream-prepared waiting hand. Do not
        # move that hand toward the panel while the primary still grasps it.
        self.approach_complete = self.release_then_enter
        self.approach_hold: Any = None
        self.approach_point_panel: Any = None
        self.approach_error: float | None = None
        self.inside_complete = False
        self.inside_error: float | None = None
        self.inside_path_clear: bool | None = None
        self.entry_rotation: Any = None
        self.entry_frame_target: Any = None
        from .push_region import DoorPushRegion

        self.region = DoorPushRegion(config.alignment_tolerance_m)
        self.region_distance: float | None = None
        self.progress_region_distance: float | None = None
        self.region_point: Any = None
        self.contact_frame: str | None = None

    @property
    def stage(self) -> str:
        if not self.release_then_enter:
            return self.phase
        if self.phase == "pull":
            if not self.approach_complete:
                return "prepare_helper"
            return "pull" if self.hold is None else "wait_still"
        if self.phase == "push" and not self.retreat_complete:
            return "withdraw"
        if self.phase == "enter" and self.inside_complete:
            return "establish_contact"
        return self.phase

    def update(self, state: Any, goal: Any, current: Any, axis: Any, hinge: Any, delta: float) -> tuple[Any, Any, Any]:
        import coal
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp import PointTarget, RevolutePath
        from fastsim_wholebody_qp.model import distance, transform

        time = state.timestamp
        phase_at_start = self.phase
        dt = 0.0 if self.last_time is None else time - self.last_time
        if dt < 0 or (self.last_time is not None and dt == 0):
            raise ValueError("handoff requires fresh measured state")
        self.last_time = time
        if self.started is None:
            self.started = self.progress_time = time
            self.progress_angle = state.measured_angle
        direction = 1 if self.motion.door.target_angle_rad >= self.progress_angle else -1
        if direction * (state.measured_angle - self.progress_angle) > 0.005:
            self.progress_angle, self.progress_time = state.measured_angle, time
            if self.phase == "push":
                # A moving panel can temporarily outrun the pushing finger.
                # Measure reacquisition against this new door position, not
                # the near-zero gap from before it moved. Worsening distance
                # alone must never reset the progress clock or baseline.
                self.progress_region_distance = None
        root = state.world_from_model
        tip = self.robot.pose(self.push.frame).act(np.array(self.push.point))
        # Annotation +Z points into the permitted inside approach space. This
        # orientation describes the surface; it is never an EE orientation task.
        qw, qx, qy, qz = goal.quaternion
        goal_pose = root.inverse() * pin.SE3(pin.Quaternion(qw, qx, qy, qz).matrix(), np.array(goal.position))
        normal = goal_pose.rotation[:, 2]
        panel = [obstacle for obstacle in state.obstacles if obstacle.name == self.motion.handoff.push_geometry]
        if len(panel) != 1:
            raise ValueError("handoff requires exactly one admitted push collision geometry")
        if np.linalg.norm(panel[0].angular_velocity) <= self.config.alignment_tolerance_rad:
            if self.stationary_since is None:
                self.stationary_since = time
        else:
            self.stationary_since = None
        self.door_stationary = (
            self.stationary_since is not None and time - self.stationary_since >= max(.2, 2 * self.config.dt)
        )
        if self.region.source is not panel[0].shape:
            self.region.closest(panel[0], normal, tip, hinge, axis, direction)
        # TCP placement is a kinematic convention, not a physical contact
        # surface. Project each admitted finger geometry onto the visible door
        # region and control the nearest actual surface witness instead.
        contacts = []
        for geometry in self.robot.geometry.geometryObjects:
            frame = self.robot.model.frames[geometry.parentFrame].name
            if frame not in self.push.contact_frames:
                continue
            pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
            request, result = coal.DistanceRequest(), coal.DistanceResult()
            request.enable_signed_distance = True
            coal.distance(self.region.surface, transform(panel[0].pose), geometry.geometry,
                          transform(pose), request, result)
            witness = result.getNearestPoint2()
            surface = self.region.closest(panel[0], normal, witness, hinge, axis, direction)
            if np.linalg.norm(surface - result.getNearestPoint1()) > self.config.alignment_tolerance_m:
                # Visibility can move a hidden mesh back face onto the real
                # interior skin. Refresh the finger witness against that skin.
                result = coal.DistanceResult()
                coal.distance(geometry.geometry, transform(pose), coal.Sphere(0.),
                              transform(pin.SE3(np.eye(3), surface)), request, result)
                witness = result.getNearestPoint1()
                surface = self.region.closest(panel[0], normal, witness, hinge, axis, direction)
            contacts.append((float(np.linalg.norm(witness - surface)), frame, witness, surface))
        if not contacts:
            raise ValueError("assisting contact frames require collision geometry")
        admitted_contacts = [item for item in contacts if item[0] <= .08
                             and float((item[2] - item[3]) @ normal) >= -self.config.alignment_tolerance_m]
        admitted_frames = frozenset(item[1] for item in admitted_contacts)
        _, target_frame, tip, goal_point = min(admitted_contacts or contacts, key=lambda item: item[0])
        # The pushing gripper remains held. Express its measured surface
        # witness in the already registered EE frame for the numeric model.
        local_point = self.robot.pose(self.push.frame).actInv(tip)
        self.contact_frame = target_frame
        error = tip - goal_point
        self.region_distance = float(np.linalg.norm(error))
        self.region_point = root.act(goal_point)
        if self.phase in ("pull", "push") and (
            self.progress_region_distance is None
            or self.progress_region_distance - self.region_distance > self.config.alignment_tolerance_m
        ):
            self.progress_region_distance, self.progress_time = self.region_distance, time
        near = float(np.linalg.norm(error)) <= 0.08 and float(error @ normal) >= -self.config.alignment_tolerance_m
        # Bring the assisting hand outside the surface before advancing the
        # door. The offset follows its entire terminal branch, not an asset
        # name or a manually selected opening angle.
        approach_target = None
        if self.phase == "pull" and not self.approach_complete:
            from itertools import product

            center = self.robot.pose(self.push.frame).act(np.array(self.push.point))
            if self.approach_point_panel is None:
                support = -float("inf")
                for geometry in self.push_body_geometry:
                    geometry.geometry.computeLocalAABB()
                    box = geometry.geometry.aabb_local
                    pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
                    for corner in product(*zip(box.min_, box.max_, strict=True)):
                        support = max(support, float((pose.act(np.array(corner)) - center) @ normal))
                if not np.isfinite(support):
                    raise ValueError("assisting contact geometry requires finite bounds")
                panel[0].shape.computeLocalAABB()
                box = panel[0].shape.aabb_local
                outer = min(float(panel[0].pose.act(np.array(corner)) @ normal)
                            for corner in product(*zip(box.min_, box.max_, strict=True)))
                # Only the projected hand extent must clear the outermost panel plane.
                # A full bounding-sphere diameter can place this waypoint far
                # outside reach. Freeze the selected stage reference once.
                staging = goal_point - normal * (
                    float(goal_point @ normal) - outer + max(0., support)
                    + self.config.safe_distance + self.config.alignment_tolerance_m
                )
                self.approach_point_panel = panel[0].pose.actInv(staging)
            staging = panel[0].pose.act(self.approach_point_panel)
            approach_error = float(np.linalg.norm(center - staging))
            self.approach_complete = near or approach_error <= self.config.alignment_tolerance_m
            if not self.approach_complete:
                if self.approach_hold is None:
                    self.approach_hold = current.copy()
                approach_target = staging
                if (self.approach_error is None
                        or self.approach_error - approach_error > self.config.alignment_tolerance_m):
                    self.approach_error, self.progress_time = approach_error, time
            else:
                self.progress_angle, self.progress_time = state.measured_angle, time
        inside_target = None
        entry_blocked = False
        if self.phase in ("pull", "enter") and self.approach_complete and not self.inside_complete:
            from itertools import product

            center = self.robot.pose(self.push.frame).act(np.array(self.push.point))
            support = float("inf")
            for geometry in self.robot.geometry.geometryObjects:
                if self.robot.model.frames[geometry.parentFrame].name not in self.push.contact_frames:
                    continue
                geometry.geometry.computeLocalAABB()
                box = geometry.geometry.aabb_local
                pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
                for corner in product(*zip(box.min_, box.max_, strict=True)):
                    support = min(support, float((pose.act(np.array(corner)) - center) @ normal))
            # Keep the staging endpoint off the avoidance boundary so the
            # full swept path can be certified at model alignment precision.
            clearance_offset = normal * (
                max(0., -support) + self.config.safe_distance + self.config.alignment_tolerance_m
            )

            surface = self.region.closest(panel[0], normal, center, hinge, axis, direction)
            offset = center - surface
            lateral_error = float(np.linalg.norm(offset - normal * (offset @ normal)))
            self.inside_complete = (
                float(offset @ normal) + support >= -self.config.alignment_tolerance_m
                and lateral_error <= self.config.alignment_tolerance_m + 1e-9
            )
            if not self.inside_complete:
                inside_target = surface + clearance_offset
                displacement = inside_target - center
                self.inside_path_clear = all(
                    self._translation_clear(
                        geometry.geometry, self.robot.data.oMi[geometry.parentJoint] * geometry.placement,
                        obstacle, displacement,
                    )
                    for geometry in self.push_body_geometry
                    for obstacle in state.obstacles
                    if self.robot.model.frames[geometry.parentFrame].name not in obstacle.allowed_frames
                )
                # Let the pulling hand create a real aperture first. A safe
                # destination alone does not permit crossing a panel en route.
                entry_blocked = not self.inside_path_clear
                if self.phase == "enter" and entry_blocked:
                    raise RuntimeError("released door no longer admits the checked helper entry")
                if self.inside_path_clear and self.hold is None:
                    # Separate aperture creation from insertion: once the
                    # complete entry is clear, stop pulling and keep this
                    # primary pose while the helper enters the stationary door.
                    self.hold = current.copy()
                elif entry_blocked and self.phase == "pull":
                    # Fresh finger geometry can invalidate an earlier entry
                    # after the helper changes posture. Resume aperture
                    # creation with the helper stopped, then re-admit entry.
                    self.hold = None
                inside_error = float(np.linalg.norm(center - inside_target))
                if (self.inside_error is None
                        or self.inside_error - inside_error > self.config.alignment_tolerance_m):
                    self.inside_error, self.progress_time = inside_error, time
            else:
                self.progress_angle, self.progress_time = state.measured_angle, time
                # Once the fingers are inside, stop advancing the door while
                # they settle onto its surface. Otherwise the helper must chase
                # a moving target throughout the transfer.
                self.hold = current.copy()
        if not self.inside_complete:
            admitted_frames = frozenset()
        obstacles = []
        push_obstacles = []
        for obstacle in state.obstacles:
            allowed = obstacle.allowed_frames
            if obstacle.name == self.motion.handoff.push_geometry:
                allowed = allowed | admitted_frames
                push_obstacles.append(obstacle)
            # Once the released hand clears the handle, restore its avoidance.
            # Clearance is measured, not inferred from a retreat timer.
            if self.phase in ("push", "enter") and obstacle.name == self.motion.contact.geometry:
                cleared = True
                for geometry in self.robot.geometry.geometryObjects:
                    frame = self.robot.model.frames[geometry.parentFrame].name
                    if frame in self.pull.contact_frames:
                        pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
                        if (
                            distance(geometry.geometry, pose, obstacle.shape, obstacle.pose)[0]
                            < self.config.safe_distance
                        ):
                            cleared = False
                self.primary_cleared = self.primary_cleared or cleared
                if self.primary_cleared:
                    allowed = allowed - frozenset(self.pull.contact_frames)
            obstacles.append(replace(obstacle, allowed_frames=allowed))
        if len(push_obstacles) != 1:
            raise ValueError("handoff requires exactly one admitted push collision geometry")
        margin = self.config.alignment_tolerance_m
        surface_gap = distance(
            coal.Sphere(0.001), pin.SE3(np.eye(3), tip), push_obstacles[0].shape, push_obstacles[0].pose
        )[0]
        require_support = self.phase != "pull" and (
            not self.release_then_enter or (self.phase == "push" and self.retreat_complete)
        )
        if require_support and (not near or surface_gap < -margin):
            raise RuntimeError("handoff lost the admitted inside push region")
        # Release only after an admitted finger surface reaches the panel at
        # model precision. A merely nearby TCP/finger cannot yet support it.
        ready = (self.inside_complete and near and np.linalg.norm(error) <= margin + 1e-9
                 and -margin <= surface_gap <= margin)
        if self.release_then_enter and self.phase == "pull":
            # Certify the entry while still grasping, then stop the door. The
            # helper stays outside throughout release and withdrawal.
            ready = self.approach_complete and bool(self.inside_path_clear) and self.door_stationary
        if self.phase == "enter" and ready:
            self.phase = "push"
            self.push_start_angle = state.measured_angle
            self.progress_time = time
        if self.phase == "pull" and ready:
            # Check full measured robot geometry against all non-exempt scene
            # pairs. QP feasibility additionally gates the atomic release command.
            for geometry in self.robot.geometry.geometryObjects:
                frame = self.robot.model.frames[geometry.parentFrame].name
                pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
                for obstacle in obstacles:
                    if frame in obstacle.allowed_frames:
                        continue
                    if (
                        distance(geometry.geometry, pose, obstacle.shape, obstacle.pose)[0]
                        < self.config.safe_distance - margin
                    ):
                        ready = False
            if ready:
                self.phase = "release"
                self.progress_time = time
                self.hold = current.copy()
                self.release_tolerances = {
                    name: (self.config.alignment_tolerance_m
                           if self.robot.model.joints[self.robot.model.getJointId(name)].shortname()
                           .startswith("JointModelP") else self.config.alignment_tolerance_rad)
                    for name in self.pull.open_joints
                }
                self.release_progress_positions = {
                    name: state.positions[name] for name in self.pull.open_joints
                }
                self.release_directions = {
                    name: float(np.sign(value - state.positions[name]))
                    for name, value in self.pull.open_joints.items()
                }
        if self.phase == "release":
            # Keep successful collision-driven pose adjustments; do not pull
            # the hand back to the pose from before the first opening step.
            self.hold = current.copy()
        released = self._release_update(state, obstacles, -normal * 0.15) if self.phase == "release" else False
        if self.phase == "release" and self.release_pose_offset is not None:
            self.hold.translation += self.release_pose_offset
        if self.phase == phase_at_start == "release" and released:
            self.phase = "push"
            self.release_targets = {}
            self.release_positions = {name: state.positions[name] for name in self.pull.open_joints}
            self.progress_angle, self.progress_time = state.measured_angle, time
            self.progress_region_distance = self.region_distance
            self.retreat_origin = current.copy()
            self.retreat_delta = -normal * 0.15
            self.retreat_time = time
            self.push_start_angle = state.measured_angle
        progress_timeout = 5.0 if self.phase == "pull" else 5.0 * _TRANSFER_TIME_SCALE
        if time - self.progress_time > progress_timeout:
            raise RuntimeError(
                "handoff stopped: no measured door-angle progress or assisting approach progress "
                f"for {progress_timeout:g} seconds"
            )
        if self.phase == "push":
            self.hold = self.retreat_origin.copy()
            self.hold.translation += self.retreat_delta * smoothstep(
                (time - self.retreat_time) / (3.0 * _TRANSFER_TIME_SCALE)
            )
            # Keep the assisting finger at the measured panel while the released
            # hand withdraws. Concurrent panel advance can drive the moving handle
            # back into that hand and inject an impulse into the unactuated door.
            # Elapsed trajectory time alone does not prove physical withdrawal.
            retreat_goal = self.retreat_origin.translation + self.retreat_delta
            self.retreat_error = float(np.linalg.norm(current.translation - retreat_goal))
            if (self.progress_retreat_error is None
                    or self.progress_retreat_error - self.retreat_error > margin):
                self.progress_retreat_error, self.progress_time = self.retreat_error, time
            if (not self.retreat_complete and self.retreat_error <= margin + 1e-9
                    and time - self.retreat_time >= 3.0 * _TRANSFER_TIME_SCALE
                    and (not self.release_then_enter or self.door_stationary)):
                self.retreat_complete = True
                self.push_start_angle = state.measured_angle
                self.progress_time = time
                if self.release_then_enter:
                    self.phase = "enter"
                    self.inside_complete = False
            if self.retreat_complete and self.phase == "push":
                goal_point = RevolutePath(hinge.translation, axis, pin.SE3(np.eye(3), goal_point)).pose(
                    delta
                ).translation
        if self.release_then_enter and self.phase == "enter" and not self.door_stationary:
            raise RuntimeError("released door moved before helper contact was established")
        tracking_point = goal_point if approach_target is None else approach_target
        if approach_target is not None:
            local_point = np.array(self.push.point)
            tip = self.robot.pose(self.push.frame).act(local_point)
        if inside_target is not None:
            tracking_point = inside_target
            local_point = np.array(self.push.point)
            tip = self.robot.pose(self.push.frame).act(local_point)
        feedforward = panel[0].velocity_at(tracking_point)
        if self.phase == "push" and self.retreat_complete:
            tangent = direction * np.cross(axis, tracking_point - hinge.translation)
            squared_length = float(tangent @ tangent)
            reverse = float(feedforward @ tangent)
            if squared_length > 0 and reverse < 0:
                # A unilateral pusher must not retreat just because the panel
                # recoils. Following that velocity can overwhelm the forward
                # contact correction and actively surrender opening progress.
                feedforward = feedforward - tangent * (reverse / squared_length)
        desired = np.zeros(3) if entry_blocked else feedforward + 2.0 * (tracking_point - tip)
        self.hold_helper = self.release_then_enter and (
            (self.phase == "pull" and self.approach_complete)
            or self.phase == "release"
            or (self.phase == "push" and not self.retreat_complete)
        )
        if self.hold_helper:
            desired = np.zeros(3)
            self.velocity[:] = 0.
        reference_scale = 1.0 if self.retreat_complete else _TRANSFER_TIME_SCALE
        speed = 0.06 if self.phase == "pull" else 0.02 / reference_scale
        acceleration = 0.08 if self.phase == "pull" else 0.08 / reference_scale**2
        norm = float(np.linalg.norm(desired))
        if norm > speed:
            desired *= speed / norm
        change = desired - self.velocity
        norm = float(np.linalg.norm(change))
        if norm > acceleration * dt:
            change *= acceleration * dt / norm
        self.velocity += change
        task = PointTarget(
            self.push.frame, tip, local_point=local_point, velocity=self.velocity, weight=2.0
        )
        self.entry_frame_target = None
        if (self.phase == "enter" or (self.phase == "pull" and not self.release_then_enter)) \
                and self.approach_complete and not self.inside_complete:
            helper_pose = self.robot.pose(self.push.frame)
            if self.entry_rotation is None:
                self.entry_rotation = helper_pose.rotation.copy()
            # The swept entry check certifies translation, not free rotation.
            # Keep the prepared orientation and use a bounded receding pose
            # target until every declared finger has entered the inside space.
            self.entry_frame_target = pin.SE3(
                self.entry_rotation, helper_pose.translation + self.velocity * self.config.dt
            )
        return (self.hold if approach_target is None else self.approach_hold), (task,), tuple(obstacles)

    def _release_update(self, state: Any, obstacles: Any, withdrawal: Any) -> bool:
        """Open in measured increments, stopping as soon as the handle is clear."""
        import math

        import numpy as np
        from fastsim_wholebody_qp.model import distance

        handle_gaps: list[float] = []
        other_gaps: list[float] = []
        handle_pairs = []
        other_witnesses = []
        self.release_pose_offset = np.zeros(3)
        for geometry in self.robot.geometry.geometryObjects:
            frame = self.robot.model.frames[geometry.parentFrame].name
            if frame not in self.pull.contact_frames:
                continue
            pose = self.robot.data.oMi[geometry.parentJoint] * geometry.placement
            for obstacle in obstacles:
                is_handle = obstacle.name == self.motion.contact.geometry
                if not is_handle and frame in obstacle.allowed_frames:
                    continue
                gap, first, second = distance(geometry.geometry, pose, obstacle.shape, obstacle.pose)
                (handle_gaps if is_handle else other_gaps).append(gap)
                if is_handle:
                    handle_pairs.append((geometry.geometry, pose, obstacle))
                else:
                    other_witnesses.append((gap, first, second))
        self.handle_clearance = min(handle_gaps) if handle_gaps else None
        self.release_clearance = min(other_gaps) if other_gaps else None
        at_limit = all(abs(state.positions[name] - value) <= self.release_tolerances[name]
                       for name, value in self.pull.open_joints.items())
        # Captured handle geometry permits early release at a partial aperture.
        # Without that evidence only the authored opening position can certify
        # completion (e.g. geometry-free numerical callers).
        released = (self.handle_clearance >= self.config.safe_distance
                    if self.handle_clearance is not None else at_limit)
        # Positive gaps at the grasp pose do not prove that the fingers can
        # leave the handle: an enclosed bar can still intersect their exit path.
        # Certify translation using the 1-Lipschitz distance bound. Each step
        # advances by less than the available clearance, including between
        # samples; a bounded search that cannot certify clearance fails closed.
        self.release_path_clear = released and all(
            self._translation_clear(shape, pose, obstacle, withdrawal)
            for shape, pose, obstacle in handle_pairs
        )
        released = (released and self.release_path_clear
                    and (self.release_clearance is None or self.release_clearance >= self.config.safe_distance))
        self.release_targets = {}
        if released:
            return True
        if other_witnesses:
            gap, first, second = min(other_witnesses, key=lambda item: item[0])
            away = first - second
            norm = float(np.linalg.norm(away))
            room = self.config.alignment_tolerance_m
            if self.handle_clearance is not None:
                room = min(room, max(0., self.handle_clearance - self.config.safe_distance))
            correction = min(room, max(0., self.config.safe_distance + self.config.alignment_tolerance_m - gap))
            if norm > 1e-12:
                # A current-pose hold otherwise balances at the avoidance
                # boundary and can leave no room for the next jaw increment.
                # Recover a tolerance-sized working gap. Limit translation by
                # measured handle clearance so this adjustment cannot re-grasp it.
                self.release_pose_offset = away / norm * math.copysign(correction, gap)
        for name, limit in self.pull.open_joints.items():
            measured = state.positions[name]
            increment = self.release_tolerances[name] * .25
            previous = self.release_progress_positions.get(name, measured)
            if (limit - previous) * (measured - previous) > 0 and abs(measured - previous) > increment * .25:
                self.progress_time = state.timestamp
                self.release_progress_positions[name] = measured
            # Let the QP restore clearance before requesting more opening.
            # Each physical increment is followed by a fresh geometry capture.
            if self.release_clearance is not None and self.release_clearance < self.config.safe_distance:
                continue
            remaining = limit - measured
            direction = self.release_directions.get(name, math.copysign(1., remaining))
            if direction * remaining > 1e-9:
                self.release_targets[name] = measured + math.copysign(min(increment, abs(remaining)), remaining)
        return False

    def _translation_clear(self, shape: Any, pose: Any, obstacle: Any, withdrawal: Any) -> bool:
        import numpy as np
        from fastsim_wholebody_qp.model import distance

        length = float(np.linalg.norm(withdrawal))
        if length <= 1e-12:
            return bool(distance(shape, pose, obstacle.shape, obstacle.pose)[0] >= self.config.safe_distance)
        direction = withdrawal / length
        travelled = 0.0
        for _ in range(128):
            candidate = pose.copy()
            candidate.translation += direction * travelled
            clearance = distance(shape, candidate, obstacle.shape, obstacle.pose)[0] - self.config.safe_distance
            if clearance < 0:
                return False
            remaining = length - travelled
            if remaining <= clearance:
                return True
            if clearance <= 1e-9:
                return False
            travelled += clearance * .9
        return False
