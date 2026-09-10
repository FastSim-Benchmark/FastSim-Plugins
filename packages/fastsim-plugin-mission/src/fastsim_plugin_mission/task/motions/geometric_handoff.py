"""Mission-side geometric handoff. No force observations or simulator imports."""

from __future__ import annotations

from dataclasses import replace
from typing import Any


def smoothstep(value: float) -> float:
    u = min(1.0, max(0.0, value))
    return u**3 * (10 + u * (-15 + 6 * u))


class GeometricHandoff:
    def __init__(self, config: Any, motion: Any, robot: Any) -> None:
        import numpy as np

        self.config, self.motion, self.robot = config, motion, robot
        spec = motion.handoff
        try:
            self.pull = config.effectors[spec.pull_effector]
            self.push = config.effectors[spec.push_effector]
        except KeyError as error:
            raise ValueError(f"unknown handoff effector preset: {error.args[0]}") from error
        if self.pull.frame != config.tool_frame or self.push.frame != motion.secondary_ee.result.removeprefix(
            "world_to_"
        ):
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
        self.phase = "pull"
        self.velocity = np.zeros(3)
        self.last_time = None
        self.started = None
        self.hold: Any = None
        self.retreat_origin: Any = None
        self.retreat_delta: Any = None
        self.progress_angle = None
        self.progress_time = None
        self.push_start_angle = None
        self.primary_cleared = False
        self.release_tolerances: dict[str, float] = {}

    def update(self, state: Any, goal: Any, current: Any, axis: Any, hinge: Any, delta: float) -> tuple[Any, Any, Any]:
        import coal
        import numpy as np
        import pinocchio as pin
        from fastsim_wholebody_qp import PointTarget, RevolutePath
        from fastsim_wholebody_qp.model import distance

        time = state.timestamp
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
        if time - self.progress_time > 5.0:
            raise RuntimeError("handoff stopped: no measured door-angle progress for 5 seconds")
        root = state.world_from_model
        tip = self.robot.pose(self.push.frame).act(np.array(self.push.point))
        goal_point = root.inverse().act(np.array(goal.position))
        # Annotation +Z points into the permitted inside approach space. This
        # orientation describes the surface; it is never an EE orientation task.
        qw, qx, qy, qz = goal.quaternion
        goal_pose = root.inverse() * pin.SE3(pin.Quaternion(qw, qx, qy, qz).matrix(), np.array(goal.position))
        normal = goal_pose.rotation[:, 2]
        error = tip - goal_point
        near = float(np.linalg.norm(error)) <= 0.08 and float(error @ normal) >= -self.config.alignment_tolerance_m
        obstacles = []
        push_obstacles = []
        for obstacle in state.obstacles:
            allowed = obstacle.allowed_frames
            if obstacle.name == self.motion.handoff.push_geometry:
                if near or self.phase != "pull":
                    allowed = allowed | frozenset(self.push.contact_frames)
                push_obstacles.append(obstacle)
            # Once the released hand clears the handle, restore its avoidance.
            # Clearance is measured, not inferred from a retreat timer.
            if self.phase == "push" and obstacle.name == self.motion.contact.geometry:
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
        if self.phase != "pull" and (not near or surface_gap < -margin):
            raise RuntimeError("handoff lost the admitted inside push region")
        ready = near and np.linalg.norm(error) <= 0.01 + margin and -margin <= surface_gap <= 0.03 + margin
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
                self.hold = current.copy()
                self.release_tolerances = {
                    name: max(1e-6, min(0.002, abs(state.positions[name] - value) * 0.05))
                    for name, value in self.pull.open_joints.items()
                }
        if self.phase == "release" and all(
            abs(state.positions[name] - value) <= self.release_tolerances[name]
            for name, value in self.pull.open_joints.items()
        ):
            self.phase = "push"
            self.retreat_origin = current.copy()
            self.retreat_delta = -normal * 0.15
            self.retreat_time = time
            self.push_start_angle = state.measured_angle
        if self.phase == "push":
            self.hold = self.retreat_origin.copy()
            self.hold.translation += self.retreat_delta * smoothstep((time - self.retreat_time) / 3.0)
            goal_point = RevolutePath(hinge.translation, axis, pin.SE3(np.eye(3), goal_point)).pose(delta).translation
        desired = 2.0 * (goal_point - tip)
        speed = 0.06 if self.phase == "pull" else 0.02
        norm = float(np.linalg.norm(desired))
        if norm > speed:
            desired *= speed / norm
        change = desired - self.velocity
        norm = float(np.linalg.norm(change))
        if norm > 0.08 * dt:
            change *= 0.08 * dt / norm
        self.velocity += change
        task = PointTarget(
            self.push.frame, tip, local_point=np.array(self.push.point), velocity=self.velocity, weight=2.0
        )
        return self.hold, (task,), tuple(obstacles)
