"""Physical navigation checks from YAML candidates and declared robot resources."""

from __future__ import annotations

import math

from ..task.planar import PlanarMapping
from .action_graph import _wrap, _yaw


class NavigationDetector:
    def __init__(self, atom, catalog):
        if "heading_required" in atom and type(atom["heading_required"]) is not bool:
            raise ValueError("Navigation heading_required must be a boolean")
        self.atom = atom
        self.joints = []
        for index, name in enumerate(atom.get("base_joints") or []):
            found = [
                j
                for art in catalog.articulations
                if art.entity_id == atom["robot_entity_id"]
                for j in art.joints
                if name in (j.authored_name, j.joint_id)
            ]
            unit = "rad" if index == 2 else "m"
            if len(found) != 1 or found[0].position_unit != unit:
                raise ValueError("Declared navigation base axis unavailable: " + name)
            self.joints.append((found[0].joint_id, unit))
        self.stable_since = None
        self.last_result = dict(passed=False, state="waiting_for_navigation_evidence")

    def update(self, snapshot):
        entity = self.atom["robot_entity_id"]
        pose = next(
            (
                p
                for p in snapshot.poses
                if p.entity_id == entity and p.link_id is None and p.frame_id in {"world", "frame.world"}
            ),
            None,
        )
        if pose is None or not all(math.isfinite(v) for v in (*pose.xyz_m, *pose.quat_xyzw)):
            self.last_result = dict(passed=None, reason="navigation_root_pose_unavailable")
            return self.last_result
        if abs(math.hypot(*pose.quat_xyzw) - 1.0) > 1e-4:
            self.last_result = dict(passed=None, reason="navigation_root_quaternion_invalid")
            return self.last_result
        actual = (*pose.xyz_m[:2], _yaw(pose.quat_xyzw))
        if self.joints:
            positions = [
                next(
                    (
                        j.position
                        for j in snapshot.joints
                        if j.entity_id == entity and j.joint_id == key and j.unit == unit
                    ),
                    None,
                )
                for key, unit in self.joints
            ]
            if any(v is None or not math.isfinite(v) for v in positions):
                self.last_result = dict(passed=None, reason="navigation_declared_base_joint_unavailable")
                return self.last_result
            actual = PlanarMapping(actual).to_parent(tuple(positions))
        tolerance = self.atom["position_tolerance_m"]
        yaw_tolerance = self.atom["yaw_tolerance_rad"]
        candidates = [
            (math.dist(actual[:2], g[:2]), abs(_wrap(actual[2] - g[2])), g) for g in self.atom["goal_candidates_xy_yaw"]
        ]
        distance, yaw_error, goal = min(
            candidates,
            key=lambda r: (
                not (r[0] <= tolerance and (not self.atom.get('heading_required', True) or r[1] <= yaw_tolerance)),
                r[0],
                r[1],
            ),
        )
        passed = distance <= tolerance and (not self.atom.get('heading_required', True) or yaw_error <= yaw_tolerance)
        now = snapshot.evidence.sim_time_s
        if passed:
            if self.stable_since is None:
                self.stable_since = now
        else:
            self.stable_since = None
        stable = now - self.stable_since if self.stable_since is not None else 0.0
        self.last_result = dict(
            passed=passed and stable + 1e-9 >= self.atom["hold_s"],
            state="at_goal" if passed else "navigating",
            goal_xy_yaw=goal,
            actual_xy_yaw=actual,
            distance_m=distance,
            yaw_error_rad=yaw_error,
            stable_s=stable,
            position_tolerance_m=tolerance,
            yaw_tolerance_rad=yaw_tolerance,
            base_source="declared_embedded_base_joints" if self.joints else "robot_root",
        )
        if not self.atom.get("heading_required", True):
            self.last_result["heading_required"] = False
            self.last_result["diagnostic_yaw_error_rad"] = self.last_result.pop("yaw_error_rad")
            self.last_result.pop("yaw_tolerance_rad")
        return self.last_result
