"""Captured closed-linkage opening prediction and bounded model-path admission.

The certificate concerns the piecewise joint path of the measured branch. It is
not a native contact/servo guarantee; execution must recapture after each step.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from itertools import pairwise, product
from numbers import Real
from typing import Any


class ReleaseOpening:
    def __init__(self, config: Any, robot: Any, pull: Any, handle: str,
                 scene_catalog: Any, passive_joints: tuple[str, ...]) -> None:
        import numpy as np
        from fastsim_kinematics import CapturedKinematics, PointClosure, PointClosureProjector

        self.config, self.robot, self.pull, self.handle = config, robot, pull, handle
        if set(pull.open_joints)-set(robot.independent) or set(pull.open_joints) & set(robot.mimic):
            raise ValueError("release opening axes must be independent robot coordinates")
        if set(passive_joints) & set(pull.open_joints):
            raise ValueError("release opening axes cannot be passive")
        if set(passive_joints)-set(robot.independent):
            raise ValueError("release passive axes must be independent robot coordinates")
        links = {item.link_id: item for item in scene_catalog.links}
        # A URDF TCP may be virtual and absent from the physical link catalog.
        # The actual collision-bearing grasp frames establish ownership.
        contact_links = []
        for frame in pull.contact_frames:
            matches = [item for item in links.values() if item.authored_name == frame]
            if len(matches) != 1:
                raise ValueError("release requires unambiguous captured contact links")
            contact_links.extend(matches)
        owners = {item.entity_id for item in contact_links}
        if len(owners) != 1:
            raise ValueError("release contact links must belong to one captured robot")
        owner, = owners
        self.owner = owner
        articulations = [item for item in scene_catalog.articulations if item.entity_id == owner]
        if len(articulations) != 1:
            raise ValueError("release requires one captured robot articulation")
        joints = {item.joint_id: item.authored_name for item in articulations[0].joints}
        closures = tuple(item for item in scene_catalog.point_closures if item.entity_id == owner)
        self.closure_signature = closures

        def independent_root(name: str) -> str | None:
            seen: set[str] = set()
            depends = True
            while name in robot.mimic:
                if name in seen:
                    raise ValueError("release mimic dependencies contain a cycle")
                seen.add(name)
                leader, multiplier, offset = robot.mimic[name]
                if not math.isfinite(multiplier) or not math.isfinite(offset):
                    raise ValueError("release mimic coefficients must be finite")
                depends = depends and multiplier != 0.
                name = leader
            if name not in robot.independent:
                raise ValueError("release mimic leader must resolve to an independent coordinate")
            return name if depends else None

        # Captured closure paths contain physical follower names. Resolve their
        # actual scalar dependencies before finding the driven component. A
        # zero multiplier breaks dependency, but never hides invalid topology.
        roots = {name: independent_root(name) for name in (*robot.independent, *robot.mimic)}
        dependencies: list[set[str]] = []
        for closure in closures:
            if any(name not in joints or joints[name] not in roots for name in closure.coupled_joint_ids):
                raise ValueError("release closure coupling must name modeled scalar joints")
            dependencies.append({root for name in closure.coupled_joint_ids
                                 if (root := roots[joints[name]]) is not None})
        affected = set(pull.open_joints)
        selected_indices: set[int] = set()
        while True:
            added = {index for index, roots_for_closure in enumerate(dependencies)
                     if index not in selected_indices and affected & roots_for_closure}
            if not added:
                break
            selected_indices.update(added)
            affected.update(name for index in added for name in dependencies[index])
        selected = tuple(item for index, item in enumerate(closures) if index in selected_indices)
        parent = robot.model.frames[robot.model.getFrameId(pull.frame)].parentJoint
        tool_passive = {name for name in passive_joints
                        if self._descendant(robot.model.getJointId(name), parent)}
        passive = tuple(name for name in passive_joints if name in affected)
        covered = {name for index in selected_indices for name in dependencies[index]}
        if tool_passive - covered:
            raise ValueError("release passive coordinates require captured point closures")
        self.projector = None
        self.projected_closure_ids = tuple(item.closure_id for item in selected)
        if selected:
            if not passive:
                raise ValueError("release point closures require passive coordinates")
            model = CapturedKinematics(robot.urdf, tuple(robot.independent), {}, np, fixed_coordinates=True)
            self.projector = PointClosureProjector(model, tuple(
                PointClosure(item.closure_id, links[item.link_a_id].authored_name,
                             links[item.link_b_id].authored_name, item.anchor_a_m, item.anchor_b_m)
                for item in selected
            ), passive)
        self._data = robot.model.createData()
        self._types = {item.get("name"): item.get("type") for item in ET.parse(robot.urdf).getroot().findall("joint")}
        self.geometries = tuple(robot.geometry.geometryObjects)
        self.frames = tuple(robot.model.frames[item.parentFrame].name for item in self.geometries)
        self.tool_indices = tuple(index for index, item in enumerate(self.geometries)
                                  if self._descendant(item.parentJoint, parent))
        excluded = {frozenset(pair) for pair in config.excluded_frame_pairs}
        self.self_pairs = tuple((first, second) for first in range(len(self.geometries))
                                for second in range(first)
                                if frozenset((self.frames[first], self.frames[second])) not in excluded)
        self.status = "not_checked"
        self.minimum_clearance_m: float | None = None
        self.sample_count = 0
        self.refinement_count = 0

    def _descendant(self, joint: int, parent: int) -> bool:
        while joint and joint != parent:
            joint = self.robot.model.parents[joint]
        return joint == parent

    def _poses(self, positions: Any) -> tuple[Any, ...]:
        import pinocchio as pin

        pin.forwardKinematics(self.robot.model, self._data, self.robot.configuration(positions))
        return tuple(self._data.oMi[item.parentJoint]*item.placement for item in self.geometries)

    def _motion_geometry(self, index: int) -> tuple[float, tuple[tuple[str, str | None, float], ...]]:
        """Detach geometry-only scalars for one interval and its refinements."""
        import numpy as np

        item = self.geometries[index]
        item.geometry.computeLocalAABB()
        box = item.geometry.aabb_local
        corners = np.array(tuple(product(*zip(box.min_, box.max_, strict=True))))
        radius = float(np.max(np.linalg.norm(corners, axis=1)))+float(np.linalg.norm(item.placement.translation))
        ancestors = []
        joint = item.parentJoint
        while joint:
            name = self.robot.model.names[joint]
            ancestors.append((name, self._types[name],
                              float(np.linalg.norm(self.robot.model.jointPlacements[joint].translation))))
            joint = self.robot.model.parents[joint]
        return radius, tuple(ancestors)

    @staticmethod
    def _motion_bound_values(geometry: Any, first: Any, second: Any) -> float:
        """Use the original scalar sum, with already normalized complete endpoints."""
        radius, ancestors = geometry
        total = 0.
        for name, kind, length in ancestors:
            change = abs(second[name]-first[name])
            if kind == "prismatic":
                total += change
                radius += max(abs(first[name]), abs(second[name]))
            elif kind in {"revolute", "continuous"}:
                total += change*radius
            else:
                raise ValueError("release sweep supports scalar URDF joints only")
            radius += length
        if not math.isfinite(total):
            raise ValueError("release sweep requires finite geometry motion bounds")
        return total

    def _motion_bound(self, index: int, first: Any, second: Any) -> float:
        """Bound all points on one collider along a scalar joint interpolation."""
        geometry = self._motion_geometry(index)
        first = self.robot.positions(self.robot.configuration(first))
        second = self.robot.positions(self.robot.configuration(second))
        return self._motion_bound_values(geometry, first, second)

    @staticmethod
    def _obstacle_motion(obstacle: Any, duration: float) -> float:
        import numpy as np

        obstacle.shape.computeLocalAABB()
        box = obstacle.shape.aabb_local
        angular = float(np.linalg.norm(obstacle.angular_velocity))
        radius = float(np.linalg.norm(np.maximum(np.abs(box.min_), np.abs(box.max_))))
        rotation = angular*radius if angular else 0.
        value = duration*(float(np.linalg.norm(obstacle.linear_velocity))+rotation)
        if not math.isfinite(value):
            raise ValueError("release requires bounded captured obstacle motion")
        return value

    def _certify_interval(self, first: Any, second: Any, previous: Any, current: Any,
                          obstacles: Any, floors: Any, duration_s: float) -> bool:
        from fastsim_wholebody_qp.model import distance

        pending = [(first, second, previous, current)]
        geometry: dict[int, Any] = {}
        obstacle_padding: dict[int, float] = {}
        while pending:
            start, end, start_poses, end_poses = pending.pop()
            start_values = self.robot.positions(self.robot.configuration(start))
            end_values = self.robot.positions(self.robot.configuration(end))
            bounds = []
            for index in range(len(self.geometries)):
                if index not in geometry:
                    geometry[index] = self._motion_geometry(index)
                bounds.append(self._motion_bound_values(geometry[index], start_values, end_values))
            affected = set(self.tool_indices) | {index for index, bound in enumerate(bounds) if bound > 1e-12}
            refine = False
            for index in affected:
                for obstacle_index, obstacle in enumerate(obstacles):
                    handle = obstacle.name == self.handle
                    if not handle and self.frames[index] in obstacle.allowed_frames:
                        continue
                    threshold = floors.get(index, self.config.safe_distance) if handle else self.config.safe_distance
                    if obstacle_index not in obstacle_padding:
                        obstacle_padding[obstacle_index] = self._obstacle_motion(obstacle, duration_s)
                    obstacle_motion = obstacle_padding[obstacle_index]
                    gaps = tuple(distance(self.geometries[index].geometry, pose, obstacle.shape, obstacle.pose)[0]
                                 for pose in (start_poses[index], end_poses[index]))
                    gap = min(gaps)
                    self.minimum_clearance_m = gap if self.minimum_clearance_m is None else min(
                        self.minimum_clearance_m, gap)
                    if not all(math.isfinite(value) for value in gaps) or gap-obstacle_motion < threshold-1e-10:
                        self.status = "opening_scene_sweep"
                        return False
                    refine = refine or gap-bounds[index]-obstacle_motion < threshold-1e-10
            for a, b in self.self_pairs:
                if a not in affected and b not in affected:
                    continue
                gaps = tuple(distance(self.geometries[a].geometry, poses[a], self.geometries[b].geometry, poses[b])[0]
                             for poses in (start_poses, end_poses))
                if not all(math.isfinite(value) for value in gaps) or min(gaps) < self.config.safe_distance:
                    self.status = "opening_self_sweep"
                    return False
                refine = refine or min(gaps)-bounds[a]-bounds[b] < self.config.safe_distance
            if not refine:
                self.sample_count += 1
                continue
            if self.refinement_count >= 64:
                self.status = "opening_refinement_budget"
                return False
            # Subdivide the same complete scalar polyline, without another
            # closure solve or changing held coordinates. Each child retains
            # the full scheduled obstacle-motion padding; its timing is unknown.
            middle = {name: value if value == end[name] else value*.5+end[name]*.5
                      for name, value in start.items()}
            middle_poses = self._poses(middle)
            self.refinement_count += 1
            pending.extend(((middle, end, middle_poses, end_poses),
                            (start, middle, start_poses, middle_poses)))
        return True

    def admit(self, measured: Any, targets: Any, obstacles: Any, duration_s: float,
              *, retain_grasp_contact: bool = True) -> bool:
        """Reject missing branch prediction or any uncertified opening interval.

        Every projected point is on the measured branch. Collision intervals
        use an enclosing joint-motion bound, including the initial projection
        correction. The held grasp may retain its measured handle contact;
        it never exempts a noncontact palm or another obstacle.
        A cleared hand uses retain_grasp_contact=False to preserve the strict
        handle clearance over every interval, including declared finger frames.
        """
        return self._admit(measured, targets, obstacles, duration_s, retain_grasp_contact=retain_grasp_contact)

    def _admit_reference_path(self, measured: Any, previous: Any, targets: Any, obstacles: Any, duration_s: float,
                              *, retain_grasp_contact: bool = True) -> bool:
        """Certify three paths against one raw branch and its original contact floor."""
        return self._admit(measured, targets, obstacles, duration_s,
                           retain_grasp_contact=retain_grasp_contact, reference_start=previous)

    def _admit(self, measured: Any, targets: Any, obstacles: Any, duration_s: float,
               *, retain_grasp_contact: bool, reference_start: Any = None) -> bool:
        import numpy as np
        from fastsim_wholebody_qp.model import distance

        self.refinement_count = 0
        self._reference_path_index = 0
        if not math.isfinite(duration_s) or duration_s <= 0:
            raise ValueError("release requires a positive physical duration")
        if not isinstance(retain_grasp_contact, bool):
            raise ValueError("release handle contact mode must be boolean")
        captured = dict(measured)
        independent = set(self.robot.independent)
        missing = independent-set(captured)
        if missing:
            raise ValueError(f"release measurement omits independent coordinates: {sorted(missing)}")
        fixed = {name for name, kind in self._types.items() if kind == "fixed"}
        unknown = set(captured)-independent-fixed-set(self.robot.mimic)
        if unknown:
            raise ValueError(f"release measurement contains unmodeled coordinates: {sorted(unknown)}")
        if any(isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value)
               for value in captured.values()):
            raise ValueError("release measurement requires finite numeric positions")
        # Physical captures include fixed joints and mimic followers. The
        # projector requires the complete independent layout, with raw values
        # retained: an FK round trip would wrap continuous measurements.
        measured = {name: captured[name] for name in self.robot.independent}
        if set(targets)-set(self.pull.open_joints):
            raise ValueError("release prediction may drive only declared opening axes")
        for name, value in targets.items():
            joint = self.robot.model.joints[self.robot.model.getJointId(name)]
            if (not math.isfinite(value) or joint.nq != 1
                    or not self.robot.model.lowerPositionLimit[joint.idx_q] <= value
                    <= self.robot.model.upperPositionLimit[joint.idx_q]):
                raise ValueError("release prediction target exceeds a finite scalar joint limit")
        obstacles = tuple(obstacles)
        if sum(item.name == self.handle for item in obstacles) != 1:
            raise ValueError("release requires exactly one captured handle")
        self.status, self.minimum_clearance_m, self.sample_count = "predicting", None, 0

        def continuation(initial: Any, start: Any, end: Any) -> list[Any] | None:
            rows = [dict(initial)]
            # Continue from this branch; never replace the captured closure
            # anchors or interpret a projected reference as a new measurement.
            for fraction in np.linspace(0., 1., 17):
                driven = {name: start[name]+float(fraction)*(value-start[name]) for name, value in end.items()}
                if self.projector is not None:
                    result = self.projector.project(rows[-1], driven)
                    if not result.success:
                        self.status = "projection_"+result.status
                        return None
                    row = dict(result.positions)
                else:
                    row = {**initial, **driven}
                rows.append(row)
            return rows

        initial = self._poses(measured)
        floors = {}
        for index in self.tool_indices:
            for obstacle in obstacles:
                if (retain_grasp_contact and obstacle.name == self.handle
                        and self.frames[index] in self.pull.contact_frames):
                    gap = distance(self.geometries[index].geometry, initial[index], obstacle.shape, obstacle.pose)[0]
                    if not math.isfinite(gap) or gap < -self.config.alignment_tolerance_m:
                        self.status = "invalid_measured_handle_contact"
                        return False
                    # The explicit model alignment budget covers captured
                    # contact and projection error; it is not a scene exemption.
                    floors[index] = -self.config.alignment_tolerance_m
        def certify(path: list[Any] | None) -> bool:
            if path is None:
                return False
            previous = self._poses(path[0])
            for first, second in pairwise(path):
                current = self._poses(second)
                if not self._certify_interval(first, second, previous, current, obstacles, floors, duration_s):
                    return False
                previous = current
            return True

        if not certify(continuation(measured, measured, targets)):
            return False
        if reference_start is not None:
            # The original measured-to-end proof retains rejection priority.
            # Only its successful fresh result admits an additional reference.
            self._reference_path_index = 1
            if (set(reference_start) != set(targets)
                    or any(isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value)
                           for value in reference_start.values())):
                raise ValueError("release reference requires the complete finite opening layout")
            for name, value in reference_start.items():
                joint = self.robot.model.joints[self.robot.model.getJointId(name)]
                lower = self.robot.model.lowerPositionLimit[joint.idx_q]
                upper = self.robot.model.upperPositionLimit[joint.idx_q]
                if not lower <= value <= upper:
                    raise ValueError("release reference exceeds its scalar model limit")
            to_reference = continuation(measured, measured, reference_start)
            if not certify(to_reference):
                return False
            assert to_reference is not None
            self._reference_path_index = 2
            if not certify(continuation(to_reference[-1], reference_start, targets)):
                return False
        self.status = "admitted_model_path"
        return True
