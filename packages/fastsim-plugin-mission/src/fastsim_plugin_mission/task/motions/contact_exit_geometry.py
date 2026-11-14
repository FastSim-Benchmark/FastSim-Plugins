"""Complete pair inventory with exact contact gaps and conservative far-pair bounds."""
from __future__ import annotations

import math
from itertools import combinations
from typing import Any

from .bounded_frame_plan import _aabb_separated
from .cartesian_frame_plan import _world_aabb
from .contact_exit_guard import CollisionPair, UnilateralContactGuard


class ContactExitGeometry:
    """Keep all enabled scene/self pairs; broad phase may only certify ordinary far pairs.

    Declared contact pairs always use signed native distance, including after
    separation. Ordinary separated pairs return a conservative clearance
    certificate, not a claimed exact distance. No positive result is cached.
    """

    def __init__(
        self, robot: Any, obstacles: tuple[Any, ...], contact_obstacle_names: tuple[str, ...],
        contact_frames: tuple[str, ...], config: Any, *,
        contact_bindings: tuple[tuple[str, tuple[str, ...]], ...] | None = None,
    ) -> None:
        self.robot, self.obstacles = robot, obstacles
        self.clearance = max(.005, config.safe_distance-config.alignment_tolerance_m)
        geometry = robot.geometry.geometryObjects
        self.frames = tuple(robot.model.frames[g.parentFrame].name for g in geometry)
        self.robot_names = tuple('robot/'+g.name for g in geometry)
        self.obstacle_names = tuple('world/'+o.name for o in obstacles)
        if (len(set(self.robot_names)) != len(self.robot_names)
                or len(set(self.obstacle_names)) != len(self.obstacle_names)):
            raise ValueError('contact exit requires unique collider names')
        if (not set(contact_frames) <= set(self.frames) or not contact_frames
                or not set(contact_obstacle_names) <= {o.name for o in obstacles} or not contact_obstacle_names):
            raise ValueError('contact exit geometry selection does not resolve')
        selected = frozenset(contact_obstacle_names)
        if contact_bindings is None:
            bindings = {name: contact_frames for name in contact_obstacle_names}
        else:
            bindings = dict(contact_bindings)
            if (len(bindings) != len(contact_bindings) or set(bindings) != selected
                    or any(not frames or len(set(frames)) != len(frames) or not set(frames) <= set(self.frames)
                           for frames in bindings.values())):
                raise ValueError('contact exit per-geometry selection does not resolve exactly')
        self.contacts = frozenset((self.robot_names[i], self.obstacle_names[j])
                                 for i, frame in enumerate(self.frames) for j, o in enumerate(obstacles)
                                 if o.name in selected and frame in bindings[o.name])
        # Explicit request pairs replace their ordinary inequality with the
        # unilateral guard. Other permissions retain only their existing policy.
        self.scene_pairs = tuple((i,j) for i,frame in enumerate(self.frames) for j,o in enumerate(obstacles)
                                 if (self.robot_names[i], self.obstacle_names[j]) in self.contacts
                                 or o.name in selected or frame not in o.allowed_frames)
        exclusions = {frozenset(pair) for pair in config.excluded_frame_pairs}
        self.self_pairs = tuple((i,j) for i,j in combinations(range(len(geometry)),2)
                                if frozenset((self.frames[i], self.frames[j])) not in exclusions)
        self._bounds: dict[int, Any] = {}

    def distances(self, q: Any, obstacles: tuple[Any, ...] | None = None) -> dict[CollisionPair, float]:
        from fastsim_wholebody_qp.model import distance

        current = self.obstacles if obstacles is None else obstacles
        if (len(current) != len(self.obstacles) or any(
            a.name != b.name or a.shape is not b.shape or a.allowed_frames != b.allowed_frames
            for a,b in zip(current, self.obstacles, strict=True)
        )):
            raise ValueError('contact exit world collider inventory or policy changed')
        self.robot.update(self.robot.validate_configuration(q))
        bodies = tuple((g.geometry, self.robot.data.oMi[g.parentJoint]*g.placement)
                       for g in self.robot.geometry.geometryObjects)
        body_boxes = tuple(_world_aabb(shape, pose, self._bounds, -i-1)
                           for i,(shape,pose) in enumerate(bodies))
        world_boxes = tuple(_world_aabb(o.shape, o.pose, self._bounds, i+1) for i,o in enumerate(current))
        scene_skip = _aabb_separated(tuple(body_boxes[i] for i,_ in self.scene_pairs),
                                     tuple(world_boxes[j] for _,j in self.scene_pairs), self.clearance)
        self_skip = _aabb_separated(tuple(body_boxes[i] for i,_ in self.self_pairs),
                                    tuple(body_boxes[j] for _,j in self.self_pairs), self.clearance)
        values = {}
        for (i,j), separated in zip(self.scene_pairs, scene_skip, strict=True):
            pair = self.robot_names[i], self.obstacle_names[j]
            values[pair] = (self.clearance if separated and pair not in self.contacts
                            else distance(*bodies[i], current[j].shape, current[j].pose)[0])
        for (i,j), separated in zip(self.self_pairs, self_skip, strict=True):
            values[self.robot_names[i], self.robot_names[j]] = (
                self.clearance if separated else distance(*bodies[i], *bodies[j])[0])
        if not values or any(not math.isfinite(gap) for gap in values.values()):
            raise ValueError('contact exit distance inventory is empty or nonfinite')
        return values

    def start_guard(self, q: Any) -> UnilateralContactGuard:
        return UnilateralContactGuard(self.distances(q), self.contacts, minimum_clearance_m=self.clearance)
