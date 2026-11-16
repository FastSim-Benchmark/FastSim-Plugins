"""Complete pair inventory with exact contact gaps and conservative far-pair bounds."""
from __future__ import annotations

from itertools import combinations
from typing import Any

from ._contact_exit_distances import _DistanceInventory, _DistanceSample
from .cartesian_frame_plan import _world_aabb
from .contact_exit_guard import CollisionPair, UnilateralContactGuard


def _indexed_separation(first: Any, second: Any, pairs: Any, threshold: float) -> Any:
    """Evaluate the same conservative bound without expanding boxes per pair.

    Only topology is prepared. Boxes, validity, scale and distances come from
    this sample; unbounded or nonfinite bounds never certify separation.
    """
    import numpy as np

    separated = np.zeros(len(pairs), dtype=bool)
    if not len(pairs):
        return separated

    def packed(boxes: Any) -> tuple[Any, Any, Any, Any]:
        valid = np.asarray([box is not None for box in boxes], dtype=bool)
        low = np.asarray([box[0] if box is not None else (0., 0., 0.) for box in boxes])
        high = np.asarray([box[1] if box is not None else (0., 0., 0.) for box in boxes])
        scale = np.asarray([box[2] if box is not None else 1. for box in boxes])
        return valid, low, high, scale

    av, al, ah, asc = packed(first)
    bv, bl, bh, bsc = packed(second)
    # Bound temporary memory even for a full robot-by-scene inventory.
    for offset in range(0, len(pairs), 65536):
        a, b = pairs[offset:offset+65536].T
        with np.errstate(over="ignore", invalid="ignore"):
            separation = np.maximum(0., np.maximum(al[a]-bh[b], bl[b]-ah[a]))
            lower_bound = np.linalg.norm(separation, axis=1)
        tolerance = 64*np.finfo(float).eps*np.maximum(np.maximum(asc[a], bsc[b]), threshold)
        separated[offset:offset+len(a)] = (
            av[a] & bv[b] & np.isfinite(lower_bound) & (lower_bound > threshold+tolerance)
        )
    return separated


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
        import numpy as np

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
        self._scene_indices = np.asarray(self.scene_pairs, dtype=np.intp).reshape(-1, 2)
        self._self_indices = np.asarray(self.self_pairs, dtype=np.intp).reshape(-1, 2)
        self._scene_keys = tuple((self.robot_names[i], self.obstacle_names[j]) for i,j in self.scene_pairs)
        self._self_keys = tuple((self.robot_names[i], self.robot_names[j]) for i,j in self.self_pairs)
        self._inventory = _DistanceInventory(self._scene_keys+self._self_keys)
        self._contact_indices = np.asarray([index for index, pair in enumerate(self._scene_keys)
                                           if pair in self.contacts], dtype=np.intp)
        self._bounds: dict[int, Any] = {}

    def distances(self, q: Any, obstacles: tuple[Any, ...] | None = None) -> dict[CollisionPair, float]:
        return dict(self._sample(q, obstacles))

    def _sample(self, q: Any, obstacles: tuple[Any, ...] | None = None) -> _DistanceSample:
        import numpy as np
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
        scene_skip = _indexed_separation(body_boxes, world_boxes, self._scene_indices, self.clearance)
        self_skip = _indexed_separation(body_boxes, body_boxes, self._self_indices, self.clearance)
        values = np.full(len(self._inventory.pairs), self.clearance)
        scene_skip[self._contact_indices] = False
        for index in np.flatnonzero(~scene_skip):
            i, j = self.scene_pairs[int(index)]
            values[index] = distance(*bodies[i], current[j].shape, current[j].pose)[0]
        for index in np.flatnonzero(~self_skip):
            i, j = self.self_pairs[int(index)]
            values[len(self.scene_pairs)+index] = distance(*bodies[i], *bodies[j])[0]
        return _DistanceSample(self._inventory, values)

    def start_guard(self, q: Any) -> UnilateralContactGuard:
        return UnilateralContactGuard(self._sample(q), self.contacts, minimum_clearance_m=self.clearance)
