# ruff: noqa: RUF001
"""Read-only, per-action evaluation of an authored Mission Blueprint.

This module consumes compiled Action recipes and public scene facts.  It never
dispatches a Motion or treats a controller acknowledgement as physical proof.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import asdict, dataclass, field, replace

from fastsim_plugin_mission.blueprint.model import CompiledBlueprint
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, PoseFact
from fastsim_plugin_mission.task.motions.models import (
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MultiPoseMotion,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
    RevoluteDoorMotion,
)
from fastsim_plugin_mission.task.planar import PlanarMapping
from fastsim_plugin_mission.task.pose.models import PoseFrame, PoseSource, PoseTarget

NAVIGATION_POSITION_TOLERANCE_M = 0.50
PLACE_TIERS_M = ((0.02, 100), (0.04, 80), (0.06, 60), (0.08, 40), (0.10, 20))


def _mul(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, ...]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def _rotate(q: tuple[float, ...], v: tuple[float, ...]) -> tuple[float, ...]:
    x, y, z, w = q
    u = (x, y, z)
    uv = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    uuv = (u[1] * uv[2] - u[2] * uv[1], u[2] * uv[0] - u[0] * uv[2], u[0] * uv[1] - u[1] * uv[0])
    return tuple(v[i] + 2 * (w * uv[i] + uuv[i]) for i in range(3))


def _compose(a: tuple[tuple[float, ...], tuple[float, ...]], b: tuple[tuple[float, ...], tuple[float, ...]]):
    p, q = a
    r, s = b
    rotated = _rotate(q, r)
    return (tuple(p[i] + rotated[i] for i in range(3)), _mul(q, s))


def _inverse(value: tuple[tuple[float, ...], tuple[float, ...]]):
    p, q = value
    qi = (-q[0], -q[1], -q[2], q[3])
    return (_rotate(qi, tuple(-x for x in p)), qi)


def _angle(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    dot = min(1.0, abs(sum(x * y for x, y in zip(a, b, strict=True))))
    return 2 * math.acos(dot)


def _yaw(q: tuple[float, ...]) -> float:
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def _wrap(value: float) -> float:
    return (value + math.pi) % (2 * math.pi) - math.pi


@dataclass(slots=True)
class MotionReading:
    passed: bool | None
    reason: str | None = None
    evidence: dict[str, object] = field(default_factory=dict)


@dataclass(slots=True)
class ActionState:
    node_id: str
    action_type: str
    status: str = "blocked"
    activation: int = 0
    started_s: float | None = None
    ended_s: float | None = None
    motion_index: int = 0
    score: float | None = None
    reason: str | None = None
    evidence: dict[str, object] = field(default_factory=dict)
    seen: bool = False
    captured_relations: dict[str, tuple[tuple[float, ...], tuple[float, ...]]] = field(default_factory=dict)
    captured_frames: dict[str, tuple[tuple[float, ...], tuple[float, ...]]] = field(default_factory=dict)
    button_baseline: dict[str, float] = field(default_factory=dict)
    button_peak: dict[str, float] = field(default_factory=dict)
    place_distance_m: float | None = None


class ActionGraphTracker:
    """One evaluator per Run.  Dependencies activate nodes; facts settle them."""

    def __init__(
        self,
        blueprint: CompiledBlueprint,
        scene: Mapping[str, object],
        catalog: object,
        *,
        position_tolerance_m: float = 0.05,
        angle_tolerance_rad: float = 0.20,
        navigation_tolerance_m: float = NAVIGATION_POSITION_TOLERANCE_M,
        joint_tolerance: float = 0.005,
        button_threshold_m: float = 0.0002,
        button_rebound_m: float = 0.00005,
        place_tiers_m: tuple[tuple[float, int], ...] = PLACE_TIERS_M,
    ):
        for key, node in blueprint.nodes.items():
            if node.kind not in {"action", "success", "join"}:
                raise ValueError(f"Action evaluation cannot interpret control node {key!r} kind {node.kind!r}")
            if node.kind == "success" and set(node.control_ports) - {"success", "failure"}:
                raise ValueError(f"Action evaluation cannot interpret conditional control node {key!r}")
        if blueprint.subgraphs:
            raise ValueError("Action evaluation cannot interpret nested subgraphs")
        self.blueprint = blueprint
        self.scene = scene
        self.catalog = catalog
        self.position_tolerance_m = position_tolerance_m
        self.angle_tolerance_rad = angle_tolerance_rad
        self.navigation_tolerance_m = navigation_tolerance_m
        self.joint_tolerance = joint_tolerance
        self.button_threshold_m = button_threshold_m
        self.button_rebound_m = button_rebound_m
        self.place_tiers_m = place_tiers_m
        self.states = {
            key: ActionState(key, str(node.action.type.value))
            for key, node in blueprint.nodes.items()
            if node.kind == "action" and node.action is not None
        }
        self.events: list[dict[str, object]] = []
        self.series: list[dict[str, object]] = []
        self.run_id: str | None = None
        self.previous_tick = -1
        self.arrivals: dict[str, set[str]] = {}
        self.joined: set[str] = set()
        self.choice_winners: dict[str, str] = {}
        self.choice_owner: dict[str, tuple[str, str]] = {}
        self.waiting_after: set[str] = set()
        self.completed_nodes: set[str] = set()
        for join_id, join in blueprint.joins.items():
            if join.mode == "choice":
                for slot, nodes in join.owned_nodes.items():
                    for node_id in nodes:
                        self.choice_owner[node_id] = (join_id, slot)
        self.links = {(link.entity_id, link.authored_name): link.link_id for link in catalog.links}
        self.joints = {
            (art.entity_id, joint.authored_name): (joint.joint_id, joint.position_unit)
            for art in catalog.articulations
            for joint in art.joints
        }
        self._activate(blueprint.entry, 0.0)

    def is_auxiliary_node(self, key: str) -> bool:
        action = self.blueprint.nodes[key].action
        return (
            action is not None
            and bool(action.motion_list)
            and all(
                isinstance(motion, (PhysicalAttachmentMotion, CuroboAttachmentMotion)) for motion in action.motion_list
            )
        )

    def _entity(self, group: str, alias: str) -> str | None:
        collection = self.scene.get(group, {})
        raw = collection.get(alias) if isinstance(collection, Mapping) else None
        entity_id = raw.get("id") if isinstance(raw, Mapping) else None
        return entity_id if isinstance(entity_id, str) else f"{group}.{alias}" if isinstance(raw, Mapping) else None

    def _object(self, alias: str) -> str | None:
        candidates = [self._entity(group, alias) for group in ("objects", "articulations")]
        candidates = [value for value in candidates if value is not None]
        return candidates[0] if len(candidates) == 1 else None

    def _robot(self, alias: str) -> str | None:
        return self._entity("robots", alias)

    @staticmethod
    def _pose(snapshot: EvaluationSnapshot, entity_id: str | None, link_id: str | None = None) -> PoseFact | None:
        if entity_id is None or entity_id not in snapshot.entities:
            return None
        return next(
            (
                p
                for p in snapshot.poses
                if p.entity_id == entity_id
                and p.link_id == link_id
                and p.frame_id in {"world", "frame.world"}
                and all(math.isfinite(x) for x in (*p.xyz_m, *p.quat_xyzw))
            ),
            None,
        )

    @staticmethod
    def _transform(pose: PoseFact):
        return pose.xyz_m, pose.quat_xyzw

    def _activate(self, key: str, stamp: float) -> None:
        node = self.blueprint.nodes[key]
        if node.kind != "action":
            self._complete_non_action(key, stamp)
            return
        state = self.states[key]
        if state.status != "blocked":
            return
        owner = self.choice_owner.get(key)
        if owner is not None and owner[0] in self.choice_winners and self.choice_winners[owner[0]] != owner[1]:
            state.status = "skipped"
            return
        after = (*node.config.get("after", ()), *node.config.get("ready_after", ()))
        if any(dep not in self.completed_nodes for dep in after):
            self.waiting_after.add(key)
            return
        state.status = "active"
        state.activation += 1
        state.started_s = stamp
        self.events.append({"event": "started", "node_id": key, "t": stamp, "activation": state.activation})
        action = node.action
        assert action is not None
        if self.is_auxiliary_node(key):
            state.status = "auxiliary"
            state.ended_s = stamp
            state.reason = "internal attachment helper; excluded from task average"
            self.events.append({"event": "auxiliary", "node_id": key, "t": stamp})
            self._advance(key, stamp)

    def _complete_non_action(self, key: str, stamp: float) -> None:
        self.completed_nodes.add(key)
        self._advance(key, stamp)
        for pending in tuple(self.waiting_after):
            self._activate(pending, stamp)
            if pending in self.states and self.states[pending].status != "blocked":
                self.waiting_after.discard(pending)

    def _arrive(self, join_id: str, slot: str | None, stamp: float) -> None:
        join = self.blueprint.joins[join_id]
        if slot is None or join_id in self.joined:
            return
        self.arrivals.setdefault(join_id, set()).add(slot)
        required = set(join.inputs)
        if join.mode == "choice":
            winner = self.choice_winners.get(join_id)
            ready = winner is not None and winner in self.arrivals[join_id]
        elif join.mode in {"and", "all_settled"}:
            ready = required <= self.arrivals[join_id]
        else:
            ready = bool(self.arrivals[join_id] & required)
        if ready:
            self.joined.add(join_id)
            self.completed_nodes.add(join_id)
            self._advance(join_id, stamp)

    def _select_choice(self, node_id: str, stamp: float) -> None:
        owner = self.choice_owner.get(node_id)
        if owner is None or not self.blueprint.nodes[node_id].config.get("feedback", False):
            return
        join_id, slot = owner
        if join_id in self.choice_winners:
            return
        self.choice_winners[join_id] = slot
        self.events.append({"event": "choice_selected", "join_id": join_id, "slot": slot, "t": stamp})
        join = self.blueprint.joins[join_id]
        for loser_slot, nodes in join.owned_nodes.items():
            if loser_slot == slot:
                continue
            for loser in nodes:
                state = self.states.get(loser)
                if state is not None and state.status in {"blocked", "active"}:
                    state.status = "skipped"
                    state.reason = "unselected choice branch"

    def _advance(self, key: str, stamp: float) -> None:
        for edge in self.blueprint.edges:
            if edge.from_node != key or edge.from_port != "success":
                continue
            if edge.to_node in self.blueprint.joins:
                self._arrive(edge.to_node, edge.to_input, stamp)
            else:
                self._activate(edge.to_node, stamp)

    def _target(
        self,
        target: PoseTarget,
        motion: PoseMotion | MultiPoseMotion,
        snapshot: EvaluationSnapshot,
        state: ActionState,
        *,
        apply_trans: bool = True,
        end_effector: str | None = None,
    ):
        ee = motion.ee if isinstance(motion, PoseMotion) else end_effector
        capture_scope = f"{state.motion_index}:{motion.name}"
        if end_effector is not None:
            capture_scope += f":{end_effector}"
        source = target.pose
        if source.source is not PoseSource.INLINE:
            return None, "external pose data not present in the evaluation snapshot"
        if any(target.world_offset_m) and (
            source.frame is not PoseFrame.WORLD
            or any(item.from_object is not None for item in target.trans)
        ):
            return None, (
                "dynamic world-offset target requires the authoritative planning goal; "
                "observation snapshots cannot reconstruct it"
            )
        if source.frame is PoseFrame.WORLD:
            base = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
        elif source.frame in {PoseFrame.OBJECT, PoseFrame.OBJECT_LINK}:
            entity = self._object(source.object or "")
            link = None if source.frame is PoseFrame.OBJECT else self.links.get((entity, source.link))
            if source.frame is PoseFrame.OBJECT_LINK and link is None:
                return None, f"reference link unavailable: {source.object}/{source.link}"
            pose = self._pose(snapshot, entity, link)
            if pose is None:
                return None, f"reference pose unavailable: {source.object}/{source.link}"
            base = self._transform(pose)
        elif source.frame is PoseFrame.ROBOT:
            frame_key = f"{capture_scope}:robot"
            base = state.captured_frames.get(frame_key)
            if base is None:
                pose = self._pose(snapshot, self._robot(motion.robot))
                if pose is None:
                    return None, "robot root pose unavailable"
                base = self._transform(pose)
                state.captured_frames[frame_key] = base
        elif source.frame is PoseFrame.EE:
            frame_key = f"{capture_scope}:ee"
            base = state.captured_frames.get(frame_key)
            if base is None:
                robot = self._robot(motion.robot)
                link = self.links.get((robot, ee))
                if link is None:
                    return None, "end-effector link unavailable"
                pose = self._pose(snapshot, robot, link)
                if pose is None:
                    return None, "end-effector pose unavailable"
                base = self._transform(pose)
                state.captured_frames[frame_key] = base
        else:
            return None, "unsupported pose frame"
        values = []
        for entry in source.data:
            w, x, y, z = entry.quaternion
            root = _compose(base, (entry.position, (x, y, z, w)))
            if any(target.world_offset_m):
                root = _compose((target.world_offset_m, (0.0, 0.0, 0.0, 1.0)), root)
            values.append(root)
        for trans in target.trans if apply_trans else ():
            if trans.from_object is not None:
                relation_key = f"{capture_scope}:{trans.name}" if end_effector is not None else trans.name
                relation = state.captured_relations.get(relation_key)
                if relation is None:
                    obj = self._pose(snapshot, self._object(trans.from_object))
                    robot = self._robot(motion.robot)
                    link = self.links.get((robot, trans.to_link))
                    tool_pose = self._pose(snapshot, robot, link) if link is not None else None
                    if obj is None or tool_pose is None:
                        return None, f"transform relation unavailable: {trans.name}"
                    relation = _compose(_inverse(self._transform(obj)), self._transform(tool_pose))
                    state.captured_relations[relation_key] = relation
            elif trans.quaternion is not None and trans.position is not None:
                w, x, y, z = trans.quaternion
                relation = (trans.position, (x, y, z, w))
            else:
                return None, f"sampled transform requires execution-time selection: {trans.name}"
            values = [_compose(value, relation) for value in values]
        return values, None

    def _multi_pose_reading(
        self, motion: MultiPoseMotion, snapshot: EvaluationSnapshot, state: ActionState,
    ) -> MotionReading:
        robot = self._robot(motion.robot)
        captured = replace(
            state,
            captured_frames=dict(state.captured_frames),
            captured_relations=dict(state.captured_relations),
        )
        readings = {}
        resolved = True
        for ee, target in motion.targets.items():
            link = self.links.get((robot, ee))
            actual = self._pose(snapshot, robot, link) if link is not None else None
            goals, reason = self._target(target, motion, snapshot, captured, end_effector=ee)
            if goals is None or len(goals) != 1 or actual is None:
                resolved = False
                readings[ee] = {
                    "passed": None,
                    "reason": reason or (
                        "multi-pose evaluation requires exactly one goal per end effector"
                        if goals is not None and len(goals) != 1
                        else "end-effector pose unavailable"
                    ),
                    "entity_id": robot,
                    "link_id": link,
                }
                continue
            goal = goals[0]
            distance = math.dist(actual.xyz_m, goal[0])
            orientation = _angle(actual.quat_xyzw, goal[1])
            readings[ee] = {
                "passed": distance <= self.position_tolerance_m and orientation <= self.angle_tolerance_rad,
                "reason": None,
                "entity_id": robot,
                "link_id": link,
                "goal_xyz_m": goal[0],
                "goal_quat_xyzw": goal[1],
                "distance_m": distance,
                "orientation_error_rad": orientation,
            }
        if not resolved:
            return MotionReading(None, "one or more end-effector goals or poses are unavailable", {"targets": readings})
        state.captured_frames = captured.captured_frames
        state.captured_relations = captured.captured_relations
        return MotionReading(
            all(reading["passed"] is True for reading in readings.values()), evidence={"targets": readings},
        )

    def _pose_reading(self, motion: PoseMotion, snapshot: EvaluationSnapshot, state: ActionState) -> MotionReading:
        authored_tail = motion.target.name.removeprefix("world_to_")
        manipulated = {trans.from_object for trans in motion.target.trans if trans.from_object is not None}
        if len(manipulated) > 1:
            return MotionReading(None, "multiple manipulated objects in one Action target")
        manipulated_alias = next(iter(manipulated), authored_tail)
        target_object = self._object(manipulated_alias)
        is_place = state.action_type == "place" or (state.action_type == "pick_and_place" and motion.name == "place")
        if (is_place or state.action_type in {"insert", "push", "pull", "twist"}) and target_object is None:
            return MotionReading(None, "manipulated object cannot be uniquely resolved from the Action target")
        object_target = (
            is_place or state.action_type in {"move", "insert", "push", "pull", "twist"}
        ) and target_object is not None
        goals, reason = self._target(motion.target, motion, snapshot, state, apply_trans=not object_target)
        if goals is None:
            return MotionReading(None, reason)
        tail = manipulated_alias if object_target else motion.target.result.removeprefix("world_to_")
        robot = self._robot(motion.robot)
        subject = self._object(tail)
        if subject is None:
            subject = robot
            link = self.links.get((robot, motion.ee))
        else:
            link = None
        actual = self._pose(snapshot, subject, link)
        if actual is None:
            return MotionReading(None, f"target subject pose unavailable: {tail}")
        selected_goal = min(
            goals,
            key=lambda goal: math.dist(actual.xyz_m, goal[0]) + _angle(actual.quat_xyzw, goal[1]) * 0.01,
        )
        distance = math.dist(actual.xyz_m, selected_goal[0])
        orientation = _angle(actual.quat_xyzw, selected_goal[1])
        tolerance = max(self.position_tolerance_m, self.place_tiers_m[-1][0]) if is_place else self.position_tolerance_m
        return MotionReading(
            distance <= tolerance and orientation <= self.angle_tolerance_rad,
            evidence={
                "entity_id": subject,
                "link_id": link,
                "goal_xyz_m": selected_goal[0],
                "goal_quat_xyzw": selected_goal[1],
                "distance_m": distance,
                "orientation_error_rad": orientation,
                "position_tolerance_m": tolerance,
                "orientation_tolerance_rad": self.angle_tolerance_rad,
            },
        )

    def _joint_reading(self, motion: JointMotion, snapshot: EvaluationSnapshot) -> MotionReading:
        entity = self._robot(motion.robot)
        if entity is None:
            return MotionReading(None, f"robot alias unresolved: {motion.robot}")
        if motion.goalset is not None:
            return MotionReading(None, "joint goalset requires the admitted execution-time candidate")
        differences: dict[str, float] = {}
        for name, target in motion.joints.items():
            identity = self.joints.get((entity, name))
            if identity is None:
                return MotionReading(None, f"joint not in scene catalog: {entity}/{name}")
            joint_id, unit = identity
            actual = next(
                (
                    joint.position
                    for joint in snapshot.joints
                    if joint.entity_id == entity and joint.joint_id == joint_id and joint.unit == unit
                ),
                None,
            )
            if actual is None or not math.isfinite(actual):
                return MotionReading(None, f"joint state unavailable: {entity}/{name}")
            differences[name] = abs(actual - target)
        tolerance = max(motion.tolerance, self.joint_tolerance)
        return MotionReading(
            all(value <= tolerance for value in differences.values()),
            evidence={"joint_targets": dict(motion.joints), "joint_errors": differences, "tolerance": tolerance},
        )

    def _navigation_reading(self, motion: NavigationMotion, snapshot: EvaluationSnapshot) -> MotionReading:
        entity = self._robot(motion.robot)
        pose = self._pose(snapshot, entity)
        if pose is None:
            return MotionReading(None, f"robot root pose unavailable: {motion.robot}")
        current_yaw = _yaw(pose.quat_xyzw)
        current_xy = pose.xyz_m[:2]
        source = "robot_root"
        base_names = ("joint_mobile_forward", "joint_mobile_side", "joint_mobile_yaw")
        identities = [self.joints.get((entity, name)) for name in base_names]
        if all(identity is not None for identity in identities[:2]):
            values = [
                next(
                    (
                        joint.position
                        for joint in snapshot.joints
                        if identity is not None and joint.entity_id == entity and joint.joint_id == identity[0]
                    ),
                    None,
                )
                for identity in identities
            ]
            if any(value is None or not math.isfinite(value) for value in values[:2]):
                return MotionReading(None, f"embedded base joint state unavailable: {motion.robot}")
            measured_yaw = values[2] is not None and math.isfinite(values[2])
            current_x, current_y, current_yaw = PlanarMapping((pose.xyz_m[0], pose.xyz_m[1], current_yaw)).to_parent(
                (*values[:2], values[2] if measured_yaw else 0.0)
            )
            if not measured_yaw:
                current_yaw = None
            current_xy = (current_x, current_y)
            source = "embedded_base_joints"
        selected_goal = min(
            motion.goals,
            key=lambda goal: math.dist(current_xy, (goal.x, goal.y)),
        )
        distance = math.dist(current_xy, (selected_goal.x, selected_goal.y))
        angle = None if current_yaw is None else abs(_wrap(current_yaw - selected_goal.yaw))
        return MotionReading(
            distance <= self.navigation_tolerance_m,
            evidence={
                "robot": entity,
                "base_source": source,
                "goal_xy_yaw": (selected_goal.x, selected_goal.y, selected_goal.yaw),
                "distance_m": distance,
                "diagnostic_yaw_error_rad": angle,
                "position_tolerance_m": self.navigation_tolerance_m,
                "heading_required": False,
            },
        )

    def _revolute_reading(self, motion: RevoluteDoorMotion, snapshot: EvaluationSnapshot) -> MotionReading:
        entity = self._object(motion.door.object)
        key = self.joints.get((entity, motion.door.joint))
        if entity is None or key is None:
            return MotionReading(None, f"door joint unresolved: {motion.door.object}/{motion.door.joint}")
        joint_id, unit = key
        value = next(
            (
                j.position
                for j in snapshot.joints
                if j.entity_id == entity and j.joint_id == joint_id and j.unit == unit
            ),
            None,
        )
        if value is None:
            return MotionReading(None, f"door joint state unavailable: {motion.door.joint}")
        error = abs(value - motion.door.target_angle_rad)
        return MotionReading(
            error <= self.angle_tolerance_rad,
            evidence={
                "entity_id": entity,
                "joint_id": joint_id,
                "error_rad": error,
                "target_rad": motion.door.target_angle_rad,
            },
        )

    def _click_reading(self, action, snapshot: EvaluationSnapshot, state: ActionState) -> MotionReading:
        press = next(
            (motion for motion in action.motion_list if isinstance(motion, PoseMotion) and motion.name == "press"), None
        )
        if press is None:
            return MotionReading(None, "click has no press PoseMotion")
        pose = press.target.pose
        entity = self._object(pose.object or "")
        if entity is None:
            return MotionReading(None, "click target does not identify an articulation")
        articulation = next((a for a in self.catalog.articulations if a.entity_id == entity), None)
        if articulation is None:
            return MotionReading(None, "click target has no articulation state")
        candidates = [
            joint for joint in articulation.joints if joint.joint_type == "prismatic" and joint.position_unit == "m"
        ]
        if pose.frame is PoseFrame.OBJECT_LINK:
            link_id = self.links.get((entity, pose.link))
            candidates = [joint for joint in candidates if joint.child_link_id == link_id]
        if len(candidates) != 1:
            return MotionReading(None, "button joint is not uniquely identified by the Action target")
        joint = candidates[0]
        value = next(
            (
                item.position
                for item in snapshot.joints
                if item.entity_id == entity and item.joint_id == joint.joint_id and item.unit == "m"
            ),
            None,
        )
        if value is None or not math.isfinite(value):
            return MotionReading(None, "button joint position unavailable")
        baseline = state.button_baseline.setdefault(joint.joint_id, value)
        displacement = abs(value - baseline)
        peak = max(state.button_peak.get(joint.joint_id, 0.0), displacement)
        state.button_peak[joint.joint_id] = peak
        rebound = peak - displacement
        return MotionReading(
            peak >= self.button_threshold_m and rebound >= self.button_rebound_m,
            evidence={
                "joint_id": joint.joint_id,
                "baseline_m": baseline,
                "peak_displacement_m": peak,
                "rebound_m": rebound,
                "press_threshold_m": self.button_threshold_m,
                "rebound_threshold_m": self.button_rebound_m,
            },
        )

    def _attachment_reading(self, motion: PhysicalAttachmentMotion, snapshot: EvaluationSnapshot) -> MotionReading:
        entity = self._object(motion.object)
        robot = self._robot(motion.robot)
        if entity is None or robot is None:
            return MotionReading(None, "physical attachment endpoints unresolved")
        attached = any(a.child_entity_id == entity and a.parent_entity_id == robot for a in snapshot.attachments)
        expected = motion.operation.value == "attach"
        return MotionReading(attached == expected, evidence={"object": entity, "robot": robot, "attached": attached})

    def _motion(self, motion: object, snapshot: EvaluationSnapshot, state: ActionState) -> MotionReading:
        if isinstance(motion, MultiPoseMotion):
            return self._multi_pose_reading(motion, snapshot, state)
        if isinstance(motion, PoseMotion):
            return self._pose_reading(motion, snapshot, state)
        if isinstance(motion, JointMotion):
            return self._joint_reading(motion, snapshot)
        if isinstance(motion, NavigationMotion):
            return self._navigation_reading(motion, snapshot)
        if isinstance(motion, RevoluteDoorMotion):
            return self._revolute_reading(motion, snapshot)
        if isinstance(motion, PhysicalAttachmentMotion):
            return self._attachment_reading(motion, snapshot)
        if isinstance(motion, CuroboAttachmentMotion):
            return MotionReading(None, "planner attachment is not physical scene evidence")
        if isinstance(motion, FluidMotion):
            return MotionReading(None, "liquid amount or dispenser state is not observable")
        return MotionReading(None, f"unsupported Motion type: {type(motion).__name__}")

    def update(self, snapshot: EvaluationSnapshot) -> list[dict[str, object]]:
        stamp = snapshot.evidence
        if self.run_id is None:
            self.run_id = stamp.run_id
        if stamp.run_id != self.run_id or stamp.sim_tick < self.previous_tick:
            raise ValueError("action evaluation crossed a Run or reset boundary")
        if stamp.sim_tick == self.previous_tick:
            return []
        self.previous_tick = stamp.sim_tick
        emitted: list[dict[str, object]] = []
        for key, state in self.states.items():
            if state.status == "auxiliary":
                action = self.blueprint.nodes[key].action
                assert action is not None
                for motion in action.motion_list:
                    reading = self._motion(motion, snapshot, state)
                    state.evidence[motion.name] = {
                        "passed": reading.passed,
                        "reason": reading.reason,
                        **reading.evidence,
                    }
        active = [key for key, state in self.states.items() if state.status == "active"]
        for key in active:
            state = self.states[key]
            if state.status != "active":
                continue
            action = self.blueprint.nodes[key].action
            assert action is not None
            if not action.motion_list:
                state.status, state.reason = "unknown", "Action contains no observable Motion"
                continue
            motion = action.motion_list[state.motion_index]
            reading = (
                self._click_reading(action, snapshot, state)
                if state.action_type == "click"
                else self._motion(motion, snapshot, state)
            )
            state.seen = state.seen or reading.passed is not None
            state.reason = reading.reason
            state.evidence = {"motion": motion.name, **reading.evidence}
            if (
                state.action_type == "place" or (state.action_type == "pick_and_place" and motion.name == "place")
            ) and isinstance(reading.evidence.get("distance_m"), (int, float)):
                state.place_distance_m = float(reading.evidence["distance_m"])
            if reading.passed is not True:
                continue
            state.motion_index = len(action.motion_list) if state.action_type == "click" else state.motion_index + 1
            emitted.append(
                {
                    "event": "motion_completed",
                    "node_id": key,
                    "motion": motion.name,
                    "t": stamp.sim_time_s,
                    "tick": stamp.sim_tick,
                    "evidence": state.evidence,
                }
            )
            if state.motion_index < len(action.motion_list):
                continue
            state.status = "completed"
            self.completed_nodes.add(key)
            state.ended_s = stamp.sim_time_s
            state.score = 100
            if state.action_type in {"place", "pick_and_place"}:
                place_motion = next(
                    (m for m in action.motion_list if isinstance(m, PoseMotion) and m.name == "place"), None
                )
                final_place = (
                    self._pose_reading(place_motion, snapshot, state)
                    if place_motion is not None
                    else MotionReading(None, "place has no pose target")
                )
                distance = final_place.evidence.get("distance_m")
                if not isinstance(distance, (int, float)):
                    state.status = "unknown"
                    state.score = None
                    state.reason = final_place.reason or "placed object position unavailable at release"
                    self.completed_nodes.discard(key)
                    continue
                state.place_distance_m = float(distance)
                state.evidence = {"motion": motion.name, "release": state.evidence, "final_place": final_place.evidence}
                place_score = next((score for threshold, score in self.place_tiers_m if distance <= threshold), 0)
                state.score = (100 + place_score) / 2 if state.action_type == "pick_and_place" else place_score
            event = {
                "event": "completed",
                "node_id": key,
                "t": stamp.sim_time_s,
                "tick": stamp.sim_tick,
                "score": state.score,
                "evidence": state.evidence,
            }
            emitted.append(event)
            self._select_choice(key, stamp.sim_time_s)
            self._advance(key, stamp.sim_time_s)
            for pending in tuple(self.waiting_after):
                self._activate(pending, stamp.sim_time_s)
                if self.states[pending].status != "blocked":
                    self.waiting_after.discard(pending)
        self.events.extend(emitted)
        self.series.append(
            {
                "t": stamp.sim_time_s,
                "tick": stamp.sim_tick,
                "active": [key for key, state in self.states.items() if state.status == "active"],
                "completed": [key for key, state in self.states.items() if state.status == "completed"],
            }
        )
        return emitted

    def _binding(self, key: str) -> dict[str, object]:
        action = self.blueprint.nodes[key].action
        assert action is not None
        motions = []
        for motion in action.motion_list:
            item: dict[str, object] = {"motion": motion.name, "kind": motion.kind.value, "robot": motion.robot}
            if isinstance(motion, MultiPoseMotion):
                item["targets"] = {
                    ee: {
                        "end_effector": ee,
                        "target_relation": target.name,
                        "reference_frame": target.pose.frame.value,
                        "reference_object": target.pose.object,
                        "reference_entity_id": self._object(target.pose.object or ""),
                    }
                    for ee, target in motion.targets.items()
                }
            elif isinstance(motion, PoseMotion):
                source = motion.target.pose
                manipulated = {part.from_object for part in motion.target.trans if part.from_object is not None}
                authored = motion.target.name.removeprefix("world_to_")
                alias = next(iter(manipulated), authored) if len(manipulated) <= 1 else None
                item.update(
                    {
                        "manipulated_object": alias if self._object(alias or "") is not None else None,
                        "manipulated_entity_id": self._object(alias or ""),
                        "reference_frame": source.frame.value,
                        "reference_object": source.object,
                        "reference_entity_id": self._object(source.object or ""),
                        "target_relation": motion.target.name,
                        "end_effector": motion.ee,
                    }
                )
            elif isinstance(motion, NavigationMotion):
                item["goals_xy_yaw"] = [(goal.x, goal.y, goal.yaw) for goal in motion.goals]
            elif isinstance(motion, JointMotion):
                item["joint_targets"] = dict(motion.joints)
            elif isinstance(motion, RevoluteDoorMotion):
                item["joint_target"] = {
                    "object": motion.door.object,
                    "joint": motion.door.joint,
                    "angle_rad": motion.door.target_angle_rad,
                }
            motions.append(item)
        return {"motions": motions}

    def finish(self, *, failure: dict[str, object] | None = None) -> dict[str, object]:
        for state in self.states.values():
            if state.status == "active":
                if state.reason is not None or not state.seen:
                    state.status = "unknown"
                    state.reason = state.reason or "no valid state evidence was observed"
                elif failure is None:
                    state.status, state.score = "failed", 0
                else:
                    state.status, state.reason = "interrupted", "run ended before action condition was met"
        counted = [
            state
            for state in self.states.values()
            if state.status != "skipped" and not self.is_auxiliary_node(state.node_id)
        ]
        scores = [state.score for state in counted if state.score is not None]
        complete = failure is None and len(scores) == len(counted)
        return {
            "schema": "mission-action-evaluation/1",
            "run_id": self.run_id,
            "actions": {key: {**asdict(state), "binding": self._binding(key)} for key, state in self.states.items()},
            "events": list(self.events),
            "series": list(self.series),
            "total_score": sum(scores) / len(scores) if complete and scores else None,
            "observed_average": sum(scores) / len(scores) if scores else None,
            "coverage": {"scored": len(scores), "eligible": len(counted)},
            "complete": complete,
            "failure": failure,
        }


def render_action_report(report: Mapping[str, object]) -> str:
    lines = [
        "# Mission 动作评测",
        "",
        f"- Run ID：`{report['run_id']}`",
        f"- 完整总分：{report['total_score']}",
        f"- 已评分平均：{report['observed_average']}",
        f"- 覆盖率：{report['coverage']}",
        "",
        "| 节点 | 动作 | 状态 | 分数 | 原因 |",
        "| --- | --- | --- | ---: | --- |",
    ]
    for key, state in report["actions"].items():
        lines.append(
            f"| {key} | {state['action_type']} | {state['status']} | {state['score']} | {state['reason'] or ''} |"
        )
    if report.get("failure"):
        lines.extend(("", "## 运行失败", "", str(report["failure"])))
    return "\n".join(lines) + "\n"
