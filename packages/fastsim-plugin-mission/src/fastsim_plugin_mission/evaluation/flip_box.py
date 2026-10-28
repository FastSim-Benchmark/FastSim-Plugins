"""Explicit source-bound box flip scoring over the current Run's physical root poses.

This named task has no matching semantic action in the production action
library. Its opt-in is deterministic source identity, never a model decision.
"""

from __future__ import annotations

import math
import re
from collections import Counter
from urllib.parse import unquote, urlparse

from .time_budget import MAX_SIM_DURATION_S


def source_identity(raw, source_uri=None):
    """Match the authored Run name or an exact ``flip_box`` URI path segment."""
    name = raw.get("name")
    named = isinstance(name, str) and bool(re.match(r"^flip_box(?:$|[-_/])", name))
    segments = unquote(urlparse(str(source_uri)).path).split("/") if source_uri is not None else []
    uri_flip = "flip_box" in segments
    other_tasks = {"move_box", "cosmetics", "fruit"}
    other_name = isinstance(name, str) and any(re.match(r"^" + task + r"(?:$|[-_/])", name) for task in other_tasks)
    if (named and other_tasks.intersection(segments)) or (uri_flip and other_name):
        raise ValueError("flip_box source URI and authored Run name identify different tasks")
    if named:
        return dict(field="name", value=name)
    if uri_flip:
        return dict(field="source_uri", value=str(source_uri))
    return None


def compile_flip_spec(raw, *, sample_id, duration_s, identity):
    from .source_actions import semantic_settings

    objects = raw.get("scenario", {}).get("scene", {}).get("objects", {})
    if not isinstance(objects, dict):
        raise ValueError("flip_box requires source scene.objects bindings")
    boxes = []
    for name, definition in objects.items():
        if not isinstance(definition, dict) or definition.get("static") is True:
            continue
        component = definition.get("use", "")
        component_name = (
            urlparse(component).path.rsplit("/", 1)[-1].split("@", 1)[0] if isinstance(component, str) else ""
        )
        if any(re.search(r"(?:^|[-_])box(?:$|[-_])", value) for value in (name, component_name)):
            boxes.append(name)
    settings = semantic_settings(raw)
    if not isinstance(settings, dict):
        raise ValueError("flip_box requires a mapping of semantic evaluation settings")
    configuration = settings.get("flip_box", {})
    if not isinstance(configuration, dict) or set(configuration) - {"target_entity"}:
        raise ValueError("evaluation.flip_box only supports an explicit target_entity")
    target = configuration.get("target_entity")
    if target is not None:
        if type(target) is not str or target not in {"objects." + name for name in boxes}:
            raise ValueError("flip_box.target_entity must reference a source-declared dynamic box entity")
        boxes = [target.removeprefix("objects.")]
        selection = "explicit_target_entity"
    elif len(boxes) == 1:
        selection = "sole_source_dynamic_box"
    else:
        raise ValueError("flip_box requires exactly one dynamic box or an explicit "
                         "evaluation.flip_box.target_entity; candidates=" +
                         str(["objects." + name for name in sorted(boxes)]) +
                         ". Set scenario.evaluation.flip_box.target_entity or supply it in evaluation_yaml.")
    atoms = [
        dict(
            id="flip." + name,
            kind="flip",
            label=name + " · 翻转",
            object_entity_id="objects." + name,
            source_nodes=[],
            source_pointer="scenario.scene.objects." + name,
            max_score=100.0,
            rule=dict(angle_tolerance_deg=10.0, hold_s=0.75, max_gap_s=0.25),
        )
        for name in sorted(boxes)
    ]
    task = raw.get("scenario", {}).get("behavior", {}).get("task", {})
    source_nodes = [
        dict(
            node_id=key,
            action_type=node["action"]["type"],
            source_pointer="scenario.behavior.task." + key,
            disposition="replaced_by_named_physical_rule",
            atomic_ids=[],
            reason="named flip_box rule scores one selected box orientation; expert steps are not separate task atoms",
        )
        for key, node in task.items()
        if isinstance(node, dict) and node.get("kind") == "action"
    ]
    return dict(
        schema="atomic-task-evaluation/1",
        sample_id=sample_id,
        atoms=atoms,
        atomic_task_count=len(boxes),
        parser="flip_box_single_object_orientation/2",
        source_graph_node_count=len(source_nodes),
        source_action_audit=dict(
            schema="flip-box-source-routing/1", identity=identity, nodes=source_nodes,
            source_action_node_count=len(source_nodes),
            atomic_task_count=len(boxes),
            task_kind_counts={"flip": len(boxes)},
            source_action_type_counts=dict(Counter(node["action_type"] for node in source_nodes)),
            silently_omitted_nodes=[],
            runtime_llm_required=False,
            target_selection=dict(policy=selection, target_entity="objects." + boxes[0]),
            object_bindings=[dict(entity_id=a["object_entity_id"], source_pointer=a["source_pointer"]) for a in atoms],
            policy="named flip_box rule replaces action-library decomposition; read-only physical orientation",
        ),
        expected_duration_s=float(duration_s),
        max_sim_duration_s=MAX_SIM_DURATION_S,
        evaluation_deadline_s=min(float(duration_s), MAX_SIM_DURATION_S),
        provenance={},
        aggregation=dict(
            # A single selected atom already spans the full 0–100 scale.
            # Legacy two-box specifications keep their archived sum policy.
            score="mean",
            max_score=100.0,
            success="all_atoms_pass_within_simulation_deadline_and_no_controller_failure",
            atomic_completion="latch_first_verified_completion",
            controller_failure="preserve_completed_atoms_and_settle_unfinished_atoms_as_failed",
            simulation_time_limit="preserve_completed_atoms_and_settle_unfinished_atoms_as_failed",
        ),
    )


def _multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


class FlipDetector:
    """Latch earned 90/180 degree tiers, relative to the first valid root pose.

    Compare world vertical with its image under q_current * inverse(q_initial).
    This measures horizontal-axis overturning, ignores pure world-yaw and is
    independent of the mesh's authored up direction (including inverted starts).
    It is an absolute relative orientation, never accumulated travelled angle.
    """

    def __init__(self, atom):
        self.entity = atom["object_entity_id"]
        # Already compiled historical two-box specifications retain their
        # original 50-point contribution scale. New specs select one 100-point box.
        self.max_score = atom.get("max_score", 50.0)
        if type(self.max_score) not in (int, float) or self.max_score not in (50.0, 100.0):
            raise ValueError("Invalid flip maximum score")
        self.rule = dict(atom["rule"])
        for name in ("angle_tolerance_deg", "hold_s", "max_gap_s"):
            value = self.rule[name]
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid flip threshold: " + name)
        if self.rule["angle_tolerance_deg"] >= 45:
            raise ValueError("Flip bands must not overlap")
        self.identity = None
        self.initial = None
        self.initial_stamp = None
        self.previous_time = None
        self.since = {90: None, 180: None}
        self.earned_score = 0.0
        self.earned_angle_deg = 0
        self.last_result = dict(passed=False, earned_score=0.0, earned_angle_deg=0, state="awaiting_initial_pose")

    def _invalid(self, reason):
        self.since = {90: None, 180: None}
        self.last_result = dict(passed=None, reason=reason, state="unknown", earned_score=self.earned_score)
        return self.last_result

    def update(self, snapshot):
        stamp = snapshot.evidence
        identity = (stamp.run_id, stamp.generation)
        if self.identity is not None and self.identity != identity:
            raise ValueError("Flip evidence Run/generation changed")
        self.identity = identity
        pose = next(
            (p for p in snapshot.poses if p.entity_id == self.entity and p.link_id is None
             and p.frame_id in {"world", "frame.world"}), None,
        )
        if pose is None:
            return self._invalid("required_pose_unavailable")
        if not all(math.isfinite(v) for v in (*pose.xyz_m, *pose.quat_xyzw)):
            return self._invalid("nonfinite_pose")
        norm = math.hypot(*pose.quat_xyzw)
        if norm < 1e-12:
            return self._invalid("invalid_quaternion")
        q = tuple(v / norm for v in pose.quat_xyzw)
        now = stamp.sim_time_s
        if self.previous_time is not None and now - self.previous_time > self.rule["max_gap_s"] + 1e-9:
            self.previous_time = now
            return self._invalid("sample_gap")
        self.previous_time = now
        if self.initial is None:
            self.initial = q
            self.initial_stamp = dict(
                run_id=stamp.run_id, generation=stamp.generation, sim_tick=stamp.sim_tick, sim_time_s=now,
            )
        x, y, z, w = self.initial
        delta = _multiply(q, (-x, -y, -z, w))
        # R(q_delta)[2, 2] is the dot product of initial/current world-up.
        cosine = max(-1.0, min(1.0, 1 - 2 * (delta[0] ** 2 + delta[1] ** 2)))
        angle = math.degrees(math.acos(cosine))
        stable = {}
        for target in (90, 180):
            if abs(angle - target) <= self.rule["angle_tolerance_deg"] + 1e-9:
                if self.since[target] is None:
                    self.since[target] = now
                stable[target] = now - self.since[target]
                if stable[target] + 1e-9 >= self.rule["hold_s"]:
                    self.earned_score = max(self.earned_score, target / 180 * self.max_score)
                    self.earned_angle_deg = max(self.earned_angle_deg, target)
            else:
                self.since[target] = None
                stable[target] = 0.0
        passed = self.earned_angle_deg == 180
        self.last_result = dict(
            passed=passed,
            state="passed" if passed else "partial" if self.earned_score else "observing",
            angle_deg=angle,
            stable_90_s=stable[90], stable_180_s=stable[180],
            earned_score=self.earned_score, earned_angle_deg=self.earned_angle_deg,
            initial_quat_xyzw=list(self.initial), initial_stamp=self.initial_stamp,
            current_quat_xyzw=list(q), relative_quat_xyzw=list(delta),
        )
        return self.last_result
