"""Deterministic task/production-step classification over Mission's Action library.

No task-family names, node-name heuristics, LLM or expert outcomes are used.
Each source node receives an auditable task/merged/production disposition.
"""

from __future__ import annotations

from collections import Counter

from ..task.actions.definitions import get_action_definition
from ..task.config.enums import ActionType


PRODUCTION_TYPES = frozenset(
    {
        "move",
        "move_to_joint_state",
        "restore_joint_state",
        "retreat",
        "custom",
        "physical_attachment",
        "curobo_attachment",
        "grasp",
        "release",
        "safe_release",
    }
)


def semantic_settings(source):
    if "evaluation" in source:
        return source["evaluation"]
    scenario = source.get("scenario", {})
    document = scenario.get("evaluation", {})
    if document.get("schema") == "mission-semantic-evaluation/1":
        return document
    return scenario.get("behavior", {}).get("evaluation", {})


def articulated_references(value, names):
    if isinstance(value, dict):
        if value.get("frame") in {"object", "object_link"} and value.get("object") in names:
            return True
        return any(articulated_references(v, names) for v in value.values())
    if isinstance(value, list):
        return any(articulated_references(v, names) for v in value)
    return False


def source_order(task, *, robot_bindings=None, gripper_joints=()):
    from .source_control_dag import ordered_action_nodes

    nodes = {k: v for k, v in task.items() if isinstance(v, dict) and v.get("kind") == "action"}
    if not nodes:
        raise ValueError("Source task has no Action library invocations")
    return nodes, ordered_action_nodes(task, robot_bindings=robot_bindings, gripper_joints=gripper_joints)


def semantic_audit(source, atoms, *, through_action=None):
    settings = semantic_settings(source)
    from .source_control_dag import declared_gripper_joints

    nodes, order = source_order(source["scenario"]["behavior"]["task"],
                                robot_bindings=source.get("plugins", {}).get("mission", {}).get("bindings", {}),
                                gripper_joints=declared_gripper_joints(source))
    rows = []
    excluded = set()
    if through_action is not None:
        if through_action not in order:
            raise ValueError("Evaluation action cutoff is not reachable in the source")
        excluded = set(order[order.index(through_action) + 1:])
    auxiliary = settings.get("auxiliary_nodes", [])
    if not isinstance(auxiliary, list) or any(not isinstance(k, str) or k not in nodes for k in auxiliary):
        raise ValueError("evaluation.auxiliary_nodes must reference existing source Action nodes")
    articulations = set(source.get("scenario", {}).get("scene", {}).get("articulations", {}))
    for key in order:
        node = nodes[key]
        pointer = "scenario.behavior.task." + key
        action_type = ActionType(node["action"]["type"])
        get_action_definition(action_type)
        uses = [a for a in atoms if key in a.get("source_nodes", [])]
        if key in excluded:
            if uses:
                raise ValueError("Evaluation atom crosses the declared source cutoff: " + key)
            rows.append(dict(node_id=key, action_type=action_type.value, source_pointer=pointer,
                             disposition="outside_evaluation_scope", atomic_ids=[],
                             reason="authored action follows the benchmark cutoff"))
            continue
        if uses:
            rows.append(
                dict(
                    node_id=key,
                    action_type=action_type.value,
                    source_pointer=pointer,
                    disposition="task" if any(a["id"] == key for a in uses) else "merged_into_task",
                    atomic_ids=[a["id"] for a in uses],
                    reason="typed task goal or its declared completion evidence",
                )
            )
            continue
        if action_type.value not in PRODUCTION_TYPES:
            raise ValueError("Task Action has no semantic evaluator; provide an explicit YAML binding: " + key)
        if key not in auxiliary and articulated_references(node["action"], articulations):
            raise ValueError("Unbound articulated-object interaction at " + pointer +
                             "; declare scenario.evaluation.semantic_tasks or explicitly mark auxiliary_nodes")
        rows.append(
            dict(
                node_id=key,
                action_type=action_type.value,
                source_pointer=pointer,
                disposition="production_auxiliary",
                atomic_ids=[],
                reason="production pose/joint/attachment/preparation/settling; not an independent task outcome",
            )
        )
    return dict(
        schema="yaml-semantic-decomposition/1",
        policy="semantic_tasks/1",
        source_action_node_count=len(rows),
        atomic_task_count=len(atoms),
        task_kind_counts=dict(Counter(a["kind"] for a in atoms)),
        source_action_type_counts=dict(Counter(r["action_type"] for r in rows)),
        nodes=rows,
        silently_omitted_nodes=[],
        runtime_llm_required=False,
    )
