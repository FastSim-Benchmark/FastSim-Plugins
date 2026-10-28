"""Cosmetics uses source manipulation cycles, never a fixed object/task list."""

from collections import Counter
from copy import deepcopy

import pytest
from test_source_motion_ir import custom, jaw, pose

from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec


def cosmetics_source(count):
    names = [f"arbitrary_product_{index}" for index in range(count)]
    actions = [custom(jaw(0))]
    for name in names:
        actions.extend((custom(pose(name, grasp=True), jaw(-.02)), custom(pose(name)), custom(jaw(0))))
    graph = dict(schema="mission-blueprint/3", entry="step_0")
    for index, action in enumerate(actions):
        graph[f"step_{index}"] = dict(
            kind="action", action=action,
            next=dict(success=[f"step_{index+1}"]) if index + 1 < len(actions) else {},
        )
    source = dict(schema="fastsim/2", name="cosmetics-dynamic-source", scenario=dict(
        scene=dict(robots={"unit": {}}, objects={
            **{name: {} for name in names}, "display_stand": {"static": True},
        }), behavior=dict(task=graph),
    ), evaluation=dict(gripper_bindings=[dict(robot="unit", ee="tool", joint="jaw", open_position_m=0)]))
    robot = dict(semantics=dict(planning_frames=dict(entries={"tool": dict(owner_link="physical-tool")})))
    return source, robot, names


@pytest.mark.parametrize("count", [0, 1, 2, 5])
def test_cosmetics_task_count_follows_typed_source_cycles_for_zero_one_two_or_five_products(count):
    source, robot, names = cosmetics_source(count)
    original = deepcopy(source)
    if count == 0:
        # A legal production-only graph has no evaluation outcome. Reject it
        # explicitly rather than inventing a fixed set of cosmetics tasks.
        with pytest.raises(ValueError, match="No semantic task outcomes"):
            compile_spec(source, sample_id="empty-cosmetics", duration_s=300,
                         robot_manifests={"robots.unit": robot})
        assert source == original
        return
    compiled = compile_spec(source, sample_id="cosmetics-variable-count", duration_s=300,
                            robot_manifests={"robots.unit": robot})
    assert compiled["parser"] == "yaml_semantic_tasks/2"
    assert compiled["atomic_task_count"] == 2 * count
    assert Counter(atom["kind"] for atom in compiled["atoms"]) == {"grasp": count, "place": count}
    assert Counter(atom["object_entity_id"] for atom in compiled["atoms"]) == {
        "objects." + name: 2 for name in names
    }
    assert len({atom["id"] for atom in compiled["atoms"]}) == 2 * count
    assert compiled["source_action_audit"]["runtime_llm_required"] is False
    assert compiled["source_action_audit"]["silently_omitted_nodes"] == []
    assert all(atom["goal_provenance"]["derived"] is False
               for atom in compiled["atoms"] if atom["kind"] == "place")
    assert source == original
