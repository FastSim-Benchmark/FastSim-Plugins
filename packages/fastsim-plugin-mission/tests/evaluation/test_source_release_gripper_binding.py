"""Opening references come from authored release semantics, not task names."""

from copy import deepcopy

import pytest

from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.source_motion_ir import declared_grippers


OPEN_POSITION_M = -.004


def _source(*, explicit_open=None, repeated_release=None):
    gripper = {"close": {"jaw_axis": -.02}}
    if explicit_open is not None:
        gripper["open"] = {"jaw_axis": explicit_open}
    actions = [
        dict(type="pick", robot="operator", ee="tool", gripper=gripper, pose=dict(
            name="world_to_tool", trans=[], pose=dict(source="inline", frame="object", object="parcel",
                data=[dict(name="candidate", position=[0, 0, 0], quaternion=[1, 0, 0, 0])]))),
        dict(type="move", robot="operator", ee="tool", pose=dict(
            name="world_to_parcel", pose=dict(source="inline", frame="world",
                data=[dict(name="candidate", position=[1, 2, 3], quaternion=[1, 0, 0, 0])]),
            trans=[dict(name="parcel_to_tool", position=[0, 0, .1], quaternion=[1, 0, 0, 0])])),
        dict(type="release", robot="alternate", joints={"jaw_axis": OPEN_POSITION_M}),
    ]
    if repeated_release is not None:
        actions.append(dict(type="release", robot="alternate", joints={"jaw_axis": repeated_release}))
    task = dict(schema="mission-blueprint/3", entry="node-0")
    for index, action in enumerate(actions):
        task["node-" + str(index)] = dict(kind="action", action=action,
            next=dict(success=["node-" + str(index + 1)]) if index + 1 < len(actions) else {})
    return dict(schema="fastsim/2", name="unrelated-name", plugins=dict(mission=dict(
        bindings=dict(operator="unit", alternate="unit"))), scenario=dict(
            scene=dict(objects=dict(parcel={}), robots=dict(unit=dict(initial_state=dict(
                joints=dict(jaw_axis=dict(position=.123, velocity=0.)))))), behavior=dict(task=task)))


def _manifest():
    return {"robots.unit": dict(semantics=dict(
        joints=["jaw_axis"], joint_units=dict(jaw_axis="m"),
        planning_frames=dict(entries=dict(tool=dict(owner_link="physical_tool"))),
    ))}


def _compile(source):
    return compile_spec(source, sample_id="generic-release-binding", duration_s=10, robot_manifests=_manifest())


def test_close_only_pick_uses_later_release_of_same_physical_gripper_not_initial_position():
    source = _source()
    before = deepcopy(source)
    bindings = declared_grippers(source, robot_manifests=_manifest())
    assert len(bindings) == 1
    binding = bindings[0]
    assert (binding.robot_entity_id, binding.ee_frame, binding.joint) == ("robots.unit", "tool", "jaw_axis")
    assert binding.open_position_m == OPEN_POSITION_M
    assert "node-2" in binding.source_pointer
    spec = _compile(source)
    assert [atom["kind"] for atom in spec["atoms"]] == ["grasp", "place"]
    assert all(atom["gripper_attempt"]["open_position_m"] == OPEN_POSITION_M for atom in spec["atoms"])
    assert spec["atoms"][0]["gripper_owner_link"] == "physical_tool"
    assert spec["atoms"][1]["goal_xyz_m"] == pytest.approx([1, 2, 3])
    assert spec["source_action_audit"]["runtime_llm_required"] is False
    assert spec["source_action_audit"]["silently_omitted_nodes"] == []
    assert source == before


def test_consistent_repeated_release_declarations_share_one_binding_and_one_task_pair():
    source = _source(repeated_release=OPEN_POSITION_M)
    assert len(declared_grippers(source, robot_manifests=_manifest())) == 1
    spec = _compile(source)
    assert [atom["kind"] for atom in spec["atoms"]] == ["grasp", "place"]
    assert spec["source_action_audit"]["source_action_node_count"] == 4


@pytest.mark.parametrize("explicit_open", [None, OPEN_POSITION_M])
def test_conflicting_release_declarations_are_rejected_instead_of_selecting_one(explicit_open):
    with pytest.raises(ValueError, match="(?i)conflict"):
        _compile(_source(explicit_open=explicit_open, repeated_release=OPEN_POSITION_M + .001))


def test_explicit_pick_open_remains_the_binding_authority_when_release_agrees():
    bindings = declared_grippers(_source(explicit_open=OPEN_POSITION_M), robot_manifests=_manifest())
    assert len(bindings) == 1
    assert bindings[0].open_position_m == OPEN_POSITION_M
    assert "node-0" in bindings[0].source_pointer and "gripper.open" in bindings[0].source_pointer


def test_explicit_pick_open_and_inconsistent_release_are_rejected():
    with pytest.raises(ValueError, match="(?i)conflict"):
        _compile(_source(explicit_open=OPEN_POSITION_M + .001))


def test_source_initial_joint_position_cannot_replace_missing_explicit_open_or_release():
    source = _source()
    task = source["scenario"]["behavior"]["task"]
    del task["node-2"]
    task["node-1"]["next"] = {}
    with pytest.raises(ValueError, match="(?i)(open|reference|release)"):
        _compile(source)


def test_a_different_joint_release_does_not_bind_the_pick_gripper():
    source = _source()
    source["scenario"]["behavior"]["task"]["node-2"]["action"]["joints"] = {"other_jaw": OPEN_POSITION_M}
    with pytest.raises(ValueError, match="(?i)(open|reference|release|gripper)"):
        _compile(source)


def test_renamed_source_nodes_and_task_name_do_not_change_release_bound_outcomes():
    source = _source()
    before = _compile(source)
    task = source["scenario"]["behavior"]["task"]
    mapping = {key: "arbitrary-" + str(index * 29) for index, (key, value) in enumerate(task.items())
               if isinstance(value, dict) and value.get("kind") == "action"}
    renamed = dict(schema=task["schema"], entry=mapping[task["entry"]])
    for key, new in mapping.items():
        node = deepcopy(task[key])
        if node.get("next"):
            node["next"]["success"] = [mapping[target] for target in node["next"]["success"]]
        renamed[new] = node
    source["name"] = "another-unrelated-name"
    source["scenario"]["behavior"]["task"] = renamed
    after = _compile(source)
    for result in (before, after):
        assert [atom["kind"] for atom in result["atoms"]] == ["grasp", "place"]
        assert [atom["object_entity_id"] for atom in result["atoms"]] == ["objects.parcel", "objects.parcel"]
        assert result["atoms"][1]["goal_xyz_m"] == pytest.approx([1, 2, 3])
        assert all(atom["gripper_attempt"]["open_position_m"] == OPEN_POSITION_M for atom in result["atoms"])


@pytest.mark.parametrize('sign', [1, -1])
def test_authored_closing_direction_does_not_consume_attempt_when_initially_more_open(sign):
    from types import SimpleNamespace
    from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
    from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact, JointFact
    source = _source(explicit_open=OPEN_POSITION_M)
    spec = _compile(source)
    spec['atoms'] = spec['atoms'][:1]
    atom = spec['atoms'][0]
    atom['gripper_attempt'].update(open_position_m=sign * .005215576,
                                  close_position_m=sign * .02)
    atom['grasp_rule'].update(tau_s=.1, stability_duration_s=.2)
    catalog = SimpleNamespace(links=(SimpleNamespace(entity_id='robots.unit',authored_name='physical_tool',link_id='tcp'),),
        articulations=(SimpleNamespace(entity_id='robots.unit', joints=(SimpleNamespace(authored_name='jaw_axis',position_unit='m',joint_id='jaw'),)),))
    engine = AtomicEvaluator(spec,catalog)
    for i, (joint, x) in enumerate([(0,0), (sign*.0027,0), (sign*.012,.01),
                                  (sign*.012,.02), (sign*.012,.03), (sign*.012,.04), (sign*.012,.05)]):
        snap = EvaluationSnapshot(EvidenceStamp('test',1,i,i/10,i+1,1,1,'a'*64,1,i),
            ('objects.parcel','robots.unit'),(('tcp','robots.unit'),),
            (PoseFact('objects.parcel',None,'world',(x,0,.04 if i>=3 else 0),(0,0,0,1),(0,0,0)),
             PoseFact('robots.unit','tcp','world',(x,0,.14 if i>=3 else .1),(0,0,0,1),(0,0,0))),
            (JointFact('robots.unit','jaw',joint,'m'),),())
        engine.update(snap)
        if i < 2:
            assert next(iter(engine.gripper_attempts.values()))['ordinal'] == 0
    result = engine.report()['actions'][atom['id']]
    assert result['success'] is True
    assert result['success_basis'] == 'sustained_world_z_lift_and_relative_pose_stability'
    assert next(iter(engine.gripper_attempts.values()))['ordinal'] == 1
