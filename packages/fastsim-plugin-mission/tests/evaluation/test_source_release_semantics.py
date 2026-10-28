"""Native EE owners and release intent are independent of arbitrary labels."""

from copy import deepcopy

import pytest

from fastsim_plugin_mission.evaluation.source_motion_ir import analyze_manipulation_cycles

from test_source_release_gripper_binding import _compile, _manifest, _source


def _custom_source(*, grasp_ee="tool", attachment_link=None):
    source = _source()
    source["evaluation"] = dict(gripper_bindings=[dict(
        robot="operator", ee="tool", joint="jaw_axis", open_position_m=.012,
    )])
    task = source["scenario"]["behavior"]["task"]
    target = deepcopy(task["node-0"]["action"]["pose"])
    task["node-0"]["action"] = dict(type="custom", robot="operator", motions=[
        dict(kind="pose", name="arbitrary-grasp-pose", robot="operator", ee=grasp_ee,
             grasp_object="parcel", target=target),
        dict(kind="joints", name="unrelated-closing-label", robot="operator", joints={"jaw_axis": -.02}),
    ])
    if attachment_link is not None:
        task["node-0"]["next"] = dict(success=["payload-node"])
        task["payload-node"] = dict(kind="action", action=dict(type="custom", robot="alternate", motions=[dict(
            kind="curobo_attachment", name="arbitrary-payload", robot="alternate", solver_profile="planner",
            operation="attach", object="parcel", link=attachment_link,
        )]), next=dict(success=["node-1"]))
    return source


@pytest.mark.parametrize("grasp_ee", ["tool", "physical_tool"])
@pytest.mark.parametrize("attachment_link", ["tool", "physical_tool"])
def test_native_ee_owner_alias_matches_declared_gripper_for_pose_and_attachment(grasp_ee, attachment_link):
    source = _custom_source(grasp_ee=grasp_ee, attachment_link=attachment_link)
    before = deepcopy(source)
    analysis = analyze_manipulation_cycles(source, robot_manifests=_manifest())
    assert analysis["ready"] is True and len(analysis["cycles"]) == 1
    cycle = analysis["cycles"][0]
    assert cycle["ee_frame"] == "tool" and cycle["object_entity_id"] == "objects.parcel"
    assert "payload-node" in cycle["object_binding_nodes"]
    assert [atom["kind"] for atom in _compile(source)["atoms"]] == ["grasp", "place"]
    assert source == before


def test_unrelated_attachment_link_is_not_an_alias_for_the_native_ee_owner():
    source = _custom_source(attachment_link="unrelated_palm")
    analysis = analyze_manipulation_cycles(source, robot_manifests=_manifest())
    assert analysis["ready"] is False
    assert any(issue["code"] == "attachment_gripper_binding_ambiguous" for issue in analysis["issues"])
    with pytest.raises(ValueError, match="attachment_gripper_binding_ambiguous"):
        _compile(source)


def test_typed_release_keeps_its_actual_value_separate_from_an_existing_open_reference():
    source = _custom_source()
    result = analyze_manipulation_cycles(source, robot_manifests=_manifest())
    assert result["ready"] is True
    cycle = result["cycles"][0]
    assert cycle["open_position_m"] == .012
    assert cycle["release_position_m"] == -.004
    grasp, place = _compile(source)["atoms"]
    assert grasp["gripper_attempt"]["open_position_m"] == .012
    assert place["gripper_attempt"]["open_position_m"] == .012
    assert place["release_position_m"] == -.004


@pytest.mark.parametrize("misleading_name", ["open", "arbitrary-closed-adjustment"])
def test_motion_label_cannot_release_a_closed_value_before_the_actual_typed_release(misleading_name):
    source = _custom_source()
    task = source["scenario"]["behavior"]["task"]
    task["node-1"]["next"] = dict(success=["adjustment-node"])
    task["adjustment-node"] = dict(kind="action", action=dict(type="custom", robot="alternate", motions=[dict(
        kind="joints", name=misleading_name, robot="alternate", joints={"jaw_axis": -.015},
    )]), next=dict(success=["node-2"]))
    analysis = analyze_manipulation_cycles(source, robot_manifests=_manifest())
    assert analysis["ready"] is True and len(analysis["cycles"]) == 1
    assert analysis["cycles"][0]["release_node_id"] == "node-2"
    assert analysis["cycles"][0]["release_position_m"] == -.004
    spec = _compile(source)
    assert [atom["kind"] for atom in spec["atoms"]] == ["grasp", "place"]
    assert spec["atoms"][1]["id"] == "node-2"
    assert any(row["node_id"] == "adjustment-node" and row["disposition"] == "production_auxiliary"
               for row in spec["source_action_audit"]["nodes"])
