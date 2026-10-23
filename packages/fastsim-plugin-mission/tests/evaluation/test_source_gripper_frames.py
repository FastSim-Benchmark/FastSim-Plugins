"""Joint-only production plans bind EE frames through native source semantics."""

import hashlib

import pytest
import yaml

from fastsim_plugin_mission.evaluation.source_motion_ir import analyze_manipulation_cycles, declared_grippers


def joint_only_source(*, opening=.012):
    motions = [
        dict(kind="joints", name="close", robot="worker", joints={"drive": -.017}),
        dict(kind="curobo_attachment", name="payload", robot="worker", solver_profile="planner",
             operation="attach", object="parcel"),
        dict(kind="joints", name="placement", robot="worker", solver_profile="planner", joints={"arm": .4}),
        dict(kind="joints", name="open", robot="worker", joints={"drive": opening}),
    ]
    task = dict(schema="mission-blueprint/3", entry="node-0")
    for index, motion in enumerate(motions):
        task["node-" + str(index)] = dict(
            kind="action", action=dict(type="custom", robot="worker", motions=[motion]),
            next=dict(success=["node-" + str(index+1)]) if index+1 < len(motions) else {},
        )
    return dict(schema="fastsim/2", name="unrelated-production-plan", scenario=dict(
        scene=dict(robots={"actor": {}}, objects={"parcel": {}}), behavior=dict(task=task)),
        plugins=dict(mission=dict(bindings={"worker": "actor"}, config=dict(
            robots={"worker": dict(model="asset://robots/source/robot.yaml")},
        ))))


def native_robot(*, ambiguous=False, wrong_owner=False):
    entries = {"tool-tip": dict(kind="ee", owner_link="root" if wrong_owner else "palm")}
    if ambiguous:
        entries["second-tip"] = dict(kind="ee", owner_link="palm")
    return {"robots.actor": dict(initial_state={}, semantics=dict(
        joints=["arm", "drive"], planning_frames=dict(entries=entries),
    ))}


def source_reader(*, bad_hash=False, missing_frame=False):
    # An intervening fixed joint is valid. An unrelated arm/base owner is not.
    text = '''<robot name="authored">
      <link name="root"/><link name="palm"/><link name="spacer"/>
      <link name="finger"/><link name="tool-tip"/><link name="second-tip"/>
      <joint name="arm" type="revolute"><parent link="root"/><child link="palm"/></joint>
      <joint name="offset" type="fixed"><parent link="palm"/><child link="spacer"/></joint>
      <joint name="drive" type="prismatic"><parent link="spacer"/><child link="finger"/>
        <limit lower="-99" upper="99"/></joint>
      <joint name="tip" type="fixed"><parent link="palm"/><child link="tool-tip"/></joint>
      <joint name="other-tip" type="fixed"><parent link="palm"/><child link="second-tip"/></joint>
    </robot>'''
    if missing_frame:
        text = text.replace('name="tool-tip"', 'name="not-the-declared-frame"').replace(
            'link="tool-tip"', 'link="not-the-declared-frame"')
    digest = hashlib.sha256(text.encode()).hexdigest()
    descriptor = yaml.safe_dump(dict(schema="fastsim-robot/2", urdf="robot.urdf", urdf_sha256=digest))
    calls = []

    def read(uri, *, base_uri=None):
        calls.append((uri, base_uri))
        payload = descriptor if uri.endswith(".yaml") else text
        return dict(uri="/native-cache/robot.yaml" if uri.endswith(".yaml") else "/native-cache/robot.urdf",
                    source_uri=uri, text=payload,
                    sha256="0"*64 if bad_hash else hashlib.sha256(payload.encode()).hexdigest())

    read.calls = calls
    read.urdf_sha256 = digest
    return read


def test_joint_only_ee_uses_native_owner_and_source_urdf_not_names_or_limits():
    raw, reader = joint_only_source(), source_reader()
    result = analyze_manipulation_cycles(
        raw, allow_derived_goals=True, robot_manifests=native_robot(), read_resource=reader,
    )
    assert result["ready"] is True
    assert len(result["cycles"]) == 1
    cycle = result["cycles"][0]
    assert (cycle["ee_frame"], cycle["gripper_joint"], cycle["open_position_m"]) == ("tool-tip", "drive", .012)
    assert cycle["object_entity_id"] == "objects.parcel"
    binding = result["bindings"][0]
    proof = binding["ee_binding_provenance"]
    assert proof["joint_parent_link"] == "spacer" and proof["ee_owner_link"] == "palm"
    assert proof["urdf_uri"] == "asset://robots/source/robot.urdf"
    assert proof["urdf_sha256"] == reader.urdf_sha256
    assert proof["robot_descriptor_uri"] == "asset://robots/source/robot.yaml"
    assert proof["source_declared_frames"] == []
    assert len(reader.calls) == 2
    assert raw == joint_only_source()


def test_explicit_gripper_binding_precedes_ambiguous_native_frames_and_reads_nothing():
    raw = joint_only_source()
    raw["evaluation"] = dict(gripper_bindings=[dict(
        robot="worker", ee="declared-tool", joint="drive", open_position_m=.012,
    )])

    def forbidden(*_args, **_kwargs):
        pytest.fail("Explicit source binding must not read source robot resources")

    bindings = declared_grippers(raw, robot_manifests=native_robot(ambiguous=True), read_resource=forbidden)
    assert len(bindings) == 1 and bindings[0].ee_frame == "declared-tool"
    assert bindings[0].ee_binding_provenance is None


@pytest.mark.parametrize("fault", ["ambiguous", "wrong_owner", "missing_frame"])
def test_native_and_urdf_frame_matching_rejects_ambiguity_or_unproven_ownership(fault):
    with pytest.raises(ValueError, match="exactly one gripper EE"):
        declared_grippers(joint_only_source(), robot_manifests=native_robot(
            ambiguous=fault == "ambiguous", wrong_owner=fault == "wrong_owner",
        ), read_resource=source_reader(missing_frame=fault == "missing_frame"))


def test_joint_only_frame_fallback_requires_native_declarations():
    with pytest.raises(ValueError, match="native robot planning frames"):
        declared_grippers(joint_only_source(), read_resource=source_reader())


def test_source_resource_fingerprints_are_checked_for_frame_binding():
    with pytest.raises(ValueError, match="SHA256 mismatch"):
        declared_grippers(joint_only_source(), robot_manifests=native_robot(),
                          read_resource=source_reader(bad_hash=True))


def test_joint_limits_never_create_an_authored_opening_reference():
    raw, reader = joint_only_source(), source_reader()
    raw["scenario"]["behavior"]["task"]["node-3"]["action"]["motions"][0]["name"] = "unrelated-joint-label"
    assert declared_grippers(raw, robot_manifests=native_robot(), read_resource=reader) == ()
    assert reader.calls == []
