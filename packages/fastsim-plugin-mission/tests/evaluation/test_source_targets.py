"""Physical transform and ambiguity tests for authored-source-only targets."""

import hashlib
import math
from types import SimpleNamespace

import pytest
import yaml

from fastsim_plugin_mission.evaluation.source_targets import SourceTargetResolver, SourceURDF
from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.pose.codec import decode_target

URDF = """<robot name="fixture">
<link name="root"/><link name="mobile"/><link name="arm"/><link name="ee"/><link name="finger"/>
<joint name="height" type="fixed"><parent link="root"/><child link="mobile"/><origin xyz="0 0 0.040822"/></joint>
<joint name="arm_slide" type="prismatic"><parent link="mobile"/><child link="arm"/><axis xyz="1 0 0"/></joint>
<joint name="tool" type="fixed"><parent link="arm"/><child link="ee"/><origin xyz="0.5 0 0"/></joint>
<joint name="grip" type="prismatic"><parent link="ee"/><child link="finger"/><axis xyz="0 1 0"/></joint>
</robot>"""


def fixture(actions, *, object_xyz=(10.2, 21.6, 0.1)):
    descriptor = yaml.safe_dump(
        dict(
            schema="fastsim-robot/2",
            reference_link="mobile",
            urdf="robot.urdf",
            urdf_sha256=hashlib.sha256(URDF.encode()).hexdigest(),
            joints={n: {"default": 0.0} for n in ["arm_slide", "grip"]},
        )
    )
    resources = {"asset://fixture/robot.yaml": descriptor, "robot.urdf": URDF}

    def reader(uri, *, base_uri=None):
        assert base_uri is None or base_uri == "asset://fixture/robot.yaml"
        text = resources[uri]
        return dict(uri=uri, text=text, sha256=hashlib.sha256(text.encode()).hexdigest())

    source = dict(
        scenario=dict(
            scene=dict(
                robots=dict(
                    r=dict(
                        pose=dict(xyz_m=[10, 20, 0.04], quat_xyzw=[0, 0, math.sqrt(0.5), math.sqrt(0.5)]),
                        initial_state=dict(joints={"arm_slide": {"position": 0}, "grip": {"position": 0}}),
                    )
                ),
                objects=dict(
                    obj=dict(pose=dict(xyz_m=list(object_xyz), quat_xyzw=[0, 0, 0, 1])),
                    plate=dict(pose=dict(xyz_m=[3, 4, 5], quat_xyzw=[0, 0, math.sqrt(0.5), math.sqrt(0.5)])),
                ),
            )
        ),
        plugins=dict(
            mission=dict(
                bindings=dict(left="r"),
                config=dict(
                    robots=dict(left=dict(model="asset://fixture/robot.yaml", tool_frames=["ee"])),
                    solvers=dict(ik=dict(motion=dict(lock_joints={"except": ["arm_slide"]}))),
                ),
            )
        ),
    )
    tape = []
    for ordinal, action in enumerate(actions):
        ir = compile_action(action, name="n" + str(ordinal), path="source.n" + str(ordinal))
        assert len(ir.motion_list) == 1
        tape.append(
            SimpleNamespace(ordinal=ordinal, motion=ir.motion_list[0], source_pointer="source.n" + str(ordinal))
        )
    return source, tuple(tape), reader


def joint(value, name="arm_slide", *, candidates=None):
    result = dict(type="move_to_joint_state", robot="left", solver_profile="ik")
    if candidates is None:
        result["joints"] = {name: value}
    else:
        result["goalset"] = {"candidates": [{name: x} for x in candidates]}
    return result


def grip(close):
    return dict(type="grasp" if close else "release", robot="left", joints={"grip": -0.02 if close else 0})


def resolve(source, tape, reader, **kw):
    return SourceTargetResolver(source, tape, read_resource=reader).resolve_cycle(
        object_alias="obj",
        robot_alias="left",
        ee_frame="ee",
        close_ordinal=1,
        release_ordinal=3,
        place_motion_ordinal=2,
        **kw,
    )


def test_source_root_fixed_height_and_world_yaw_are_preserved():
    source, tape, reader = fixture([joint(1), grip(True), joint(2), grip(False)])
    goal = resolve(source, tape, reader)
    assert goal["goal_xyz_m"] == pytest.approx([10.2, 22.6, 0.1])
    assert goal["goal_quat_xyzw"] == pytest.approx([0, 0, 0, 1])
    assert goal["goal_provenance"]["source_grasp_ee"]["xyz_m"] == pytest.approx([10, 21.5, 0.080822])
    assert goal["goal_provenance"]["derived"] is True
    assert goal["goal_provenance"]["urdf_sha256"] == hashlib.sha256(URDF.encode()).hexdigest()


def test_explicit_object_target_uses_reference_frame_and_ignores_ee_trans():
    target = dict(
        name="world_to_obj",
        pose=dict(
            source="inline",
            frame="object",
            object="plate",
            data=[dict(name="goal", position=[1, 0, 0], quaternion=[1, 0, 0, 0])],
        ),
        trans=[dict(name="obj_to_ee", position=[0.25, 0, 0], quaternion=[1, 0, 0, 0])],
    )
    action = dict(
        type="custom",
        robot="left",
        motions=[dict(kind="pose", name="place", robot="left", solver_profile="ik", ee="ee", target=target)],
    )
    source, tape, reader = fixture([joint(1), grip(True), action, grip(False)])
    goal = resolve(source, tape, reader, explicit_target=decode_target(target, "target"))
    assert goal["goal_xyz_m"] == pytest.approx([1, 0, 0])
    assert goal["goal_reference_entity_id"] == "objects.plate"
    assert goal["goal_provenance"]["derived"] is False


def test_ambiguous_grasp_is_rejected_but_prior_overwritten_candidates_are_allowed():
    source, tape, reader = fixture([joint(None, candidates=[1, 2]), grip(True), joint(3), grip(False)])
    with pytest.raises(ValueError, match="unknown|ambiguous"):
        resolve(source, tape, reader)
    source, tape, reader = fixture([joint(None, candidates=[1, 2]), joint(1), grip(True), joint(3), grip(False)])
    result = SourceTargetResolver(source, tape, read_resource=reader).resolve_cycle(
        object_alias="obj",
        robot_alias="left",
        ee_frame="ee",
        close_ordinal=2,
        release_ordinal=4,
        place_motion_ordinal=3,
    )
    assert result["goal_xyz_m"] == pytest.approx([10.2, 23.6, 0.1])


def test_explicit_object_goal_does_not_need_an_unambiguous_expert_grasp_branch():
    source, tape, reader = fixture([joint(None, candidates=[1, 2]), grip(True), joint(3), grip(False)])
    target = decode_target(
        dict(
            name="world_to_obj",
            pose=dict(
                source="inline", frame="world", data=[dict(name="goal", position=[7, 8, 9], quaternion=[1, 0, 0, 0])]
            ),
            trans=[],
        ),
        "target",
    )
    assert resolve(source, tape, reader, explicit_target=target)["goal_xyz_m"] == [7, 8, 9]


def test_pose_motion_marks_unresolved_joints_then_joint_goal_recovers_state():
    target = dict(
        name="world_to_ee",
        pose=dict(
            source="inline",
            frame="world",
            data=[dict(name="grasp", position=[10, 21.5, 0.080822], quaternion=[math.sqrt(0.5), 0, 0, math.sqrt(0.5)])],
        ),
        trans=[],
    )
    action = dict(
        type="custom",
        robot="left",
        motions=[dict(kind="pose", name="grasp", robot="left", solver_profile="ik", ee="ee", target=target)],
    )
    source, tape, reader = fixture([action, grip(True), joint(2), grip(False)])
    assert resolve(source, tape, reader)["goal_xyz_m"] == pytest.approx([10.2, 22.6, 0.1])


def test_source_urdf_sha_mismatch_is_rejected():
    source, tape, reader = fixture([joint(1), grip(True), joint(2), grip(False)])

    def wrong(uri, *, base_uri=None):
        value = reader(uri, base_uri=base_uri)
        if uri == "robot.urdf":
            value["sha256"] = "0" * 64
        return value

    with pytest.raises(ValueError, match="SHA256 mismatch"):
        resolve(source, tape, wrong)


def test_revolute_prismatic_origin_and_mimic_are_real_fk():
    text = """<robot name="r"><link name="a"/><link name="b"/><link name="c"/>
    <joint name="yaw" type="revolute"><parent link="a"/><child link="b"/><axis xyz="0 0 1"/></joint>
    <joint name="slide" type="prismatic"><parent link="b"/><child link="c"/><origin xyz="1 0 0"/><axis xyz="1 0 0"/>
    <mimic joint="yaw" multiplier="2" offset="1"/></joint></robot>"""
    value = SourceURDF(text).pose("c", {"yaw": math.pi / 2})
    assert value.position == pytest.approx([0, 2 + math.pi, 0])


def test_unknown_movable_joint_and_urdf_cycles_are_rejected():
    with pytest.raises(ValueError, match="unknown"):
        SourceURDF(URDF).pose("ee", {})
    with pytest.raises(ValueError, match="root"):
        SourceURDF(
            '<robot name="r"><link name="a"/><link name="b"/>\n'
            '<joint name="x" type="fixed"><parent link="a"/><child link="b"/></joint>'
            '<joint name="y" type="fixed"><parent link="b"/><child link="a"/></joint></robot>'
        )


def test_explicit_reference_and_multiple_candidates_require_no_robot_resources():
    source, tape, _reader = fixture([joint(1), grip(True), joint(2), grip(False)])
    source["plugins"]["mission"]["config"].pop("robots")
    target = decode_target(
        dict(
            name="world_to_obj",
            pose=dict(
                source="inline",
                frame="object_link",
                object="plate",
                link="rim",
                data=[
                    dict(name="a", position=[1, 0, 0], quaternion=[1, 0, 0, 0]),
                    dict(name="b", position=[2, 0, 0], quaternion=[1, 0, 0, 0]),
                ],
            ),
            trans=[],
        ),
        "target",
    )

    def forbidden(*_a, **_kw):
        raise AssertionError("Explicit object target must not read robot resources")

    result = resolve(source, tape, forbidden, explicit_target=target)
    assert result["goal_reference_entity_id"] == "objects.plate"
    assert result["goal_reference_link"] == "rim"
    assert [c["xyz_m"] for c in result["goal_candidates"]] == [[1, 0, 0], [2, 0, 0]]


def test_navigation_is_not_silently_ignored_for_derived_grasp_targets():
    nav = dict(type="navigate", robot="left", solver_profile="ik", position=[1, 2])
    source, tape, reader = fixture([nav, joint(1), grip(True), joint(2), grip(False)])
    resolver = SourceTargetResolver(source, tape, read_resource=reader)
    kwargs = dict(
        object_alias="obj",
        robot_alias="left",
        ee_frame="ee",
        close_ordinal=2,
        release_ordinal=4,
        place_motion_ordinal=3,
    )
    with pytest.raises(ValueError, match="navigation changes"):
        resolver.resolve_cycle(**kwargs)
    target = decode_target(
        dict(
            name="world_to_obj",
            pose=dict(
                source="inline", frame="world", data=[dict(name="g", position=[4, 5, 6], quaternion=[1, 0, 0, 0])]
            ),
            trans=[],
        ),
        "target",
    )
    assert resolver.resolve_cycle(**kwargs, explicit_target=target)["goal_xyz_m"] == [4, 5, 6]


def test_derived_provenance_has_portable_uris_and_exact_source_fk_state():
    source, tape, reader = fixture([joint(1), grip(True), joint(2), grip(False)])
    goal = resolve(source, tape, reader)["goal_provenance"]
    assert goal["robot_descriptor_uri"] == "asset://fixture/robot.yaml"
    assert goal["urdf_uri"] == "asset://fixture/robot.urdf"
    assert goal["source_close_joint_positions"]["arm_slide"] == 1
    assert goal["source_place_joint_positions"]["arm_slide"] == 2
    assert goal["source_release_ee"]["xyz_m"] == pytest.approx([10, 22.5, 0.080822])
    assert goal["source_grasp_object_to_ee"] and goal["source_grasp_ee_to_object"]
    assert any(x["overwritten_joint_states"] for x in goal["source_joint_state_trace"])


def test_different_kinematics_for_aliases_of_one_robot_are_rejected():
    source, tape, reader = fixture([joint(1), grip(True), joint(2), grip(False)])
    source["plugins"]["mission"]["bindings"]["right"] = "r"
    source["plugins"]["mission"]["config"]["robots"]["right"] = {"model": "asset://other/robot.yaml"}
    changed = URDF.replace("0.5 0 0", "0.6 0 0")

    def other(uri, *, base_uri=None):
        if uri == "asset://other/robot.yaml":
            d = yaml.safe_load(reader("asset://fixture/robot.yaml")["text"])
            d["urdf_sha256"] = hashlib.sha256(changed.encode()).hexdigest()
            text = yaml.safe_dump(d)
        elif base_uri == "asset://other/robot.yaml":
            text = changed
        else:
            return reader(uri, base_uri=base_uri)
        return dict(uri=uri, text=text, sha256=hashlib.sha256(text.encode()).hexdigest())

    resolver = SourceTargetResolver(source, tape, read_resource=other)
    resolver._model("left")
    with pytest.raises(ValueError, match="Aliases"):
        resolver._model("right")


def test_prior_explicit_multi_goal_remains_ambiguous_for_later_derived_grasp():
    source, tape, reader = fixture(
        [joint(1), grip(True), joint(2), grip(False), joint(3), grip(True), joint(4), grip(False)]
    )
    target = decode_target(
        dict(
            name="world_to_obj",
            pose=dict(
                source="inline",
                frame="world",
                data=[
                    dict(name="a", position=[1, 0, 0], quaternion=[1, 0, 0, 0]),
                    dict(name="b", position=[2, 0, 0], quaternion=[1, 0, 0, 0]),
                ],
            ),
            trans=[],
        ),
        "target",
    )
    resolver = SourceTargetResolver(source, tape, read_resource=reader)
    resolver.resolve_cycle(
        object_alias="obj",
        robot_alias="left",
        ee_frame="ee",
        close_ordinal=1,
        release_ordinal=3,
        place_motion_ordinal=2,
        explicit_target=target,
    )
    with pytest.raises(ValueError, match="ambiguous earlier release"):
        resolver.resolve_cycle(
            object_alias="obj",
            robot_alias="left",
            ee_frame="ee",
            close_ordinal=5,
            release_ordinal=7,
            place_motion_ordinal=6,
        )


def test_source_body_state_freed_by_pose_is_not_assumed_initial_for_later_fk():
    source, tape, reader = fixture([joint(1), grip(True), joint(2), grip(False)])
    target = dict(
        name="world_to_ee",
        pose=dict(
            source="inline",
            frame="world",
            data=[dict(name="g", position=[10, 21.5, 0.080822], quaternion=[1, 0, 0, 0])],
        ),
        trans=[],
    )
    pose = dict(
        type="custom",
        robot="left",
        motions=[dict(kind="pose", robot="left", name="grasp", ee="ee", solver_profile="ik", target=target)],
    )
    source, tape, reader = fixture([pose, grip(True), joint(2), grip(False)])
    changed = URDF.replace('name="height" type="fixed"', 'name="height" type="revolute"')

    def body(uri, *, base_uri=None):
        if uri == "robot.urdf":
            text = changed
        else:
            d = yaml.safe_load(reader(uri, base_uri=base_uri)["text"])
            d["joints"]["height"] = {"default": 0.0}
            d["urdf_sha256"] = hashlib.sha256(changed.encode()).hexdigest()
            text = yaml.safe_dump(d)
        return dict(uri=uri, text=text, sha256=hashlib.sha256(text.encode()).hexdigest())

    source["plugins"]["mission"]["config"]["solvers"]["ik"]["motion"]["lock_joints"]["except"].append("height")
    with pytest.raises(ValueError, match="unknown: height"):
        resolve(source, tape, body)


def test_native_component_initial_positions_override_planner_defaults():
    source, tape, reader = fixture([grip(True), joint(2), grip(False)])
    source["scenario"]["scene"]["robots"]["r"]["initial_state"]["joints"].pop("arm_slide")
    native = {
        "robots.r": dict(
            semantics=dict(joints=["arm_slide", "grip"]), initial_state=dict(joints={"arm_slide": {"position": 1.0}})
        )
    }
    goal = SourceTargetResolver(source, tape, read_resource=reader, robot_manifests=native).resolve_cycle(
        object_alias="obj",
        robot_alias="left",
        ee_frame="ee",
        close_ordinal=0,
        place_motion_ordinal=1,
        release_ordinal=2,
    )
    assert goal["goal_xyz_m"] == pytest.approx([10.2, 22.6, 0.1])
    provenance = goal["goal_provenance"]
    assert provenance["source_close_joint_positions"]["arm_slide"] == 1.0
    assert provenance["source_close_joint_positions"]["grip"] == 0.0
    assert provenance["initial_state_default_source"].startswith("native_component")


def test_aliases_with_identical_fk_and_different_planning_limits_are_accepted():
    source, tape, reader = fixture([joint(1), grip(True), joint(2), grip(False)])
    source['plugins']['mission']['bindings']['right'] = 'r'
    source['plugins']['mission']['config']['robots']['right'] = {'model':'asset://other/robot.yaml'}
    changed = URDF.replace('<axis xyz="1 0 0"/>', '<axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="2"/>')
    def other(uri, *, base_uri=None):
        if uri == 'asset://other/robot.yaml':
            descriptor = yaml.safe_load(reader('asset://fixture/robot.yaml')['text'])
            descriptor['urdf_sha256'] = hashlib.sha256(changed.encode()).hexdigest()
            text = yaml.safe_dump(descriptor)
        elif base_uri == 'asset://other/robot.yaml':text = changed
        else:return reader(uri, base_uri=base_uri)
        return dict(uri=uri,text=text,sha256=hashlib.sha256(text.encode()).hexdigest())
    resolver = SourceTargetResolver(source,tape,read_resource=other)
    left,right=resolver._model('left'),resolver._model('right')
    assert left['provenance']['urdf_sha256'] != right['provenance']['urdf_sha256']
    assert left['tree'].pose('ee',{'arm_slide':0.2}) == right['tree'].pose('ee',{'arm_slide':0.2})
    assert 'Planning limits' in right['provenance']['alias_kinematic_equivalence']
