"""Blueprint authoring compatibility with existing recipes and Motion codecs.

These are compiler/admission contracts over inline fixtures. They do not execute
a simulator, resolve physical capabilities, or certify a Motion's GPU backend.
"""

from __future__ import annotations

from copy import deepcopy
from dataclasses import replace

import pytest
from fastsim_plugin_mission_test_support.graphs import task_graph

from fastsim_plugin_mission.blueprint.admission import StandaloneMotionUnit, admit_blueprint
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, thaw_value
from fastsim_plugin_mission.task.actions import ACTION_DEFINITIONS, authored_motion_slots
from fastsim_plugin_mission.task.config import ActionType, TaskConfig, admit_task, task_from_dict, task_to_dict
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import (
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MotionKind,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
    PosePathMotion,
    RevoluteDoorMotion,
)
from fastsim_plugin_mission.task.motions.codec import decode_motion_slot, encode_motion_slot
from fastsim_plugin_mission.task.result import Err, Ok

from ..actions.test_definitions import VALID_ACTIONS, c, e
from ..config.test_fill_schema import _configured_fluid_motion, _overlay_fluid_motion
from ..motions.test_models_and_codec import complete_document
from ..task.test_pose_path_motion import document as pose_path_document
from ..task.test_revolute_door_motion import document as door_document


def _graph(node):
    return task_graph(name="recipe_compatibility", entry="node_entry", nodes={"entry": node})


def _offline_only(_url):
    raise AssertionError("recipe compatibility fixtures must never read external pose data")


def _action_case(action_type, include_optional=False):
    original = VALID_ACTIONS[action_type]
    if include_optional:
        replacements = {}
        for step in ACTION_DEFINITIONS[action_type].recipe:
            if step.optional:
                assert step.name is not None
                factory = {MotionKind.POSE: c, MotionKind.JOINTS: e}[step.motion_kind]
                replacements[step.name] = factory(step.name)
        original = replace(original, motion_list=tuple(
            motion if motion is not None else replacements[name]
            for name, motion in authored_motion_slots(original)
        ))
    encoded = task_to_dict(TaskConfig(1, "legacy", (original,)))
    assert isinstance(encoded, Ok)
    authored = encoded.value["actions"][0]
    # Mapping insertion order is intentionally unrelated to execution order.
    authored["motions"] = dict(reversed(tuple(authored["motions"].items())))
    return original, authored


def _legacy_action(authored):
    return task_from_dict({"format_version": 1, "name": "legacy", "actions": [authored]})


def _assert_action_rejection(authored):
    legacy = _legacy_action(authored)
    assert isinstance(legacy, Err)
    with pytest.raises(BlueprintCompileError) as caught:
        admit_blueprint(compile_blueprint(_graph({"kind": "action", "action": authored})))
    assert caught.value.code == "ACTION_INVALID"
    assert caught.value.message == legacy.error.message
    assert caught.value.path == "$.node_entry.action" + legacy.error.path.removeprefix("$.actions[0]")


def _motion_cases():
    motions = {
        MotionKind(body["kind"]): deepcopy(body)
        for action in complete_document()["actions"]
        for body in action["motions"].values()
    }
    path = pose_path_document()
    del path["name"]
    path.update(
        position_tolerance_m=0.007, orientation_tolerance_rad=0.06,
        terminal_joint_velocity_tolerance=0.012, max_steps=27,
    )
    motions[MotionKind.POSE_PATH] = path
    door = door_document()
    del door["name"]
    motions[MotionKind.REVOLUTE_DOOR] = door
    motions[MotionKind.FLUID] = _configured_fluid_motion()
    cases = {kind.value: body for kind, body in motions.items()}
    cases["fluid_overlay"] = _overlay_fluid_motion()
    for kind in (MotionKind.PHYSICAL_ATTACHMENT, MotionKind.CUROBO_ATTACHMENT):
        detached = deepcopy(motions[kind])
        detached["operation"] = "detach"
        detached.pop("link", None)
        cases[kind.value + "_detach"] = detached
    return cases


MOTION_CASES = _motion_cases()
MOTION_TYPES = {
    MotionKind.POSE: PoseMotion,
    MotionKind.POSE_PATH: PosePathMotion,
    MotionKind.REVOLUTE_DOOR: RevoluteDoorMotion,
    MotionKind.JOINTS: JointMotion,
    MotionKind.NAVIGATION: NavigationMotion,
    MotionKind.FLUID: FluidMotion,
    MotionKind.PHYSICAL_ATTACHMENT: PhysicalAttachmentMotion,
    MotionKind.CUROBO_ATTACHMENT: CuroboAttachmentMotion,
}
ACTION_CASES = [
    pytest.param(action_type, optional, id=action_type.value + ("-optional-present" if optional else "-minimal"))
    for action_type, definition in ACTION_DEFINITIONS.items()
    for optional in ([False, True] if any(step.optional for step in definition.recipe) else [False])
]
SERIES_CASES = [
    pytest.param(action_type, step.series_prefix, id=action_type.value + "-" + step.series_prefix)
    for action_type, definition in ACTION_DEFINITIONS.items()
    for step in definition.recipe
    if step.series_prefix is not None
]


def test_compatibility_inventory_covers_every_registered_recipe_and_motion_kind():
    assert set(VALID_ACTIONS) == set(ACTION_DEFINITIONS) == set(ActionType)
    assert set(MOTION_TYPES) == {MotionKind(body["kind"]) for body in MOTION_CASES.values()} == set(MotionKind)


@pytest.mark.parametrize("action_type,include_optional", ACTION_CASES)
def test_every_action_preserves_recipe_order_parameters_and_pose_admission(action_type, include_optional):
    original, authored = _action_case(action_type, include_optional)
    legacy = _legacy_action(authored)
    assert isinstance(legacy, Ok)
    assert legacy.value.actions == (original,)

    compiled = compile_blueprint(_graph({"kind": "action", "action": authored}))
    assert compiled.leaves[0].action == original
    admitted = admit_blueprint(compiled, remote_loader=_offline_only)
    assert len(admitted.entries) == len(admitted.units) == 1
    entry = admitted.for_node((), "node_entry")[0]
    assert entry.ordinal == 1
    assert entry.unit == replace(original, name=entry.unit.name)
    assert [motion.name for motion in entry.unit.motion_list] == [motion.name for motion in original.motion_list]
    assert [type(motion) for motion in entry.unit.motion_list] == [type(motion) for motion in original.motion_list]
    assert [encode_motion_slot(motion) for motion in entry.unit.motion_list] == [
        encode_motion_slot(motion) for motion in original.motion_list
    ]
    assert entry.unit.special == original.special

    frozen_legacy = admit_task(legacy.value, remote_loader=_offline_only)
    assert isinstance(frozen_legacy, Ok)
    assert entry.pose_sets == tuple(
        replace(pose_set, action_name=entry.unit.name) for pose_set in frozen_legacy.value.pose_sets
    )
    assert entry.pose_bindings == tuple(
        replace(binding, action_name=entry.unit.name) for binding in frozen_legacy.value.pose_bindings
    )


@pytest.mark.parametrize("action_type", tuple(ACTION_DEFINITIONS), ids=lambda item: item.value)
def test_every_action_rejects_a_wrong_motion_kind_with_the_existing_recipe_reason(action_type):
    original, authored = _action_case(action_type)
    slot = original.motion_list[0]
    replacement = MOTION_CASES["pose"] if slot.kind is MotionKind.JOINTS else MOTION_CASES["joints"]
    authored["motions"][slot.name] = deepcopy(replacement)
    _assert_action_rejection(authored)


@pytest.mark.parametrize("action_type", tuple(ACTION_DEFINITIONS), ids=lambda item: item.value)
@pytest.mark.parametrize("mutation", ["missing", "null"])
def test_every_action_keeps_required_slot_rejections(action_type, mutation):
    original, authored = _action_case(action_type)
    required = original.motion_list[0].name
    if mutation == "missing":
        del authored["motions"][required]
    else:
        authored["motions"][required] = None
    _assert_action_rejection(authored)


@pytest.mark.parametrize("action_type,prefix", SERIES_CASES)
def test_numbered_recipe_series_still_rejects_gaps_after_blueprint_compilation(action_type, prefix):
    _original, authored = _action_case(action_type)
    name = prefix + "_001"
    authored["motions"][prefix + "_003"] = authored["motions"].pop(name)
    _assert_action_rejection(authored)


@pytest.mark.parametrize("mutation", ["missing_optional", "unknown_slot", "missing_binding", "unknown_action"])
def test_blueprint_preserves_remaining_recipe_authoring_rejections(mutation):
    action_type = ActionType.PICK_AND_PLACE if mutation == "missing_binding" else ActionType.PICK
    _original, authored = _action_case(action_type)
    if mutation == "missing_optional":
        del authored["motions"]["pre_grasp"]
    elif mutation == "unknown_slot":
        authored["motions"]["unexpected"] = deepcopy(MOTION_CASES["joints"])
    elif mutation == "missing_binding":
        del authored["special"]
    else:
        authored["type"] = "not_registered"
    _assert_action_rejection(authored)


@pytest.mark.parametrize("case", tuple(MOTION_CASES))
def test_every_standalone_motion_keeps_its_dto_and_parameters(case):
    body = deepcopy(MOTION_CASES[case])
    kind = MotionKind(body["kind"])
    expected = decode_motion_slot("node_entry", body, "$.node_entry.motion")
    node = {"kind": "motion", "robot": "robot", "motion": body}
    if kind is MotionKind.FLUID:
        node["capture_group"] = "arm"
    compiled = compile_blueprint(_graph(node))
    assert compiled.leaves[0].motion == expected
    admitted = admit_blueprint(compiled, remote_loader=_offline_only)
    entry = admitted.entries[0]
    assert isinstance(entry.unit, StandaloneMotionUnit)
    assert entry.unit.motion_list == (expected,)
    assert type(entry.unit.motion_list[0]) is MOTION_TYPES[kind]
    assert entry.unit.robot == "robot"
    assert encode_motion_slot(entry.unit.motion_list[0]) == encode_motion_slot(expected)
    if kind is MotionKind.POSE:
        assert len(entry.pose_sets) == 1
        assert entry.pose_sets[0].entries == expected.target.pose.data
    elif kind is MotionKind.POSE_PATH:
        assert entry.pose_sets == ()  # Ordered waypoints are not candidate pose sets.
        assert [waypoint.name for waypoint in expected.target.pose.data] == ["first", "second"]
        assert expected.max_steps == 27
        assert expected.position_tolerance_m == 0.007
    elif kind is MotionKind.FLUID:
        assert entry.unit.capture_group == "arm"


@pytest.mark.parametrize("kind", tuple(MotionKind), ids=lambda item: item.value)
def test_every_motion_keeps_bad_parameter_rejections_at_the_blueprint_boundary(kind):
    body = deepcopy(MOTION_CASES[kind.value])
    if kind is MotionKind.POSE:
        body["target"]["trans"][0]["name"] = "wrong_to_ee"
    elif kind is MotionKind.POSE_PATH:
        body["max_steps"] = 0
    elif kind is MotionKind.REVOLUTE_DOOR:
        body["door"]["target_angle_rad"] = True
    elif kind is MotionKind.JOINTS:
        body["joints"][next(iter(body["joints"]))] = True
    elif kind is MotionKind.NAVIGATION:
        body["pose"]["yaw"] = "not_numeric"
    elif kind is MotionKind.FLUID:
        body["renderer"] = "not_registered"
    elif kind is MotionKind.PHYSICAL_ATTACHMENT:
        del body["link"]
    else:
        body["solver_profile"] = ""

    with pytest.raises(ConfigurationError) as legacy:
        decode_motion_slot("node_entry", body, "$.node_entry.motion")
    node = {"kind": "motion", "robot": "robot", "motion": body}
    if kind is MotionKind.FLUID:
        node["capture_group"] = "arm"
    with pytest.raises(BlueprintCompileError) as caught:
        admit_blueprint(compile_blueprint(_graph(node)))
    assert caught.value.code == "MOTION_INVALID"
    assert caught.value.path == legacy.value.path
    assert caught.value.message == legacy.value.message


def test_pose_path_is_standalone_and_does_not_silently_replace_an_existing_pose_recipe():
    _original, authored = _action_case(ActionType.MOVE)
    authored["motions"]["move"] = deepcopy(MOTION_CASES["pose_path"])
    _assert_action_rejection(authored)


def test_move_explicitly_accepts_revolute_door():
    _original, authored = _action_case(ActionType.MOVE)
    authored["motions"]["move"] = deepcopy(MOTION_CASES["revolute_door"])
    assert isinstance(_legacy_action(authored), Ok)
    admit_blueprint(compile_blueprint(_graph({"kind": "action", "action": authored})))


@pytest.mark.parametrize("selector", [
    ["door", "object"], ["door", "joint"], ["contact", "geometry"],
    ["contact", "robot_frames", 0], ["secondary_ee", "name"],
])
def test_grouped_door_bindings_cannot_change_resources_or_contact_permissions(selector):
    _original, authored = _action_case(ActionType.MOVE)
    motion = deepcopy(MOTION_CASES["revolute_door"])
    from ..task.test_revolute_door_motion import secondary_document

    motion["secondary_ee"] = secondary_document()
    authored["motions"]["move"] = motion
    graph = _graph({"kind": "action", "action": authored, "bindings": [
        {"path": ["motions", "move", *selector], "type": "string", "value": "another"},
    ]})
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(graph)
    assert caught.value.code == "BINDING_AUTHORITY_CHANGE"


def test_grouped_door_numeric_goal_can_be_bound_and_revalidated():
    _original, authored = _action_case(ActionType.MOVE)
    authored["motions"]["move"] = deepcopy(MOTION_CASES["revolute_door"])
    graph = _graph({"kind": "action", "action": authored, "bindings": [
        {"path": ["motions", "move", "door", "target_angle_rad"], "type": "number", "value": -0.3},
    ]})
    compiled = compile_blueprint(graph)
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["node_entry"].config)
    config["action"]["motions"]["move"]["door"]["target_angle_rad"] = -0.3
    motion = admitted.for_node((), "node_entry", config)[0].unit.motion_list[0]
    assert isinstance(motion, RevoluteDoorMotion) and motion.door.target_angle_rad == -0.3
