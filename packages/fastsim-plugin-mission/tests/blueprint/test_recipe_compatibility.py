"""Custom Actions preserve every Motion codec, candidate and resource boundary."""
from copy import deepcopy

import pytest

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, thaw_value
from fastsim_plugin_mission.task.motions import (
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MotionKind,
    MultiPoseMotion,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
    RevoluteDoorMotion,
)
from fastsim_plugin_mission.task.motions.codec import decode_motion_slot, encode_motion_slot

from ..config.test_fill_schema import _configured_fluid_motion, _overlay_fluid_motion
from ..motions.test_models_and_codec import complete_document
from ..task.test_revolute_door_motion import document as door_document


def graph(body, **node_fields):
    return {
        "schema": "mission-blueprint/3",
        "name": "custom",
        "entry": "run",
        "run": {
            "kind": "action",
            "action": {"type": "custom", "robot": "robot", "motions": [{"name": "step", **body}]},
            **node_fields,
        },
    }

def _motion_cases():
    motions = {
        MotionKind(body["kind"]): deepcopy(body)
        for action in complete_document()["actions"]
        for body in action["motions"].values()
    }
    path = door_document()
    del path["name"]
    motions[MotionKind.REVOLUTE_DOOR] = path
    motions[MotionKind.FLUID] = _configured_fluid_motion()
    target = deepcopy(motions[MotionKind.POSE]["target"])
    target["pose"]["data"] = target["pose"]["data"][:1]
    motions[MotionKind.MULTI_POSE] = {
        "kind": "multi_pose", "robot": "robot", "solver_profile": "default",
        "targets": {"left_ee": deepcopy(target), "right_ee": deepcopy(target)},
    }
    from ..task.test_posture_motion import document as posture_document
    posture = posture_document()
    del posture["name"]
    cases = {kind.value: body for kind, body in motions.items()}
    cases["joint_goalset"] = posture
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
    MotionKind.MULTI_POSE: MultiPoseMotion,
    MotionKind.REVOLUTE_DOOR: RevoluteDoorMotion,
    MotionKind.JOINTS: JointMotion,
    MotionKind.NAVIGATION: NavigationMotion,
    MotionKind.FLUID: FluidMotion,
    MotionKind.PHYSICAL_ATTACHMENT: PhysicalAttachmentMotion,
    MotionKind.CUROBO_ATTACHMENT: CuroboAttachmentMotion,
}

@pytest.mark.parametrize("case", tuple(MOTION_CASES))
def test_every_motion_roundtrips_through_custom_action_admission(case):
    body = deepcopy(MOTION_CASES[case])
    expected = decode_motion_slot("step", body, "$")
    compiled = compile_blueprint(graph(body))
    admitted = admit_blueprint(compiled)
    actual = admitted.entries[0].unit.motion_list[0]
    assert actual == expected
    assert encode_motion_slot(actual) == encode_motion_slot(expected)
    assert isinstance(actual, MOTION_TYPES[actual.kind])
    assert compile_blueprint(thaw_value(compiled.document)).digest == compiled.digest


@pytest.mark.parametrize("case", tuple(MOTION_CASES))
def test_standalone_motion_execution_is_still_rejected(case):
    document = graph(MOTION_CASES[case])
    document["run"] = {"kind": "motion", "robot": "robot", "motion": MOTION_CASES[case]}
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(document)
    assert caught.value.code == "ACTION_REQUIRED"


@pytest.mark.parametrize("kind", tuple(MotionKind))
def test_custom_does_not_bypass_motion_parameter_validation(kind):
    body = deepcopy(MOTION_CASES[kind.value])
    body["unrecognized_parameter"] = True
    with pytest.raises(BlueprintCompileError, match="unknown field"):
        compile_blueprint(graph(body))


@pytest.mark.parametrize("selector", [
    ["door", "object"], ["door", "joint"], ["contact", "geometry"],
    ["contact", "robot_frames", 0], ["secondary_ee", "target", "name"],
])
def test_custom_door_bindings_cannot_change_resources_or_contact_permissions(selector):
    from ..task.test_revolute_door_motion import secondary_document

    body = deepcopy(MOTION_CASES["revolute_door"])
    body["secondary_ee"] = secondary_document()
    document = graph(body, bindings=[{"path": ["motions", 0, *selector], "type": "string", "value": "another"}])
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(document)
    assert caught.value.code == "BINDING_AUTHORITY_CHANGE"


def test_custom_door_numeric_goal_can_be_bound_and_revalidated():
    document = graph(MOTION_CASES["revolute_door"], bindings=[{
        "path": ["motions", 0, "door", "target_angle_rad"], "type": "number", "value": -0.3,
    }])
    compiled = compile_blueprint(document)
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["run"].config)
    config["action"]["motions"][0]["door"]["target_angle_rad"] = -0.3
    motion = admitted.for_node((), "run", config)[0].unit.motion_list[0]
    assert isinstance(motion, RevoluteDoorMotion) and motion.door.target_angle_rad == -0.3
