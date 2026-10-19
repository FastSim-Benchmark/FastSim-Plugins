"""Action completion includes its explicitly collision-planned withdrawal."""
from copy import deepcopy
from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.actions.definitions import get_action_definition, validate_action
from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.models import CuroboAttachmentMotion, JointMotion, PoseMotion


def withdrawal():
    return {"type": "retreat", "solver_profile": "curobo", "ee": "right",
            "directions": [[0, 0, -1], [0, 1, -1]],
            "distance": {"minimum": .15, "maximum": .25, "count": 3},
            "payload": "unchanged"}


def action(kind="move_to_joint_state"):
    if kind == "move_to_joint_state":
        return {"type": kind, "robot": "g2", "joints": {"finger": .1}, "withdrawal": withdrawal()}
    return {"type": kind, "robot": "g2", "solver_profile": "curobo", "ee": "right",
            "pose": {"name": "world_to_grasp", "pose": {"source": "inline", "frame": "object",
                     "object": "cup", "data": [{"name": "grasp", "position": [0, 0, 0],
                                                 "quaternion": [1, 0, 0, 0]}]}, "trans": []},
            "gripper": {"open": {"finger": 0}, "close": {"finger": .1}},
            "withdrawal": {**withdrawal(), "payload": {
                "operation": "attach" if kind == "pick" else "detach", "object": "cup"}}}


def compile_(raw):
    result = compile_action(raw, name="work", path="$")
    validate_action(result)
    definition = get_action_definition(result.type)
    slots = dict(definition.authored_slots(result, path="$"))
    assert definition.compile_slots(slots, path="$") == result.motion_list
    return result


@pytest.mark.parametrize("kind", ["pick", "place"])
def test_payload_change_precedes_live_relative_withdrawal(kind):
    compiled = compile_(action(kind))
    assert [m.name for m in compiled.motion_list] == [
        "grasp" if kind == "pick" else "place", "close" if kind == "pick" else "open",
        "withdrawal_payload", "withdrawal"]
    effect, retreat = compiled.motion_list[-2:]
    assert isinstance(effect, CuroboAttachmentMotion)
    assert effect.operation.value == ("attach" if kind == "pick" else "detach")
    assert effect.object == "cup" and effect.solver_profile == retreat.solver_profile
    assert isinstance(retreat, PoseMotion) and retreat.withdrawal
    assert retreat.grasp_object is None and retreat.allow_boundary_collision == "none"
    assert retreat.target.pose.frame.value == "ee" and len(retreat.target.pose.data) == 6
    for motion in compiled.motion_list:
        assert decode_motion(encode_motion(motion), "$") == motion


def test_existing_action_defaults_unchanged_and_joint_exit_can_use_bridge():
    raw = action()
    old = deepcopy(raw)
    del old["withdrawal"]
    assert compile_(old).motion_list == compile_(raw).motion_list[:1]
    raw["withdrawal"] = {"type": "move_to_joint_state", "solver_profile": "curobo",
                         "payload": "unchanged", "joints": {"base": -.22},
                         "transition": {"via": [{"base": -.1}], "try_direct": False}}
    exit_motion = compile_(raw).motion_list[-1]
    assert isinstance(exit_motion, JointMotion) and exit_motion.withdrawal
    assert exit_motion.transition is not None
    assert decode_motion(encode_motion(exit_motion), "$") == exit_motion


@pytest.mark.parametrize("field,value", [
    ("type", "navigate"), ("robot", "other"), ("withdrawal", {}),
    ("allow_boundary_collision", "start"), ("allow_boundary_collision", "end"),
    ("allow_boundary_collision", "both"), ("directions", [[0, 0, 0]]),
    ("distance", {"minimum": .1, "maximum": .3, "count": 257}),
    ("payload", {}), ("payload", {"operation": "attach", "object": "cup", "ignore": True}),
])
def test_unsafe_or_ambiguous_exit_rejected(field, value):
    raw = action()
    raw["withdrawal"][field] = value
    with pytest.raises(ValueError):
        compile_(raw)


@pytest.mark.parametrize("kind", ["pick", "place"])
@pytest.mark.parametrize("payload", ["unchanged", {"operation": "attach", "object": "other"}])
def test_pick_place_cannot_silently_omit_or_invert_payload_update(kind, payload):
    raw = action(kind)
    raw["withdrawal"]["payload"] = payload
    with pytest.raises(ValueError):
        compile_(raw)


@pytest.mark.parametrize("change", [
    {"solver_profile": None}, {"allow_boundary_collision": "both"}, {"withdrawal": "yes"},
])
def test_withdrawal_guard_survives_dto_and_codec(change):
    motion = compile_(action()).motion_list[-1]
    with pytest.raises((ValueError, TypeError)):
        replace(motion, **change)
    with pytest.raises((ValueError, TypeError)):
        decode_motion({**encode_motion(motion), **change}, "$")


def test_only_explicit_load_contact_can_depart_at_start():
    raw = action()
    raw["withdrawal"] = {"type": "move_to_joint_state", "solver_profile": "curobo",
                         "payload": "unchanged", "joints": {"arm": .2},
                         "allow_boundary_collision": "start", "contact_scope": "attached_object",
                         "max_initial_penetration": .002}
    motion = compile_(raw).motion_list[-1]
    assert motion.withdrawal and motion.requires_goalset_planning
    assert motion.contact_scope == "attached_object" and motion.max_initial_penetration == .002
    with pytest.raises(ValueError):
        replace(motion, contact_scope="robot")
    with pytest.raises(ValueError):
        replace(motion, allow_boundary_collision="both")


def test_serialized_suffix_cannot_lose_collision_guard_or_payload_profile():
    compiled = compile_(action("pick"))
    definition = get_action_definition(compiled.type)
    slots = dict(definition.authored_slots(compiled, path="$"))
    with pytest.raises(ValueError, match="collision-planned"):
        definition.compile_slots({**slots, "withdrawal": replace(slots["withdrawal"], withdrawal=False)}, path="$")
    with pytest.raises(ValueError, match="same robot and solver"):
        definition.compile_slots({**slots, "withdrawal_payload": replace(
            slots["withdrawal_payload"], solver_profile="other")}, path="$")
    with pytest.raises(ValueError, match="requires a withdrawal"):
        definition.compile_slots({k: v for k, v in slots.items() if k != "withdrawal"}, path="$")


def test_admitted_pick_cannot_drop_payload_suffix():
    compiled = compile_(action("pick"))
    with pytest.raises(ValueError, match="requires payload attach"):
        validate_action(replace(compiled, motion_list=tuple(
            m for m in compiled.motion_list if m.name != "withdrawal_payload")))


def test_withdrawal_cannot_reuse_grasp_only_collision_binding():
    grasp = compile_(action("pick")).motion_list[0]
    with pytest.raises(ValueError, match="grasp object"):
        replace(grasp, withdrawal=True)
