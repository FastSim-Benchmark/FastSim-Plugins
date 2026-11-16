"""Explicit QP separation has no implicit collision-policy relaxation."""

from dataclasses import FrozenInstanceError, replace

import pytest

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import ContactExit, ContactExitContact, decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.contact_exit_config import MAX_CONTACT_PENETRATION_M


def document():
    return {
        "name": "leave_button", "kind": "pose", "robot": "g2", "ee": "left_gripper_center",
        "solver_profile": "contact_qp", "contact_exit": {
            "object": "microwave", "geometry": "Microwave003_Body",
            "robot_frames": ["op3_e_link16", "op3_e_link26"]},
        "target": {"name": "world_to_left_gripper_center", "pose": {
            "source": "inline", "frame": "object_link", "object": "microwave", "link": "Button1",
            "data": [{"name": "separated", "position": [0., -.06, 0.], "quaternion": [1., 0., 0., 0.]}]},
            "trans": []}}


@pytest.mark.parametrize('count', [0, 1, 2, 3])
def test_explicit_bounded_measured_replans_roundtrip(count):
    raw = document()
    raw['contact_exit']['max_measured_replans'] = count
    motion = decode_motion(raw, '$')
    assert motion.contact_exit.max_measured_replans == count
    encoded = encode_motion(motion)
    assert ('max_measured_replans' in encoded['contact_exit']) == bool(count)
    assert decode_motion(encoded, '$') == motion


@pytest.mark.parametrize('count', [-1, 4, True, False, 1., None, '1'])
def test_measured_replans_requires_bounded_integer(count):
    raw = document()
    raw['contact_exit']['max_measured_replans'] = count
    with pytest.raises(ConfigurationError, match='max_measured_replans'):
        decode_motion(raw, '$')


def test_contact_identity_roundtrip_and_no_implicit_boundary_override():
    raw = document()
    motion = decode_motion(raw, "$")
    assert motion.contact_exit == ContactExit("microwave", "Microwave003_Body", ("op3_e_link16", "op3_e_link26"))
    assert motion.allow_boundary_collision == "none" and not motion.withdrawal
    assert decode_motion(encode_motion(motion), "$") == motion
    raw["contact_exit"]["robot_frames"].append("unrelated")
    assert motion.contact_exit.robot_frames == ("op3_e_link16", "op3_e_link26")
    with pytest.raises(FrozenInstanceError):
        motion.contact_exit.geometry = "other"


def test_legacy_pose_keeps_contact_exit_disabled_and_omitted():
    raw = document()
    del raw["contact_exit"]
    motion = decode_motion(raw, "$")
    assert motion.contact_exit is None
    assert "contact_exit" not in encode_motion(motion)


@pytest.mark.parametrize("frames", [[], "finger", [""], [" finger"], ["a", "a"], [1], [True]])
def test_nonexact_or_empty_robot_frame_selection_refused(frames):
    raw = document()
    raw["contact_exit"]["robot_frames"] = frames
    with pytest.raises(ConfigurationError):
        decode_motion(raw, "$")


@pytest.mark.parametrize("field,value", [("object", ""), ("geometry", ""), ("geometry", " body"),
                                         ("object", None), ("geometry", True)])
def test_contact_requires_exact_object_and_geometry(field, value):
    raw = document()
    raw["contact_exit"][field] = value
    with pytest.raises(ConfigurationError):
        decode_motion(raw, "$")


@pytest.mark.parametrize("field", ["max_initial_penetration", "disabled_collision_ids", "collision_tolerance"])
def test_no_authored_escape_from_two_millimetre_contact_budget(field):
    assert MAX_CONTACT_PENETRATION_M == .002
    raw = document()
    raw["contact_exit"][field] = .008
    with pytest.raises(ConfigurationError, match="unknown field"):
        decode_motion(raw, "$")


@pytest.mark.parametrize("change", [
    {"solver_profile": None}, {"withdrawal": True}, {"allow_boundary_collision": "start"},
    {"allow_boundary_collision": "end"}, {"allow_boundary_collision": "both"},
    {"stationary_contact_links": ("other_finger",)}, {"grasp_object": "microwave"},
])
def test_incompatible_motion_policies_refused(change):
    motion = decode_motion(document(), "$")
    with pytest.raises(ValueError, match="contact_exit"):
        replace(motion, **change)


def test_target_cannot_be_silently_bound_to_another_object():
    raw = document()
    raw["target"]["pose"]["object"] = "another_appliance"
    with pytest.raises(ConfigurationError, match="contact_exit target"):
        decode_motion(raw, "$")


@pytest.mark.parametrize("kind", ["joints", "navigation"])
def test_contact_exit_cannot_be_accepted_as_another_motion_kind(kind):
    raw = document()
    raw["kind"] = kind
    with pytest.raises(ConfigurationError):
        decode_motion(raw, "$")


def test_additional_contacts_roundtrip_owns_immutable_per_geometry_frames():
    raw = document()
    raw['contact_exit']['additional_contacts'] = [
        {'geometry': 'Button1', 'robot_frames': ['finger_tip']},
        {'geometry': 'Handle', 'robot_frames': ['finger_side']},
    ]
    motion = decode_motion(raw, '$')
    assert motion.contact_exit.additional_contacts == (
        ContactExitContact('Button1', ('finger_tip',)), ContactExitContact('Handle', ('finger_side',)))
    assert len(motion.contact_exit.contacts) == 3
    assert encode_motion(motion)['contact_exit'] == raw['contact_exit']
    assert decode_motion(encode_motion(motion), '$') == motion
    raw['contact_exit']['additional_contacts'][0]['robot_frames'].append('not-declared')
    assert motion.contact_exit.additional_contacts[0].robot_frames == ('finger_tip',)


def test_empty_additional_contacts_preserves_original_encoding():
    raw = document()
    original = decode_motion(raw, '$')
    raw['contact_exit']['additional_contacts'] = []
    assert decode_motion(raw, '$') == original
    assert 'additional_contacts' not in encode_motion(original)['contact_exit']


@pytest.mark.parametrize('extra', [
    None, True, 'Body', [{}], [{'geometry': 'Body'}],
    [{'geometry': 'Body', 'robot_frames': []}],
    [{'geometry': 'Body', 'robot_frames': [' finger']}],
    [{'geometry': 'Body', 'robot_frames': ['a', 'a']}],
    [{'geometry': 'Body', 'robot_frames': ['a'], 'object': 'another-object'}],
    [{'geometry': 'Microwave003_Body', 'robot_frames': ['another-finger']}],
    [{'geometry': 'Body', 'robot_frames': ['a']}, {'geometry': 'Body', 'robot_frames': ['b']}],
])
def test_invalid_or_duplicate_additional_contacts_refused(extra):
    raw = document()
    raw['contact_exit']['additional_contacts'] = extra
    with pytest.raises(ConfigurationError):
        decode_motion(raw, '$')


@pytest.mark.parametrize('extra', [[], ({'geometry': 'Body', 'robot_frames': ('a',)},)])
def test_direct_construction_rejects_mutable_or_untyped_additional_contacts(extra):
    with pytest.raises(ValueError, match='additional_contacts'):
        ContactExit('microwave', 'Button', ('a',), additional_contacts=extra)
