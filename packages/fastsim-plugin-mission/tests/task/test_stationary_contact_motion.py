"""Stationary holding contacts are explicit and do not alter legacy motions."""

from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion
from fastsim_plugin_mission.task.unisolver.core.collision_world import CollisionPolicy


def document():
    return {"name": "insert", "kind": "pose", "robot": "robot", "ee": "right",
            "solver_profile": "curobo", "target": {
                "name": "world_to_seat", "pose": {"source": "inline", "frame": "object",
                    "object": "phone", "data": [{"name": "seat", "position": [0, 0, 0],
                                                   "quaternion": [1, 0, 0, 0]}]}, "trans": []}}


def test_explicit_contact_roundtrip_and_legacy_default():
    legacy = decode_motion(document(), "$")
    assert "stationary_contact_links" not in encode_motion(legacy)
    current = decode_motion({**document(), "stationary_contact_links": ["left_finger"]}, "$")
    assert current.stationary_contact_links == ("left_finger",)
    assert decode_motion(encode_motion(current), "$") == current


@pytest.mark.parametrize("links", ["finger", [""], [" a"], ["a", "a"], [1]])
def test_malformed_contact_names_reject(links):
    with pytest.raises(ValueError):
        decode_motion({**document(), "stationary_contact_links": links}, "$")


def test_contact_requires_solver_and_no_terminal_or_withdrawal_override():
    motion = decode_motion({**document(), "stationary_contact_links": ["left"]}, "$")
    with pytest.raises(ValueError, match="stationary_contact_links"):
        replace(motion, solver_profile=None)
    for mode in ['end', 'both']:
        with pytest.raises(ValueError, match="stationary_contact_links"):
            replace(motion, allow_boundary_collision=mode)
    with pytest.raises(ValueError, match="stationary_contact_links"):
        replace(motion, withdrawal=True)


def test_holding_contact_and_start_departure_roundtrip():
    motion = decode_motion({**document(), 'stationary_contact_links': ['left'],
                            'allow_boundary_collision': 'start'}, '$')
    assert motion.allow_boundary_collision == 'start'
    assert motion.stationary_contact_links == ('left',)
    assert decode_motion(encode_motion(motion), '$') == motion


def test_collision_policy_validates_names_without_disabling_objects():
    policy = CollisionPolicy(stationary_contact_links=("left",))
    assert policy.disabled_collision_ids == frozenset()
    with pytest.raises(ValueError, match="stationary_contact_links"):
        CollisionPolicy(stationary_contact_links=("left", "left"))
