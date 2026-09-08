"""The single boundary option survives authoring and cannot silently lose its solver."""

import pytest
from tests.motions.test_axis_hold import motion_document

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion


@pytest.mark.parametrize("kind", ["pose", "joints"])
@pytest.mark.parametrize("mode", ["none", "start", "end", "both"])
def test_boundary_option_round_trip(kind, mode):
    document = motion_document(kind)
    del document["hold_axis"]
    document["allow_boundary_collision"] = mode
    motion = decode_motion(document, "$")
    assert motion.allow_boundary_collision == mode
    assert decode_motion(encode_motion(motion), "$") == motion


@pytest.mark.parametrize("mode", [True, None, "all", [], 1])
def test_invalid_boundary_option_is_rejected(mode):
    document = motion_document()
    document["allow_boundary_collision"] = mode
    with pytest.raises(ConfigurationError):
        decode_motion(document, "$")


def test_boundary_option_requires_a_planner():
    document = motion_document()
    del document["hold_axis"]
    del document["solver_profile"]
    document["allow_boundary_collision"] = "end"
    with pytest.raises(ConfigurationError, match="solver_profile"):
        decode_motion(document, "$")
