"""Physical base observations locate the complete model root through resident FK."""

import math
from types import SimpleNamespace as NS

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.unisolver import (
    Err,
    FrameId,
    JointState,
    Ok,
    Pose,
    SolverSessionError,
    SolverSessionErrorCode,
    Transform,
)
from fastsim_plugin_mission.task.unisolver.arm import FkResult


def setup_alignment():
    state = JointState("robot", FrameId.world(), ("x", "y", "yaw"), (0.7, -0.2, 0.6), revision=12)
    model_reference = Transform((0.7, -0.2, 0.1), (math.cos(0.3), 0, 0, math.sin(0.3)))
    root = Pose(state.frame_id, (2, -3, 0.4), (math.cos(0.5), 0, 0, math.sin(0.5)))
    measured = root.compose(model_reference)
    w, x, y, z = measured.quaternion
    planning = NS(
        scene_catalog=NS(links=(NS(entity_id="robot", authored_name="mobile_base", link_id="base-id"),)),
        scene_state=NS(sequence=12,
                       entity_states=(NS(entity_id="robot", pose=NS(frame_id="world")),),
                       link_states=(NS(link_id="base-id", pose=NS(
                           frame_id="world", xyz_m=measured.position, quat_xyzw=(x, y, z, w),
                       )),)),
    )
    local = Pose(state.frame_id, model_reference.position, model_reference.quaternion)

    def fk(key, request):
        assert key == "lula" and request.state is state
        assert request.link_names == ("mobile_base",)
        assert request.robot_root.pose.transform == Transform()
        return Ok(FkResult(local, {"mobile_base": local}))

    return planning, state, root, NS(solve_fk=fk)


def test_lula_root_removes_nonzero_base_coordinates_in_rotated_world():
    planning, state, expected, session = setup_alignment()
    actual = MissionPlugin._aligned_lula_robot_root(
        session, "lula", planning, NS(entity_id="robot"), state, "mobile_base",
    )
    assert actual.pose.position == pytest.approx(expected.position)
    assert actual.pose.quaternion == pytest.approx(expected.quaternion)
    assert actual.robot_id == state.robot_id and actual.revision == state.revision


@pytest.mark.parametrize("failure", ["missing_link", "duplicate_link", "missing_fk", "fk_error"])
def test_lula_alignment_rejects_missing_or_ambiguous_evidence(failure):
    planning, state, _, session = setup_alignment()
    if failure == "missing_link":
        planning.scene_catalog.links = ()
    elif failure == "duplicate_link":
        planning.scene_catalog.links *= 2
    elif failure == "missing_fk":
        session.solve_fk = lambda *_: Ok(FkResult(Pose(state.frame_id, (0, 0, 0), (1, 0, 0, 0))))
    else:
        session.solve_fk = lambda *_: Err(SolverSessionError(SolverSessionErrorCode.BACKEND_FAILURE, "bad FK"))
    with pytest.raises(PluginContractError, match="Lula"):
        MissionPlugin._aligned_lula_robot_root(session, "lula", planning, NS(entity_id="robot"), state, "mobile_base")
