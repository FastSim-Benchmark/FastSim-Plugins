"""FK reuses resident models before world alignment and respects shared ownership."""

from dataclasses import replace
from threading import Thread

import pytest
from tests.task.unisolver.test_session import BlockingArmBackend, _arm_context

from fastsim_plugin_mission.task.unisolver import (
    Capability,
    Err,
    FrameId,
    JointPlanRequest,
    JointState,
    Ok,
    Pose,
    SolverRole,
    SolverSessionErrorCode,
    SolverSpec,
    UniSolverSession,
)
from fastsim_plugin_mission.task.unisolver.arm import FkRequest, FkResult


class KinematicsBackend(BlockingArmBackend):
    descriptor = replace(BlockingArmBackend.descriptor, capabilities=frozenset({
        Capability.ARM_FK, Capability.ARM_MOTION_PLANNING,
    }))

    def solve_ik(self, request):
        raise AssertionError("alignment must not invoke IK")

    def solve_batch_ik(self, request):
        raise AssertionError("alignment must not invoke IK")

    def solve_fk(self, request):
        self.request = request
        pose = Pose(request.state.frame_id, (request.state.position[0], 0, 0), (1, 0, 0, 0))
        return FkResult(pose, dict.fromkeys(request.link_names, pose))


def session_for(backend):
    specs = tuple(SolverSpec(key, "fake_arm", SolverRole.ARM, "same", "robot") for key in ("a", "b"))
    return UniSolverSession(specs, dict.fromkeys(("a", "b"), backend))


def request():
    return FkRequest(JointState("robot", FrameId.world(), ("joint",), (0.3,)), ("base",))


def test_fk_before_context_and_shared_plan_exclusion():
    backend = KinematicsBackend()
    session = session_for(backend)
    fk = request()
    assert session.solve_fk("a", fk).error.code is SolverSessionErrorCode.NOT_PREPARED
    assert session.prepare() == Ok(None)
    result = session.solve_fk("b", fk)
    assert isinstance(result, Ok)
    assert result.value.link_poses["base"].position == (0.3, 0, 0)
    assert backend.request is fk
    assert session.apply_arm_context("a", _arm_context()) == Ok(None)
    thread = Thread(target=lambda: session.plan_to_joints("a", JointPlanRequest(fk.state, fk.state)))
    thread.start()
    try:
        assert backend.plan_started.wait(2)
        for key in ("a", "b"):
            assert isinstance(session.solve_fk(key, fk), Err)
    finally:
        backend.release_plan.set()
        thread.join(2)
        assert not thread.is_alive()
        assert session.close() == Ok(None)
    assert session.solve_fk("a", fk).error.code is SolverSessionErrorCode.CLOSED


@pytest.mark.parametrize("failure", ["unsupported", "type", "frame", "exception", "request"])
def test_fk_rejects_missing_capability_and_invalid_results(failure):
    backend = KinematicsBackend()
    if failure == "unsupported":
        backend.descriptor = BlockingArmBackend.descriptor
    elif failure == "type":
        backend.solve_fk = lambda _: "not FK"
    elif failure == "frame":
        backend.solve_fk = lambda _: FkResult(Pose(FrameId("wrong"), (0, 0, 0), (1, 0, 0, 0)))
    elif failure == "exception":
        def fail(_):
            raise ValueError("unknown link")
        backend.solve_fk = fail
    session = session_for(backend)
    assert session.prepare() == Ok(None)
    try:
        result = session.solve_fk("a", object() if failure == "request" else request())
        assert isinstance(result, Err)
        assert result.error.code is {
            "unsupported": SolverSessionErrorCode.UNSUPPORTED_CAPABILITY,
            "type": SolverSessionErrorCode.INVALID_BACKEND,
            "frame": SolverSessionErrorCode.INVALID_BACKEND,
            "exception": SolverSessionErrorCode.BACKEND_FAILURE,
            "request": SolverSessionErrorCode.INVALID_SPEC,
        }[failure]
    finally:
        session.close()
