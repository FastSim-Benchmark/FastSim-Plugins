from __future__ import annotations

from threading import Thread

import pytest
from tests.task.unisolver.test_session import BlockingArmBackend, FakeArmBackend, _arm_context

from fastsim_plugin_mission.task.unisolver import (
    Err,
    Ok,
    SolverRole,
    SolverSessionErrorCode,
    SolverSpec,
    UniSolverSession,
)
from fastsim_plugin_mission.task.unisolver.arm import JointPlanRequest
from fastsim_plugin_mission.task.unisolver.core import BackendRegistry, FrameId, JointState


class ProfileBackend(BlockingArmBackend):
    def __init__(self, configs):
        super().__init__()
        self.config = configs[0]
        self.prepared = self.close_count = 0
        self.joint_names = ("joint",)

    def activate_profile(self, config):
        self.config = config
        self.arm_planning_context = None

    def prepare(self):
        self.prepared += 1

    def close(self):
        self.close_count += 1
        super().close()


def session_for(backend):
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    registry.register("fake_arm", lambda config: backend, profile_factory=lambda configs: backend)
    result = UniSolverSession.create(tuple(
        SolverSpec(key, "fake_arm", SolverRole.ARM, key, robot_key="robot") for key in ("slow", "fast")
    ), backend_registry=registry)
    assert isinstance(result, Ok)
    assert result.value.prepare() == Ok(None)
    return result.value


def test_profile_switch_reuses_one_instance_and_requires_fresh_context():
    backend = ProfileBackend(("slow", "fast"))
    session = session_for(backend)
    try:
        assert session._backends["slow"] is session._backends["fast"]
        assert backend.prepared == 1
        assert session.apply_arm_context("slow", _arm_context()) == Ok(None)
        assert session.arm_joint_names("fast") == Ok(("joint",))
        assert backend.config == "fast"
        state = JointState("robot", FrameId.world(), ("joint",), (0.0,))
        outcome = session.plan_to_joints("slow", JointPlanRequest(state, state))
        assert isinstance(outcome, Err) and outcome.error.code is SolverSessionErrorCode.CONTEXT_REQUIRED
        assert backend.config == "slow"
        assert backend.plan_calls == []
    finally:
        assert session.close() == session.close() == Ok(None)
    assert backend.close_count == 1


def test_shared_instance_rejects_switch_while_another_profile_is_solving():
    backend = ProfileBackend(("slow", "fast"))
    session = session_for(backend)
    state = JointState("robot", FrameId.world(), ("joint",), (0.0,))
    assert session.apply_arm_context("slow", _arm_context()) == Ok(None)
    outcomes = []
    thread = Thread(target=lambda: outcomes.append(session.plan_to_joints("slow", JointPlanRequest(state, state))))
    thread.start()
    try:
        assert backend.plan_started.wait(2)
        outcome = session.arm_joint_names("fast")
        assert isinstance(outcome, Err) and "shared solver" in outcome.error.message
        assert backend.config == "slow"
    finally:
        backend.release_plan.set()
        thread.join(2)
        assert not thread.is_alive()
        assert session.close() == Ok(None)
    assert isinstance(outcomes[0], Ok)


def test_backend_without_profile_contract_rejects_distinct_configs_before_allocation():
    created = []
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    registry.register("fake_arm", lambda config: created.append(FakeArmBackend()) or created[-1])
    result = UniSolverSession.create((
        SolverSpec("a", "fake_arm", SolverRole.ARM, 1, robot_key="robot"),
        SolverSpec("b", "fake_arm", SolverRole.ARM, 2, robot_key="robot"),
    ), backend_registry=registry)
    assert isinstance(result, Err)
    assert "cannot switch profiles" in result.error.message
    assert created == []


def test_unnamed_robot_scope_also_allocates_once():
    created = []
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    registry.register("fake_arm", lambda config: created.append(FakeArmBackend()) or created[-1])
    result = UniSolverSession.create(tuple(
        SolverSpec(key, "fake_arm", SolverRole.ARM, 1) for key in ("a", "b")
    ), backend_registry=registry)
    assert isinstance(result, Ok)
    assert len(created) == 1
    assert result.value._backends["a"] is result.value._backends["b"]
    assert result.value.close() == Ok(None)


def test_direct_constructor_cannot_bypass_instance_ownership():
    specs = tuple(SolverSpec(key, "fake_arm", SolverRole.ARM, 1) for key in ("a", "b"))
    with pytest.raises(ValueError, match="exactly one solver instance"):
        UniSolverSession(specs, {key: FakeArmBackend() for key in ("a", "b")})


def test_failed_switch_invalidates_all_aliases():
    class FailingProfileBackend(ProfileBackend):
        def activate_profile(self, config):
            super().activate_profile(config)
            raise ValueError("injected partial update")

    backend = FailingProfileBackend(("slow", "fast"))
    session = session_for(backend)
    try:
        assert session.apply_arm_context("slow", _arm_context()) == Ok(None)
        result = session.arm_joint_names("fast")
        assert isinstance(result, Err) and "partial update" in result.error.message
        result = session.arm_joint_names("slow")
        assert isinstance(result, Err) and "invalidated" in result.error.message
        assert session._arm_context_keys == set()
    finally:
        assert session.close() == Ok(None)
    assert backend.close_count == 1
