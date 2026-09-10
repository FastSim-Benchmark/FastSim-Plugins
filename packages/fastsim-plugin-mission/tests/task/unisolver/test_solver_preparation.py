from __future__ import annotations

import pytest
from tests.task.unisolver.test_curobo_backend import (
    FakeV2MotionSolver,
    _large_native_world,
    robot_config,
    v2_motion_bindings,
)
from tests.task.unisolver.test_session import FakeArmBackend, FakeNavigationBackend, _registry

from fastsim_plugin_mission.task.unisolver import (
    Err,
    Ok,
    SolverRole,
    SolverSessionErrorCode,
    SolverSessionState,
    SolverSpec,
    UniSolverSession,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import CollisionPolicy, FrameId, RobotRootState
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


class PreparedArm(FakeArmBackend):
    def __init__(self, *, fail: bool = False) -> None:
        super().__init__()
        self.prepare_calls = 0
        self.fail = fail

    def prepare(self) -> None:
        self.prepare_calls += 1
        if self.fail:
            raise RuntimeError("GPU preparation failed")


@pytest.mark.parametrize("fail", [False, True])
def test_session_prepares_arm_before_becoming_ready(fail: bool) -> None:
    backend = PreparedArm(fail=fail)
    created = UniSolverSession.create(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        backend_registry=_registry(backend, FakeNavigationBackend()),
    )
    assert isinstance(created, Ok)
    session = created.value
    result = session.prepare()
    assert backend.prepare_calls == 1
    if fail:
        assert isinstance(result, Err)
        assert result.error.code is SolverSessionErrorCode.BACKEND_PREPARE_FAILED
        assert result.error.solver_key == "arm"
        assert session.state is SolverSessionState.CREATED
    else:
        assert result == Ok(None)
        assert session.prepare() == Ok(None)
        assert backend.prepare_calls == 1
    assert session.close() == Ok(None)
    assert backend.closed


def test_curobo_prepares_once_and_rejects_capacity_overflow_without_rebuilding(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    original_warmup = FakeV2MotionSolver.warmup

    def warmup_in_empty_world(self, **kwargs):
        assert self.worlds == []
        return original_warmup(self, **kwargs)

    monkeypatch.setattr(FakeV2MotionSolver, "warmup", warmup_in_empty_world)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", collision_cache={"obb": 4, "mesh": 1}),
        motion_bindings_loader=v2_motion_bindings,
    )
    try:
        backend.prepare()
        first = backend._motion
        assert first is not None and first.warmup_called
        assert first.worlds == []
        root = RobotRootState.identity("robot", FrameId.world())
        _, loaded = backend._ensure_motion(_large_native_world(1, mesh_count=1), root, CollisionPolicy())
        assert loaded is first and len(first.worlds) == 1
        backend.prepare()
        assert backend._motion is first and len(first.worlds) == 1
        with pytest.raises(ConfigurationError, match="prepared collision_cache capacity"):
            backend._ensure_motion(_large_native_world(2, mesh_count=2), root, CollisionPolicy())
        assert backend._motion is first and not first.destroy_called
    finally:
        backend.close()
    with pytest.raises(RuntimeError, match="closed"):
        backend.prepare()


def test_curobo_false_warmup_result_is_a_preparation_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(FakeV2MotionSolver, "warmup", lambda self, **kwargs: False)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=v2_motion_bindings,
    )
    with pytest.raises(ConfigurationError, match="warmup failed"):
        backend.prepare()
    assert backend._motion is None
    assert FakeV2MotionSolver.instances[-1].destroy_called
    assert not backend._motion_warmup_completed
    monkeypatch.setattr(FakeV2MotionSolver, "warmup", lambda self, **kwargs: True)
    backend.prepare()
    assert backend._motion_warmup_completed
    backend.close()
