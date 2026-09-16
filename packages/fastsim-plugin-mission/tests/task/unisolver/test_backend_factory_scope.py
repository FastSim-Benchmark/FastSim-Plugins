from __future__ import annotations

import ast
from pathlib import Path

import pytest
from tests.task.unisolver.test_curobo_backend import robot_config, v2_motion_bindings
from tests.task.unisolver.test_session import FakeArmBackend

from fastsim_plugin_mission.task.unisolver import Err, Ok, SolverRole, SolverSpec, UniSolverSession
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo import factory as curobo_factory
from fastsim_plugin_mission.task.unisolver.core import BackendRegistry, registry
from fastsim_plugin_mission.task.unisolver.core.errors import BackendCreationError


def test_session_uses_registered_scope_and_closes_prior_backends_on_creation_failure() -> None:
    backends = []
    keys = []

    def create(config, robot_key):
        keys.append(robot_key)
        if config == "fail":
            raise RuntimeError("cannot bind shared resources")
        backend = FakeArmBackend()
        backends.append(backend)
        return backend

    custom = BackendRegistry()
    custom._entry_points_loaded = True
    custom.register("fake_arm", lambda config: pytest.fail("session must use its scoped factory"),
                    scoped_factory=lambda: create)
    result = UniSolverSession.create((
        SolverSpec("first", "fake_arm", SolverRole.ARM, None, robot_key="robot"),
        SolverSpec("second", "fake_arm", SolverRole.ARM, "fail", robot_key="other"),
    ), backend_registry=custom)
    assert isinstance(result, Err)
    assert "cannot bind shared resources" in result.error.message
    assert keys == ["robot", "other"]
    assert len(backends) == 1 and backends[0].closed


def test_curobo_workspaces_share_only_within_one_robot_and_session(monkeypatch) -> None:
    backends = []

    def create(config):
        backend = CuroboBackend(config, motion_bindings_loader=v2_motion_bindings)
        backends.append(backend)
        return backend

    monkeypatch.setattr(curobo_factory, "CuroboBackend", create)
    config = CuroboConfig(robot_config=robot_config(), device="cpu")
    specs = tuple(SolverSpec(key, "curobo", SolverRole.ARM, config, robot_key=robot)
                  for key, robot in (("first", "robot"), ("second", "robot"), ("other", "other"), ("alone", None)))
    first = UniSolverSession.create(specs)
    second = UniSolverSession.create(specs[:1])
    assert isinstance(first, Ok) and isinstance(second, Ok)
    try:
        assert first.value._backends["first"] is first.value._backends["second"]
        assert backends[0]._workspace is not None
        assert len(backends) == 4
        assert backends[1]._workspace is not backends[0]._workspace
        assert backends[2]._workspace is None
        assert backends[3]._workspace is not backends[0]._workspace
        assert first.value.prepare() == second.value.prepare() == Ok(None)
        planners = tuple(backend._motion for backend in backends)
        for backend in backends * 2:
            backend.prepare()
        assert tuple(backend._motion for backend in backends) == planners
        assert planners[0] is not planners[1]
    finally:
        assert first.value.close() == second.value.close() == Ok(None)
    assert all(backend._closed for backend in backends)


@pytest.mark.parametrize("cleanup_fails", [False, True])
def test_curobo_factory_cleans_up_if_workspace_binding_fails(monkeypatch, cleanup_fails) -> None:
    closed = []

    class FailingBackend:
        def __init__(self, config):
            pass

        def bind_workspace(self, workspace):
            raise RuntimeError("workspace binding failed")

        def close(self):
            closed.append(self)
            if cleanup_fails:
                raise RuntimeError("cleanup failed too")

    monkeypatch.setattr(curobo_factory, "CuroboBackend", FailingBackend)
    result = registry.create_scope().create("curobo", None, robot_key="robot")
    assert isinstance(result, Err) and isinstance(result.error, BackendCreationError)
    assert "workspace binding failed" in str(result.error)
    assert ("cleanup failed too" in str(result.error)) is cleanup_fails
    assert len(closed) == 1


def test_session_does_not_construct_backend_specific_workspaces() -> None:
    from fastsim_plugin_mission.task.unisolver import session

    tree = ast.parse(Path(session.__file__).read_text(encoding="utf-8"))
    create = next(method for cls in tree.body if isinstance(cls, ast.ClassDef) and cls.name == "UniSolverSession"
                  for method in cls.body if isinstance(method, ast.FunctionDef) and method.name == "create")
    assert not any(isinstance(node, (ast.Import, ast.ImportFrom)) for node in ast.walk(create))
    assert not any(isinstance(node, ast.Name) and node.id in {"CuroboBackend", "CuroboWorkspace"}
                   for node in ast.walk(create))
