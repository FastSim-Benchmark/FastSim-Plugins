import pytest

from fastsim_plugin_mission.task.unisolver.core import (
    BackendCreationError,
    BackendDiscoveryError,
    BackendRegistry,
    DuplicateBackendError,
    Err,
    InvalidBackendRegistrationError,
    Ok,
    UnknownBackendError,
    registry,
)


def test_product_registry_contains_builtins_without_self_entry_points() -> None:
    assert set(registry._factories) == {"curobo", "fastsim_navigation", "lula", "wholebody_qp"}


def test_registry_creates_explicit_backend_without_importing_others() -> None:
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    match registry.register("fake", lambda config: ("backend", config)):
        case Ok(None):
            pass
        case Err(error):
            raise AssertionError(f"unexpected registration error: {error}")

    match registry.create("FAKE", {"value": 1}):
        case Ok(value):
            assert value == ("backend", {"value": 1})
        case Err(error):
            raise AssertionError(f"unexpected creation error: {error}")

    assert registry.available() == Ok(("fake",))


def test_registry_returns_typed_errors_for_expected_failures() -> None:
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    assert registry.register("fake", object) == Ok(None)

    match registry.register("fake", object):
        case Err(DuplicateBackendError()):
            pass
        case result:
            raise AssertionError(f"unexpected duplicate result: {result}")

    match registry.create("missing", None):
        case Err(UnknownBackendError()):
            pass
        case result:
            raise AssertionError(f"unexpected missing-backend result: {result}")


def test_registry_converts_factory_exceptions_at_the_boundary() -> None:
    registry = BackendRegistry()
    registry._entry_points_loaded = True

    def failing_factory(_config):
        raise RuntimeError("factory exploded")

    assert registry.register("broken", failing_factory) == Ok(None)
    match registry.create("broken", None):
        case Err(BackendCreationError() as error):
            assert "factory exploded" in str(error)
        case result:
            raise AssertionError(f"unexpected factory result: {result}")


def test_registry_preserves_discovery_failure_as_a_typed_result(monkeypatch) -> None:
    import importlib

    registry_module = importlib.import_module("fastsim_plugin_mission.task.unisolver.core.registry")
    registry = BackendRegistry()

    def fail_discovery(*, group):
        assert group == "fastsim_plugin_mission.task.unisolver.backends"
        raise RuntimeError("metadata unavailable")

    monkeypatch.setattr(registry_module.metadata, "entry_points", fail_discovery)
    for operation in (registry.available, lambda: registry.create("fake", None),
                      lambda: registry.create_scope().create("fake", None)):
        match operation():
            case Err(BackendDiscoveryError() as error):
                assert "metadata unavailable" in str(error)
            case result:
                raise AssertionError(f"unexpected discovery result: {result}")


def test_scoped_factories_are_lazy_isolated_and_receive_robot_identity() -> None:
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    scopes = []

    def scoped_factory():
        token = object()
        scopes.append(token)
        return lambda config, robot_key: (token, config, robot_key)

    assert registry.register("shared", lambda config: ("standalone", config), scoped_factory=scoped_factory) == Ok(None)
    assert registry.register("plain", lambda config: ("plain", config)) == Ok(None)
    first, second = registry.create_scope(), registry.create_scope()
    assert scopes == []
    assert first.create("plain", 1, robot_key="robot") == Ok(("plain", 1))
    assert registry.create("shared", 2) == Ok(("standalone", 2))
    assert scopes == []
    a = first.create("SHARED", 3, robot_key="robot")
    b = first.create("shared", 4, robot_key="another")
    c = second.create("shared", 5)
    assert a == Ok((scopes[0], 3, "robot"))
    assert b == Ok((scopes[0], 4, "another"))
    assert c == Ok((scopes[1], 5, None))
    assert len(scopes) == 2 and scopes[0] is not scopes[1]
    assert isinstance(first.create("missing", None), Err)


@pytest.mark.parametrize("failure", ["provider", "noncallable", "creation"])
def test_scoped_factory_failures_remain_typed(failure) -> None:
    registry = BackendRegistry()
    registry._entry_points_loaded = True

    def fail(*args):
        raise RuntimeError("scoped factory failed")

    provider = {"provider": fail, "noncallable": lambda: None, "creation": lambda: fail}[failure]
    assert registry.register("broken", lambda config: config, scoped_factory=provider) == Ok(None)
    result = registry.create_scope().create("broken", None, robot_key="robot")
    assert isinstance(result, Err)
    assert isinstance(result.error, BackendCreationError)
    invalid = registry.register("invalid", object, scoped_factory=object())
    assert isinstance(invalid, Err)
    assert isinstance(invalid.error, InvalidBackendRegistrationError)


def test_replacing_registration_does_not_reuse_a_previous_scoped_factory() -> None:
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    registry.register("fake", object, scoped_factory=lambda: lambda config, key: "old")
    scope = registry.create_scope()
    assert scope.create("fake", None) == Ok("old")
    registry.register("fake", object, replace=True, scoped_factory=lambda: lambda config, key: "new")
    assert scope.create("fake", None) == Ok("new")
