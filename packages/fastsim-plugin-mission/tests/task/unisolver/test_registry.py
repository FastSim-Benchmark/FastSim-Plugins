from fastsim_plugin_mission.task.unisolver.core import (
    BackendCreationError,
    BackendDiscoveryError,
    BackendRegistry,
    DuplicateBackendError,
    Err,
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
    for operation in (registry.available, lambda: registry.create("fake", None)):
        match operation():
            case Err(BackendDiscoveryError() as error):
                assert "metadata unavailable" in str(error)
            case result:
                raise AssertionError(f"unexpected discovery result: {result}")
