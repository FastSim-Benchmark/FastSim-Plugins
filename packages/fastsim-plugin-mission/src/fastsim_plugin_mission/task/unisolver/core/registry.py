from __future__ import annotations

from collections.abc import Callable
from importlib import metadata
from threading import RLock
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.errors import (
    BackendCreationError,
    BackendDiscoveryError,
    DuplicateBackendError,
    InvalidBackendRegistrationError,
    RegistryError,
    SolverError,
    UnknownBackendError,
)
from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok, Result

BackendFactory = Callable[[Any], Any]


class BackendRegistry:
    """Lazy backend registry with entry-point discovery."""

    def __init__(self) -> None:
        self._factories: dict[str, BackendFactory] = {}
        self._entry_points_loaded = False
        self._entry_points_error: RegistryError | None = None
        self._lock = RLock()

    def register(
        self,
        backend_id: str,
        factory: BackendFactory,
        *,
        replace: bool = False,
    ) -> Result[None, RegistryError]:
        backend_id = str(backend_id).strip().lower()
        if not backend_id or not callable(factory):
            return Err(
                InvalidBackendRegistrationError("backend id and factory are required")
            )
        with self._lock:
            if backend_id in self._factories and not replace:
                return Err(
                    DuplicateBackendError(
                        f"backend {backend_id!r} is already registered"
                    )
                )
            self._factories[backend_id] = factory
        return Ok(None)

    def create(self, backend_id: str, config: Any) -> Result[Any, RegistryError]:
        match self._load_entry_points():
            case Err(error):
                return Err(error)
            case Ok():
                pass
        key = str(backend_id).strip().lower()
        with self._lock:
            factory = self._factories.get(key)
        if factory is None:
            with self._lock:
                available = ", ".join(sorted(self._factories)) or "none"
            return Err(
                UnknownBackendError(
                    f"unknown backend {key!r}; available backends: {available}"
                )
            )
        try:
            return Ok(factory(config))
        except SolverError as error:
            return Err(BackendCreationError(str(error)))
        except Exception as error:
            return Err(
                BackendCreationError(
                    f"backend {key!r} factory failed: {type(error).__name__}: {error}"
                )
            )

    def available(self) -> Result[tuple[str, ...], RegistryError]:
        match self._load_entry_points():
            case Err(error):
                return Err(error)
            case Ok():
                pass
        with self._lock:
            return Ok(tuple(sorted(self._factories)))

    def _load_entry_points(self) -> Result[None, RegistryError]:
        with self._lock:
            if self._entry_points_loaded:
                return (
                    Ok(None)
                    if self._entry_points_error is None
                    else Err(self._entry_points_error)
                )
            self._entry_points_loaded = True
        try:
            discovered = metadata.entry_points(group="fastsim_plugin_mission.task.unisolver.backends")
        except Exception as error:
            discovery_error = BackendDiscoveryError(
                f"backend entry-point discovery failed: {type(error).__name__}: {error}"
            )
            with self._lock:
                self._entry_points_error = discovery_error
            return Err(discovery_error)
        for entry_point in discovered:
            with self._lock:
                if entry_point.name.lower() in self._factories:
                    continue
            try:
                factory = entry_point.load()
            except Exception as error:
                discovery_error = BackendDiscoveryError(
                    f"backend entry point {entry_point.name!r} failed to load: "
                    f"{type(error).__name__}: {error}"
                )
                with self._lock:
                    self._entry_points_error = discovery_error
                return Err(discovery_error)
            match self.register(entry_point.name, factory):
                case Err(registration_error):
                    with self._lock:
                        self._entry_points_error = registration_error
                    return Err(registration_error)
                case Ok():
                    pass
        return Ok(None)


registry = BackendRegistry()


def _create_curobo(config: Any) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend

    return CuroboBackend(config)


def _create_fastsim_navigation(config: Any) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
        FastSimNavigationBackend,
    )

    return FastSimNavigationBackend(config)


def _create_lula(config: Any) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend

    return LulaBackend(config)


def _create_wholebody_qp(config: Any) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    return WholeBodyQPBackend(config)


for _backend_id, _factory in (
    ("wholebody_qp", _create_wholebody_qp),
    ("curobo", _create_curobo),
    ("fastsim_navigation", _create_fastsim_navigation),
    ("lula", _create_lula),
):
    _registration = registry.register(_backend_id, _factory)
    if isinstance(_registration, Err):
        raise RuntimeError(f"could not register built-in backend {_backend_id!r}")
