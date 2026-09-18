from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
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
ScopedBackendFactory = Callable[[Any, str | None], Any]
ProfileBackendFactory = Callable[[tuple[Any, ...]], Any]


@dataclass(frozen=True, slots=True, eq=False)
class _BackendRegistration:
    factory: BackendFactory
    scoped_factory: Callable[[], ScopedBackendFactory] | None
    profile_factory: ProfileBackendFactory | None
    model_factory: BackendFactory | None


def _create_backend(key: str, factory: Callable[[], Any]) -> Result[Any, RegistryError]:
    try:
        return Ok(factory())
    except Exception as error:
        message = str(error) if isinstance(error, SolverError) else (
            f"backend {key!r} factory failed: {type(error).__name__}: {error}"
        )
        return Err(BackendCreationError("\n".join((message, *getattr(error, "__notes__", ())))))


class BackendCreationScope:
    """One session's lazy factories; backend instances own the resources they create."""

    def __init__(self, registry: BackendRegistry) -> None:
        self._registry = registry
        self._factories: dict[_BackendRegistration, ScopedBackendFactory] = {}
        self._lock = RLock()

    def create(self, backend_id: str, config: Any, *, robot_key: str | None = None) -> Result[Any, RegistryError]:
        key = str(backend_id).strip().lower()
        match self._registry._registration(key):
            case Err(error):
                return Err(error)
            case Ok(registration):
                pass

        def create() -> Any:
            if registration.scoped_factory is None:
                return registration.factory(config)
            factory = self._factories.get(registration)
            if factory is None:
                factory = registration.scoped_factory()
                if not callable(factory):
                    raise InvalidBackendRegistrationError("scoped factory provider must return a callable")
                self._factories[registration] = factory
            return factory(config, robot_key)

        with self._lock:
            return _create_backend(key, create)

    def create_profiles(
        self, backend_id: str, configs: tuple[Any, ...], *, robot_key: str | None = None,
    ) -> Result[Any, RegistryError]:
        """Construct one backend for all selections of one robot and solver.

        A profile factory receives the complete set before native allocation.
        Backends without this contract may share identical configurations only.
        """
        key = str(backend_id).strip().lower()
        if not configs:
            return Err(BackendCreationError("at least one profile is required"))
        match self._registry._registration(key):
            case Err(error):
                return Err(error)
            case Ok(registration):
                pass
        if all(config == configs[0] for config in configs[1:]):
            return self.create(key, configs[0], robot_key=robot_key)
        profile_factory = registration.profile_factory
        if profile_factory is None:
            return Err(BackendCreationError(f"backend {key!r} cannot switch profiles on one instance"))
        with self._lock:
            return _create_backend(key, lambda: profile_factory(configs))

    def create_model(self, backend_id: str, config: Any) -> Result[Any, RegistryError]:
        """Construct from a complete model independently of authored profiles."""
        key = str(backend_id).strip().lower()
        match self._registry._registration(key):
            case Err(error):
                return Err(error)
            case Ok(registration):
                pass
        factory = registration.model_factory
        if factory is None:
            return Err(BackendCreationError(f"backend {key!r} has no fixed-model factory"))
        with self._lock:
            return _create_backend(key, lambda: factory(config))


class BackendRegistry:
    """Lazy backend registry with entry-point discovery."""

    def __init__(self) -> None:
        self._factories: dict[str, _BackendRegistration] = {}
        self._entry_points_loaded = False
        self._entry_points_error: RegistryError | None = None
        self._lock = RLock()

    def register(
        self,
        backend_id: str,
        factory: BackendFactory,
        *,
        replace: bool = False,
        scoped_factory: Callable[[], ScopedBackendFactory] | None = None,
        profile_factory: ProfileBackendFactory | None = None,
        model_factory: BackendFactory | None = None,
    ) -> Result[None, RegistryError]:
        backend_id = str(backend_id).strip().lower()
        if not backend_id or not callable(factory):
            return Err(
                InvalidBackendRegistrationError("backend id and factory are required")
            )
        if scoped_factory is not None and not callable(scoped_factory):
            return Err(InvalidBackendRegistrationError("scoped factory provider must be callable"))
        if profile_factory is not None and not callable(profile_factory):
            return Err(InvalidBackendRegistrationError("profile factory must be callable"))
        if model_factory is not None and not callable(model_factory):
            return Err(InvalidBackendRegistrationError("model factory must be callable"))
        with self._lock:
            if backend_id in self._factories and not replace:
                return Err(
                    DuplicateBackendError(
                        f"backend {backend_id!r} is already registered"
                    )
                )
            self._factories[backend_id] = _BackendRegistration(factory, scoped_factory, profile_factory, model_factory)
        return Ok(None)

    def create(self, backend_id: str, config: Any) -> Result[Any, RegistryError]:
        key = str(backend_id).strip().lower()
        match self._registration(key):
            case Err(error):
                return Err(error)
            case Ok(registration):
                return _create_backend(key, lambda: registration.factory(config))

    def create_scope(self) -> BackendCreationScope:
        """Keep optional backend-specific sharing local to one session creation."""
        return BackendCreationScope(self)

    def _registration(self, key: str) -> Result[_BackendRegistration, RegistryError]:
        match self._load_entry_points():
            case Err(error):
                return Err(error)
            case Ok():
                pass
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
        return Ok(factory)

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


def _create_curobo_scope() -> ScopedBackendFactory:
    from fastsim_plugin_mission.task.unisolver.backends.curobo.factory import CuroboSessionFactory

    return CuroboSessionFactory()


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


def _create_humanlike(config: Any) -> Any:
    from fastsim_humanlike.unisolver import create_backend

    return create_backend(config)


def _curobo_profiles(configs: tuple[Any, ...]) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend

    return CuroboBackend.from_profiles(configs)


def _lula_profiles(configs: tuple[Any, ...]) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend

    return LulaBackend.from_profiles(configs)


def _navigation_profiles(configs: tuple[Any, ...]) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import FastSimNavigationBackend

    return FastSimNavigationBackend.from_profiles(configs)


def _wholebody_profiles(configs: tuple[Any, ...]) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    return WholeBodyQPBackend.from_profiles(configs)


def _curobo_model(config: Any) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend

    return CuroboBackend.from_model(config)


def _lula_model(config: Any) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend

    return LulaBackend.from_model(config)


def _wholebody_model(config: Any) -> Any:
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    return WholeBodyQPBackend.from_model(config)


for _backend_id, _factory, _scoped_factory, _profiles, _model_factory in (
    ("humanlike", _create_humanlike, None, None, None),
    ("wholebody_qp", _create_wholebody_qp, None, _wholebody_profiles, _wholebody_model),
    ("curobo", _create_curobo, _create_curobo_scope, _curobo_profiles, _curobo_model),
    ("fastsim_navigation", _create_fastsim_navigation, None, _navigation_profiles, _create_fastsim_navigation),
    ("lula", _create_lula, None, _lula_profiles, _lula_model),
):
    _registration = registry.register(_backend_id, _factory, scoped_factory=_scoped_factory,
                                      profile_factory=_profiles, model_factory=_model_factory)
    if isinstance(_registration, Err):
        raise RuntimeError(f"could not register built-in backend {_backend_id!r}")
