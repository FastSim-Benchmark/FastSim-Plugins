"""Managed plugin that translates declarative liquid config into Core services."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Literal, Protocol, cast, overload

from fastsim.runtime import (
    FLUID_EMITTER_SERVICE_ID,
    FLUID_EMITTER_SERVICE_KEY,
    FluidAttachment,
    FluidEmitterRequest,
    FluidEmitterStatus,
    FluidReservoirSpec,
    FluidReservoirStatus,
    FluidTrigger,
)

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .controller import LiquidEmitterController, _validate_reservoir_status


class _BindingPort(Protocol):
    plugin_id: str
    plugin_version: str
    role: str
    config: Mapping[str, Any]


class _ServicesPort(Protocol):
    def require(self, name: str) -> object: ...


class _FluidServicePort(Protocol):
    service_id: str

    def create_reservoir(self, spec: FluidReservoirSpec) -> FluidReservoirStatus: ...

    def start(self, request: FluidEmitterRequest) -> FluidEmitterStatus: ...

    def stop(self, emitter_id: str) -> FluidEmitterStatus: ...

    def status(self, emitter_id: str) -> FluidEmitterStatus: ...

    def set_enabled(self, emitter_id: str, enabled: bool) -> FluidEmitterStatus: ...

    def reservoir_status(self, reservoir_id: str) -> FluidReservoirStatus: ...


@dataclass(frozen=True, slots=True)
class _ParsedConfig:
    reservoirs: tuple[FluidReservoirSpec, ...]
    emitters: tuple[FluidEmitterRequest, ...]


class LiquidPlugin:
    """Create reservoirs and register configured outlets with Core."""

    def __init__(self, binding: object) -> None:
        if (
            getattr(binding, "plugin_id", None),
            getattr(binding, "plugin_version", None),
            getattr(binding, "role", None),
        ) != (PLUGIN_ID, PLUGIN_VERSION, "extension"):
            raise ValueError("Liquid plugin binding does not match its component contract")
        self._binding = cast(_BindingPort, binding)
        self._service: _FluidServicePort | None = None
        self._parsed: _ParsedConfig | None = None
        self._controller: LiquidEmitterController | None = None
        self._prepared = False
        self._started = False
        self._closed = False

    async def prepare(self, context: object) -> None:
        if self._closed:
            raise RuntimeError("Liquid plugin is closed")
        if self._prepared:
            raise RuntimeError("Liquid plugin prepare may run exactly once")
        if getattr(context, "binding", None) != self._binding:
            raise ValueError("Liquid runtime context differs from the factory binding")
        services = getattr(context, "services", None)
        if services is None or not callable(getattr(services, "require", None)):
            raise TypeError("Liquid plugin requires the public PluginServices catalog")
        service_value = cast(_ServicesPort, services).require(FLUID_EMITTER_SERVICE_KEY)
        if getattr(service_value, "service_id", None) != FLUID_EMITTER_SERVICE_ID or any(
            not callable(getattr(service_value, operation, None))
            for operation in (
                "create_reservoir",
                "reservoir_status",
                "start",
                "stop",
                "status",
                "set_enabled",
            )
        ):
            raise TypeError("Liquid plugin requires the public fluid.emitters@1 service contract")
        service = cast(_FluidServicePort, service_value)
        parsed = _parse_config(self._binding.config)
        reservoir_generation: int | None = None
        for reservoir in parsed.reservoirs:
            status = _validate_reservoir_status(
                service.create_reservoir(reservoir),
                reservoir,
                require_initial_volume=True,
            )
            if reservoir_generation is None:
                reservoir_generation = status.generation
            elif status.generation != reservoir_generation:
                raise RuntimeError("configured fluid reservoirs returned mixed runtime generations")
        controller = LiquidEmitterController(
            service,
            parsed.emitters,
            reservoirs=parsed.reservoirs,
            generation=reservoir_generation,
        )
        self._service = service
        self._parsed = parsed
        self._controller = controller
        self._prepared = True

    async def start(self) -> None:
        """Register the authored batch once; a failed attempt is not retryable."""

        if self._closed:
            raise RuntimeError("Liquid plugin is closed")
        if not self._prepared or self._controller is None:
            raise RuntimeError("Liquid plugin must be prepared before start")
        if self._started:
            raise RuntimeError("Liquid plugin start may run exactly once")
        self._controller.register_all()
        self._started = True

    async def stop(self, reason: object) -> None:
        controller = self._controller
        if controller is None:
            return
        controller.close()

    def start_emitter(self, emitter_id: str) -> FluidEmitterStatus:
        """Activate one configured emitter after plugin lifecycle start."""

        return self._running_controller().start_emitter(emitter_id)

    def pause_emitter(self, emitter_id: str) -> FluidEmitterStatus:
        """Pause one configured emitter without destroying its schedule."""

        return self._running_controller().pause_emitter(emitter_id)

    def stop_emitter(self, emitter_id: str) -> FluidEmitterStatus:
        """Permanently stop the current generation's configured schedule.

        Core reset may recreate the authored request as a distinct schedule in a
        strictly newer generation; the stopped schedule itself never resumes.
        """

        return self._running_controller().stop_emitter(emitter_id)

    def emitter_status(self, emitter_id: str) -> FluidEmitterStatus:
        """Return one configured emitter's current Core status."""

        return self._running_controller().emitter_status(emitter_id)

    async def close(self) -> None:
        if self._closed:
            return
        await self.stop("plugin_closed")
        self._closed = True
        self._controller = None
        self._service = None
        self._parsed = None

    def _running_controller(self) -> LiquidEmitterController:
        if not self._started or self._controller is None:
            raise RuntimeError("Liquid plugin must be started before emitter operations")
        if self._closed:
            raise RuntimeError("Liquid plugin is closed")
        return self._controller


def _parse_config(value: Mapping[str, Any]) -> _ParsedConfig:
    config = _mapping(value, "config")
    _fields(config, {"reservoirs", "emitters"}, "config")
    reservoir_values = _mapping(config.get("reservoirs", {}), "config.reservoirs")
    emitter_values = _mapping(config.get("emitters", {}), "config.emitters")
    reservoirs = tuple(_parse_reservoir(name, raw) for name, raw in reservoir_values.items())
    reservoir_ids = {item.reservoir_id for item in reservoirs}
    emitters = tuple(_parse_emitter(name, raw, reservoir_ids) for name, raw in emitter_values.items())
    return _ParsedConfig(reservoirs, emitters)


def _parse_reservoir(name: str, value: Any) -> FluidReservoirSpec:
    raw = _mapping(value, f"config.reservoirs.{name}")
    _fields(raw, {"fluid", "capacity_ml", "initial_volume_ml"}, f"config.reservoirs.{name}")
    return FluidReservoirSpec(
        reservoir_id=name,
        fluid_id=_fluid_id(raw.get("fluid")),
        capacity_ml=_number(raw.get("capacity_ml"), f"config.reservoirs.{name}.capacity_ml"),
        initial_volume_ml=_number(
            raw.get("initial_volume_ml"),
            f"config.reservoirs.{name}.initial_volume_ml",
        ),
    )


def _parse_emitter(name: str, value: Any, reservoir_ids: set[str]) -> FluidEmitterRequest:
    path = f"config.emitters.{name}"
    raw = _mapping(value, path)
    _fields(
        raw,
        {
            "fluid",
            "bind",
            "position_m",
            "direction",
            "orientation_xyzw",
            "inherit_velocity",
            "reservoir",
            "flow",
            "trigger",
            "enabled",
            "seed",
        },
        path,
    )
    flow = _mapping(raw.get("flow", {}), f"{path}.flow")
    _fields(
        flow,
        {
            "rate_ml_s",
            "rate_particles_s",
            "speed_m_s",
            "spread_radius_m",
            "spray_half_angle_deg",
            "duration_s",
            "volume_ml",
            "particle_count",
        },
        f"{path}.flow",
    )
    bind = raw.get("bind")
    link_name = None
    if bind is None or type(bind) is str:
        parent = bind
    else:
        binding = _mapping(bind, f"{path}.bind")
        _fields(binding, {"entity", "link"}, f"{path}.bind")
        parent = binding.get("entity")
        link_name = binding.get("link")
        if type(parent) is not str or not parent:
            raise TypeError(f"{path}.bind.entity must be a non-empty scene entity ID")
        if link_name is not None and (type(link_name) is not str or not link_name):
            raise TypeError(f"{path}.bind.link must be a non-empty authored link name")
    attachment = None
    if parent is not None or "orientation_xyzw" in raw or "inherit_velocity" in raw:
        attachment = FluidAttachment(
            parent=parent,
            position_m=_vector(raw.get("position_m", (0.0, 0.0, 0.0)), 3, f"{path}.position_m"),
            orientation_xyzw=_vector(
                raw.get("orientation_xyzw", (0.0, 0.0, 0.0, 1.0)),
                4,
                f"{path}.orientation_xyzw",
            ),
            direction_local=_vector(raw.get("direction", (0.0, 0.0, -1.0)), 3, f"{path}.direction"),
            inherit_velocity=raw.get("inherit_velocity", True),
            link_name=link_name,
        )
    reservoir = raw.get("reservoir")
    if reservoir is not None and (type(reservoir) is not str or reservoir not in reservoir_ids):
        raise ValueError(f"{path}.reservoir must name a configured reservoir")
    rate_ml = flow.get("rate_ml_s")
    rate_particles = flow.get("rate_particles_s")
    return FluidEmitterRequest(
        fluid_id=_fluid_id(raw.get("fluid")),
        position_m=_vector(raw.get("position_m", (0.0, 0.0, 0.0)), 3, f"{path}.position_m"),
        direction=_vector(raw.get("direction", (0.0, 0.0, -1.0)), 3, f"{path}.direction"),
        attachment=attachment,
        reservoir_id=reservoir,
        speed_m_s=flow.get("speed_m_s", 0.8),
        rate_particles_s=rate_particles,
        flow_rate_ml_s=rate_ml,
        particle_count=flow.get("particle_count"),
        volume_ml=flow.get("volume_ml"),
        duration_s=flow.get("duration_s"),
        spread_radius_m=flow.get("spread_radius_m", 0.012),
        spray_half_angle_rad=math.radians(flow.get("spray_half_angle_deg", 0.0)),
        trigger=_trigger(raw.get("trigger", "manual"), f"{path}.trigger"),
        enabled=raw.get("enabled", True),
        seed=raw.get("seed", 0),
        emitter_id=name,
    )


def _trigger(value: Any, path: str) -> FluidTrigger:
    if value == "manual":
        return FluidTrigger()
    if value == "gravity_pour":
        return FluidTrigger.gravity_pour()
    raw = _mapping(value, path)
    _fields(raw, {"mode", "start_angle_deg", "stop_angle_deg"}, path)
    if raw.get("mode") != "gravity_pour":
        raise ValueError(f"{path}.mode must be manual or gravity_pour")
    return FluidTrigger.gravity_pour(
        start_angle_deg=raw.get("start_angle_deg", 35.0),
        stop_angle_deg=raw.get("stop_angle_deg", 45.0),
    )


def _fluid_id(value: Any) -> str:
    if type(value) is not str or not value:
        raise TypeError("fluid must be a non-empty string")
    return value if value.startswith("fluids.") else f"fluids.{value}"


def _mapping(value: Any, path: str) -> dict[str, Any]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{path} must be a mapping")
    return dict(value)


def _fields(value: Mapping[str, Any], allowed: set[str], path: str) -> None:
    unknown = set(value) - allowed
    if unknown:
        raise ValueError(f"{path} contains unsupported fields: {', '.join(sorted(unknown))}")


def _number(value: Any, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{path} must be a number")
    return float(value)


@overload
def _vector(value: Any, width: Literal[3], path: str) -> tuple[float, float, float]: ...


@overload
def _vector(value: Any, width: Literal[4], path: str) -> tuple[float, float, float, float]: ...


def _vector(value: Any, width: Literal[3, 4], path: str) -> tuple[float, ...]:
    if not isinstance(value, (tuple, list)) or len(value) != width:
        raise TypeError(f"{path} must contain {width} numbers")
    return tuple(float(item) for item in value)


__all__ = ("LiquidPlugin",)
