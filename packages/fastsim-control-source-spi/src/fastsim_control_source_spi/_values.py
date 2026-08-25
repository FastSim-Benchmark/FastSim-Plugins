"""Small immutable values shared by control-source SPI packages."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import TypeAlias

CONTROL_SOURCE_SPI_VERSION = "fastsim-control-source/1"
OBSERVATION_VIEW_SCHEMA_VERSION = "fastsim.observation-view/1"
CONTROL_INTENT_BATCH_SCHEMA_VERSION = "fastsim.control-intent-batch/1"

_IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:/@-]{0,255}$")
_FRESHNESS = frozenset({"fresh", "stale", "missing", "error"})
_COMPLETION = frozenset({"all_frames_applied", "controller_done", "duration"})
_WORLD_CHANGE = frozenset({"abort", "revalidate"})
_PREEMPTION = frozenset({"allow", "deny"})
_TERMINAL = frozenset({"hold", "zero", "controller_default"})
_IDLE = frozenset({"hold", "pause_at_boundary", "continue_last_valid"})

PortableScalar: TypeAlias = bool | int | float | str | None
PortableValue: TypeAlias = PortableScalar | tuple["PortableValue", ...] | Mapping[str, "PortableValue"]


class ControlSourceContractError(ValueError):
    """A source-side DTO is malformed or exceeds its stable public contract."""


@dataclass(frozen=True, slots=True)
class ObservationChannel:
    """One immutable canonical channel projected by the owning Host."""

    key: str
    entity_id: str
    schema: str
    schema_version: str
    shape: tuple[int, ...]
    dtype: str
    unit: str
    frame: str
    provider: str
    provider_version: str
    freshness: str
    age_ticks: int
    value: object | None
    provenance: Mapping[str, PortableValue] = field(default_factory=dict)
    error_code: str | None = None
    error_message: str | None = None

    def __post_init__(self) -> None:
        for name in (
            "key",
            "entity_id",
            "schema",
            "schema_version",
            "dtype",
            "unit",
            "frame",
            "provider",
            "provider_version",
        ):
            object.__setattr__(self, name, _identifier(getattr(self, name), name))
        shape = tuple(_non_negative_int(item, "shape item") for item in self.shape)
        freshness = _choice(self.freshness, _FRESHNESS, "freshness")
        age_ticks = _non_negative_int(self.age_ticks, "age_ticks")
        value = _freeze_observation_value(self.value)
        provenance = _freeze_mapping(self.provenance, "provenance")
        error_code = _optional_text(self.error_code, "error_code", 128)
        error_message = _optional_text(self.error_message, "error_message", 2048)
        if freshness == "error" and error_code is None:
            raise ControlSourceContractError("error freshness requires error_code")
        if freshness != "error" and (error_code is not None or error_message is not None):
            raise ControlSourceContractError("only error freshness may carry error details")
        if freshness in {"missing", "error"} and value is not None:
            raise ControlSourceContractError("missing/error channels cannot carry a value")
        object.__setattr__(self, "shape", shape)
        object.__setattr__(self, "freshness", freshness)
        object.__setattr__(self, "age_ticks", age_ticks)
        object.__setattr__(self, "value", value)
        object.__setattr__(self, "provenance", provenance)
        object.__setattr__(self, "error_code", error_code)
        object.__setattr__(self, "error_message", error_message)


@dataclass(frozen=True, slots=True)
class ObservationView:
    """A capability-limited view of one committed FastSim observation envelope."""

    run_id: str
    generation: int
    sim_tick: int
    sim_time_s: float
    sequence: int
    captured_monotonic_ns: int
    observation_id: str
    channels: Mapping[str, ObservationChannel]
    schema_version: str = OBSERVATION_VIEW_SCHEMA_VERSION

    def __post_init__(self) -> None:
        object.__setattr__(self, "schema_version", _exact(self.schema_version, OBSERVATION_VIEW_SCHEMA_VERSION))
        object.__setattr__(self, "run_id", _identifier(self.run_id, "run_id"))
        object.__setattr__(self, "observation_id", _identifier(self.observation_id, "observation_id"))
        generation = _positive_int(self.generation, "generation")
        sim_tick = _non_negative_int(self.sim_tick, "sim_tick")
        sim_time_s = _non_negative_float(self.sim_time_s, "sim_time_s")
        sequence = _positive_int(self.sequence, "sequence")
        captured = _positive_int(self.captured_monotonic_ns, "captured_monotonic_ns")
        channels: dict[str, ObservationChannel] = {}
        for key, channel in self.channels.items():
            normalized_key = _identifier(key, "channel key")
            if not isinstance(channel, ObservationChannel):
                raise TypeError("ObservationView channels must contain ObservationChannel values")
            if channel.key != normalized_key:
                raise ControlSourceContractError("ObservationView channel key differs from its value")
            channels[normalized_key] = channel
        object.__setattr__(self, "generation", generation)
        object.__setattr__(self, "sim_tick", sim_tick)
        object.__setattr__(self, "sim_time_s", sim_time_s)
        object.__setattr__(self, "sequence", sequence)
        object.__setattr__(self, "captured_monotonic_ns", captured)
        object.__setattr__(self, "channels", MappingProxyType(channels))

    def require(self, key: str) -> ObservationChannel:
        """Return one selected channel or fail without consulting a simulator."""

        normalized = _identifier(key, "channel key")
        try:
            channel = self.channels[normalized]
        except KeyError:
            raise ControlSourceContractError(f"required observation channel {normalized!r} is absent") from None
        if channel.freshness != "fresh":
            raise ControlSourceContractError(f"required observation channel {normalized!r} is {channel.freshness}")
        return channel


@dataclass(frozen=True, slots=True)
class IntentFrame:
    """One source-side control frame without FastSim session authority."""

    time_from_start_s: float
    values: tuple[float, ...]
    units: tuple[str, ...] | None = None
    frame: str | None = None

    def __post_init__(self) -> None:
        time_from_start_s = _non_negative_float(self.time_from_start_s, "time_from_start_s")
        values = tuple(_finite_float(value, "frame value") for value in self.values)
        if not values:
            raise ControlSourceContractError("intent frame values cannot be empty")
        units = None if self.units is None else tuple(_identifier(unit, "unit") for unit in self.units)
        if units is not None and len(units) != len(values):
            raise ControlSourceContractError("intent frame units must match its value count")
        frame = None if self.frame is None else _identifier(self.frame, "frame")
        object.__setattr__(self, "time_from_start_s", time_from_start_s)
        object.__setattr__(self, "values", values)
        object.__setattr__(self, "units", units)
        object.__setattr__(self, "frame", frame)


@dataclass(frozen=True, slots=True)
class IntentExecutionHints:
    """Finite source hints; the Host and target descriptor remain authoritative."""

    completion: str = "all_frames_applied"
    world_change: str = "abort"
    preemption: str = "allow"
    terminal: str = "hold"
    idle: str = "hold"
    duration_s: float | None = None
    continue_valid_for_sim_s: float | None = None

    def __post_init__(self) -> None:
        completion = _choice(self.completion, _COMPLETION, "completion")
        object.__setattr__(self, "completion", completion)
        object.__setattr__(self, "world_change", _choice(self.world_change, _WORLD_CHANGE, "world_change"))
        object.__setattr__(self, "preemption", _choice(self.preemption, _PREEMPTION, "preemption"))
        object.__setattr__(self, "terminal", _choice(self.terminal, _TERMINAL, "terminal"))
        idle = _choice(self.idle, _IDLE, "idle")
        object.__setattr__(self, "idle", idle)
        duration = None if self.duration_s is None else _non_negative_float(self.duration_s, "duration_s")
        if completion == "duration" and (duration is None or duration <= 0.0):
            raise ControlSourceContractError("duration completion requires positive duration_s")
        if completion != "duration" and duration is not None:
            raise ControlSourceContractError("duration_s is valid only for duration completion")
        horizon = (
            None
            if self.continue_valid_for_sim_s is None
            else _non_negative_float(self.continue_valid_for_sim_s, "continue_valid_for_sim_s")
        )
        if idle == "continue_last_valid" and (horizon is None or horizon <= 0.0):
            raise ControlSourceContractError("continue_last_valid requires positive continue_valid_for_sim_s")
        if idle != "continue_last_valid" and horizon is not None:
            raise ControlSourceContractError("continue_valid_for_sim_s is valid only for continue_last_valid")
        object.__setattr__(self, "duration_s", duration)
        object.__setattr__(self, "continue_valid_for_sim_s", horizon)


@dataclass(frozen=True, slots=True)
class ControlIntent:
    """One target intent emitted by an unprivileged source subcomponent."""

    intent_id: str
    binding_role: str
    resource_group: str
    controller_id: str
    command_space_id: str
    frames: tuple[IntentFrame, ...]
    interpolation: str = "zero_order_hold"
    semantics: Mapping[str, PortableValue] = field(default_factory=dict)
    execution: IntentExecutionHints = field(default_factory=IntentExecutionHints)

    def __post_init__(self) -> None:
        for name in ("intent_id", "binding_role", "resource_group", "controller_id", "command_space_id"):
            object.__setattr__(self, name, _identifier(getattr(self, name), name))
        frames = tuple(self.frames)
        if not frames or any(not isinstance(frame, IntentFrame) for frame in frames):
            raise ControlSourceContractError("ControlIntent requires one or more IntentFrame values")
        previous = -1.0
        for frame in frames:
            if frame.time_from_start_s <= previous:
                raise ControlSourceContractError("intent frame times must be strictly increasing")
            previous = frame.time_from_start_s
        interpolation = _choice(self.interpolation, frozenset({"zero_order_hold", "linear"}), "interpolation")
        if not isinstance(self.execution, IntentExecutionHints):
            raise TypeError("ControlIntent execution must be IntentExecutionHints")
        object.__setattr__(self, "frames", frames)
        object.__setattr__(self, "interpolation", interpolation)
        object.__setattr__(self, "semantics", _freeze_mapping(self.semantics, "semantics"))


@dataclass(frozen=True, slots=True)
class ControlIntentBatch:
    """Versioned source output tied to the observation that produced it."""

    batch_id: str
    run_id: str
    generation: int
    observation_id: str
    produced_at_monotonic_ns: int
    intents: tuple[ControlIntent, ...]
    details: Mapping[str, PortableValue] = field(default_factory=dict)
    schema_version: str = CONTROL_INTENT_BATCH_SCHEMA_VERSION

    def __post_init__(self) -> None:
        object.__setattr__(self, "schema_version", _exact(self.schema_version, CONTROL_INTENT_BATCH_SCHEMA_VERSION))
        for name in ("batch_id", "run_id", "observation_id"):
            object.__setattr__(self, name, _identifier(getattr(self, name), name))
        generation = _positive_int(self.generation, "generation")
        produced = _positive_int(self.produced_at_monotonic_ns, "produced_at_monotonic_ns")
        intents = tuple(self.intents)
        if not intents or any(not isinstance(intent, ControlIntent) for intent in intents):
            raise ControlSourceContractError("ControlIntentBatch requires one or more ControlIntent values")
        intent_ids = tuple(intent.intent_id for intent in intents)
        if len(set(intent_ids)) != len(intent_ids):
            raise ControlSourceContractError("ControlIntentBatch intent IDs must be unique")
        object.__setattr__(self, "generation", generation)
        object.__setattr__(self, "produced_at_monotonic_ns", produced)
        object.__setattr__(self, "intents", intents)
        object.__setattr__(self, "details", _freeze_mapping(self.details, "details"))


def _freeze_observation_value(value: object | None) -> object | None:
    if value is None or type(value) in {bool, int, str, bytes}:
        return value
    if type(value) is float:
        return _finite_float(value, "observation value")
    if isinstance(value, Mapping):
        return _freeze_mapping(value, "observation value")
    if isinstance(value, (tuple, list)):
        return tuple(_freeze_observation_value(item) for item in value)
    # Canonical FastSim numeric arrays are copied once by ObservationSnapshot and
    # published read-only. Keeping that immutable buffer reference avoids another
    # image/joint-state copy without importing NumPy into this SPI distribution.
    flags = getattr(value, "flags", None)
    if flags is not None and getattr(flags, "writeable", None) is False:
        return value
    if isinstance(value, memoryview) and value.readonly:
        return value
    raise ControlSourceContractError("observation values must be immutable canonical scalars, containers, or buffers")


def _freeze_mapping(value: Mapping[str, object], label: str) -> Mapping[str, PortableValue]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    frozen: dict[str, PortableValue] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise ControlSourceContractError(f"{label} keys must be exact strings")
        frozen[key] = _freeze_portable(item, label)
    return MappingProxyType(frozen)


def _freeze_portable(value: object, label: str) -> PortableValue:
    if value is None or type(value) in {bool, int, str}:
        return value  # type: ignore[return-value]
    if type(value) is float:
        return _finite_float(value, label)
    if isinstance(value, Mapping):
        return _freeze_mapping(value, label)
    if isinstance(value, (tuple, list)):
        return tuple(_freeze_portable(item, label) for item in value)
    raise ControlSourceContractError(f"{label} contains a non-portable value")


def _identifier(value: object, label: str) -> str:
    if type(value) is not str or _IDENTIFIER.fullmatch(value) is None:
        raise ControlSourceContractError(f"{label} must be a stable non-empty identifier")
    return value


def _optional_text(value: object, label: str, maximum: int) -> str | None:
    if value is None:
        return None
    if type(value) is not str or not value or len(value) > maximum:
        raise ControlSourceContractError(f"{label} must be a bounded non-empty string or None")
    return value


def _exact(value: object, expected: str) -> str:
    if value != expected or type(value) is not str:
        raise ControlSourceContractError(f"schema_version must be exactly {expected!r}")
    return value


def _choice(value: object, choices: frozenset[str], label: str) -> str:
    if type(value) is not str or value not in choices:
        raise ControlSourceContractError(f"{label} is not supported")
    return value


def _positive_int(value: object, label: str) -> int:
    if type(value) is not int or value <= 0:
        raise ControlSourceContractError(f"{label} must be a positive integer")
    return value


def _non_negative_int(value: object, label: str) -> int:
    if type(value) is not int or value < 0:
        raise ControlSourceContractError(f"{label} must be a non-negative integer")
    return value


def _finite_float(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ControlSourceContractError(f"{label} must be finite numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ControlSourceContractError(f"{label} must be finite numeric")
    return result


def _non_negative_float(value: object, label: str) -> float:
    result = _finite_float(value, label)
    if result < 0.0:
        raise ControlSourceContractError(f"{label} must be non-negative")
    return result


__all__ = (
    "CONTROL_INTENT_BATCH_SCHEMA_VERSION",
    "CONTROL_SOURCE_SPI_VERSION",
    "OBSERVATION_VIEW_SCHEMA_VERSION",
    "ControlIntent",
    "ControlIntentBatch",
    "ControlSourceContractError",
    "IntentExecutionHints",
    "IntentFrame",
    "ObservationChannel",
    "ObservationView",
    "PortableScalar",
    "PortableValue",
)
