"""Strict, plan-locked Teleop Host configuration."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType

_COMPONENT = re.compile(r"teleop-(?:driver|mapping)://[a-z0-9_.-]+/[a-z0-9_.-]+")
_DISTRIBUTION = re.compile(r"[a-z0-9][a-z0-9_.-]{0,127}")
_ENTRY_POINT = re.compile(r"[a-z][a-z0-9_.-]{0,127}")
_SIGNAL = re.compile(r"[a-z][a-z0-9_.-]{0,127}")
_VERSION = re.compile(r"(?:0|[1-9][0-9]*)(?:\.(?:0|[1-9][0-9]*)){2}(?:[-+][0-9A-Za-z.-]+)?")
_DIGEST = re.compile(r"sha256:[0-9a-f]{64}")
_MANIFEST_DIGEST = re.compile(r"[0-9a-f]{64}")
_LOCK_SCHEMA = "fastsim-config-component-lock/1"


@dataclass(frozen=True, slots=True)
class ComponentLock:
    schema: str
    identity: str
    version: str
    variant: str
    manifest_sha256: str
    api_version: str
    capability_digest: str
    distribution: str
    distribution_version: str
    entry_point_group: str
    entry_point_name: str
    entry_point_value: str
    config: Mapping[str, object]

    @property
    def component_id(self) -> str:
        return self.identity

    @property
    def component_version(self) -> str:
        return self.version


@dataclass(frozen=True, slots=True)
class TeleopHostConfig:
    device: ComponentLock
    mapping: ComponentLock
    observation_channels: tuple[str, ...]
    deadman_signal: str
    watchdog_s: float
    neutral_epsilon: float
    queue_capacity: int
    operation_timeout_s: float
    cleanup_timeout_s: float
    heartbeat_interval_s: float | None
    task_shutdown_timeout_s: float


def parse_config(value: Mapping[str, object]) -> TeleopHostConfig:
    root = _mapping(value, "teleop config")
    _exact_fields(root, {"deadman", "device", "mapping", "observations", "queues", "runtime"}, "teleop config")
    deadman = _mapping(root["deadman"], "deadman")
    _exact_fields(deadman, {"neutral_epsilon", "signal", "watchdog_ms"}, "deadman")
    queues = _mapping(root["queues"], "queues")
    _exact_fields(queues, {"device_frames"}, "queues")
    runtime = _mapping(root["runtime"], "runtime")
    _exact_fields(
        runtime,
        {"cleanup_timeout_s", "heartbeat_interval_s", "operation_timeout_s", "task_shutdown_timeout_s"},
        "runtime",
    )
    watchdog_ms = _positive_float(deadman["watchdog_ms"], "deadman.watchdog_ms")
    neutral = _nonnegative_float(deadman["neutral_epsilon"], "deadman.neutral_epsilon")
    if neutral > 1.0:
        raise ValueError("deadman.neutral_epsilon must not exceed 1")
    capacity = queues["device_frames"]
    if type(capacity) is not int or not 1 <= capacity <= 4096:
        raise ValueError("queues.device_frames must be an integer in [1,4096]")
    heartbeat_raw = runtime["heartbeat_interval_s"]
    heartbeat = None if heartbeat_raw is None else _positive_float(heartbeat_raw, "runtime.heartbeat_interval_s")
    observation_section = _mapping(root["observations"], "observations")
    _exact_fields(observation_section, {"channels", "mode"}, "observations")
    if observation_section["mode"] != "explicit":
        raise ValueError("observations.mode must be explicit")
    observations = _mapping(observation_section["channels"], "observations.channels")
    observation_channels = tuple(
        sorted(_signal(channel, f"observations.channels.{alias}") for alias, channel in observations.items())
    )
    if len(set(observation_channels)) != len(observation_channels):
        raise ValueError("observations must select unique channels")
    return TeleopHostConfig(
        device=_component(
            root["device"],
            prefix="teleop-driver://",
            label="device",
            api_version="fastsim-teleop-driver/1",
            entry_point_group="fastsim.teleop_drivers",
        ),
        mapping=_component(
            root["mapping"],
            prefix="teleop-mapping://",
            label="mapping",
            api_version="fastsim-teleop-mapping/1",
            entry_point_group="fastsim.teleop_mappings",
        ),
        observation_channels=observation_channels,
        deadman_signal=_signal(deadman["signal"], "deadman.signal"),
        watchdog_s=watchdog_ms / 1000.0,
        neutral_epsilon=neutral,
        queue_capacity=capacity,
        operation_timeout_s=_positive_float(runtime["operation_timeout_s"], "runtime.operation_timeout_s"),
        cleanup_timeout_s=_positive_float(runtime["cleanup_timeout_s"], "runtime.cleanup_timeout_s"),
        heartbeat_interval_s=heartbeat,
        task_shutdown_timeout_s=_positive_float(
            runtime["task_shutdown_timeout_s"],
            "runtime.task_shutdown_timeout_s",
        ),
    )


def _component(
    value: object,
    *,
    prefix: str,
    label: str,
    api_version: str,
    entry_point_group: str,
) -> ComponentLock:
    data = _mapping(value, label)
    fields = {
        "schema",
        "identity",
        "version",
        "variant",
        "manifest_sha256",
        "api_version",
        "capability_digest",
        "config",
        "distribution",
        "distribution_version",
        "entry_point_group",
        "entry_point_name",
        "entry_point_value",
    }
    _exact_fields(data, fields, label)
    if data["schema"] != _LOCK_SCHEMA:
        raise ValueError(f"{label}.schema must equal {_LOCK_SCHEMA}")
    component_id = data["identity"]
    if (
        type(component_id) is not str
        or not component_id.startswith(prefix)
        or _COMPONENT.fullmatch(component_id) is None
    ):
        raise ValueError(f"{label}.identity must be a canonical {prefix} identity")
    component_version = _version(data["version"], f"{label}.version")
    variant = _match(data["variant"], _SIGNAL, f"{label}.variant") if data["variant"] != "*" else "*"
    manifest_sha256 = _match(data["manifest_sha256"], _MANIFEST_DIGEST, f"{label}.manifest_sha256")
    if data["api_version"] != api_version:
        raise ValueError(f"{label}.api_version must equal {api_version}")
    distribution = _match(data["distribution"], _DISTRIBUTION, f"{label}.distribution")
    distribution_version = _version(data["distribution_version"], f"{label}.distribution_version")
    if data["entry_point_group"] != entry_point_group:
        raise ValueError(f"{label}.entry_point_group must equal {entry_point_group}")
    entry_point_name = _match(data["entry_point_name"], _ENTRY_POINT, f"{label}.entry_point_name")
    entry_point_value = _entry_point_value(data["entry_point_value"], f"{label}.entry_point_value")
    capability_digest = _match(data["capability_digest"], _DIGEST, f"{label}.capability_digest")
    return ComponentLock(
        schema=_LOCK_SCHEMA,
        identity=component_id,
        version=component_version,
        variant=variant,
        manifest_sha256=manifest_sha256,
        api_version=api_version,
        capability_digest=capability_digest,
        distribution=distribution,
        distribution_version=distribution_version,
        entry_point_group=entry_point_group,
        entry_point_name=entry_point_name,
        entry_point_value=entry_point_value,
        config=_freeze_mapping(_mapping(data["config"], f"{label}.config")),
    )


def _mapping(value: object, label: str) -> dict[str, object]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    result: dict[str, object] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise TypeError(f"{label} keys must be strings")
        result[key] = item
    return result


def _exact_fields(value: Mapping[str, object], expected: set[str], label: str) -> None:
    if set(value) != expected:
        missing = ", ".join(sorted(expected - set(value))) or "<none>"
        extra = ", ".join(sorted(set(value) - expected)) or "<none>"
        raise ValueError(f"{label} fields differ; missing={missing}; extra={extra}")


def _positive_float(value: object, label: str) -> float:
    result = _finite_float(value, label)
    if result <= 0.0:
        raise ValueError(f"{label} must be positive")
    return result


def _nonnegative_float(value: object, label: str) -> float:
    result = _finite_float(value, label)
    if result < 0.0:
        raise ValueError(f"{label} must be non-negative")
    return result


def _finite_float(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool) or type(value) not in {int, float}:
        raise ValueError(f"{label} must be finite numeric")
    if not math.isfinite(value):
        raise ValueError(f"{label} must be finite numeric")
    return float(value)


def _signal(value: object, label: str) -> str:
    return _match(value, _SIGNAL, label)


def _version(value: object, label: str) -> str:
    return _match(value, _VERSION, label)


def _match(value: object, pattern: re.Pattern[str], label: str) -> str:
    if type(value) is not str or pattern.fullmatch(value) is None:
        raise ValueError(f"{label} is invalid")
    return value


def _entry_point_value(value: object, label: str) -> str:
    if type(value) is not str or value.count(":") != 1:
        raise ValueError(f"{label} must be module:attribute")
    module, attribute = value.split(":", 1)
    if not module or not attribute or any(not item.isidentifier() for item in (*module.split("."), attribute)):
        raise ValueError(f"{label} must be module:attribute")
    return value


def _freeze_mapping(value: Mapping[str, object]) -> Mapping[str, object]:
    return MappingProxyType({key: _freeze(value[key]) for key in sorted(value)})


def _freeze(value: object) -> object:
    if value is None or type(value) in {str, bool, int}:
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError("component config numbers must be finite")
        return value
    if isinstance(value, Mapping):
        return _freeze_mapping(_mapping(value, "component config mapping"))
    if isinstance(value, (list, tuple)) and type(value) in {list, tuple}:
        return tuple(_freeze(item) for item in value)
    raise TypeError(f"component config contains unsupported {type(value).__name__}")


__all__ = ("ComponentLock", "TeleopHostConfig", "parse_config")
