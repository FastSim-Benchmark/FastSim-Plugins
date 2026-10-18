"""Strict runtime decoding for an already expanded and locked Model Host config."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType

_LOCK_SCHEMA = "fastsim-config-component-lock/1"
_MANIFEST_DIGEST = re.compile(r"[0-9a-f]{64}")
_CAPABILITY_DIGEST = re.compile(r"sha256:[0-9a-f]{64}")
_VERSION = re.compile(r"(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)\.(?:0|[1-9][0-9]*)")


class ModelConfigurationError(ValueError):
    pass


@dataclass(frozen=True, slots=True)
class LockedComponentReference:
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
    def use(self) -> str:
        """Compatibility alias for discovery code written against the component URI."""

        return self.identity


@dataclass(frozen=True, slots=True)
class ModelSchedulingConfig:
    mode: str
    inference_timeout_s: float
    execution_timeout_s: float | None
    poll_interval_s: float
    trigger_after_applied_frames: int
    horizon_frames: int
    max_requests: int | None
    observation_timeout_s: float = 30.0
    pause_simulation_during_inference: bool = False


@dataclass(frozen=True, slots=True)
class ModelHostConfig:
    policy: LockedComponentReference
    transport: LockedComponentReference
    observation_channels: tuple[str, ...]
    scheduling: ModelSchedulingConfig

    @classmethod
    def from_mapping(cls, value: Mapping[str, object]) -> ModelHostConfig | None:
        root = _mapping(value, "config")
        if not root:
            # Sequential scheduling completes one admitted horizon before the
            # next observation/inference cycle begins.
            return None
        if "preset" in root:
            raise ModelConfigurationError("model preset must be expanded and locked before Host construction")
        _exact(root, {"observations", "policy", "transport", "scheduling"}, "config")
        policy = _component(
            root["policy"],
            "config.policy",
            prefix="model-adapter://",
            api_version="fastsim-model-adapter/1",
            entry_point_group="fastsim.model_adapters",
        )
        transport = _component(
            root["transport"],
            "config.transport",
            prefix="model-transport://",
            api_version="fastsim-model-transport/1",
            entry_point_group="fastsim.model_transports",
        )
        observations_raw = _mapping(root["observations"], "config.observations")
        _exact(observations_raw, {"channels", "mode"}, "config.observations")
        if observations_raw["mode"] != "explicit":
            raise ModelConfigurationError("config.observations.mode must be explicit")
        channel_map = _mapping(observations_raw["channels"], "config.observations.channels")
        observation_channels = tuple(
            sorted(_string(channel, f"config.observations.channels.{alias}") for alias, channel in channel_map.items())
        )
        if not observation_channels or len(set(observation_channels)) != len(observation_channels):
            raise ModelConfigurationError("config.observations.channels must select unique channels")
        scheduling_raw = {
            "pause_simulation_during_inference": False,
            "observation_timeout_s": 30.0,
            **_mapping(root["scheduling"], "config.scheduling"),
        }
        _exact(
            scheduling_raw,
            {
                "mode",
                "inference_timeout_s",
                "execution_timeout_s",
                "poll_interval_s",
                "trigger_after_applied_frames",
                "horizon_frames",
                "max_requests",
                "observation_timeout_s",
                "pause_simulation_during_inference",
            },
            "config.scheduling",
        )
        mode = _string(scheduling_raw["mode"], "config.scheduling.mode")
        if mode not in {"sequential", "receding_horizon"}:
            raise ModelConfigurationError("config.scheduling.mode is unsupported")
        freeze = scheduling_raw["pause_simulation_during_inference"]
        if type(freeze) is not bool:
            raise ModelConfigurationError("pause_simulation_during_inference must be boolean")
        if freeze and mode != "sequential":
            raise ModelConfigurationError("physics freeze supports sequential scheduling only")
        maximum = scheduling_raw["max_requests"]
        max_requests = None if maximum is None else _int(maximum, "config.scheduling.max_requests", 1, 1_000_000)
        trigger = _int(
            scheduling_raw["trigger_after_applied_frames"],
            "config.scheduling.trigger_after_applied_frames",
            1,
            1_000_000,
        )
        horizon = _int(scheduling_raw["horizon_frames"], "config.scheduling.horizon_frames", 1, 1_000_000)
        if mode == "receding_horizon" and trigger >= horizon:
            raise ModelConfigurationError("receding_horizon trigger must be smaller than horizon_frames")
        execution_timeout = scheduling_raw["execution_timeout_s"]
        scheduling = ModelSchedulingConfig(
            mode=mode,
            pause_simulation_during_inference=freeze,
            inference_timeout_s=_number(
                scheduling_raw["inference_timeout_s"], "config.scheduling.inference_timeout_s", 0.001, 3600.0
            ),
            execution_timeout_s=(
                None
                if execution_timeout is None
                else _number(execution_timeout, "config.scheduling.execution_timeout_s", 0.001, 86_400.0)
            ),
            poll_interval_s=_number(
                scheduling_raw["poll_interval_s"], "config.scheduling.poll_interval_s", 0.0001, 10.0
            ),
            trigger_after_applied_frames=trigger,
            horizon_frames=horizon,
            max_requests=max_requests,
            observation_timeout_s=_number(
                scheduling_raw["observation_timeout_s"], "config.scheduling.observation_timeout_s", 0.001, 3600.0
            ),
        )
        return cls(
            policy=policy,
            transport=transport,
            observation_channels=observation_channels,
            scheduling=scheduling,
        )


def _component(
    value: object,
    label: str,
    *,
    prefix: str,
    api_version: str,
    entry_point_group: str,
) -> LockedComponentReference:
    raw = _mapping(value, label)
    _exact(
        raw,
        {
            "schema",
            "identity",
            "version",
            "variant",
            "manifest_sha256",
            "api_version",
            "capability_digest",
            "distribution",
            "distribution_version",
            "entry_point_group",
            "entry_point_name",
            "entry_point_value",
            "config",
        },
        label,
    )
    if raw["schema"] != _LOCK_SCHEMA:
        raise ModelConfigurationError(f"{label}.schema must equal {_LOCK_SCHEMA}")
    identity = _string(raw["identity"], f"{label}.identity")
    if not identity.startswith(prefix):
        raise ModelConfigurationError(f"{label}.identity must start with {prefix}")
    version = _string(raw["version"], f"{label}.version")
    if _VERSION.fullmatch(version) is None:
        raise ModelConfigurationError(f"{label}.version must be an exact semantic version")
    variant = _string(raw["variant"], f"{label}.variant")
    manifest_sha256 = _string(raw["manifest_sha256"], f"{label}.manifest_sha256")
    if _MANIFEST_DIGEST.fullmatch(manifest_sha256) is None:
        raise ModelConfigurationError(f"{label}.manifest_sha256 must be lowercase sha256 hex")
    if raw["api_version"] != api_version:
        raise ModelConfigurationError(f"{label}.api_version must equal {api_version}")
    distribution = _string(raw["distribution"], f"{label}.distribution")
    distribution_version = _string(raw["distribution_version"], f"{label}.distribution_version")
    if raw["entry_point_group"] != entry_point_group:
        raise ModelConfigurationError(f"{label}.entry_point_group must equal {entry_point_group}")
    entry_point_name = _string(raw["entry_point_name"], f"{label}.entry_point_name")
    entry_point_value = _string(raw["entry_point_value"], f"{label}.entry_point_value")
    if entry_point_value.count(":") != 1:
        raise ModelConfigurationError(f"{label}.entry_point_value must be module:factory")
    capability_digest = _string(raw["capability_digest"], f"{label}.capability_digest")
    if _CAPABILITY_DIGEST.fullmatch(capability_digest) is None:
        raise ModelConfigurationError(f"{label}.capability_digest must use sha256:<lowercase-hex>")
    config = _mapping(raw["config"], f"{label}.config")
    return LockedComponentReference(
        schema=_LOCK_SCHEMA,
        identity=identity,
        version=version,
        variant=variant,
        manifest_sha256=manifest_sha256,
        api_version=api_version,
        capability_digest=capability_digest,
        distribution=distribution,
        distribution_version=distribution_version,
        entry_point_group=entry_point_group,
        entry_point_name=entry_point_name,
        entry_point_value=entry_point_value,
        config=_freeze_mapping(config),
    )


def _mapping(value: object, label: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping) or any(type(key) is not str for key in value):
        raise ModelConfigurationError(f"{label} must be a string-keyed mapping")
    return value


def _exact(value: Mapping[str, object], fields: set[str], label: str) -> None:
    if set(value) != fields:
        missing = ", ".join(sorted(fields - set(value))) or "<none>"
        unexpected = ", ".join(sorted(set(value) - fields)) or "<none>"
        raise ModelConfigurationError(f"{label} fields are invalid; missing={missing}; unexpected={unexpected}")


def _string(value: object, label: str) -> str:
    if type(value) is not str or not value:
        raise ModelConfigurationError(f"{label} must be a non-empty string")
    return value


def _number(value: object, label: str, minimum: float, maximum: float) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ModelConfigurationError(f"{label} must be finite numeric")
    result = float(value)
    if not math.isfinite(result) or not minimum <= result <= maximum:
        raise ModelConfigurationError(f"{label} must be in [{minimum}, {maximum}]")
    return result


def _int(value: object, label: str, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ModelConfigurationError(f"{label} must be an integer in [{minimum}, {maximum}]")
    return value


def _freeze_mapping(value: Mapping[str, object]) -> Mapping[str, object]:
    return MappingProxyType({key: _freeze(value[key]) for key in sorted(value)})


def _freeze(value: object) -> object:
    if value is None or type(value) in {str, bool, int}:
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise ModelConfigurationError("component config numbers must be finite")
        return value
    if isinstance(value, Mapping):
        return _freeze_mapping(_mapping(value, "component config mapping"))
    if isinstance(value, (list, tuple)) and type(value) in {list, tuple}:
        return tuple(_freeze(item) for item in value)
    raise ModelConfigurationError(f"component config contains unsupported {type(value).__name__}")


__all__ = (
    "LockedComponentReference",
    "ModelConfigurationError",
    "ModelHostConfig",
    "ModelSchedulingConfig",
)
