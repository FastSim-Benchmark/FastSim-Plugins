"""Strict runtime projection of the frozen Record component config schema."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any

from fastsim_recording_format import FSRLimits

from .model import LaneName, OverloadPolicy


class RecordConfigurationError(ValueError):
    pass


@dataclass(frozen=True, slots=True)
class QueueConfig:
    max_items: int
    max_bytes: int
    overload: OverloadPolicy


@dataclass(frozen=True, slots=True)
class ObservationSelection:
    channel: str
    required: bool
    every_n_samples: int


@dataclass(frozen=True, slots=True)
class CameraSelection:
    rgb: str
    intrinsics: str
    translation: str
    quaternion_xyzw: str
    required: bool
    every_n_samples: int
    encoding: str
    quality: int | None


@dataclass(frozen=True, slots=True)
class RenderStateSelection:
    """Optional simulation-time state capture used by Replay render mode."""

    enabled: bool
    rate_hz: float


@dataclass(frozen=True, slots=True)
class GeometrySelection:
    """Optional scene geometry capture for simulator-free FSR inspection."""

    enabled: bool
    rate_hz: float


@dataclass(frozen=True, slots=True)
class StreamsConfig:
    lifecycle: bool
    events: bool
    control: bool
    observation_mode: str
    observations: Mapping[str, ObservationSelection]
    cameras: Mapping[str, CameraSelection]
    render_state: RenderStateSelection
    geometry: GeometrySelection


@dataclass(frozen=True, slots=True)
class BatchingConfig:
    max_items: int
    max_bytes: int
    max_sim_duration_s: float


@dataclass(frozen=True, slots=True)
class FinalizeConfig:
    requested_timeout_s: float
    preserve_incomplete: bool
    postprocessors: Mapping[str, Mapping[str, Any]]


@dataclass(frozen=True, slots=True)
class RecordConfig:
    output_name: str
    integrity: str
    streams: StreamsConfig
    queues: Mapping[LaneName, QueueConfig]
    batching: BatchingConfig
    finalize: FinalizeConfig
    replay_source_data: bool = False
    replay_observation_overrides: tuple[str, ...] = ()
    compression: str = "auto"
    appearance: str = "auto"
    limits: FSRLimits = field(default_factory=FSRLimits)

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> RecordConfig:
        root = _mapping(value, "config")
        _required_and_optional(
            root,
            {"output", "streams", "queues", "batching", "finalize"},
            {"integrity", "replay_source_data", "replay_observation_overrides", "compression", "appearance", "limits"},
            "config",
        )
        output = _mapping(root["output"], "config.output")
        _exact(output, {"name"}, "config.output")
        output_name = _string(output["name"], "config.output.name")
        integrity = _string(root.get("integrity", "structural"), "config.integrity")
        if integrity not in {"structural", "fast", "strong"}:
            raise RecordConfigurationError("config.integrity must be structural, fast, or strong")

        appearance = _string(root.get("appearance", "auto"), "config.appearance")
        if appearance not in {"auto", "required", "off"}:
            raise RecordConfigurationError("config.appearance must be auto, required, or off")
        compression = _string(root.get("compression", "auto"), "config.compression")
        from .compression import resolve_compression
        try:
            resolve_compression(compression, integrity)
        except ValueError as exc:
            raise RecordConfigurationError(f"config.compression: {exc}") from exc

        stream_value = _mapping(root["streams"], "config.streams")
        _required_and_optional(
            stream_value,
            {"lifecycle", "events", "control", "observations", "cameras", "render_state"},
            {"geometry"},
            "config.streams",
        )
        observations_value = _mapping(stream_value["observations"], "config.streams.observations")
        _exact(observations_value, {"mode", "include"}, "config.streams.observations")
        mode = _string(observations_value["mode"], "config.streams.observations.mode")
        if mode not in {"none", "all_numeric", "explicit"}:
            raise RecordConfigurationError("config.streams.observations.mode is invalid")
        include_value = _mapping(observations_value["include"], "config.streams.observations.include")
        observations: dict[str, ObservationSelection] = {}
        for name, raw in include_value.items():
            name = _string(name, "observation selection name")
            selected = _mapping(raw, f"config.streams.observations.include.{name}")
            _exact(selected, {"channel", "required", "every_n_samples"}, f"observation selection {name}")
            observations[name] = ObservationSelection(
                channel=_string(selected["channel"], f"observation selection {name}.channel"),
                required=_bool(selected["required"], f"observation selection {name}.required"),
                every_n_samples=_int(
                    selected["every_n_samples"],
                    f"observation selection {name}.every_n_samples",
                    1,
                    1,
                ),
            )
        if mode == "none" and observations:
            raise RecordConfigurationError("observation include must be empty when mode is none")
        if mode == "explicit" and not observations:
            raise RecordConfigurationError("explicit observation mode requires at least one include entry")

        cameras_value = _mapping(stream_value["cameras"], "config.streams.cameras")
        cameras: dict[str, CameraSelection] = {}
        camera_required_fields = {
            "rgb",
            "intrinsics",
            "translation",
            "quaternion_xyzw",
            "required",
            "every_n_samples",
        }
        camera_optional_fields = {"encoding", "quality"}
        for name, raw in cameras_value.items():
            name = _string(name, "camera selection name")
            selected = _mapping(raw, f"config.streams.cameras.{name}")
            _required_and_optional(
                selected,
                camera_required_fields,
                camera_optional_fields,
                f"camera selection {name}",
            )
            encoding = _string(selected.get("encoding", "jpeg"), f"camera selection {name}.encoding")
            if encoding not in {"jpeg", "png"}:
                raise RecordConfigurationError(f"camera selection {name}.encoding must be 'jpeg' or 'png'")
            if encoding == "png":
                if "quality" in selected:
                    raise RecordConfigurationError(f"camera selection {name}.quality is valid only for jpeg")
                quality = None
            else:
                quality = _int(selected.get("quality", 92), f"camera selection {name}.quality", 1, 100)
            cameras[name] = CameraSelection(
                rgb=_string(selected["rgb"], f"camera selection {name}.rgb"),
                intrinsics=_string(selected["intrinsics"], f"camera selection {name}.intrinsics"),
                translation=_string(selected["translation"], f"camera selection {name}.translation"),
                quaternion_xyzw=_string(selected["quaternion_xyzw"], f"camera selection {name}.quaternion_xyzw"),
                required=_bool(selected["required"], f"camera selection {name}.required"),
                every_n_samples=_int(selected["every_n_samples"], f"camera selection {name}.every_n_samples", 1, 1),
                encoding=encoding,
                quality=quality,
            )
        render_state_value = _mapping(stream_value["render_state"], "config.streams.render_state")
        _exact(render_state_value, {"enabled", "rate_hz"}, "config.streams.render_state")
        render_state = RenderStateSelection(
            enabled=_bool(render_state_value["enabled"], "config.streams.render_state.enabled"),
            rate_hz=_number(render_state_value["rate_hz"], "config.streams.render_state.rate_hz", 0.0, 240.0),
        )
        geometry_value = _mapping(
            stream_value.get("geometry", {"enabled": False, "rate_hz": 30.0}),
            "config.streams.geometry",
        )
        _exact(geometry_value, {"enabled", "rate_hz"}, "config.streams.geometry")
        geometry = GeometrySelection(
            enabled=_bool(geometry_value["enabled"], "config.streams.geometry.enabled"),
            rate_hz=_number(geometry_value["rate_hz"], "config.streams.geometry.rate_hz", 0.0, 240.0),
        )
        streams = StreamsConfig(
            lifecycle=_bool(stream_value["lifecycle"], "config.streams.lifecycle"),
            events=_bool(stream_value["events"], "config.streams.events"),
            control=_bool(stream_value["control"], "config.streams.control"),
            observation_mode=mode,
            observations=MappingProxyType(observations),
            cameras=MappingProxyType(cameras),
            render_state=render_state,
            geometry=geometry,
        )

        queues_value = _mapping(root["queues"], "config.queues")
        _exact(queues_value, {"critical", "numeric", "media"}, "config.queues")
        queues: dict[LaneName, QueueConfig] = {}
        for lane in LaneName:
            raw = _mapping(queues_value[lane.value], f"config.queues.{lane.value}")
            _exact(raw, {"max_items", "max_bytes", "overload"}, f"config.queues.{lane.value}")
            try:
                overload = OverloadPolicy(_string(raw["overload"], f"config.queues.{lane.value}.overload"))
            except ValueError as error:
                raise RecordConfigurationError(f"config.queues.{lane.value}.overload is invalid") from error
            if lane is LaneName.CRITICAL and overload is not OverloadPolicy.FAIL_RUN:
                raise RecordConfigurationError("critical queue supports only fail_run")
            queues[lane] = QueueConfig(
                max_items=_int(raw["max_items"], f"config.queues.{lane.value}.max_items", 1, 65_536),
                max_bytes=_int(raw["max_bytes"], f"config.queues.{lane.value}.max_bytes", 1_048_576, 4_294_967_296),
                overload=overload,
            )

        batching_value = _mapping(root["batching"], "config.batching")
        _exact(batching_value, {"max_items", "max_bytes", "max_sim_duration_s"}, "config.batching")
        batching = BatchingConfig(
            max_items=_int(batching_value["max_items"], "config.batching.max_items", 1, 65_536),
            max_bytes=_int(batching_value["max_bytes"], "config.batching.max_bytes", 1_048_576, 67_108_864),
            max_sim_duration_s=_number(
                batching_value["max_sim_duration_s"], "config.batching.max_sim_duration_s", 0.0, 3600.0
            ),
        )

        finalize_value = _mapping(root["finalize"], "config.finalize")
        _exact(
            finalize_value,
            {"requested_timeout_s", "preserve_incomplete", "postprocessors"},
            "config.finalize",
        )
        postprocessors_value = _mapping(finalize_value["postprocessors"], "config.finalize.postprocessors")
        postprocessors: dict[str, Mapping[str, Any]] = {}
        for name, raw in postprocessors_value.items():
            name = _string(name, "postprocessor name")
            selected = _mapping(raw, f"postprocessor {name}")
            _exact(selected, {"kind", "required", "timeout_s", "config"}, f"postprocessor {name}")
            postprocessors[name] = MappingProxyType(
                {
                    "kind": _string(selected["kind"], f"postprocessor {name}.kind"),
                    "required": _bool(selected["required"], f"postprocessor {name}.required"),
                    "timeout_s": _number(selected["timeout_s"], f"postprocessor {name}.timeout_s", 0.0, 3600.0),
                    "config": _freeze_mapping(_mapping(selected["config"], f"postprocessor {name}.config")),
                }
            )
        finalize = FinalizeConfig(
            requested_timeout_s=_number(
                finalize_value["requested_timeout_s"], "config.finalize.requested_timeout_s", 0.0, 3600.0
            ),
            preserve_incomplete=_bool(finalize_value["preserve_incomplete"], "config.finalize.preserve_incomplete"),
            postprocessors=MappingProxyType(postprocessors),
        )
        overrides = root.get("replay_observation_overrides", ())
        if not isinstance(overrides, (list, tuple)) or any(type(k) is not str or not k for k in overrides):
            raise RecordConfigurationError("replay_observation_overrides must be a list of channel names")
        if len(set(overrides)) != len(overrides):
            raise RecordConfigurationError("replay_observation_overrides must be unique")
        limits_value = _mapping(root.get("limits", {}), "config.limits")
        _required_and_optional(limits_value, set(), {"max_index_bytes"}, "config.limits")
        limits = FSRLimits(max_index_bytes=_int(
            limits_value.get("max_index_bytes", FSRLimits().max_index_bytes),
            "config.limits.max_index_bytes", 1, 1_073_741_824,
        ))
        result = cls(output_name, integrity, streams, MappingProxyType(queues), batching, finalize,
                     _bool(root.get("replay_source_data", False), "config.replay_source_data"), tuple(overrides), compression, appearance, limits)
        if result.replay_source_data and (not streams.events or not streams.cameras):
            raise RecordConfigurationError("replay_source_data requires events and camera streams")
        if overrides:
            if not result.replay_source_data or streams.observation_mode == "none":
                raise RecordConfigurationError("replay_observation_overrides requires source merge and numeric recording")
            selected = {v.channel for v in streams.observations.values() if v.required}
            if streams.observation_mode == "explicit" and not set(overrides) <= selected:
                raise RecordConfigurationError("all replay observation overrides must be explicitly required")
        result.validate_loss_policy()
        return result

    def validate_loss_policy(self) -> None:
        numeric_required = (
            self.streams.observation_mode == "all_numeric"
            or any(selection.required for selection in self.streams.observations.values())
            or any(selection.required for selection in self.streams.cameras.values())
        )
        media_required = any(selection.required for selection in self.streams.cameras.values())
        for lane, required in ((LaneName.NUMERIC, numeric_required), (LaneName.MEDIA, media_required)):
            if required and self.queues[lane].overload is not OverloadPolicy.FAIL_RUN:
                raise RecordConfigurationError(
                    f"{lane.value} queue cannot use a lossy overload policy while it contains required streams"
                )


def _mapping(value: object, label: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise RecordConfigurationError(f"{label} must be an object")
    return value


def _exact(value: Mapping[str, Any], expected: set[str], label: str) -> None:
    actual = set(value)
    if actual != expected:
        raise RecordConfigurationError(
            f"{label} has invalid fields; missing={sorted(expected - actual)}, extra={sorted(actual - expected)}"
        )


def _required_and_optional(
    value: Mapping[str, Any],
    required: set[str],
    optional: set[str],
    label: str,
) -> None:
    actual = set(value)
    missing = required - actual
    extra = actual - required - optional
    if missing or extra:
        raise RecordConfigurationError(f"{label} has invalid fields; missing={sorted(missing)}, extra={sorted(extra)}")


def _string(value: object, label: str) -> str:
    if type(value) is not str or not value:
        raise RecordConfigurationError(f"{label} must be a non-empty exact string")
    return value


def _bool(value: object, label: str) -> bool:
    if type(value) is not bool:
        raise RecordConfigurationError(f"{label} must be boolean")
    return value


def _int(value: object, label: str, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise RecordConfigurationError(f"{label} must be an exact integer in [{minimum}, {maximum}]")
    return value


def _number(value: object, label: str, exclusive_minimum: float, maximum: float) -> float:
    if not isinstance(value, int | float) or isinstance(value, bool):
        raise RecordConfigurationError(f"{label} must be a finite number")
    result = float(value)
    if not math.isfinite(result) or not exclusive_minimum < result <= maximum:
        raise RecordConfigurationError(f"{label} must be in ({exclusive_minimum}, {maximum}]")
    return result


def _freeze_mapping(value: Mapping[str, Any]) -> Mapping[str, Any]:
    def freeze(item: object) -> Any:
        if item is None or type(item) in {bool, int, float, str}:
            return item
        if isinstance(item, Mapping):
            return MappingProxyType({_string(key, "config key"): freeze(nested) for key, nested in item.items()})
        if isinstance(item, list | tuple):
            return tuple(freeze(nested) for nested in item)
        raise RecordConfigurationError("postprocessor config must be deeply portable")

    return MappingProxyType({_string(key, "config key"): freeze(item) for key, item in value.items()})


__all__ = (
    "BatchingConfig",
    "CameraSelection",
    "FinalizeConfig",
    "ObservationSelection",
    "QueueConfig",
    "RecordConfig",
    "RecordConfigurationError",
    "RenderStateSelection",
    "StreamsConfig",
)
