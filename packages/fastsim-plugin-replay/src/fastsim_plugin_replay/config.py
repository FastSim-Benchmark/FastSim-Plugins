"""Strict runtime projection of Replay's render-first component config."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Literal, cast

from ._contract import ARTIFACT_ID, MAX_INPUT_BYTES_HARD
from .command import ReplayExecutionConfig
from .visibility import visibility_requests

ReplayMode = Literal["render", "resimulate"]
MAX_RENDER_FRAMES_HARD = 10_000_000
MAX_RENDER_STATE_BYTES_HARD = 1 << 40


@dataclass(frozen=True, slots=True)
class RenderExecutionConfig:
    max_frames: int
    max_bytes: int
    completion_timeout_s: float
    control_only: bool = False
    component_overrides: tuple[tuple[str, str], ...] = ()
    source_data: str = "none"
    timeline: str = "source"
    enable_global_illumination: bool = True
    enable_ambient_occlusion: bool = True
    compatibility: str = "strict"
    visibility_overrides: tuple[Mapping[str, str], ...] = ()


@dataclass(frozen=True, slots=True)
class ReplayConfig:
    mode: ReplayMode
    execution: ReplayExecutionConfig
    render: RenderExecutionConfig
    input_max_bytes: int
    source_sha256: str

    @classmethod
    def from_mapping(cls, value: object) -> ReplayConfig:
        if not isinstance(value, Mapping):
            raise TypeError("Replay config must be a mapping")
        expected = {"mode", "execution", "input", "render", "source", "timing"}
        if frozenset(value) != expected:
            raise ValueError("Replay config must contain exactly mode/source/timing/execution/render/input")
        mode = value["mode"]
        if mode not in {"render", "resimulate"}:
            raise ValueError("Replay mode must be render or resimulate")
        source = _section(value, "source", {"sha256", "uri"})
        timing = _section(value, "timing", {"mode", "speed"})
        execution = _section(value, "execution", {"chunk_timeout_s", "max_in_flight", "mode"})
        render = value.get("render")
        render_fields = {"completion_timeout_s", "max_bytes", "max_frames"}
        if not isinstance(render, Mapping) or not render_fields <= render.keys() <= render_fields | {
            "control_only",
            "component_overrides",
            "visibility_overrides",
            "source_data",
            "compatibility",
            "timeline",
            "enable_global_illumination",
            "enable_ambient_occlusion",
        }:
            raise ValueError("Replay config.render has invalid fields")
        compatibility = render.get("compatibility", "strict")
        if compatibility not in {"strict", "structural"} or (compatibility != "strict" and mode != "render"):
            raise ValueError("Replay structural compatibility is only valid in render mode")
        visibility = visibility_requests(render.get("visibility_overrides", ()), mode=mode, compatibility=compatibility)
        source_data = render.get("source_data", "none")
        if source_data not in {"none", "retained_frames"} or (source_data != "none" and mode != "render"):
            raise ValueError("Replay render.source_data must be none or retained_frames in render mode")
        timeline = render.get("timeline", "source")
        if timeline not in {"source", "compact"} or (timeline == "compact" and source_data != "retained_frames"):
            raise ValueError("Replay render.timeline compact requires retained_frames source_data")
        quality = {}
        for name in ("enable_global_illumination", "enable_ambient_occlusion"):
            quality[name] = render.get(name, True)
            if type(quality[name]) is not bool:
                raise ValueError(f"Replay render.{name} must be a boolean")
        control_only = render.get("control_only", False)
        if type(control_only) is not bool:
            raise ValueError("Replay render.control_only must be a boolean")
        if control_only and mode != "render":
            raise ValueError("Replay render.control_only requires mode render")
        overrides = render.get("component_overrides", ())
        if not isinstance(overrides, (list, tuple)) or len(overrides) > 1:
            raise ValueError("Replay render.component_overrides permits at most one robot manifest pair")
        pairs = []
        for pair in overrides:
            if not isinstance(pair, Mapping) or set(pair) != {"source_sha256", "target_sha256"}:
                raise ValueError("Replay render.component_overrides requires source_sha256/target_sha256")
            values = (pair["source_sha256"], pair["target_sha256"])
            if any(type(v) is not str or len(v) != 64 or any(c not in "0123456789abcdef" for c in v) for v in values):
                raise ValueError("Replay render.component_overrides requires lowercase SHA-256 values")
            pairs.append(values)
        if pairs and mode != "render":
            raise ValueError("Replay render.component_overrides requires mode render")
        input_config = _section(value, "input", {"max_bytes"})
        uri = source["uri"]
        sha256 = source["sha256"]
        input_max_bytes = _exact_int(input_config["max_bytes"], "input.max_bytes", 1, MAX_INPUT_BYTES_HARD)
        if uri != f"artifact://{ARTIFACT_ID}":
            raise ValueError("compiled Replay source.uri must be artifact://recording")
        if (
            type(sha256) is not str
            or len(sha256) != 64
            or any(character not in "0123456789abcdef" for character in sha256)
        ):
            raise ValueError("Replay source.sha256 must be a lowercase SHA-256")
        replay_execution = ReplayExecutionConfig(
            timing_mode=timing["mode"],
            speed=_positive_finite(timing["speed"], "timing.speed", maximum=1000.0),
            execution_mode=execution["mode"],
            chunk_timeout_s=_positive_finite(
                execution["chunk_timeout_s"],
                "execution.chunk_timeout_s",
                maximum=3600.0,
            ),
            max_in_flight=cast(int, execution["max_in_flight"]),
        )
        if mode == "render" and (replay_execution.timing_mode != "as_fast_as_valid" or replay_execution.speed != 1.0):
            raise ValueError(
                "Replay mode render requires timing.mode=as_fast_as_valid and speed=1.0; "
                "recorded timing applies only to mode resimulate"
            )
        render_execution = RenderExecutionConfig(
            control_only=control_only,
            component_overrides=tuple(pairs),
            source_data=source_data,
            compatibility=compatibility,
            visibility_overrides=visibility,
            timeline=timeline,
            enable_global_illumination=quality["enable_global_illumination"],
            enable_ambient_occlusion=quality["enable_ambient_occlusion"],
            max_frames=_exact_int(render["max_frames"], "render.max_frames", 1, MAX_RENDER_FRAMES_HARD),
            max_bytes=_exact_int(render["max_bytes"], "render.max_bytes", 1, MAX_RENDER_STATE_BYTES_HARD),
            completion_timeout_s=_positive_finite(
                render["completion_timeout_s"],
                "render.completion_timeout_s",
                maximum=3600.0,
            ),
        )
        return cls(
            mode=cast(ReplayMode, mode),
            execution=replay_execution,
            render=render_execution,
            input_max_bytes=input_max_bytes,
            source_sha256=sha256,
        )


def _section(config: Mapping[str, Any], key: str, fields: set[str]) -> Mapping[str, Any]:
    value = config.get(key)
    if not isinstance(value, Mapping) or frozenset(value) != fields:
        raise ValueError(f"Replay config.{key} has invalid fields")
    return value


def _exact_int(value: object, label: str, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"Replay {label} must be an exact integer in [{minimum}, {maximum}]")
    return value


def _positive_finite(value: object, label: str, *, maximum: float) -> float:
    if type(value) not in {int, float}:
        raise ValueError(f"Replay {label} must be a positive finite exact number")
    numeric = float(cast(int | float, value))
    if not math.isfinite(numeric) or not 0.0 < numeric <= maximum:
        raise ValueError(f"Replay {label} must be in (0, {maximum}]")
    return numeric


__all__ = (
    "MAX_RENDER_FRAMES_HARD",
    "MAX_RENDER_STATE_BYTES_HARD",
    "RenderExecutionConfig",
    "ReplayConfig",
    "ReplayMode",
)
