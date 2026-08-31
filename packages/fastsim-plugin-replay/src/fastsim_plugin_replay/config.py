"""Strict runtime projection of Replay's render-first component config."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Literal, cast

from ._contract import ARTIFACT_ID, MAX_INPUT_BYTES_HARD
from .command import ReplayExecutionConfig

ReplayMode = Literal["render", "resimulate"]
MAX_RENDER_FRAMES_HARD = 10_000_000
MAX_RENDER_STATE_BYTES_HARD = 1 << 40


@dataclass(frozen=True, slots=True)
class RenderExecutionConfig:
    max_frames: int
    max_bytes: int
    completion_timeout_s: float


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
        render = _section(value, "render", {"completion_timeout_s", "max_bytes", "max_frames"})
        input_config = _section(value, "input", {"max_bytes"})
        uri = source["uri"]
        sha256 = source["sha256"]
        input_max_bytes = _exact_int(input_config["max_bytes"], "input.max_bytes", 1, MAX_INPUT_BYTES_HARD)
        if uri != f"artifact://{ARTIFACT_ID}":
            raise ValueError("compiled Replay source.uri must be artifact://recording")
        if type(sha256) is not str or len(sha256) != 64 or any(
            character not in "0123456789abcdef" for character in sha256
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
        if mode == "render" and (
            replay_execution.timing_mode != "as_fast_as_valid" or replay_execution.speed != 1.0
        ):
            raise ValueError(
                "Replay mode render requires timing.mode=as_fast_as_valid and speed=1.0; "
                "recorded timing applies only to mode resimulate"
            )
        render_execution = RenderExecutionConfig(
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
