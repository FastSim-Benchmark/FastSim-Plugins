"""Admission of the Mission-owned Blueprint runtime and artifact settings."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import cast

from .model import freeze_value


@dataclass(frozen=True, slots=True)
class BlueprintSettings:
    inputs: Mapping[str, object]
    require_evaluation_pass: bool
    control_enabled: bool
    artifact_directory: Path | None

    @classmethod
    def from_document(cls, value: object) -> BlueprintSettings:
        if value is None:
            value = {}
        if not isinstance(value, Mapping) or set(value) - {
            "inputs", "require_evaluation_pass", "control_enabled", "artifact_directory"
        }:
            raise ValueError("blueprint runtime settings contain unsupported fields")
        inputs = value.get("inputs", {})
        required = value.get("require_evaluation_pass", False)
        control = value.get("control_enabled", True)
        directory = value.get("artifact_directory")
        if not isinstance(inputs, Mapping) or any(type(key) is not str for key in inputs):
            raise ValueError("blueprint.inputs must be an object with string keys")
        if type(required) is not bool or type(control) is not bool:
            raise ValueError("Blueprint evaluation and control flags must be boolean")
        if directory is not None and (type(directory) is not str or not Path(directory).is_absolute()):
            raise ValueError("blueprint.artifact_directory must be an absolute directory path")
        return cls(
            cast(Mapping[str, object], freeze_value(inputs)), required, control,
            None if directory is None else Path(directory),
        )
