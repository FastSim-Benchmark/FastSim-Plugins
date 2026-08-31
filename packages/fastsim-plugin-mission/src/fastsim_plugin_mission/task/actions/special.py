"""The closed V1 Action `special` schema."""

from __future__ import annotations

from dataclasses import dataclass

from fastsim_plugin_mission.task.config._validation import (
    as_mapping,
    as_non_empty_string,
    as_sequence,
    child_path,
    reject_unknown_fields,
    require_fields,
)
from fastsim_plugin_mission.task.errors import ConfigurationError


@dataclass(frozen=True, slots=True)
class PoseBinding:
    """Motion names that must use the same PoseEntry candidate name."""

    motions: tuple[str, ...]

    def __post_init__(self) -> None:
        if not isinstance(self.motions, tuple):
            raise TypeError("PoseBinding motions must be a tuple")
        if len(self.motions) < 2:
            raise ValueError("PoseBinding must contain at least two Motion names")
        if any(not isinstance(name, str) or not name.strip() for name in self.motions):
            raise ValueError("PoseBinding Motion names must be non-empty strings")
        if len(set(self.motions)) != len(self.motions):
            raise ValueError("PoseBinding Motion names must be unique")


@dataclass(frozen=True, slots=True)
class ActionSpecial:
    """Closed V1 special configuration for cross-Motion pose bindings."""

    pose_bindings: tuple[PoseBinding, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.pose_bindings, tuple):
            raise TypeError("special.pose_bindings must be a tuple")
        if any(not isinstance(binding, PoseBinding) for binding in self.pose_bindings):
            raise TypeError("pose_bindings must contain only PoseBinding values")
        all_names = [name for binding in self.pose_bindings for name in binding.motions]
        if len(all_names) != len(set(all_names)):
            raise ValueError("a Motion may belong to at most one pose binding")
        if not self.pose_bindings:
            raise ValueError("special must contain pose_bindings")


def decode_special(value: object, path: str) -> ActionSpecial:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"pose_bindings"}, path)
    require_fields(mapping, {"pose_bindings"}, path)
    bindings: list[PoseBinding] = []
    if "pose_bindings" in mapping:
        binding_values = as_sequence(
            mapping["pose_bindings"], child_path(path, "pose_bindings")
        )
        for index, raw_binding in enumerate(binding_values):
            binding_path = child_path(child_path(path, "pose_bindings"), index)
            binding_mapping = as_mapping(raw_binding, binding_path)
            reject_unknown_fields(binding_mapping, {"motions"}, binding_path)
            require_fields(binding_mapping, {"motions"}, binding_path)
            names_value = as_sequence(
                binding_mapping["motions"], child_path(binding_path, "motions")
            )
            names = tuple(
                as_non_empty_string(
                    name,
                    child_path(child_path(binding_path, "motions"), i),
                )
                for i, name in enumerate(names_value)
            )
            try:
                bindings.append(PoseBinding(motions=names))
            except (TypeError, ValueError) as error:
                raise ConfigurationError(binding_path, str(error)) from error
    try:
        return ActionSpecial(pose_bindings=tuple(bindings))
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def encode_special(value: ActionSpecial) -> dict[str, object]:
    return {
        "pose_bindings": [
            {"motions": list(binding.motions)} for binding in value.pose_bindings
        ]
    }
