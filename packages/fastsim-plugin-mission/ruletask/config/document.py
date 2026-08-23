"""Safe JSON/YAML syntax handling and strict Task envelope validation."""

from __future__ import annotations

from collections.abc import Mapping
from enum import StrEnum
import json
from pathlib import Path
from typing import cast

import yaml

from ruletask.config._validation import (
    as_int,
    as_mapping,
    as_non_empty_string,
    as_sequence,
    child_path,
    reject_unknown_fields,
    require_fields,
    require_first_field,
)
from ruletask.config.enums import ActionType
from ruletask.config.policy import policy_from_dict
from ruletask.errors import ConfigurationError


class SerializationFormat(StrEnum):
    JSON = "json"
    YAML = "yaml"


def _coerce_format(value: SerializationFormat | str) -> SerializationFormat:
    try:
        return SerializationFormat(value)
    except ValueError as error:
        raise ValueError(f"unsupported serialization format: {value!r}") from error


def parse_document(
    text: str,
    format: SerializationFormat | str,
    *,
    source: str = "<memory>",
) -> Mapping[str, object]:
    """Parse syntax safely and require a string-keyed mapping root."""

    selected = _coerce_format(format)
    try:
        if selected is SerializationFormat.JSON:
            value = json.loads(text)
        else:
            value = yaml.safe_load(text)
    except (json.JSONDecodeError, yaml.YAMLError) as error:
        raise ConfigurationError("$", f"cannot parse {source}: {error}") from error
    return as_mapping(value, "$")


def load_document(path: str | Path) -> Mapping[str, object]:
    source = Path(path)
    suffix = source.suffix.lower()
    if suffix == ".json":
        format = SerializationFormat.JSON
    elif suffix in {".yaml", ".yml"}:
        format = SerializationFormat.YAML
    else:
        raise ValueError(f"cannot infer serialization format from {source}")
    return parse_document(source.read_text(encoding="utf-8"), format, source=str(source))


def dump_document(
    value: Mapping[str, object],
    format: SerializationFormat | str,
) -> str:
    selected = _coerce_format(format)
    if selected is SerializationFormat.JSON:
        return json.dumps(value, indent=2, ensure_ascii=False) + "\n"
    return cast(
        str,
        yaml.safe_dump(
            dict(value),
            sort_keys=False,
            allow_unicode=True,
            default_flow_style=False,
        ),
    )


def validate_task_envelope(value: object) -> Mapping[str, object]:
    """Validate fields that do not depend on Motion DTO implementations."""

    root = as_mapping(value, "$")
    require_first_field(root, "format_version", "$")
    reject_unknown_fields(root, {"format_version", "name", "actions", "policy"}, "$")
    require_fields(root, {"format_version", "name", "actions"}, "$")

    version = as_int(root["format_version"], "$.format_version")
    if version != 1:
        raise ConfigurationError("$.format_version", "only format_version 1 is supported")
    as_non_empty_string(root["name"], "$.name")
    if "policy" in root:
        policy_from_dict(root["policy"])

    action_values = as_sequence(root["actions"], "$.actions")
    if not action_values:
        raise ConfigurationError("$.actions", "must not be empty")

    names: set[str] = set()
    for index, raw_action in enumerate(action_values):
        action_path = child_path("$.actions", index)
        action = as_mapping(raw_action, action_path)
        require_first_field(action, "name", action_path)
        reject_unknown_fields(
            action,
            {"name", "type", "robot", "motions", "special"},
            action_path,
        )
        require_fields(action, {"name", "type", "robot", "motions"}, action_path)
        name = as_non_empty_string(action["name"], child_path(action_path, "name"))
        if name in names:
            raise ConfigurationError(
                child_path(action_path, "name"),
                f"duplicate Action name {name!r}",
            )
        names.add(name)
        action_type = as_non_empty_string(
            action["type"], child_path(action_path, "type")
        )
        try:
            ActionType(action_type)
        except ValueError as error:
            allowed = ", ".join(member.value for member in ActionType)
            raise ConfigurationError(
                child_path(action_path, "type"),
                f"unsupported Action type {action_type!r}; expected one of: {allowed}",
            ) from error
        as_non_empty_string(action["robot"], child_path(action_path, "robot"))
        motions = as_mapping(action["motions"], child_path(action_path, "motions"))
        if not motions:
            raise ConfigurationError(
                child_path(action_path, "motions"), "must not be empty"
            )
    return root
