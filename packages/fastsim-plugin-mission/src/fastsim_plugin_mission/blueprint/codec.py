"""Strict YAML/JSON transport for the same authoritative Blueprint document."""

from __future__ import annotations

import json
import re
from collections.abc import Mapping
from typing import Any, cast

import yaml

from fastsim_plugin_mission.blueprint.compiler import blueprint_to_dict, compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, CompiledBlueprint


class _StrictLoader(yaml.SafeLoader):  # type: ignore[misc]
    def compose_node(self, parent: Any, index: Any) -> Any:
        if self.check_event(yaml.AliasEvent):
            raise BlueprintCompileError("YAML_ALIAS_FORBIDDEN", "$", "YAML aliases are not part of Blueprint authoring")
        event = self.peek_event()
        if getattr(event, "anchor", None) is not None:
            raise BlueprintCompileError(
                "YAML_ANCHOR_FORBIDDEN", "$", "use node IDs or subgraphs instead of YAML anchors"
            )
        if getattr(event, "tag", None) is not None:
            raise BlueprintCompileError("YAML_TAG_FORBIDDEN", "$", "explicit YAML tags are not supported")
        return super().compose_node(parent, index)

    def construct_mapping(self, node: yaml.MappingNode, deep: bool = False) -> dict[str, object]:
        result: dict[str, object] = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            if type(key) is not str:
                raise BlueprintCompileError("YAML_KEY_INVALID", "$", "YAML mapping keys must be strings")
            if key in result:
                raise BlueprintCompileError("DUPLICATE_KEY", f"$.{key}", "mapping key occurs more than once")
            result[key] = self.construct_object(value_node, deep=deep)
        return result


# YAML 1.2-compatible booleans: words such as on/off/yes/no remain strings.
_StrictLoader.yaml_implicit_resolvers = {
    key: [(tag, pattern) for tag, pattern in values if tag != "tag:yaml.org,2002:bool"]
    for key, values in yaml.SafeLoader.yaml_implicit_resolvers.items()
}
_StrictLoader.add_implicit_resolver(
    "tag:yaml.org,2002:bool",
    re.compile(r"^(?:true|True|TRUE|false|False|FALSE)$"),
    list("tTfF"),
)


def _pairs(pairs: list[tuple[str, object]]) -> dict[str, object]:
    result: dict[str, object] = {}
    for key, value in pairs:
        if key in result:
            raise BlueprintCompileError("DUPLICATE_KEY", f"$.{key}", "mapping key occurs more than once")
        result[key] = value
    return result


def _constant(value: str) -> object:
    raise BlueprintCompileError("VALUE_INVALID", "$", f"non-finite JSON value {value} is not supported")


def loads_blueprint(
    text: str,
    format: str = "yaml",
    *,
    metric_descriptors: Mapping[str, Mapping[str, object]] | None = None,
) -> CompiledBlueprint:
    """Parse and compile with bounded text and no executable YAML extensions."""

    if type(text) is not str or len(text.encode("utf-8")) > 8 * 1_048_576:
        raise BlueprintCompileError("DOCUMENT_BUDGET_EXCEEDED", "$", "document must be UTF-8 text of at most eight MiB")
    try:
        if format == "yaml":
            document = yaml.load(text, Loader=_StrictLoader)
        elif format == "json":
            document = json.loads(text, object_pairs_hook=_pairs, parse_constant=_constant)
        else:
            raise BlueprintCompileError("FORMAT_UNSUPPORTED", "$", "expected yaml or json")
    except BlueprintCompileError:
        raise
    except (yaml.YAMLError, ValueError, RecursionError) as error:
        raise BlueprintCompileError("DOCUMENT_PARSE_FAILED", "$", str(error)) from error
    return compile_blueprint(document, metric_descriptors=metric_descriptors)


def dumps_blueprint(blueprint: CompiledBlueprint, format: str = "yaml") -> str:
    """Serialize normalized logic; editor layout and round-trip text live elsewhere."""

    document = blueprint_to_dict(blueprint)
    if format == "yaml":
        return cast(str, yaml.safe_dump(document, allow_unicode=True, sort_keys=False))
    if format == "json":
        return json.dumps(document, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
    raise BlueprintCompileError("FORMAT_UNSUPPORTED", "$", "expected yaml or json")


__all__ = ("dumps_blueprint", "loads_blueprint")
