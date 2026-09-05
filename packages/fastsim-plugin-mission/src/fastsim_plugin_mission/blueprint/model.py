"""Simulator-independent immutable Mission Blueprint compiler values."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from fastsim_plugin_mission.task.config.models import ActionConfig
    from fastsim_plugin_mission.task.motions.models import MotionConfig


class BlueprintCompileError(ValueError):
    """A stable business diagnostic suitable for an editor location marker."""

    def __init__(self, code: str, path: str, message: str) -> None:
        self.code = code
        self.path = path
        self.message = message
        super().__init__(f"{path}: {message}")


def freeze_value(value: object) -> object:
    """Detach JSON-like values into recursively immutable containers."""

    if isinstance(value, Mapping):
        return MappingProxyType({str(key): freeze_value(item) for key, item in value.items()})
    if isinstance(value, (list, tuple)):
        return tuple(freeze_value(item) for item in value)
    return value


def thaw_value(value: object) -> object:
    """Return a detached mutable document, never the compiler's owned state."""

    if isinstance(value, Mapping):
        return {str(key): thaw_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [thaw_value(item) for item in value]
    return value


@dataclass(frozen=True, slots=True)
class BlueprintNode:
    id: str
    kind: str
    config: Mapping[str, object]
    scope: tuple[str, ...]
    outputs: Mapping[str, str]
    action: ActionConfig | None = None
    motion: MotionConfig | None = None


@dataclass(frozen=True, slots=True)
class ExecutableLeaf:
    """An admission inventory entry, not a linearized execution instruction."""

    node_id: str
    graph_path: tuple[str, ...]
    kind: str
    robot: str
    action: ActionConfig | None = None
    motion: MotionConfig | None = None
    member_id: str | None = None


@dataclass(frozen=True, slots=True)
class BlueprintEdge:
    """One version-2 control edge; parameter bindings remain separate."""

    id: str
    from_node: str
    from_port: str
    to_node: str
    to_input: str | None = None


@dataclass(frozen=True, slots=True)
class BlueprintJoin:
    """Statically proven branch ownership for one fork/terminal-port pair."""

    node_id: str
    mode: str
    fork_node: str
    fork_port: str
    inputs: tuple[str, ...]
    branches: Mapping[str, str]
    owned_nodes: Mapping[str, tuple[str, ...]]


@dataclass(frozen=True, slots=True)
class CompiledBlueprint:
    schema: str
    name: str
    entry: str
    nodes: Mapping[str, BlueprintNode]
    inputs: Mapping[str, Mapping[str, object]]
    subgraphs: Mapping[str, CompiledBlueprint]
    limits: Mapping[str, object]
    digest: str
    document: Mapping[str, object]
    leaves: tuple[ExecutableLeaf, ...]
    outputs: Mapping[str, object] = field(default_factory=lambda: MappingProxyType({}))
    output_types: Mapping[str, str] = field(default_factory=lambda: MappingProxyType({}))
    edges: tuple[BlueprintEdge, ...] = ()
    joins: Mapping[str, BlueprintJoin] = field(default_factory=lambda: MappingProxyType({}))


__all__ = (
    "BlueprintCompileError",
    "BlueprintEdge",
    "BlueprintJoin",
    "BlueprintNode",
    "CompiledBlueprint",
    "ExecutableLeaf",
    "freeze_value",
    "thaw_value",
)
