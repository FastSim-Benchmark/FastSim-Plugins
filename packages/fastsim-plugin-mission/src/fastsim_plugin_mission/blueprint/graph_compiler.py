"""Compile flat nodes and named multi-target outlets into proven control regions."""

from __future__ import annotations

import hashlib
import json
from collections import defaultdict
from collections.abc import Mapping
from dataclasses import replace
from types import MappingProxyType
from typing import cast

from fastsim_plugin_mission.blueprint.compiler import (
    _DEFAULT_LIMITS,
    _RESERVED_OUTPUT_NAMES,
    Available,
    Flow,
    _error,
    _fields,
    _GraphCompiler,
    _identifier,
    _integer,
    _mapping,
    _merge,
    _seconds,
    _sequence,
)
from fastsim_plugin_mission.blueprint.model import (
    BlueprintEdge,
    BlueprintJoin,
    BlueprintNode,
    CompiledBlueprint,
    freeze_value,
    thaw_value,
)

SCHEMA_V3 = "mission-blueprint/3"
_GRAPH_FIELDS = frozenset({"schema", "name", "entry", "inputs", "subgraphs", "limits", "outputs"})
Fork = tuple[str, str]
# Each frame identifies the creating node, chosen port, and concrete outgoing edge.
Ownership = tuple[tuple[str, str, str], ...]


def _port(value: object, path: str) -> str:
    return _identifier(value, path)


def _nodes(document: Mapping[str, object], path: str) -> dict[str, object]:
    for field in ("nodes", "edges"):
        if field in document:
            raise _error("REMOVED_FIELD", f"{path}.{field}", "declare nodes directly and connections in next")
    return {key: value for key, value in document.items() if key not in _GRAPH_FIELDS}


class _EdgeGraphCompiler(_GraphCompiler):
    def __init__(
        self,
        document: dict[str, object],
        *,
        path: str,
        graph_path: tuple[str, ...],
        limits: dict[str, object],
        subgraphs: Mapping[str, CompiledBlueprint],
        metrics: Mapping[str, Mapping[str, object]] | None,
    ) -> None:
        super().__init__(
            document, path=path, graph_path=graph_path, limits=limits, subgraphs=subgraphs, metrics=metrics
        )
        self.edges: tuple[BlueprintEdge, ...] = ()
        self.outgoing: dict[Fork, list[BlueprintEdge]] = defaultdict(list)
        self.incoming: dict[str, list[BlueprintEdge]] = defaultdict(list)
        self.fork_joins: dict[Fork, str] = {}
        self.joins: dict[str, BlueprintJoin] = {}
        self.owners: dict[str, Ownership] = {}
        self.order: list[str] = []
        self.edge_owners: dict[str, Ownership] = {}
        self.flow_cache: dict[tuple[str, Available, tuple[tuple[str, str], ...], str | None], Flow] = {}
        self.back_edges: dict[str, tuple[str, ...]] = {}
        self.checkpoint_saves: dict[str, str] = {}
        self.checkpoint_values: dict[str, Available] = {}

    def _node(self, node_id: str, raw: object) -> BlueprintNode:
        path = self._path(node_id)
        config = _mapping(raw, path)
        connections = config.pop("next", {})
        lifecycle: dict[str, object] = {
            key: config.pop(key) for key in ("stop_when", "ready_after", "after", "feedback") if key in config
        }
        kind = config.get("kind")
        if kind in {"parallel", "branch", "evaluate", "wait", "retry", "loop"}:
            raise _error("NODE_KIND_REMOVED", f"{path}.kind", "use next connections and explicit checkpoint recovery")
        if kind == "switch":
            _fields(config, {"kind", "title", "cases", "match", "default", "timeout_s"},
                    {"kind", "cases", "match", "default"}, path)
            if config["match"] not in ("first", "all"):
                raise _error("SWITCH_MATCH_INVALID", f"{path}.match", "expected first or all")
            cases = _sequence(config["cases"], f"{path}.cases")
            if not cases or len(cases) > 128:
                raise _error("SWITCH_CASES_INVALID", f"{path}.cases", "expected 1 to 128 named conditions")
            names = []
            for index, raw_case in enumerate(cases):
                case_path = f"{path}.cases[{index}]"
                case = _mapping(raw_case, case_path)
                _fields(case, {"port", "when"}, {"port", "when"}, case_path)
                names.append(_identifier(case["port"], f"{case_path}.port"))
            if len(set(names)) != len(names):
                raise _error("CONTROL_PORT_DUPLICATE", f"{path}.cases", "case result names must be unique")
            for port in (*names, config["default"]):
                _identifier(port, f"{path}.cases")
                if port in {"success", "failure", "exhausted"}:
                    raise _error("CONTROL_PORT_RESERVED", path, "switch result names must not be success or failure")
            if config["default"] in names:
                raise _error("CONTROL_PORT_DUPLICATE", f"{path}.default", "default must be a distinct result")
            node = super()._node(node_id, {"kind": "success", **{
                key: value for key, value in config.items() if key in {"title", "timeout_s"}
            }})
            node = replace(node, control_ports=(*names, str(config["default"]), "failure"))
        elif kind == "checkpoint":
            _fields(config, {"kind", "title", "operation", "checkpoint", "timeout_s", "max_restores"},
                    {"kind", "operation", "checkpoint"}, path)
            if config["operation"] not in {"save", "restore"}:
                raise _error("CHECKPOINT_OPERATION_INVALID", f"{path}.operation", "expected save or restore")
            checkpoint = _identifier(config["checkpoint"], f"{path}.checkpoint")
            if config["operation"] == "save":
                if "max_restores" in config:
                    raise _error("UNKNOWN_FIELD", f"{path}.max_restores", "only restore nodes declare a budget")
                if checkpoint in self.checkpoint_saves:
                    raise _error("CHECKPOINT_DUPLICATE", path, "each checkpoint has one save node")
                self.checkpoint_saves[checkpoint] = node_id
            else:
                if "max_restores" not in config:
                    raise _error("FIELD_REQUIRED", f"{path}.max_restores", "restore requires an explicit budget")
                _integer(config["max_restores"], f"{path}.max_restores", 100_000)
            shared = {key: value for key, value in config.items() if key in {"title", "timeout_s"}}
            node = super()._node(node_id, {"kind": "success", **shared})
            node = replace(node, outputs=MappingProxyType({
                **node.outputs, "checkpoint_id": "string", "generation": "integer",
            }))
            if config["operation"] == "restore":
                node = replace(node, control_ports=(*node.control_ports, "exhausted"))
        elif kind == "join":
            _fields(
                config,
                {"kind", "title", "mode", "fork", "inputs", "timeout_s"},
                {"kind", "mode", "fork", "inputs"},
                path,
            )
            if config["mode"] not in ("and", "or", "all_settled", "choice"):
                raise _error("JOIN_INVALID", f"{path}.mode", "expected and, or, all_settled, or choice")
            fork = _mapping(config["fork"], f"{path}.fork")
            _fields(fork, {"node", "port"}, {"node", "port"}, f"{path}.fork")
            _identifier(fork["node"], f"{path}.fork.node")
            _port(fork["port"], f"{path}.fork.port")
            slots = [
                _identifier(value, f"{path}.inputs[{index}]")
                for index, value in enumerate(_sequence(config["inputs"], f"{path}.inputs"))
            ]
            if len(set(slots)) != len(slots):
                raise _error("JOIN_INPUT_DUPLICATE", f"{path}.inputs", "join input slots must be unique")
            if len(slots) < 2:
                raise _error("JOIN_INPUT_COUNT", f"{path}.inputs", "a join requires at least two branch slots")
            config["inputs"] = slots
            shared = {key: value for key, value in config.items() if key in {"title", "timeout_s"}}
            node = super()._node(node_id, {"kind": "success", **shared})
        elif kind == "evaluation":
            _fields(
                config,
                {"kind", "title", "metric_id", "mode", "stable_ticks", "timeout_s"},
                {"kind", "metric_id", "mode"},
                path,
            )
            mode = config["mode"]
            if mode not in ("check", "measure", "await", "maintain"):
                raise _error("EVALUATION_MODE_INVALID", f"{path}.mode", "expected measure, check, await, or maintain")
            if mode in {"check", "measure"} and "stable_ticks" in config:
                raise _error("UNKNOWN_FIELD", f"{path}.stable_ticks", "a single check has no stability window")
            if mode == "await" and not ("timeout_s" in config or "stop_when" in lifecycle):
                raise _error("FIELD_REQUIRED", f"{path}.timeout_s", "await requires a timeout or stop_when boundary")
            if mode == "maintain" and "stop_when" not in lifecycle:
                raise _error("FIELD_REQUIRED", f"{path}.stop_when", "maintain requires an explicit completion boundary")
            proxy = {key: value for key, value in config.items() if key not in {"mode", "stable_ticks"}}
            proxy["kind"] = "evaluation"
            node = super()._node(node_id, proxy)
            if mode != "measure" and "passed" not in node.outputs:
                raise _error("METRIC_PASS_REQUIRED", f"{path}.metric_id", "evaluation requires a pass criterion")
            if mode not in {"check", "measure"}:
                config.setdefault("stable_ticks", 1)
                _integer(config["stable_ticks"], f"{path}.stable_ticks", 100_000)
        else:
            node = super()._node(node_id, config)
            config = cast(dict[str, object], thaw_value(node.config))
        if "stop_when" in lifecycle:
            stop = _mapping(lifecycle["stop_when"], f"{path}.stop_when")
            _fields(stop, {"node", "event", "boundary"}, {"node", "event", "boundary"}, f"{path}.stop_when")
            _identifier(stop["node"], f"{path}.stop_when.node")
            if stop["event"] != "settled":
                raise _error("LIFECYCLE_EVENT_INVALID", f"{path}.stop_when.event", "expected settled")
            if stop["boundary"] != "logical_completion":
                raise _error(
                    "CAPABILITY_UNAVAILABLE",
                    f"{path}.stop_when.boundary",
                    "only logical_completion is supported; exact physical termination evidence is unavailable",
                )
        for field in ("ready_after", "after"):
            if field not in lifecycle:
                continue
            ready = [
                _identifier(value, f"{path}.{field}[{index}]")
                for index, value in enumerate(_sequence(lifecycle[field], f"{path}.{field}"))
            ]
            if len(set(ready)) != len(ready):
                raise _error("NODE_REFERENCE_DUPLICATE", f"{path}.{field}", "dependencies must be distinct")
            lifecycle[field] = ready
        if "feedback" in lifecycle and type(lifecycle["feedback"]) is not bool:
            raise _error("FEEDBACK_INVALID", f"{path}.feedback", "feedback must be a boolean")
        config.update(lifecycle)
        # All kinds share timeout/title checks through the leaf decoder above.
        if "timeout_s" in node.config:
            config["timeout_s"] = node.config["timeout_s"]
        if kind == "success":
            node = replace(node, control_ports=("success", "failure") if "after" in lifecycle else ("success",))
        elif kind == "fail":
            node = replace(node, control_ports=("failure",))
        config["next"] = _mapping(connections, f"{path}.next")
        return replace(node, kind=str(kind), config=cast(Mapping[str, object], freeze_value(config)))

    def _parse_edges(self) -> None:
        edges: list[BlueprintEdge] = []
        for start, node in self.nodes.items():
            for port, targets in cast(Mapping[str, object], node.config["next"]).items():
                path = f"{self._path(start)}.next.{port}"
                if port not in node.control_ports:
                    raise _error("CONTROL_PORT_INVALID", path, "outlet is not declared by this node")
                seen: set[tuple[str, str | None]] = set()
                for index, raw in enumerate(_sequence(targets, path)):
                    target_path = f"{path}[{index}]"
                    if isinstance(raw, str):
                        end, slot = _identifier(raw, target_path), None
                    else:
                        target = _mapping(raw, target_path)
                        _fields(target, {"node", "input"}, {"node", "input"}, target_path)
                        end = _identifier(target["node"], f"{target_path}.node")
                        slot = _identifier(target["input"], f"{target_path}.input")
                    if end not in self.nodes:
                        raise _error("NODE_NOT_FOUND", target_path, f"node {end!r} does not exist")
                    if self.nodes[end].kind == "join":
                        if slot not in cast(tuple[str, ...], self.nodes[end].config["inputs"]):
                            raise _error("JOIN_INPUT_INVALID", target_path, "target must name a declared join input")
                    elif slot is not None:
                        raise _error("JOIN_INPUT_INVALID", target_path, "only join nodes have named inputs")
                    if (end, slot) in seen:
                        raise _error("EDGE_DUPLICATE", target_path, "duplicate targets would repeat activation")
                    seen.add((end, slot))
                    edge_id = json.dumps([start, port, end, slot], separators=(",", ":"))
                    edge = BlueprintEdge(edge_id, start, port, end, slot)
                    edges.append(edge)
                    self.outgoing[(start, port)].append(edge)
                    self.incoming[end].append(edge)
        if len(edges) > 8192:
            raise _error("EDGE_BUDGET_EXCEEDED", self.path, "at most 8192 connections are supported")
        for (node_id, _), outgoing in self.outgoing.items():
            if len(outgoing) > 1024:
                raise _error("EDGE_BUDGET_EXCEEDED", self._path(node_id), "a fork supports at most 1024 branches")
        self.edges = tuple(edges)

    def _scope(self, node_id: str, scope: tuple[str, ...], stack: tuple[str, ...]) -> None:
        if node_id not in self.nodes:
            raise _error("NODE_NOT_FOUND", self.path, f"node {node_id!r} does not exist")
        if node_id in stack:
            raise _error("CONTROL_CYCLE", self._path(node_id), "container ownership cannot form a cycle")
        if len(scope) > cast(int, self.limits["max_depth"]) or len(stack) > 256:
            raise _error("DEPTH_EXCEEDED", self._path(node_id), "control nesting exceeds the configured budget")
        if node_id in self.scopes:
            if self.scopes[node_id] != scope:
                raise _error("SCOPE_CROSSING", self._path(node_id), "control edges cannot cross container scopes")
            return
        self.scopes[node_id] = scope
        for label, child in self._children(self.nodes[node_id]):
            self._scope(child, (*scope, node_id, label), (*stack, node_id))
        for port in self.nodes[node_id].control_ports:
            for edge in self.outgoing[(node_id, port)]:
                ancestors = (*stack, node_id)
                if edge.to_node in ancestors:
                    self.back_edges[edge.id] = ancestors[ancestors.index(edge.to_node):]
                    continue
                self._scope(edge.to_node, scope, (*stack, node_id))
        self.order.append(node_id)

    def _ownership(self, entry: str) -> None:
        for node_id, node in self.nodes.items():
            if node.kind != "join":
                continue
            fork = cast(Mapping[str, str], node.config["fork"])
            key = (fork["node"], fork["port"])
            if key[0] not in self.nodes:
                raise _error("NODE_NOT_FOUND", f"{self._path(node_id)}.fork.node", "fork node does not exist")
            if len(self.outgoing[key]) < 2:
                raise _error("JOIN_FORK_INVALID", f"{self._path(node_id)}.fork", "join must identify an actual fan-out")
            if key in self.fork_joins:
                raise _error("JOIN_FORK_AMBIGUOUS", self._path(node_id), "one fork port has exactly one owning join")
            if self.scopes[key[0]] != self.scopes[node_id]:
                raise _error("SCOPE_CROSSING", self._path(node_id), "join and fork must share a container scope")
            if len(cast(tuple[str, ...], node.config["inputs"])) != len(self.outgoing[key]):
                raise _error("JOIN_INPUT_COUNT", self._path(node_id), "join slots must match fork branch count")
            self.fork_joins[key] = node_id
        roots = {entry, *(child for node in self.nodes.values() for _, child in self._children(node))}
        slot_edges: dict[str, dict[str, str]] = defaultdict(dict)
        for node_id in reversed(self.order):
            node = self.nodes[node_id]
            incoming = [edge for edge in self.incoming[node_id] if edge.id not in self.back_edges]
            if node_id in roots and incoming:
                raise _error("SCOPE_CROSSING", self._path(node_id), "a flow entry cannot also receive a control edge")
            owners = [self.edge_owners[edge.id] for edge in incoming]
            if node.kind == "join":
                fork = cast(Mapping[str, str], node.config["fork"])
                for edge, owner in zip(incoming, owners, strict=True):
                    if not owner or owner[-1][:2] != (fork["node"], fork["port"]):
                        raise _error("JOIN_SCOPE_INVALID", self._path(node_id), "join arrival belongs to another fork")
                    assert edge.to_input is not None
                    old = slot_edges[node_id].setdefault(edge.to_input, owner[-1][2])
                    if old != owner[-1][2]:
                        raise _error(
                            "JOIN_INPUT_AMBIGUOUS", self._path(node_id), "parallel branches cannot share a slot"
                        )
                owners = [owner[:-1] for owner in owners]
            if len(set(owners)) > 1:
                raise _error(
                    "PARALLEL_MERGE_REQUIRED", self._path(node_id), "parallel branches must merge at their join"
                )
            self.owners[node_id] = owners[0] if owners else ()
            for port in self.nodes[node_id].control_ports:
                outgoing = self.outgoing[(node_id, port)]
                for edge in outgoing:
                    self.edge_owners[edge.id] = (
                        (*self.owners[node_id], (node_id, port, edge.id)) if len(outgoing) > 1 else self.owners[node_id]
                    )
        self._cycles_and_checkpoints()
        for (fork_node, fork_port), node_id in self.fork_joins.items():
            node = self.nodes[node_id]
            slots = cast(tuple[str, ...], node.config["inputs"])
            correspondence = slot_edges[node_id]
            if set(correspondence) != set(slots) or len(set(correspondence.values())) != len(slots):
                raise _error(
                    "JOIN_INPUT_UNREACHABLE", self._path(node_id), "each branch must reach exactly one input slot"
                )
            branches = {
                slot: next(
                    edge.to_node for edge in self.outgoing[(fork_node, fork_port)] if edge.id == correspondence[slot]
                )
                for slot in slots
            }
            if node.config["mode"] == "choice":
                for branch in branches.values():
                    if branch == node_id:
                        raise _error("CHOICE_ENTRY_INVALID", self._path(node_id),
                                     "each candidate requires its own entry node")
                    entry_node = self.nodes[branch]
                    if entry_node.config.get("feedback") is not True:
                        raise _error("FEEDBACK_REQUIRED", self._path(branch),
                                     "choice candidates require feedback entry nodes")
                    if entry_node.kind == "switch" or self.outgoing[(branch, "failure")]:
                        raise _error("CHOICE_SELECTION_BYPASS", self._path(branch),
                                     "feedback entries must not forward before successful selection")
            owned = {
                slot: tuple(
                    key for key, owner in self.owners.items() if (fork_node, fork_port, correspondence[slot]) in owner
                )
                for slot in slots
            }
            self.joins[node_id] = BlueprintJoin(
                node_id,
                str(node.config["mode"]),
                fork_node,
                fork_port,
                slots,
                MappingProxyType(branches),
                MappingProxyType(owned),
            )
        feedback_entries = {entry for join in self.joins.values() if join.mode == "choice"
                            for entry in join.branches.values()}
        for feedback_id, item in self.nodes.items():
            if item.config.get("feedback") is True and feedback_id not in feedback_entries:
                raise _error("FEEDBACK_SCOPE_INVALID", self._path(feedback_id),
                             "feedback requires an owning choice fork")
        self._lifecycle()
        self._completion_dependencies()
        # Multiple selected outlets are concurrent regions, never an implicit merge.
        for source, node in self.nodes.items():
            if node.kind != "switch" or node.config["match"] != "all":
                continue
            claimed: set[str] = set()
            for port in node.control_ports:
                if port == "failure":
                    continue
                pending = [edge.to_node for edge in self.outgoing[(source, port)]]
                reached: set[str] = set()
                while pending:
                    target = pending.pop()
                    if target in reached:
                        continue
                    reached.add(target)
                    pending.extend(child for _, child in self._children(self.nodes[target]))
                    pending.extend(edge.to_node for output in self.nodes[target].control_ports
                                   for edge in self.outgoing[(target, output)])
                if claimed & reached:
                    raise _error("PARALLEL_MERGE_REQUIRED", self._path(source),
                                 "concurrent switch outlets must own disjoint continuations")
                claimed.update(reached)
                concurrent_cases = [
                    case["port"] for case in cast(tuple[Mapping[str, object], ...], node.config["cases"])
                    if self.outgoing[(source, str(case["port"]))]
                ]
                if len(concurrent_cases) > 1 and port in concurrent_cases:
                    for target in reached:
                        if self._has_checkpoint(self.nodes[target]):
                            raise _error("CHECKPOINT_SCOPE_INVALID", self._path(target),
                                         "concurrent switch outlets cannot capture or restore the world")

    def _has_checkpoint(self, node: BlueprintNode) -> bool:
        return node.kind == "checkpoint" or (
            node.kind == "subgraph" and self.subgraphs[str(node.config["graph"])].has_checkpoints
        )

    def _cycles_and_checkpoints(self) -> None:
        dominators: dict[str, set[str]] = {}
        for node_id in reversed(self.order):
            parents = [edge.from_node for edge in self.incoming[node_id] if edge.id not in self.back_edges]
            inherited = set.intersection(*(dominators[p] for p in parents)) if parents else set()
            dominators[node_id] = {node_id} | inherited
        for edge in self.edges:
            if edge.id not in self.back_edges:
                continue
            if self.nodes[edge.to_node].kind == "join":
                raise _error("CYCLE_SCOPE_INVALID", self._path(edge.from_node),
                             "a new round must enter before its fork, not at a join")
            if (
                self.edge_owners[edge.id] != self.owners[edge.to_node]
                or self.scopes[edge.from_node] != self.scopes[edge.to_node]
            ):
                raise _error("CYCLE_SCOPE_INVALID", self._path(edge.from_node),
                             "a back edge must remain in its branch and return after owned forks settle")
            if edge.to_node not in dominators[edge.from_node]:
                raise _error("CYCLE_ENTRY_INVALID", self._path(edge.to_node), "a cycle requires one dominating entry")
            members = {edge.to_node}
            pending = [edge.from_node]
            while pending:
                current = pending.pop()
                if current in members:
                    continue
                members.add(current)
                pending.extend(item.from_node for item in self.incoming[current] if item.id not in self.back_edges)
            containers = tuple((*self.scopes[member], member) for member in members)
            members.update(key for key, scope in self.scopes.items()
                           if any(scope[:len(prefix)] == prefix for prefix in containers))
            self.back_edges[edge.id] = tuple(sorted(members))
            for member, node in self.nodes.items():
                references = set(cast(tuple[str, ...], node.config.get("ready_after", ())))
                references.update(cast(tuple[str, ...], node.config.get("after", ())))
                if "stop_when" in node.config:
                    references.add(str(cast(Mapping[str, object], node.config["stop_when"])["node"]))
                if (references - members if member in members else references & members):
                    raise _error("LIFECYCLE_CYCLE_BOUNDARY", self._path(member),
                                 "lifecycle dependencies must belong to the same cycle round")
        for node_id, node in self.nodes.items():
            ancestors = self.scopes[node_id][len(self.graph_path)::2]
            parallel = self.owners[node_id] or any(self.owners[parent] for parent in ancestors)
            if node.kind == "checkpoint":
                if parallel:
                    raise _error("CHECKPOINT_SCOPE_INVALID", self._path(node_id),
                                 "checkpoint operations require a settled world boundary after the join")
                if node.config["checkpoint"] not in self.checkpoint_saves:
                    raise _error("CHECKPOINT_NOT_FOUND", self._path(node_id), "restore requires a save in this graph")
            if parallel and node.kind == "subgraph" and self.subgraphs[str(node.config["graph"])].has_checkpoints:
                raise _error("CHECKPOINT_SCOPE_INVALID", self._path(node_id),
                             "checkpoint subgraphs require a settled world boundary")

    def _completion_dependencies(self) -> None:
        """Completion facts may cross nested forks, but never optional/cancelled regions."""
        if not any("after" in node.config for node in self.nodes.values()):
            return
        restore_graphs: dict[str, bool] = {}

        def restores(graph: CompiledBlueprint) -> bool:
            if graph.digest in restore_graphs:
                return restore_graphs[graph.digest]
            result = any(
                (item.kind == "checkpoint" and item.config["operation"] == "restore")
                or (item.kind == "subgraph" and restores(graph.subgraphs[str(item.config["graph"])]))
                for item in graph.nodes.values()
            )
            restore_graphs[graph.digest] = result
            return result

        resetters = {
            key for key, item in self.nodes.items()
            if (item.kind == "checkpoint" and item.config["operation"] == "restore")
            or (item.kind == "subgraph" and restores(self.subgraphs[str(item.config["graph"])]))
        }
        resetters.update(parent for key in tuple(resetters)
                         for parent in self.scopes[key][len(self.graph_path)::2])
        dominators: dict[str, set[str]] = {}
        dependencies: dict[str, set[str]] = {}
        for node_id in reversed(self.order):
            parents = [edge.from_node for edge in self.incoming[node_id] if edge.id not in self.back_edges]
            inherited = set.intersection(*(dominators[p] for p in parents)) if parents else set()
            dominators[node_id] = {node_id} | inherited
            dependencies[node_id] = set(parents)
        for node_id, node in self.nodes.items():
            dependencies[node_id].update(cast(tuple[str, ...], node.config.get("ready_after", ())))
            for source in cast(tuple[str, ...], node.config.get("after", ())):
                path = f"{self._path(node_id)}.after"
                if source not in self.nodes:
                    raise _error("NODE_NOT_FOUND", path, "completion dependency does not exist")
                if source == node_id or self.scopes[source] != self.scopes[node_id]:
                    raise _error("AFTER_SCOPE_INVALID", path, "completion dependency must share the container scope")
                pending = [edge.from_node for edge in self.incoming[node_id] if edge.id not in self.back_edges]
                visited = {source}
                while pending:
                    predecessor = pending.pop()
                    if predecessor in visited:
                        continue
                    visited.add(predecessor)
                    if predecessor in resetters and source in dominators[predecessor]:
                        raise _error("AFTER_SCOPE_INVALID", path,
                                     "completion dependencies cannot cross a checkpoint restore")
                    pending.extend(edge.from_node for edge in self.incoming[predecessor]
                                   if edge.id not in self.back_edges)
                if source not in dominators[node_id]:
                    owner, other = self.owners[node_id], self.owners[source]
                    common = 0
                    while common < min(len(owner), len(other)) and owner[common] == other[common]:
                        common += 1
                    if (common >= len(owner) or len(other) != common + 1
                            or owner[common][:2] != other[common][:2]):
                        raise _error("AFTER_SCOPE_INVALID", path, "source must be an ancestor or a peer fork entry")
                    fork = other[-1][:2]
                    origin = next(edge.to_node for edge in self.outgoing[fork] if edge.id == other[-1][2])
                    join_id = self.fork_joins.get(fork)
                    if source != origin or (join_id is not None and self.joins[join_id].mode in {"or", "choice"}):
                        raise _error("AFTER_SCOPE_INVALID", path,
                                     "source must be an unconditional, non-competing entry")
                dependencies[node_id].add(source)
        dependents: dict[str, set[str]] = defaultdict(set)
        for node_id, sources in dependencies.items():
            for source in sources:
                dependents[source].add(node_id)
        pending = [key for key, sources in dependencies.items() if not sources]
        while pending:
            source = pending.pop()
            for node_id in dependents[source]:
                dependencies[node_id].remove(source)
                if not dependencies[node_id]:
                    pending.append(node_id)
        for node_id, sources in dependencies.items():
            if sources:
                raise _error("LIFECYCLE_CYCLE", self._path(node_id), "completion/readiness dependencies form a cycle")

    def _lifecycle(self) -> None:
        for node_id, node in self.nodes.items():
            references: list[tuple[str, str]] = []
            if "stop_when" in node.config:
                stop = cast(Mapping[str, str], node.config["stop_when"])
                references.append(("stop_when", stop["node"]))
            references.extend(("ready_after", key) for key in cast(tuple[str, ...], node.config.get("ready_after", ())))
            for field, other_id in references:
                path = f"{self._path(node_id)}.{field}"
                if other_id not in self.nodes:
                    raise _error("NODE_NOT_FOUND", path, "lifecycle target does not exist")
                owner, other_owner = self.owners[node_id], self.owners[other_id]
                if (
                    not owner
                    or not other_owner
                    or owner[:-1] != other_owner[:-1]
                    or owner[-1][:2] != other_owner[-1][:2]
                    or owner[-1][2] == other_owner[-1][2]
                ):
                    raise _error("LIFECYCLE_SCOPE_INVALID", path, "lifecycle targets must be peer fork branches")
                # A conditional descendant may never start; bind only actual peer activations.
                origins = {edge.id: edge.to_node for edge in self.outgoing[owner[-1][:2]]}
                if origins[owner[-1][2]] != node_id or origins[other_owner[-1][2]] != other_id:
                    raise _error("LIFECYCLE_SCOPE_INVALID", path, "lifecycle targets must be direct fork entries")
                other = self.nodes[other_id]
                if field == "ready_after" and (
                    other.kind != "evaluation" or other.config["mode"] not in ("await", "maintain")
                ):
                    raise _error("READY_TARGET_INVALID", path, "readiness requires an await or maintain Evaluation")

        # Readiness cycles can prevent dispatch even when the control graph is acyclic.
        def visit(node_id: str, visiting: frozenset[str], complete: set[str]) -> None:
            if node_id in visiting:
                raise _error("LIFECYCLE_CYCLE", self._path(node_id), "ready_after dependencies cannot form a cycle")
            if node_id in complete:
                return
            for other in cast(tuple[str, ...], self.nodes[node_id].config.get("ready_after", ())):
                visit(other, visiting | {node_id}, complete)
            complete.add(node_id)

        complete: set[str] = set()
        for node_id in self.nodes:
            visit(node_id, frozenset(), complete)

    def _flow(self, node_id: str, available: Available, local: Mapping[str, str]) -> Flow:
        return self._walk(node_id, available, local, None)

    def _walk(self, node_id: str, available: Available, local: Mapping[str, str], stop: str | None) -> Flow:
        key = (node_id, available, tuple(sorted(local.items())), stop)
        if key in self.flow_cache:
            return self.flow_cache[key]
        node = self.nodes[node_id]
        restored_available = None
        if node.kind == "checkpoint" and node.config["operation"] == "restore":
            saved = self.checkpoint_saves[str(node.config["checkpoint"])]
            if (saved, "checkpoint_id") not in available:
                raise _error("CHECKPOINT_NOT_AVAILABLE", self._path(node_id),
                             "checkpoint must be saved on every incoming path")
            restored_available = self.checkpoint_values[saved]
        if node.kind == "switch":
            for index, case in enumerate(cast(tuple[Mapping[str, object], ...], node.config["cases"])):
                self._expect(case["when"], "boolean", f"{self._path(node_id)}.cases[{index}].when", available, local)
        intrinsic = super()._flow(node_id, available, local)
        if "after" in node.config:
            intrinsic = intrinsic[0], _merge([intrinsic[1], available | {(node_id, "status"), (node_id, "error")}])
        if restored_available is not None:
            intrinsic = (
                restored_available | frozenset((node_id, output) for output in node.outputs if output != "error"),
                intrinsic[1],
            )
        if node.kind == "checkpoint" and node.config["operation"] == "save":
            assert intrinsic[0] is not None
            self.checkpoint_values[node_id] = intrinsic[0]
        result = self._continue(node_id, intrinsic, available, local, stop)
        self.flow_cache[key] = result
        return result

    def _continue(
        self, node_id: str, intrinsic: Flow, available: Available, local: Mapping[str, str], stop: str | None
    ) -> Flow:
        outcomes: list[Flow] = []
        for port in self.nodes[node_id].control_ports:
            failed_port = port in {"failure", "exhausted"}
            ports = (
                available | {(node_id, "status"), (node_id, "error")}
                if port == "exhausted" else intrinsic[1 if port == "failure" else 0]
            )
            outgoing = self.outgoing[(node_id, port)]
            # Validate impossible exits too, without adding their results to availability.
            current = ports if ports is not None else available
            if not outgoing:
                flow: Flow = (None, current) if failed_port else (current, None)
                if stop is not None:
                    # A path closed before its declared join cannot satisfy a join input.
                    flow = (None, current)
            elif len(outgoing) == 1:
                edge = outgoing[0]
                if edge.id in self.back_edges:
                    self._check_reentry(edge, current)
                    flow = None, None
                elif edge.to_node == stop:
                    flow = (None, current) if failed_port else (current, None)
                else:
                    flow = self._walk(edge.to_node, current, local, stop)
            else:
                join_id = self.fork_joins.get((node_id, port))
                flows: list[Flow] = []
                for edge in outgoing:
                    if edge.id in self.back_edges:
                        self._check_reentry(edge, current)
                        flows.append((None, None))
                    elif edge.to_node == join_id:
                        flows.append((None, current) if failed_port else (current, None))
                    else:
                        flows.append(self._walk(edge.to_node, current, local, join_id))
                mode = self.joins[join_id].mode if join_id is not None else "and"
                success = (
                    _merge([branch[0] for branch in flows])
                    if mode in {"or", "choice"}
                    else None
                    if any(branch[0] is None for branch in flows)
                    else frozenset().union(*(cast(Available, branch[0]) for branch in flows))
                )
                failure = current if any(branch[1] is not None for branch in flows) else None
                if mode == "all_settled":
                    success = frozenset().union(*(cast(Available, _merge(flow)) for flow in flows))
                    failure = None
                if mode == "or" and any(branch[1] is None for branch in flows):
                    failure = None
                if join_id is not None:
                    if "after" in self.nodes[join_id].config:
                        failure = current
                    if success is not None:
                        success |= frozenset((join_id, key) for key in self.nodes[join_id].outputs if key != "error")
                    if failure is not None:
                        failure |= {(join_id, "status"), (join_id, "error")}
                    flow = self._continue(join_id, (success, failure), current, local, stop)
                else:
                    flow = success, failure
                    if stop is not None:
                        # An unjoined inner fork cannot arrive at an outer join:
                        # its child tokens still belong to the inner domain.
                        flow = None, _merge(flow)
            if ports is not None:
                outcomes.append(flow)
        return _merge([flow[0] for flow in outcomes]), _merge([flow[1] for flow in outcomes])

    def _check_reentry(self, edge: BlueprintEdge, available: Available) -> None:
        """A restore must not discard external bindings required by the next round."""
        members = set(self.back_edges[edge.id])
        pending: list[object] = []
        for member in members:
            node = self.nodes[member]
            config = node.config
            pending.extend(binding["value"] for binding in cast(tuple[Mapping[str, object], ...],
                                                               config.get("bindings", ())))
            if node.kind == "switch":
                pending.extend(case["when"] for case in cast(tuple[Mapping[str, object], ...], config["cases"]))
            elif node.kind == "subgraph":
                pending.append(config.get("inputs", {}))
            elif node.kind == "foreach":
                pending.append(config["items"])
        while pending:
            value = pending.pop()
            if isinstance(value, Mapping):
                if set(value) == {"literal"}:
                    continue
                if set(value) == {"from"}:
                    path = self._path(edge.from_node)
                    source = _mapping(value["from"], path)
                    _fields(source, {"node", "output"}, {"node", "output"}, path)
                    source_node = _identifier(source["node"], path)
                    source_output = _identifier(source["output"], path)
                    if source_node not in members and (source_node, source_output) not in available:
                        raise _error("OUTPUT_NOT_AVAILABLE", self._path(edge.from_node),
                                     "return edge discards a binding required by the next round")
                else:
                    pending.extend(value.values())
            elif isinstance(value, (list, tuple)):
                pending.extend(value)

    def compile(self) -> CompiledBlueprint:
        raw_nodes = _nodes(self.document, self.path)
        if not raw_nodes or len(raw_nodes) > 1024:
            raise _error("NODE_BUDGET_EXCEEDED", f"{self.path}.nodes", "a graph needs 1 to 1024 nodes")
        for node_id, raw in raw_nodes.items():
            _identifier(node_id, self._path(node_id))
            self.nodes[node_id] = self._node(node_id, raw)
        self._parse_edges()
        entry = _identifier(self.document["entry"], f"{self.path}.entry")
        self._scope(entry, self.graph_path, ())
        unreachable = sorted(set(self.nodes) - set(self.scopes))
        if unreachable:
            raise _error("NODE_UNREACHABLE", self._path(unreachable[0]), "node is not reachable from graph entry")
        self.nodes = {key: replace(node, scope=self.scopes[key]) for key, node in self.nodes.items()}
        self._ownership(entry)
        succeeded, _ = self._flow(entry, frozenset(), {})
        outputs = _mapping(self.document.get("outputs", {}), f"{self.path}.outputs")
        types: dict[str, str] = {}
        for key, binding in outputs.items():
            _identifier(key, f"{self.path}.outputs.{key}")
            if key in _RESERVED_OUTPUT_NAMES:
                raise _error(
                    "OUTPUT_NAME_RESERVED", f"{self.path}.outputs.{key}", "execution output names are reserved"
                )
            types[key] = self._binding_type(binding, f"{self.path}.outputs.{key}", succeeded or frozenset(), {})
        self.document["inputs"] = thaw_value(self.inputs)
        self.document.update({key: thaw_value(node.config) for key, node in self.nodes.items()})
        self.document["outputs"] = outputs
        canonical = cast(Mapping[str, object], freeze_value(self.document))
        digest = hashlib.sha256(
            json.dumps(
                thaw_value(canonical), sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False
            ).encode("utf-8")
        ).hexdigest()
        return CompiledBlueprint(
            SCHEMA_V3,
            cast(str, self.document.get("name", self.graph_path[-1])),
            entry,
            MappingProxyType(self.nodes),
            MappingProxyType(self.inputs),
            self.subgraphs,
            MappingProxyType(self.limits),
            digest,
            canonical,
            tuple(self.leaves),
            cast(Mapping[str, object], freeze_value(outputs)),
            MappingProxyType(types),
            self.edges,
            MappingProxyType(self.joins),
            MappingProxyType(self.back_edges),
        )


def compile_graph(
    root: dict[str, object], *, metric_descriptors: Mapping[str, Mapping[str, object]] | None
) -> CompiledBlueprint:
    """Compile a detached portable root prepared by the public version dispatcher."""

    if "actors" in root:
        raise _error("ACTORS_REMOVED", "$.actors", "specify robot and solver_profile on Actions or Motions")
    _nodes(root, "$")
    for field in ("schema", "name", "entry"):
        if field not in root:
            raise _error("FIELD_REQUIRED", f"$.{field}", "required task metadata is missing")
    if type(root["name"]) is not str or not root["name"]:
        raise _error("NAME_INVALID", "$.name", "name must be non-empty text")
    supplied = _mapping(root.get("limits", {}), "$.limits")
    _fields(supplied, set(_DEFAULT_LIMITS), set(), "$.limits")
    limits = {**_DEFAULT_LIMITS, **supplied}
    for key in ("max_activations", "max_depth", "max_parallel"):
        _integer(limits[key], f"$.limits.{key}", cast(int, _DEFAULT_LIMITS[key]))
    limits["timeout_s"] = _seconds(limits["timeout_s"], "$.limits.timeout_s", maximum=86_400.0)
    root["limits"] = limits
    definitions = _mapping(root.get("subgraphs", {}), "$.subgraphs")
    if len(definitions) > 128:
        raise _error("SUBGRAPH_BUDGET_EXCEEDED", "$.subgraphs", "at most 128 subgraphs are allowed")
    compiled: dict[str, CompiledBlueprint] = {}

    def build(name: str, stack: tuple[str, ...]) -> None:
        path = f"$.subgraphs.{name}"
        _identifier(name, path)
        if name in stack:
            raise _error("SUBGRAPH_RECURSION", path, "recursive subgraphs are not supported")
        if len(stack) >= cast(int, limits["max_depth"]):
            raise _error("DEPTH_EXCEEDED", path, "subgraph calls exceed max_depth")
        if name in compiled:
            return
        if name not in definitions:
            raise _error("SUBGRAPH_NOT_FOUND", path, "subgraph definition does not exist")
        definition = _mapping(definitions[name], path)
        if "entry" not in definition:
            raise _error("FIELD_REQUIRED", f"{path}.entry", "subgraph requires an entry")
        for raw in _nodes(definition, path).values():
            node = _mapping(raw, f"{path}.nodes")
            if node.get("kind") == "subgraph":
                build(_identifier(node.get("graph"), f"{path}.nodes.graph"), (*stack, name))
        compiled[name] = _EdgeGraphCompiler(
            definition,
            path=path,
            graph_path=(name,),
            limits=limits,
            subgraphs=MappingProxyType(dict(compiled)),
            metrics=metric_descriptors,
        ).compile()

    for name in definitions:
        build(name, ())
    root["subgraphs"] = {name: thaw_value(graph.document) for name, graph in compiled.items()}
    result = _EdgeGraphCompiler(
        root,
        path="$",
        graph_path=("root",),
        limits=limits,
        subgraphs=MappingProxyType(compiled),
        metrics=metric_descriptors,
    ).compile()
    referenced: set[str] = set()

    def collect(graph: CompiledBlueprint) -> None:
        for node in graph.nodes.values():
            if node.kind == "subgraph":
                name = str(node.config["graph"])
                if name not in referenced:
                    referenced.add(name)
                    collect(compiled[name])

    collect(result)
    return replace(
        result, leaves=(*result.leaves, *(leaf for name in sorted(referenced) for leaf in compiled[name].leaves))
    )
