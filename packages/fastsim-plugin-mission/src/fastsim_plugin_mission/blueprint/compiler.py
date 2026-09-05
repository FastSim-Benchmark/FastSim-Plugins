"""Strict, bounded compilation of structured Mission control and data flow."""

from __future__ import annotations

import hashlib
import json
import math
import re
from collections.abc import Mapping, Sequence
from dataclasses import replace
from types import MappingProxyType
from typing import cast

from fastsim_plugin_mission.blueprint.model import (
    BlueprintCompileError,
    BlueprintNode,
    CompiledBlueprint,
    ExecutableLeaf,
    freeze_value,
    thaw_value,
)
from fastsim_plugin_mission.task.config.codec import task_from_dict
from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.codec import decode_motion_slot
from fastsim_plugin_mission.task.motions.models import FluidMotion, JointMotion, MotionConfig
from fastsim_plugin_mission.task.result import Err

SCHEMA = "mission-blueprint/1"
_ID = re.compile(r"[A-Za-z_][A-Za-z0-9_-]{0,127}\Z")
_ERROR = re.compile(r"[A-Z][A-Z0-9_]{0,127}\Z")
_TYPES = frozenset({"boolean", "integer", "number", "string", "object", "array", "null"})
_RESERVED_OUTPUT_NAMES = frozenset({"status", "error", "result"})
_DEFAULT_LIMITS: dict[str, object] = {
    "max_activations": 100_000,
    "max_depth": 32,
    "max_parallel": 32,
    "timeout_s": 3600.0,
}
_FIELDS = {
    "sequence": {"children"},
    "branch": {"condition", "if_true", "if_false"},
    "parallel": {"branches", "join"},
    "retry": {"body", "recover", "max_attempts", "retry_on"},
    "loop": {"body", "condition", "max_iterations", "check"},
    "foreach": {"body", "items", "max_items", "item_type"},
    "subgraph": {"graph", "inputs"},
    "evaluate": {"metric_id"},
    "wait": {"metric_id", "stable_ticks"},
    "action": {"action", "bindings"},
    "motion": {"robot", "motion", "bindings", "capture_group"},
    "coordinated_motion": {"motions"},
    "success": set(),
    "fail": {"code", "message"},
}
_REQUIRED = {
    "sequence": {"children"},
    "branch": {"condition", "if_true", "if_false"},
    "parallel": {"branches", "join"},
    "retry": {"body", "max_attempts", "retry_on"},
    "loop": {"body", "condition", "max_iterations"},
    "foreach": {"body", "items", "max_items"},
    "subgraph": {"graph"},
    "evaluate": {"metric_id"},
    "wait": {"metric_id", "timeout_s"},
    "action": {"action"},
    "motion": {"robot", "motion"},
    "coordinated_motion": {"motions", "timeout_s"},
    "success": set(),
    "fail": {"code"},
}
_RESERVED_BINDING_FIELDS = frozenset(
    {
        "robot",
        "arm",
        "group",
        "solver_profile",
        "kind",
        "type",
        "name",
        "object",
        "link",
        "frame",
        "source",
        "operation",
        "emitter",
        "emitter_id",
        "target_id",
        "capture_group",
        "fluid_id",
        "fluid",
        "renderer",
        "verification",
        "entity_alias",
        "link_name",
        "from_object",
        "to_link",
    }
)
Port = tuple[str, str]
Available = frozenset[Port]
Flow = tuple[Available | None, Available | None]


def _error(code: str, path: str, message: str) -> BlueprintCompileError:
    return BlueprintCompileError(code, path, message)


def _mapping(value: object, path: str) -> dict[str, object]:
    if not isinstance(value, Mapping) or any(type(key) is not str for key in value):
        raise _error("MAPPING_REQUIRED", path, "expected a mapping with string keys")
    return dict(value)


def _sequence(value: object, path: str, *, nonempty: bool = True) -> list[object]:
    if not isinstance(value, (list, tuple)) or (nonempty and not value):
        raise _error("ARRAY_REQUIRED", path, "expected a non-empty array" if nonempty else "expected an array")
    return list(value)


def _fields(value: Mapping[str, object], allowed: set[str], required: set[str], path: str) -> None:
    unknown = sorted(set(value) - allowed)
    missing = sorted(required - set(value))
    if unknown:
        raise _error("UNKNOWN_FIELD", f"{path}.{unknown[0]}", "field is not part of this node contract")
    if missing:
        raise _error("FIELD_REQUIRED", f"{path}.{missing[0]}", "required field is missing")


def _identifier(value: object, path: str) -> str:
    if type(value) is not str or _ID.fullmatch(value) is None:
        raise _error("IDENTIFIER_INVALID", path, "expected a stable ASCII identifier of at most 128 characters")
    return value


def _integer(value: object, path: str, maximum: int, *, minimum: int = 1) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise _error("BUDGET_INVALID", path, f"expected an integer from {minimum} to {maximum}")
    return value


def _seconds(value: object, path: str, maximum: float = 3600.0) -> float:
    if type(value) not in {int, float}:
        raise _error("BUDGET_INVALID", path, "expected positive finite seconds")
    number = float(cast(float, value))
    if not math.isfinite(number) or not 0 < number <= maximum:
        raise _error("BUDGET_INVALID", path, f"seconds must be positive and at most {maximum}")
    return number


def _type(value: object, path: str) -> str:
    if type(value) is not str or value not in _TYPES:
        raise _error("TYPE_INVALID", path, f"expected one of {', '.join(sorted(_TYPES))}")
    return value


def _value_type(value: object) -> str:
    if value is None:
        return "null"
    if type(value) is bool:
        return "boolean"
    if type(value) is int:
        return "integer"
    if type(value) is float:
        return "number"
    if type(value) is str:
        return "string"
    if isinstance(value, Mapping):
        return "object"
    return "array"


def _compatible(actual: str, expected: str) -> bool:
    return actual == expected or expected == "any" or (actual == "integer" and expected == "number")


def _portable(value: object, path: str, depth: int = 0, budget: list[int] | None = None) -> object:
    counter = budget if budget is not None else [0]
    counter[0] += 1
    if depth > 64 or counter[0] > 100_000:
        raise _error("DOCUMENT_BUDGET_EXCEEDED", path, "document exceeds depth or value-count budget")
    if value is None or type(value) in {bool, int, str}:
        if type(value) is str and len(value.encode("utf-8")) > 1_048_576:
            raise _error("DOCUMENT_BUDGET_EXCEEDED", path, "text value exceeds one MiB")
        return value
    if type(value) is float:
        if not math.isfinite(value):
            raise _error("VALUE_INVALID", path, "numbers must be finite")
        return value
    if isinstance(value, Mapping):
        mapping = _mapping(value, path)
        return {key: _portable(item, f"{path}.{key}", depth + 1, counter) for key, item in sorted(mapping.items())}
    if isinstance(value, (list, tuple)):
        return [_portable(item, f"{path}[{index}]", depth + 1, counter) for index, item in enumerate(value)]
    raise _error("VALUE_INVALID", path, "only portable JSON values are accepted")


def _decode_action(value: object, path: str) -> ActionConfig:
    result = task_from_dict({"format_version": 1, "name": "blueprint", "actions": [value]})
    if isinstance(result, Err):
        suffix = (result.error.path or "$").removeprefix("$.actions[0]")
        raise _error("ACTION_INVALID", path + suffix, result.error.message)
    return result.value.actions[0]


def _decode_motion(node_id: str, value: object, path: str) -> MotionConfig:
    try:
        return decode_motion_slot(node_id, value, path)
    except ConfigurationError as error:
        raise _error("MOTION_INVALID", error.path or path, error.message) from error


def _merge(values: Sequence[Available | None]) -> Available | None:
    present = [value for value in values if value is not None]
    if not present:
        return None
    return frozenset.intersection(*present)


class _GraphCompiler:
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
        self.document = document
        self.path = path
        self.graph_path = graph_path
        self.limits = limits
        self.subgraphs = subgraphs
        self.metrics = metrics
        self.nodes: dict[str, BlueprintNode] = {}
        self.leaves: list[ExecutableLeaf] = []
        self.scopes: dict[str, tuple[str, ...]] = {}
        self.calls = 0
        self.inputs = self._inputs(document.get("inputs", {}), f"{path}.inputs")

    @staticmethod
    def _inputs(value: object, path: str) -> dict[str, Mapping[str, object]]:
        result: dict[str, Mapping[str, object]] = {}
        for key, raw in _mapping(value, path).items():
            _identifier(key, f"{path}.{key}")
            spec = _mapping(raw, f"{path}.{key}")
            _fields(spec, {"type", "default"}, {"type"}, f"{path}.{key}")
            expected = _type(spec["type"], f"{path}.{key}.type")
            if "default" in spec and not _compatible(_value_type(spec["default"]), expected):
                raise _error("TYPE_MISMATCH", f"{path}.{key}.default", "input default differs from its declared type")
            result[key] = cast(Mapping[str, object], freeze_value(spec))
        return result

    def compile(self) -> CompiledBlueprint:
        raw_nodes = _mapping(self.document["nodes"], f"{self.path}.nodes")
        if not raw_nodes or len(raw_nodes) > 1024:
            raise _error("NODE_BUDGET_EXCEEDED", f"{self.path}.nodes", "a graph needs 1 to 1024 nodes")
        for node_id, raw in raw_nodes.items():
            _identifier(node_id, f"{self.path}.nodes.{node_id}")
            self.nodes[node_id] = self._node(node_id, raw)
        entry = _identifier(self.document["entry"], f"{self.path}.entry")
        self._scope(entry, self.graph_path, ())
        unreachable = sorted(set(self.nodes) - set(self.scopes))
        if unreachable:
            raise _error("NODE_UNREACHABLE", self._path(unreachable[0]), "node is not reachable from the graph entry")
        self.nodes = {key: replace(node, scope=self.scopes[key]) for key, node in self.nodes.items()}
        succeeded, _ = self._flow(entry, frozenset(), {})
        output_bindings = _mapping(self.document.get("outputs", {}), f"{self.path}.outputs")
        output_types: dict[str, str] = {}
        for key, binding in output_bindings.items():
            _identifier(key, f"{self.path}.outputs.{key}")
            if key in _RESERVED_OUTPUT_NAMES:
                raise _error(
                    "OUTPUT_NAME_RESERVED", f"{self.path}.outputs.{key}",
                    "graph exports cannot replace an execution status, error, or result port",
                )
            output_types[key] = self._binding_type(binding, f"{self.path}.outputs.{key}", succeeded or frozenset(), {})
        self.document["inputs"] = thaw_value(self.inputs)
        self.document["nodes"] = {key: thaw_value(node.config) for key, node in self.nodes.items()}
        self.document["outputs"] = output_bindings
        canonical = cast(Mapping[str, object], freeze_value(self.document))
        digest = hashlib.sha256(
            json.dumps(
                thaw_value(canonical), sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False
            ).encode("utf-8")
        ).hexdigest()
        return CompiledBlueprint(
            schema=SCHEMA,
            name=cast(str, self.document.get("name", self.graph_path[-1])),
            entry=entry,
            nodes=MappingProxyType(self.nodes),
            inputs=MappingProxyType(self.inputs),
            subgraphs=self.subgraphs,
            limits=MappingProxyType(self.limits),
            digest=digest,
            document=canonical,
            leaves=tuple(self.leaves),
            outputs=cast(Mapping[str, object], freeze_value(output_bindings)),
            output_types=MappingProxyType(output_types),
        )

    def _path(self, node_id: str) -> str:
        return f"{self.path}.nodes.{node_id}"

    def _node(self, node_id: str, raw: object) -> BlueprintNode:
        path = self._path(node_id)
        config = _mapping(raw, path)
        kind = config.get("kind")
        if type(kind) is not str or kind not in _FIELDS:
            raise _error("NODE_KIND_INVALID", f"{path}.kind", "unknown Blueprint node kind")
        _fields(
            config,
            _FIELDS[kind] | {"kind", "title", "on_success", "on_failure", "timeout_s"},
            _REQUIRED[kind] | {"kind"},
            path,
        )
        if "title" in config and (type(config["title"]) is not str or not config["title"]):
            raise _error("VALUE_INVALID", f"{path}.title", "title must be non-empty text")
        if "timeout_s" in config:
            config["timeout_s"] = _seconds(
                config["timeout_s"], f"{path}.timeout_s", float(cast(float, self.limits["timeout_s"]))
            )
        if kind in {"success", "fail"} and set(config) & {"on_success", "on_failure"}:
            raise _error("TERMINAL_CONTINUATION", path, "terminal nodes cannot have continuation links")
        for field in ("on_success", "on_failure", "body", "recover", "if_true", "if_false"):
            if field in config:
                _identifier(config[field], f"{path}.{field}")
        if kind in {"sequence", "parallel"}:
            field = "children" if kind == "sequence" else "branches"
            values = _sequence(config[field], f"{path}.{field}")
            targets = [_identifier(value, f"{path}.{field}[{index}]") for index, value in enumerate(values)]
            if len(set(targets)) != len(targets):
                raise _error("NODE_REFERENCE_DUPLICATE", f"{path}.{field}", "container children must be distinct")
            if kind == "parallel" and len(targets) > cast(int, self.limits["max_parallel"]):
                raise _error("PARALLEL_BUDGET_EXCEEDED", path, "parallel branches exceed the configured limit")
            config[field] = targets
        if kind == "parallel" and config["join"] not in ("all", "all_settled", "any_success"):
            raise _error("JOIN_INVALID", f"{path}.join", "expected all, all_settled, or any_success")
        if kind == "retry":
            _integer(config["max_attempts"], f"{path}.max_attempts", 100)
            codes = _sequence(config["retry_on"], f"{path}.retry_on")
            if any(type(code) is not str or _ERROR.fullmatch(code) is None for code in codes):
                raise _error("ERROR_CODE_INVALID", f"{path}.retry_on", "retry errors must be explicit uppercase codes")
            if len(set(cast(list[str], codes))) != len(codes):
                raise _error("VALUE_DUPLICATE", f"{path}.retry_on", "retry error codes must be unique")
        if kind == "loop":
            _integer(config["max_iterations"], f"{path}.max_iterations", 10_000)
            config.setdefault("check", "before")
            if config["check"] not in ("before", "after"):
                raise _error("LOOP_CHECK_INVALID", f"{path}.check", "expected before or after")
        if kind == "foreach":
            _integer(config["max_items"], f"{path}.max_items", 10_000)
            config.setdefault("item_type", "object")
            _type(config["item_type"], f"{path}.item_type")
        if kind == "wait":
            config.setdefault("stable_ticks", 1)
            _integer(config["stable_ticks"], f"{path}.stable_ticks", 100_000)
        if kind == "fail":
            code = config["code"]
            if type(code) is not str or _ERROR.fullmatch(code) is None:
                raise _error("ERROR_CODE_INVALID", f"{path}.code", "failure code must be uppercase ASCII")
            if "message" in config and type(config["message"]) is not str:
                raise _error("VALUE_INVALID", f"{path}.message", "failure message must be text")
        outputs = {"status": "string", "error": "object", "result": "object"}
        action = None
        motion = None
        if kind == "action":
            action = _decode_action(config["action"], f"{path}.action")
            self.leaves.append(ExecutableLeaf(node_id, self.graph_path, kind, action.robot, action=action))
        elif kind == "motion":
            robot = _identifier(config["robot"], f"{path}.robot")
            motion = _decode_motion(node_id, config["motion"], f"{path}.motion")
            if isinstance(motion, FluidMotion):
                if "capture_group" not in config:
                    raise _error(
                        "CAPTURE_GROUP_REQUIRED",
                        f"{path}.capture_group",
                        "standalone FluidMotion needs an explicit source-capture control group",
                    )
                _identifier(config["capture_group"], f"{path}.capture_group")
            elif "capture_group" in config:
                raise _error(
                    "CAPTURE_GROUP_INVALID",
                    f"{path}.capture_group",
                    "capture_group applies only to standalone FluidMotion",
                )
            self.leaves.append(ExecutableLeaf(node_id, self.graph_path, kind, robot, motion=motion))
        elif kind == "coordinated_motion":
            members = _sequence(config["motions"], f"{path}.motions")
            if len(members) < 2:
                raise _error(
                    "COORDINATED_MEMBER_COUNT", f"{path}.motions",
                    "coordinated execution requires at least two independent motion members",
                )
            if len(members) > min(16, cast(int, self.limits["max_parallel"])):
                raise _error("PARALLEL_BUDGET_EXCEEDED", path, "coordinated targets exceed the supported limit")
            identities: set[str] = set()
            resources: set[tuple[str, str]] = set()
            for index, raw_member in enumerate(members):
                member_path = f"{path}.motions[{index}]"
                member = _mapping(raw_member, member_path)
                _fields(member, {"id", "robot", "motion"}, {"id", "robot", "motion"}, member_path)
                member_id = _identifier(member["id"], f"{member_path}.id")
                robot = _identifier(member["robot"], f"{member_path}.robot")
                if member_id in identities:
                    raise _error("VALUE_DUPLICATE", f"{member_path}.id", "coordinated member IDs must be unique")
                identities.add(member_id)
                decoded = _decode_motion(member_id, member["motion"], f"{member_path}.motion")
                if not isinstance(decoded, JointMotion) or decoded.solver_profile is not None:
                    raise _error(
                        "CAPABILITY_UNAVAILABLE",
                        member_path,
                        "coordinated execution currently supports only direct JointMotion without a solver",
                    )
                resource = (robot, decoded.arm)
                if resource in resources:
                    raise _error("RESOURCE_CONFLICT", member_path, "coordinated members name the same control group")
                resources.add(resource)
                self.leaves.append(
                    ExecutableLeaf(node_id, self.graph_path, kind, robot, motion=decoded, member_id=member_id)
                )
        elif kind in {"evaluate", "wait"}:
            metric_id = _identifier(config["metric_id"], f"{path}.metric_id")
            descriptor = None if self.metrics is None else self.metrics.get(metric_id)
            if self.metrics is not None and descriptor is None:
                raise _error("METRIC_NOT_FOUND", f"{path}.metric_id", "metric is absent from the evaluation plan")
            descriptor = descriptor or {"value_type": "any", "has_score": True, "has_pass": True}
            value_type = descriptor.get("value_type", "number")
            if type(value_type) is not str or value_type not in _TYPES | {"any"}:
                raise _error(
                    "METRIC_TYPE_INVALID", f"{path}.metric_id", "metric descriptor has an unsupported value type"
                )
            outputs.update({"value": value_type, "evidence": "object"})
            if descriptor.get("has_score", False):
                outputs["score"] = "number"
            if descriptor.get("has_pass", False):
                outputs["passed"] = "boolean"
            if kind == "wait" and "passed" not in outputs:
                raise _error("METRIC_PASS_REQUIRED", f"{path}.metric_id", "wait requires a metric pass criterion")
        elif kind == "subgraph":
            graph_id = _identifier(config["graph"], f"{path}.graph")
            if graph_id not in self.subgraphs:
                raise _error("SUBGRAPH_NOT_FOUND", f"{path}.graph", "subgraph definition does not exist")
            outputs.update(self.subgraphs[graph_id].output_types)
            config.setdefault("inputs", {})
        return BlueprintNode(
            node_id,
            kind,
            cast(Mapping[str, object], freeze_value(config)),
            (),
            MappingProxyType(outputs),
            action=action,
            motion=motion,
        )

    def _children(self, node: BlueprintNode) -> tuple[tuple[str, str], ...]:
        config = node.config
        if node.kind in {"sequence", "parallel"}:
            field = "children" if node.kind == "sequence" else "branches"
            return tuple(
                (str(index), str(value)) for index, value in enumerate(cast(tuple[object, ...], config[field]))
            )
        if node.kind == "branch":
            return (("true", str(config["if_true"])), ("false", str(config["if_false"])))
        return tuple((field, str(config[field])) for field in ("body", "recover") if field in config)

    def _scope(self, node_id: str, scope: tuple[str, ...], stack: tuple[str, ...]) -> None:
        if node_id not in self.nodes:
            raise _error("NODE_NOT_FOUND", self.path, f"node reference {node_id!r} does not exist")
        if node_id in stack:
            raise _error("CONTROL_CYCLE", self._path(node_id), "back edges require a bounded Loop or Retry container")
        if len(scope) > cast(int, self.limits["max_depth"]) or len(stack) > 256:
            raise _error("DEPTH_EXCEEDED", self._path(node_id), "control nesting exceeds the configured budget")
        previous = self.scopes.get(node_id)
        if previous is not None:
            if previous != scope:
                raise _error("SCOPE_CROSSING", self._path(node_id), "node belongs to more than one container scope")
            return
        self.scopes[node_id] = scope
        node = self.nodes[node_id]
        for label, child in self._children(node):
            self._scope(child, (*scope, node_id, label), (*stack, node_id))
        for field in ("on_success", "on_failure"):
            if field in node.config:
                self._scope(str(node.config[field]), scope, (*stack, node_id))

    def _binding_type(self, value: object, path: str, available: Available, local: Mapping[str, str]) -> str:
        if isinstance(value, Mapping) and set(value) == {"literal"}:
            return _value_type(value["literal"])
        if isinstance(value, Mapping) and set(value) & {"from", "input", "local"}:
            if len(value) != 1:
                raise _error("BINDING_INVALID", path, "a data reference must have exactly one selector")
            if "input" in value:
                name = _identifier(value["input"], f"{path}.input")
                if name not in self.inputs:
                    raise _error("INPUT_NOT_FOUND", path, f"input {name!r} is not declared")
                return str(self.inputs[name]["type"])
            if "local" in value:
                name = str(value["local"])
                if name not in local:
                    raise _error("LOCAL_NOT_AVAILABLE", path, "local is not declared in this container scope")
                return local[name]
            source = _mapping(value["from"], f"{path}.from")
            _fields(source, {"node", "output"}, {"node", "output"}, f"{path}.from")
            node_id = _identifier(source["node"], f"{path}.from.node")
            output = _identifier(source["output"], f"{path}.from.output")
            if node_id not in self.nodes:
                raise _error("NODE_NOT_FOUND", path, f"data source {node_id!r} does not exist")
            if output not in self.nodes[node_id].outputs:
                raise _error("OUTPUT_NOT_FOUND", path, f"node {node_id!r} has no {output!r} output")
            if (node_id, output) not in available:
                raise _error(
                    "OUTPUT_NOT_AVAILABLE", path, "source output is not guaranteed at this activation boundary"
                )
            return self.nodes[node_id].outputs[output]
        if isinstance(value, Mapping):
            for key, item in value.items():
                self._binding_type(item, f"{path}.{key}", available, local)
        elif isinstance(value, (list, tuple)):
            for index, item in enumerate(value):
                self._binding_type(item, f"{path}[{index}]", available, local)
        return _value_type(value)

    def _expect(self, value: object, expected: str, path: str, available: Available, local: Mapping[str, str]) -> None:
        actual = self._binding_type(value, path, available, local)
        if not _compatible(actual, expected):
            raise _error("TYPE_MISMATCH", path, f"expected {expected}, got {actual}")

    def _bindings(self, node: BlueprintNode, available: Available, local: Mapping[str, str]) -> None:
        if "bindings" not in node.config:
            return
        path = f"{self._path(node.id)}.bindings"
        seen: list[tuple[object, ...]] = []
        for index, raw in enumerate(_sequence(node.config["bindings"], path)):
            item_path = f"{path}[{index}]"
            binding = _mapping(raw, item_path)
            _fields(binding, {"path", "type", "value"}, {"path", "type", "value"}, item_path)
            parts = tuple(_sequence(binding["path"], f"{item_path}.path"))
            if any(type(part) not in {str, int} or (type(part) is int and part < 0) for part in parts):
                raise _error(
                    "BINDING_PATH_INVALID", item_path, "binding path parts must be keys or nonnegative indices"
                )
            if any(type(part) is str and part in _RESERVED_BINDING_FIELDS for part in parts):
                raise _error(
                    "BINDING_AUTHORITY_CHANGE", item_path, "bindings cannot change capability or resource selectors"
                )
            if any(parts[: len(prior)] == prior or prior[: len(parts)] == parts for prior in seen):
                raise _error("BINDING_PATH_OVERLAP", item_path, "binding paths cannot duplicate or overlap")
            seen.append(parts)
            target: object = node.config["action" if node.kind == "action" else "motion"]
            for part in parts:
                if part == "data" and isinstance(target, Mapping) and target.get("source") in ("local", "remote"):
                    raise _error("BINDING_AUTHORITY_CHANGE", item_path, "external pose source identity is frozen")
                if isinstance(target, Mapping) and type(part) is str and part in target:  # noqa: SIM114
                    target = target[part]
                elif isinstance(target, (tuple, list)) and type(part) is int and part < len(target):
                    target = target[part]
                else:
                    raise _error(
                        "BINDING_PATH_NOT_FOUND", item_path, "bindings may only replace existing parameter values"
                    )
            expected = _type(binding["type"], f"{item_path}.type")
            if not _compatible(_value_type(target), expected):
                raise _error("TYPE_MISMATCH", item_path, "binding type differs from the existing parameter")
            if isinstance(target, (Mapping, list, tuple)):
                raise _error(
                    "BINDING_CONTAINER_FORBIDDEN",
                    item_path,
                    "bind scalar parameter leaves explicitly to preserve the fixed Action/Motion recipe",
                )
            self._expect(binding["value"], expected, f"{item_path}.value", available, local)

    def _flow(self, node_id: str, available: Available, local: Mapping[str, str]) -> Flow:
        self.calls += 1
        if self.calls > 20_000:
            raise _error(
                "ANALYSIS_BUDGET_EXCEEDED", self._path(node_id), "control paths exceed the compiler analysis budget"
            )
        node = self.nodes[node_id]
        config, path = node.config, self._path(node_id)
        success: Available | None = available
        failure: Available | None = available
        self._bindings(node, available, local)
        if node.kind == "sequence":
            failures: list[Available | None] = []
            for child in cast(tuple[str, ...], config["children"]):
                child_success, child_failure = self._flow(child, success or available, local)
                failures.append(child_failure)
                success = child_success if success is not None else None
            failure = _merge(failures)
        elif node.kind == "branch":
            self._expect(config["condition"], "boolean", f"{path}.condition", available, local)
            flows = [self._flow(str(config[field]), available, local) for field in ("if_true", "if_false")]
            success, failure = _merge([flow[0] for flow in flows]), _merge([flow[1] for flow in flows])
        elif node.kind == "parallel":
            flows = [self._flow(child, available, local) for child in cast(tuple[str, ...], config["branches"])]
            join = config["join"]
            if join == "all":
                success = (
                    None
                    if any(flow[0] is None for flow in flows)
                    else frozenset().union(*(cast(Available, flow[0]) for flow in flows))
                )
            elif join == "all_settled":
                success = frozenset().union(*(cast(Available, _merge(flow)) for flow in flows))
                failure = None
            else:
                success = _merge([flow[0] for flow in flows])
        elif node.kind == "retry":
            body_success, body_failure = self._flow(str(config["body"]), available, local)
            if "recover" in config:
                self._flow(str(config["recover"]), body_failure or available, {**local, "error": "object"})
            success = available if body_success is not None else None
        elif node.kind == "loop":
            if config["check"] == "before":
                self._expect(config["condition"], "boolean", f"{path}.condition", available, local)
            body_success, _ = self._flow(str(config["body"]), available, {**local, "index": "integer"})
            if config["check"] == "after":
                self._expect(
                    config["condition"],
                    "boolean",
                    f"{path}.condition",
                    body_success or available,
                    {**local, "index": "integer"},
                )
            success = available
        elif node.kind == "foreach":
            self._expect(config["items"], "array", f"{path}.items", available, local)
            item_type = str(config["item_type"])
            items = config["items"]
            if isinstance(items, (list, tuple)):
                if len(items) > cast(int, config["max_items"]):
                    raise _error("ITERATION_BUDGET_EXCEEDED", f"{path}.items", "literal items exceed max_items")
                for index, item in enumerate(items):
                    self._expect(item, item_type, f"{path}.items[{index}]", available, local)
            self._flow(str(config["body"]), available, {**local, "item": item_type, "index": "integer"})
            success = available
        elif node.kind == "subgraph":
            graph = self.subgraphs[str(config["graph"])]
            arguments = _mapping(config["inputs"], f"{path}.inputs")
            _fields(
                arguments,
                set(graph.inputs),
                {key for key, spec in graph.inputs.items() if "default" not in spec},
                f"{path}.inputs",
            )
            for key, value in arguments.items():
                self._expect(value, str(graph.inputs[key]["type"]), f"{path}.inputs.{key}", available, local)
        elif node.kind == "success":
            failure = None
        elif node.kind == "fail":
            success = None
        if success is not None:
            success = success | frozenset((node_id, key) for key in node.outputs if key != "error")
        if failure is not None:
            failure = failure | {(node_id, "status"), (node_id, "error")}
        outcomes: list[Flow] = []
        if "on_success" in config:
            next_flow = self._flow(str(config["on_success"]), success or available, local)
            if success is not None:
                outcomes.append(next_flow)
        elif success is not None:
            outcomes.append((success, None))
        if "on_failure" in config:
            next_flow = self._flow(str(config["on_failure"]), failure or available, local)
            if failure is not None:
                outcomes.append(next_flow)
        elif failure is not None:
            outcomes.append((None, failure))
        return _merge([flow[0] for flow in outcomes]), _merge([flow[1] for flow in outcomes])


def compile_blueprint(
    document: object,
    *,
    metric_descriptors: Mapping[str, Mapping[str, object]] | None = None,
) -> CompiledBlueprint:
    """Compile without simulator access, I/O, solver execution, or runtime graph flattening."""

    root = _mapping(_portable(document, "$"), "$")
    if root.get("schema") == "mission-blueprint/2":
        from fastsim_plugin_mission.blueprint.compiler_v2 import compile_v2

        return compile_v2(root, metric_descriptors=metric_descriptors)
    _fields(
        root,
        {"schema", "name", "entry", "nodes", "inputs", "subgraphs", "limits", "outputs"},
        {"schema", "name", "entry", "nodes"},
        "$",
    )
    if root["schema"] != SCHEMA:
        raise _error("SCHEMA_UNSUPPORTED", "$.schema", f"expected {SCHEMA}")
    if type(root["name"]) is not str or not root["name"]:
        raise _error("NAME_INVALID", "$.name", "name must be non-empty text")
    supplied_limits = _mapping(root.get("limits", {}), "$.limits")
    _fields(supplied_limits, set(_DEFAULT_LIMITS), set(), "$.limits")
    limits = {**_DEFAULT_LIMITS, **supplied_limits}
    for key in ("max_activations", "max_depth", "max_parallel"):
        _integer(limits[key], f"$.limits.{key}", cast(int, _DEFAULT_LIMITS[key]))
    limits["timeout_s"] = _seconds(limits["timeout_s"], "$.limits.timeout_s")
    root["limits"] = limits
    definitions = _mapping(root.get("subgraphs", {}), "$.subgraphs")
    if len(definitions) > 128:
        raise _error("SUBGRAPH_BUDGET_EXCEEDED", "$.subgraphs", "at most 128 subgraphs are allowed")
    compiled: dict[str, CompiledBlueprint] = {}

    def build(name: str, stack: tuple[str, ...]) -> None:
        _identifier(name, f"$.subgraphs.{name}")
        if name in stack:
            raise _error("SUBGRAPH_RECURSION", f"$.subgraphs.{name}", "recursive subgraphs are not supported")
        if len(stack) >= cast(int, limits["max_depth"]):
            raise _error("DEPTH_EXCEEDED", f"$.subgraphs.{name}", "subgraph calls exceed max_depth")
        if name in compiled:
            return
        if name not in definitions:
            raise _error("SUBGRAPH_NOT_FOUND", "$.subgraphs", f"subgraph {name!r} does not exist")
        definition = _mapping(definitions[name], f"$.subgraphs.{name}")
        _fields(definition, {"entry", "nodes", "inputs", "outputs"}, {"entry", "nodes"}, f"$.subgraphs.{name}")
        for raw in _mapping(definition["nodes"], f"$.subgraphs.{name}.nodes").values():
            node = _mapping(raw, f"$.subgraphs.{name}.nodes")
            if node.get("kind") == "subgraph":
                build(_identifier(node.get("graph"), f"$.subgraphs.{name}.nodes.graph"), (*stack, name))
        compiled[name] = _GraphCompiler(
            definition,
            path=f"$.subgraphs.{name}",
            graph_path=(name,),
            limits=limits,
            subgraphs=MappingProxyType(dict(compiled)),
            metrics=metric_descriptors,
        ).compile()

    for name in definitions:
        build(name, ())
    root["subgraphs"] = {name: thaw_value(graph.document) for name, graph in compiled.items()}
    result = _GraphCompiler(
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
    leaves = (*result.leaves, *(leaf for name in sorted(referenced) for leaf in compiled[name].leaves))
    return replace(result, leaves=leaves)


def blueprint_to_dict(blueprint: CompiledBlueprint) -> dict[str, object]:
    """Export the sole authoritative logic document with a detached mutable representation."""

    return cast(dict[str, object], thaw_value(blueprint.document))


__all__ = ("SCHEMA", "blueprint_to_dict", "compile_blueprint")
