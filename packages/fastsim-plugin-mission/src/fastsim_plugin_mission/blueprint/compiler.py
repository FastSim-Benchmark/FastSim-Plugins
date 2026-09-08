"""Strict, bounded compilation of structured Mission control and data flow."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping, Sequence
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

SCHEMA = "mission-blueprint/3"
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
    "retry": {"body", "recover", "max_attempts", "retry_on"},
    "loop": {"body", "condition", "max_iterations", "check"},
    "foreach": {"body", "items", "max_items", "item_type"},
    "subgraph": {"graph", "inputs"},
    "evaluation": {"metric_id"},
    "action": {"action", "bindings"},
    "motion": {"robot", "motion", "bindings", "capture_group"},
    "coordinated_motion": {"motions"},
    "success": set(),
    "fail": {"code", "message"},
}
_REQUIRED = {
    "sequence": {"children"},
    "retry": {"body", "max_attempts", "retry_on"},
    "loop": {"body", "condition", "max_iterations"},
    "foreach": {"body", "items", "max_items"},
    "subgraph": {"graph"},
    "evaluation": {"metric_id"},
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

    def _path(self, node_id: str) -> str:
        return f"{self.path}.{node_id}"

    def _node(self, node_id: str, raw: object) -> BlueprintNode:
        path = self._path(node_id)
        config = _mapping(raw, path)
        kind = config.get("kind")
        if type(kind) is not str or kind not in _FIELDS:
            raise _error("NODE_KIND_INVALID", f"{path}.kind", "unknown Blueprint node kind")
        _fields(
            config,
            _FIELDS[kind] | {"kind", "title", "timeout_s"},
            _REQUIRED[kind] | {"kind"},
            path,
        )
        if "title" in config and (type(config["title"]) is not str or not config["title"]):
            raise _error("VALUE_INVALID", f"{path}.title", "title must be non-empty text")
        if "timeout_s" in config:
            config["timeout_s"] = _seconds(
                config["timeout_s"], f"{path}.timeout_s", float(cast(float, self.limits["timeout_s"]))
            )
        for field in ("body", "recover"):
            if field in config:
                _identifier(config[field], f"{path}.{field}")
        if kind == "sequence":
            field = "children"
            values = _sequence(config[field], f"{path}.{field}")
            targets = [_identifier(value, f"{path}.{field}[{index}]") for index, value in enumerate(values)]
            if len(set(targets)) != len(targets):
                raise _error("NODE_REFERENCE_DUPLICATE", f"{path}.{field}", "container children must be distinct")
            config[field] = targets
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
        elif kind == "evaluation":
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
        if node.kind == "sequence":
            field = "children"
            return tuple(
                (str(index), str(value)) for index, value in enumerate(cast(tuple[object, ...], config[field]))
            )
        return tuple((field, str(config[field])) for field in ("body", "recover") if field in config)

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
            action = cast(Mapping[str, object], node.config.get("action", {}))
            motions = cast(Mapping[str, object], action.get("motions", {}))
            if len(parts) >= 3 and parts[0] == "motions" and type(parts[1]) is str:
                motion = motions.get(parts[1], {})
                selectors = (
                    ("door", "joint"),
                    ("contact", "geometry"),
                    ("contact", "robot_frames"),
                    ("grasp", "link"),
                )
                if (
                    isinstance(motion, Mapping)
                    and motion.get("kind") == "revolute_door"
                    and any(parts[2:4] == selector for selector in selectors)
                ):
                    raise _error(
                        "BINDING_AUTHORITY_CHANGE",
                        item_path,
                        "door contact and joint selectors are frozen at admission",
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
        return success, failure


def compile_blueprint(
    document: object,
    *,
    metric_descriptors: Mapping[str, Mapping[str, object]] | None = None,
) -> CompiledBlueprint:
    """Compile without simulator access, I/O, solver execution, or runtime graph flattening."""

    root = _mapping(_portable(document, "$"), "$")
    if root.get("schema") != SCHEMA:
        raise _error("SCHEMA_UNSUPPORTED", "$.schema", "task must use mission-blueprint/3")
    from fastsim_plugin_mission.blueprint.graph_compiler import compile_graph

    return compile_graph(root, metric_descriptors=metric_descriptors)


def blueprint_to_dict(blueprint: CompiledBlueprint) -> dict[str, object]:
    """Export the sole authoritative logic document with a detached mutable representation."""

    return cast(dict[str, object], thaw_value(blueprint.document))


__all__ = ("SCHEMA", "blueprint_to_dict", "compile_blueprint")
