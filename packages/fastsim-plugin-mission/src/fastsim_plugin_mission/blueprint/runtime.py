"""Structured, bounded Mission execution over explicit motion and evaluation ports."""

from __future__ import annotations

import asyncio
import base64
import hashlib
import json
import math
import time
from collections import OrderedDict, deque
from collections.abc import Callable, Mapping
from contextlib import nullcontext
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Protocol, cast

from fastsim_plugin_mission.blueprint.control import ControlIdentity, MissionControlError
from fastsim_plugin_mission.blueprint.model import BlueprintNode, CompiledBlueprint, freeze_value, thaw_value
from fastsim_plugin_mission.blueprint.resources import ResourceReservations, ResourceWait
from fastsim_plugin_mission.evaluation.models import EvaluationReadError, EvaluationReport, EvidenceStamp, MetricResult

if TYPE_CHECKING:
    from fastsim_plugin_mission.blueprint.runtime_v2 import FlowDomain

_PAGE_BYTES = 65_536
_PAGE_NODES = 6_000
_INLINE_BYTES = 2_048
_VALUE_BYTES = 262_144
_TOTAL_VALUE_BYTES = 64 * 1024 * 1024
_QUERY_VALUE_BYTES = 8 * 1024 * 1024
_FATAL_ERRORS = frozenset(
    {
        "CONTROL_SETTLEMENT_UNKNOWN",
        "RESOURCE_SETTLEMENT_UNKNOWN",
        "GENERATION_CHANGED",
        "ACTIVATION_BUDGET",
        "DEPTH_BUDGET",
        "OUTPUT_BUDGET",
        "OUTPUT_INVALID",
    }
)


class BlueprintExecutionError(RuntimeError):
    """A typed adapter or scheduler failure; execution fencing failures are fatal."""

    def __init__(self, code: str, message: str) -> None:
        self.code = code
        self.message = message
        super().__init__(message)


class ExecutionDriver(Protocol):
    """Mission-owned physical adapter. Cancellation must drain accepted controls."""

    def resources(self, node: BlueprintNode, config: Mapping[str, object]) -> tuple[str, ...]: ...

    async def execute(
        self, node: BlueprintNode, config: Mapping[str, object], invocation_id: str
    ) -> Mapping[str, object]: ...


class EvaluationPort(Protocol):
    async def evaluate(self, metric_id: str) -> MetricResult: ...

    async def next_evidence(
        self, after: EvidenceStamp, timeout_s: float, *, on_ready: Callable[[], None] | None = None,
    ) -> None:
        """Wait for new evidence; acknowledge a gap-free subscription before yielding.

        When provided, on_ready is called only after subscription succeeds. Its
        absence cannot be interpreted as permission to start a dependent Motion.
        """
        ...

    async def report(self) -> EvaluationReport | None: ...


@dataclass(frozen=True, slots=True)
class NodeOutcome:
    status: str
    outputs: Mapping[str, object]

    def __post_init__(self) -> None:
        if self.status not in {"succeeded", "failed", "cancelled"}:
            raise ValueError("node outcomes require a terminal state")
        object.__setattr__(self, "outputs", freeze_value(self.outputs))

    @property
    def error_code(self) -> str:
        error = self.outputs.get("error", {})
        return str(error.get("code", "EXECUTION_FAILED")) if isinstance(error, Mapping) else "EXECUTION_FAILED"


@dataclass(slots=True)
class _Context:
    inputs: dict[str, object]
    outputs: dict[str, Mapping[str, object]] = field(default_factory=dict)
    locals: dict[str, object] = field(default_factory=dict)
    graph_path: tuple[str, ...] = ()
    inputs_ref: dict[str, object] | None = None
    domain: FlowDomain | None = None
    join_result: NodeOutcome | None = None

    def fork(self) -> _Context:
        return _Context(
            dict(self.inputs), dict(self.outputs), dict(self.locals), self.graph_path, self.inputs_ref, self.domain
        )


def _mapping(value: object, label: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise BlueprintExecutionError("INVALID_RUNTIME_VALUE", f"{label} must be a mapping")
    return cast(Mapping[str, object], value)


def _sequence(value: object, label: str) -> tuple[object, ...]:
    if not isinstance(value, (list, tuple)):
        raise BlueprintExecutionError("INVALID_RUNTIME_VALUE", f"{label} must be an array")
    return tuple(value)


def _matches(value: object, kind: str) -> bool:
    return (
        kind == "any"
        or (kind == "null" and value is None)
        or (kind == "boolean" and type(value) is bool)
        or (kind == "integer" and type(value) is int)
        or (kind == "number" and type(value) in (int, float) and math.isfinite(cast(float, value)))
        or (kind == "string" and type(value) is str)
        or (kind == "object" and isinstance(value, Mapping))
        or (kind == "array" and isinstance(value, (tuple, list)))
    )


def _outcome(status: str, result: object = None, *, code: str = "", message: str = "") -> NodeOutcome:
    return NodeOutcome(
        status,
        {
            "status": status,
            "error": {"code": code, "message": message} if code else {},
            "result": {} if result is None else result,
        },
    )


def _resolve(value: object, context: _Context) -> object:
    if isinstance(value, Mapping):
        if set(value) == {"literal"}:
            return thaw_value(value["literal"])
        if set(value) == {"input"}:
            key = str(value["input"])
            if key not in context.inputs:
                raise BlueprintExecutionError("INPUT_UNAVAILABLE", f"input {key!r} is unavailable")
            return thaw_value(context.inputs[key])
        if set(value) == {"local"}:
            key = str(value["local"])
            if key not in context.locals:
                raise BlueprintExecutionError("LOCAL_UNAVAILABLE", f"local {key!r} is unavailable")
            return thaw_value(context.locals[key])
        if set(value) == {"from"}:
            reference = _mapping(value["from"], "output reference")
            node_id, port = str(reference["node"]), str(reference["output"])
            outputs = context.outputs.get(node_id)
            if outputs is None or port not in outputs:
                raise BlueprintExecutionError("OUTPUT_UNAVAILABLE", f"output {node_id}.{port} is unavailable")
            return thaw_value(outputs[port])
        return {str(key): _resolve(item, context) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_resolve(item, context) for item in value]
    return value


class BlueprintRuntime:
    """One execution and its authoritative node journal, confined to one event loop.

    Containers spawn owned tasks and join cancellation before returning. Queries
    and command admission run without await between revision check and mutation;
    physical work is delegated only after atomic logical resource reservation.
    """

    def __init__(
        self,
        blueprint: CompiledBlueprint,
        driver: ExecutionDriver,
        identity: ControlIdentity,
        *,
        evaluation: EvaluationPort | None = None,
        inputs: Mapping[str, object] | None = None,
        require_evaluation_pass: bool = False,
        on_event: Callable[[Mapping[str, object]], None] | None = None,
        event_capacity: int = 10_000,
        command_capacity: int = 10_000,
    ) -> None:
        if identity.blueprint_digest != blueprint.digest:
            raise ValueError("control identity differs from the compiled Blueprint")
        if (
            type(event_capacity) is not int
            or type(command_capacity) is not int
            or event_capacity < 1
            or command_capacity < 1
        ):
            raise ValueError("journal capacities must be positive")
        self.blueprint = blueprint
        self.driver = driver
        self._identity = identity
        self.evaluation = evaluation
        self.require_evaluation_pass = require_evaluation_pass
        self._inputs = self._admit_inputs(blueprint, dict(inputs or {}))
        self._on_event = on_event
        self._state = "ready"
        self._revision = 0
        self._events: deque[dict[str, object]] = deque(maxlen=event_capacity)
        self._records: dict[str, dict[str, object]] = {}
        self._tasks: dict[str, asyncio.Task[NodeOutcome]] = {}
        self._commands: dict[str, tuple[str, dict[str, object]]] = {}
        self._command_capacity = command_capacity
        self._resources = ResourceReservations()
        self._gate = asyncio.Condition()
        self._paused = False
        self._breakpoints: set[str] = set()
        self._step_permits: set[str] = set()
        self._active_leaves = 0
        self._counter = 0
        self._parallel = asyncio.Semaphore(int(cast(int, blueprint.limits["max_parallel"])))
        self._evaluation_parallel = asyncio.Semaphore(int(cast(int, blueprint.limits["max_parallel"])))
        self._domain_counter = 0
        self._root_task: asyncio.Task[object] | None = None
        self._deadline = math.inf
        self._root_result: NodeOutcome | None = None
        self._evaluation_report: EvaluationReport | None = None
        self._output_bytes = 0
        self._values: dict[str, bytes] = {}
        self._query_values: OrderedDict[str, bytes] = OrderedDict()
        self._query_bytes = 0
        self._result_ref: dict[str, object] | None = None
        self._evaluation_ref: dict[str, object] | None = None
        self._fatal_error: BlueprintExecutionError | None = None
        self._evidence_generation: int | None = None
        self._inputs_ref = self._store_value("inputs", self._inputs, maximum=_TOTAL_VALUE_BYTES)

    @property
    def identity(self) -> ControlIdentity:
        return self._identity

    @property
    def revision(self) -> int:
        return self._revision

    @property
    def state(self) -> str:
        return self._state

    @property
    def evaluation_report(self) -> EvaluationReport | None:
        return self._evaluation_report

    def bind_generation(self, generation: int) -> None:
        """Fence execution to the generation observed by its public control session."""
        if type(generation) is not int or generation < 1:
            raise BlueprintExecutionError("INVALID_GENERATION", "generation must be a positive integer")
        if self._root_task is not None or self._state not in {"ready", "paused"}:
            raise BlueprintExecutionError("ALREADY_RUN", "generation must be bound before execution starts")
        self._check_generation(generation)

    def _check_generation(self, generation: int) -> None:
        if self._evidence_generation is None:
            self._evidence_generation = generation
            self._emit("execution.generation_bound", generation=generation)
        elif generation != self._evidence_generation:
            raise BlueprintExecutionError("GENERATION_CHANGED", "evidence belongs to a new world generation")

    def _emit(self, event_kind: str, **payload: object) -> None:
        self._revision += 1
        event: dict[str, object] = {
            "sequence": self._revision,
            "kind": event_kind,
            "execution_id": self.identity.execution_id,
            "monotonic_s": time.monotonic(),
            **payload,
        }
        self._events.append(cast(dict[str, object], thaw_value(event)))
        if self._on_event is not None:
            self._on_event(cast(Mapping[str, object], thaw_value(event)))

    def _transition(self, record: dict[str, object], state: str, **details: object) -> None:
        record.update(state=state, **details)
        self._emit(
            "node.state", invocation_id=record["invocation_id"], node_id=record["node_id"], state=state, **details
        )

    def snapshot(self, *, offset: int = 0, limit: int = 100, expected_revision: int | None = None) -> dict[str, object]:
        if expected_revision is not None and (type(expected_revision) is not int or expected_revision < 0):
            raise MissionControlError("INVALID_PAGE", "expected_revision must be a non-negative integer")
        if expected_revision is not None and expected_revision != self._revision:
            raise MissionControlError("SNAPSHOT_CHANGED", "restart pagination from the current revision")
        if type(offset) is not int or offset < 0 or type(limit) is not int or not 1 <= limit <= 200:
            raise MissionControlError("INVALID_PAGE", "snapshot requires offset >= 0 and limit between 1 and 200")
        records = tuple(self._records.values())
        page = self._page(records[offset : offset + limit])
        resources = self._store_query_value("query/resources", self._resources.snapshot())
        breakpoints = self._store_query_value("query/breakpoints", sorted(self._breakpoints))
        return cast(
            dict[str, object],
            thaw_value(
                {
                    "identity": self.identity.to_dict(),
                    "revision": self._revision,
                    "state": self._state,
                    "generation": self._evidence_generation,
                    "inputs": self._inputs_ref,
                    "paused_dispatch": self._paused,
                    "breakpoints": breakpoints,
                    "total": len(records),
                    "offset": offset,
                    "nodes": page,
                    "next_offset": offset + len(page),
                    "has_more": offset + len(page) < len(records),
                    "resources": resources,
                    "result": self._result_ref,
                    "evaluation": self._evaluation_ref,
                }
            ),
        )

    def events(self, after: int, limit: int) -> dict[str, object]:
        if type(after) is not int or after < 0 or type(limit) is not int or not 1 <= limit <= 200:
            raise MissionControlError("INVALID_PAGE", "events requires a non-negative cursor and limit up to 200")
        if after > self._revision:
            raise MissionControlError("CURSOR_AHEAD", "event cursor is newer than this execution")
        if self._events and after < cast(int, self._events[0]["sequence"]) - 1:
            raise MissionControlError("CURSOR_EVICTED", "rebuild from a complete node snapshot")
        selected = self._page(tuple(event for event in self._events if cast(int, event["sequence"]) > after)[:limit])
        cursor = after if not selected else cast(int, selected[-1]["sequence"])
        return cast(
            dict[str, object],
            thaw_value(
                {
                    "revision": self._revision,
                    "events": selected,
                    "cursor": cursor,
                    "has_more": cursor < self._revision,
                }
            ),
        )

    @staticmethod
    def _page(values: tuple[dict[str, object], ...]) -> tuple[dict[str, object], ...]:
        page: list[dict[str, object]] = []
        size = 0
        nodes = 0
        for value in values:
            decoded = thaw_value(value)
            encoded = json.dumps(decoded, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
            pending = [decoded]
            count = 0
            while pending:
                item = pending.pop()
                count += 1
                if type(item) is dict:
                    pending.extend(item.values())
                elif type(item) is list:
                    pending.extend(item)
            if (size + len(encoded) > _PAGE_BYTES or nodes + count > _PAGE_NODES) and page:
                break
            page.append(value)
            size += len(encoded)
            nodes += count
        return tuple(page)

    def value(
        self,
        value_id: str,
        *,
        offset: int = 0,
        limit: int = 32_768,
        expected_revision: int | None = None,
        content_digest: str | None = None,
    ) -> dict[str, object]:
        """Read complete canonical JSON bytes through bounded base64 chunks."""
        if type(value_id) is not str or not value_id:
            raise MissionControlError("INVALID_PAGE", "value_id must be a non-empty string")
        if expected_revision is not None and (type(expected_revision) is not int or expected_revision < 0):
            raise MissionControlError("INVALID_PAGE", "expected_revision must be a non-negative integer")
        if expected_revision is not None and expected_revision != self._revision:
            raise MissionControlError("SNAPSHOT_CHANGED", "execution revision changed; refresh the value reference")
        if type(offset) is not int or offset < 0 or type(limit) is not int or not 1 <= limit <= 32_768:
            raise MissionControlError("INVALID_PAGE", "value pages require offset >= 0 and limit from 1 to 32768")
        raw = self._values.get(value_id, self._query_values.get(value_id))
        if raw is None:
            raise MissionControlError("VALUE_NOT_FOUND", "the value is not retained by this execution")
        digest = hashlib.sha256(raw).hexdigest()
        if content_digest is not None and content_digest != digest:
            raise MissionControlError("VALUE_CHANGED", "value content changed; restart reading from the new reference")
        if offset > len(raw):
            raise MissionControlError("INVALID_PAGE", "value offset exceeds its total byte size")
        chunk = raw[offset : offset + limit]
        return {
            "value_id": value_id,
            "revision": self._revision,
            "sha256": digest,
            "encoding": "base64",
            "media_type": "application/json; charset=utf-8",
            "total_bytes": len(raw),
            "offset": offset,
            "next_offset": offset + len(chunk),
            "has_more": offset + len(chunk) < len(raw),
            "data": base64.b64encode(chunk).decode("ascii"),
        }

    def export_execution(self) -> dict[str, object]:
        """Detach the complete terminal record for an immutable local artifact.

        The retained event range is explicit because its ring may have evicted
        earlier transitions. Node and event references resolve against one unique
        values directory, so complete values are not copied into every record.
        """
        if self._state not in {"succeeded", "failed", "cancelled"} or self._tasks or self._active_leaves:
            raise MissionControlError("EXECUTION_NOT_SETTLED", "only a terminal, drained execution can be exported")
        resources = self._resources.snapshot()
        if resources["held"] or resources["waiting"]:
            raise MissionControlError("EXECUTION_NOT_SETTLED", "resource reservations have not drained")

        first = self._revision + 1 if not self._events else cast(int, self._events[0]["sequence"])
        return cast(
            dict[str, object],
            thaw_value(
                {
                    "schema": "mission-execution/1",
                    "identity": self.identity.to_dict(),
                    "blueprint_digest": self.blueprint.digest,
                    "state": self._state,
                    "generation": self._evidence_generation,
                    "inputs": self._inputs_ref,
                    "revision": self._revision,
                    "result": self._result_ref,
                    "evaluation": self._evaluation_ref,
                    "nodes": tuple(self._records.values()),
                    "values": {value_id: json.loads(raw) for value_id, raw in self._values.items()},
                    "events": {
                        "first_sequence": first,
                        "last_sequence": self._revision,
                        "complete": first <= 1,
                        "records": tuple(self._events),
                    },
                    "resources": resources,
                }
            ),
        )

    def _store_value(self, value_id: str, value: object, *, maximum: int = _VALUE_BYTES) -> dict[str, object]:
        raw = self._portable_bytes(value)
        size = len(raw)
        digest = hashlib.sha256(raw).hexdigest()
        value_id = f"{value_id}/{digest}"
        previous = len(self._values.get(value_id, b""))
        if size > maximum or self._output_bytes - previous + size > _TOTAL_VALUE_BYTES:
            raise BlueprintExecutionError("OUTPUT_BUDGET", "retained results exceed the execution output budget")
        self._values[value_id] = raw
        self._output_bytes += size - previous
        return self._value_reference(value_id, raw)

    def _store_query_value(self, value_id: str, value: object) -> dict[str, object]:
        try:
            raw = self._portable_bytes(value)
        except BlueprintExecutionError:
            raise MissionControlError("QUERY_VALUE_BUDGET", "query metadata exceeds its structural budget") from None
        value_id = f"{value_id}/{hashlib.sha256(raw).hexdigest()}"
        if len(raw) > _QUERY_VALUE_BYTES // 2:
            raise MissionControlError("QUERY_VALUE_BUDGET", "query metadata exceeds its independent value budget")
        if value_id in self._query_values:
            self._query_values.move_to_end(value_id)
        else:
            while self._query_values and self._query_bytes + len(raw) > _QUERY_VALUE_BYTES:
                _, old = self._query_values.popitem(last=False)
                self._query_bytes -= len(old)
            self._query_values[value_id] = raw
            self._query_bytes += len(raw)
        return self._value_reference(value_id, raw)

    @staticmethod
    def _value_reference(value_id: str, raw: bytes) -> dict[str, object]:
        size = len(raw)
        inline = size <= _INLINE_BYTES
        decoded = json.loads(raw) if inline else None
        pending = [(decoded, 0)] if inline else []
        count = 0
        while pending and inline:
            item, depth = pending.pop()
            count += 1
            if depth > 8 or count > 128:
                inline = False
            elif type(item) is dict:
                pending.extend((child, depth + 1) for child in item.values())
            elif type(item) is list:
                pending.extend((child, depth + 1) for child in item)
        result: dict[str, object] = {
            "representation": "inline" if inline else "reference",
            "value_id": value_id,
            "byte_size": size,
            "sha256": hashlib.sha256(raw).hexdigest(),
        }
        if inline:
            result["value"] = decoded
        return result

    @staticmethod
    def _portable_bytes(value: object) -> bytes:
        pending: list[tuple[object, int]] = [(value, 0)]
        count = 0
        while pending:
            item, depth = pending.pop()
            count += 1
            if depth > 64 or count > 100_000:
                raise BlueprintExecutionError("OUTPUT_BUDGET", "runtime value exceeds structural budgets")
            if isinstance(item, Mapping):
                if any(type(key) is not str for key in item):
                    raise BlueprintExecutionError("OUTPUT_INVALID", "runtime mapping keys must be strings")
                pending.extend((child, depth + 1) for child in item.values())
            elif isinstance(item, (list, tuple)):
                pending.extend((child, depth + 1) for child in item)
            elif item is not None and type(item) not in {str, int, float, bool}:
                raise BlueprintExecutionError("OUTPUT_INVALID", "runtime values must be portable JSON")
        try:
            return json.dumps(
                thaw_value(value), sort_keys=True, allow_nan=False, ensure_ascii=False, separators=(",", ":")
            ).encode("utf-8")
        except (TypeError, ValueError, OverflowError, UnicodeError) as error:
            raise BlueprintExecutionError("OUTPUT_INVALID", "runtime value is not portable JSON") from error

    def command_status(self, command_id: str) -> dict[str, object]:
        if command_id not in self._commands:
            raise MissionControlError("COMMAND_NOT_FOUND", "command was not accepted by this execution")
        return dict(self._commands[command_id][1])

    async def command(
        self, command_id: str, expected_revision: int, kind: str, args: dict[str, object]
    ) -> dict[str, object]:
        if type(command_id) is not str or not command_id or len(command_id) > 256:
            raise MissionControlError("INVALID_COMMAND", "command_id must be bounded non-empty text")
        if (
            type(expected_revision) is not int
            or expected_revision < 0
            or type(args) is not dict
            or type(kind) is not str
        ):
            raise MissionControlError("INVALID_COMMAND", "command revision and arguments are invalid")
        try:
            if len(self._portable_bytes(args)) > _PAGE_BYTES:
                raise MissionControlError("INVALID_COMMAND", "command arguments exceed the byte budget")
        except BlueprintExecutionError:
            raise MissionControlError("INVALID_COMMAND", "command arguments must be portable JSON") from None
        encoded = json.dumps({"kind": kind, "args": args}, sort_keys=True, allow_nan=False, separators=(",", ":"))
        digest = hashlib.sha256(encoded.encode()).hexdigest()
        previous = self._commands.get(command_id)
        if previous is not None:
            if previous[0] != digest:
                raise MissionControlError("COMMAND_CONFLICT", "command ID was already used for different arguments")
            return dict(previous[1])
        if len(self._commands) >= self._command_capacity:
            raise MissionControlError("COMMAND_BUDGET_EXHAUSTED", "command journal is full for this execution")
        if expected_revision != self._revision:
            raise MissionControlError(
                "REVISION_CONFLICT", "execution state changed; refresh before issuing a new command"
            )
        if self._state in {"succeeded", "failed", "cancelled"}:
            raise MissionControlError("EXECUTION_TERMINAL", "this execution no longer accepts scheduling commands")
        if self._fatal_error is not None:
            raise MissionControlError("EXECUTION_FATAL", "execution is draining after an unrecoverable failure")
        async with self._gate:
            # Recheck after acquiring the gate: another task may have published.
            if expected_revision != self._revision:
                raise MissionControlError("REVISION_CONFLICT", "execution changed while acquiring the command gate")
            if kind == "pause_dispatch" and not args:
                self._paused = True
                self._step_permits.clear()
                self._state = "paused" if self._active_leaves == 0 else "pausing"
            elif kind == "resume_dispatch" and not args:
                self._paused = False
                self._step_permits.clear()
                self._state = "running" if self._root_task is not None else "ready"
            elif kind == "step_node" and set(args) == {"invocation_id"}:
                invocation = str(args["invocation_id"])
                record = self._records.get(invocation)
                if (
                    not self._paused
                    or self._active_leaves
                    or self._step_permits
                    or record is None
                    or record["state"] != "ready"
                ):
                    raise MissionControlError(
                        "NODE_NOT_READY", "single-step requires a ready node and a paused idle dispatcher"
                    )
                self._step_permits.add(invocation)
            elif kind == "set_breakpoints" and set(args) == {"nodes"}:
                nodes = args["nodes"]
                if not isinstance(nodes, list) or any(type(item) is not str for item in nodes):
                    raise MissionControlError("INVALID_BREAKPOINT", "breakpoints must be node identifiers")
                if any(not self._has_node_key(self.blueprint, key) for key in nodes):
                    raise MissionControlError("INVALID_BREAKPOINT", "a breakpoint references an unknown node")
                self._breakpoints = set(nodes)
            elif kind == "cancel_scope" and set(args) <= {"invocation_id"}:
                selected_invocation = args.get("invocation_id")
                if selected_invocation is None:
                    if self._root_task is None:
                        self._state = "cancelled"
                        self._root_result = _outcome(
                            "cancelled", code="CANCELLED", message="Mission was cancelled before dispatch"
                        )
                        self._result_ref = self._store_value("execution/result", self._root_result.outputs)
                    else:
                        self._state = "cancelling"
                        self._root_task.cancel()
                else:
                    selected = self._tasks.get(str(selected_invocation))
                    if selected is None or selected.done():
                        raise MissionControlError("SCOPE_NOT_ACTIVE", "requested scope is not active")
                    if not selected.cancelling():
                        selected.cancel()
            else:
                raise MissionControlError("INVALID_COMMAND", "unknown command or invalid arguments")
            self._emit("command.accepted", command_id=command_id, command=kind, state=self._state)
            result: dict[str, object] = {
                "command_id": command_id,
                "status": "accepted",
                "revision": self._revision,
                "state": self._state,
            }
            self._commands[command_id] = (digest, result)
            self._gate.notify_all()
            return dict(result)

    @staticmethod
    def _has_node_key(graph: CompiledBlueprint, key: str) -> bool:
        parts = key.split("/")
        for name in parts[:-1]:
            called = {str(node.config["graph"]) for node in graph.nodes.values() if node.kind == "subgraph"}
            if name not in called:
                return False
            graph = graph.subgraphs[name]
        return parts[-1] in graph.nodes

    @staticmethod
    def _admit_inputs(graph: CompiledBlueprint, supplied: dict[str, object]) -> dict[str, object]:
        extra = set(supplied) - set(graph.inputs)
        if extra:
            raise BlueprintExecutionError("UNKNOWN_INPUT", f"unknown input {sorted(extra)[0]!r}")
        result: dict[str, object] = {}
        for name, spec in graph.inputs.items():
            if name not in supplied and "default" not in spec:
                raise BlueprintExecutionError("INPUT_REQUIRED", f"input {name!r} is required")
            value = supplied[name] if name in supplied else spec["default"]
            if len(BlueprintRuntime._portable_bytes(value)) > _VALUE_BYTES:
                raise BlueprintExecutionError("INPUT_BUDGET", f"input {name!r} exceeds the byte budget")
            if not _matches(value, str(spec["type"])):
                raise BlueprintExecutionError("INPUT_TYPE", f"input {name!r} does not match its declared type")
            result[name] = thaw_value(value)
        return result

    async def run(self) -> NodeOutcome:
        if self._root_task is None and self._state == "cancelled" and self._root_result is not None:
            self._root_task = cast(asyncio.Task[object], asyncio.current_task())
            return self._root_result
        if self._root_task is not None or self._state not in {"ready", "paused"}:
            raise BlueprintExecutionError("ALREADY_RUN", "BlueprintRuntime is single-use")
        self._root_task = cast(asyncio.Task[object], asyncio.current_task())
        self._deadline = asyncio.get_running_loop().time() + float(cast(float, self.blueprint.limits["timeout_s"]))
        self._state = "paused" if self._paused else "running"
        context = _Context(self._inputs, inputs_ref=self._inputs_ref)
        outcome = _outcome("failed", code="EXECUTION_ERROR", message="Mission execution did not finish")
        try:
            self._emit("execution.started", state=self._state)
            async with asyncio.timeout_at(self._deadline):
                outcome = await self._flow(self.blueprint, self.blueprint.entry, context, None, 0)
                if outcome.status == "succeeded" and self.blueprint.outputs:
                    exported = {name: _resolve(value, context) for name, value in self.blueprint.outputs.items()}
                    outcome = NodeOutcome("succeeded", {**outcome.outputs, **exported})
                if self.evaluation is not None:
                    report = await self.evaluation.report()
                    if report is None:
                        if self.require_evaluation_pass:
                            raise BlueprintExecutionError("EVALUATION_REQUIRED", "no final evaluation was configured")
                    else:
                        stamps = [report.evidence, *(metric.evidence for metric in report.metrics)]
                        for stamp in stamps:
                            if stamp is None:
                                continue
                            if stamp.run_id != self.identity.run_id:
                                raise BlueprintExecutionError(
                                    "EVIDENCE_IDENTITY", "final evaluation belongs to a different Mission"
                                )
                            self._check_generation(stamp.generation)
                        self._evaluation_report = report
                        self._evaluation_ref = self._store_value(
                            "execution/evaluation", self._evaluation_report.to_document(), maximum=_TOTAL_VALUE_BYTES
                        )
                        self._emit("evaluation.completed", report=self._evaluation_ref)
                        if (
                            self.require_evaluation_pass
                            and outcome.status == "succeeded"
                            and (report.validity != "valid" or report.passed is not True)
                        ):
                            outcome = _outcome(
                                "failed",
                                outcome.outputs,
                                code="EVALUATION_FAILED",
                                message="execution did not pass its final evaluation",
                            )
                elif self.require_evaluation_pass:
                    raise BlueprintExecutionError("EVALUATION_REQUIRED", "no evaluation service was configured")
        except TimeoutError:
            outcome = _outcome("failed", code="MISSION_TIMEOUT", message="Mission exceeded its end-to-end time budget")
        except asyncio.CancelledError:
            outcome = _outcome(
                "cancelled", code="CANCELLED", message="Mission was cancelled after draining child operations"
            )
        except BlueprintExecutionError as error:
            outcome = _outcome("failed", code=error.code, message=error.message)
        except EvaluationReadError as error:
            outcome = _outcome("failed", code=error.error.code, message=error.error.message)
        except Exception as error:
            outcome = _outcome("failed", code="EXECUTION_ERROR", message=f"execution raised {type(error).__name__}")
        finally:
            try:
                await self._drain_tasks(tuple(self._tasks.values()), cancel=True)
            except asyncio.CancelledError:
                outcome = _outcome("cancelled", code="CANCELLED", message="Mission cancellation drained its children")
            except Exception as error:
                outcome = _outcome("failed", code="CLEANUP_FAILED", message=f"cleanup raised {type(error).__name__}")
        if self._fatal_error is not None:
            outcome = _outcome("failed", code=self._fatal_error.code, message=self._fatal_error.message)
        try:
            self._result_ref = self._store_value("execution/result", outcome.outputs, maximum=_TOTAL_VALUE_BYTES)
        except BlueprintExecutionError as error:
            outcome = _outcome("failed", code=error.code, message=error.message)
            self._result_ref = {"representation": "inline", "value": outcome.outputs}
        self._root_result = outcome
        self._state = outcome.status
        self._emit("execution.completed", state=outcome.status, outputs=self._result_ref)
        return outcome

    async def _flow(
        self, graph: CompiledBlueprint, entry: str, context: _Context, parent: str | None, depth: int
    ) -> NodeOutcome:
        if graph.schema == "mission-blueprint/2":
            from fastsim_plugin_mission.blueprint.runtime_v2 import GraphExecution

            return await GraphExecution(self, graph, parent, depth).run(entry, context)
        current: str | None = entry
        outcome = _outcome("succeeded")
        while current is not None:
            node = graph.nodes[current]
            outcome = await self._invoke(graph, node, context, parent, depth)
            context.outputs[node.id] = outcome.outputs
            successor = "on_success" if outcome.status == "succeeded" else "on_failure"
            selected = node.config.get(successor) if outcome.status != "cancelled" else None
            current = None if selected is None else str(selected)
        return outcome

    async def _invoke(
        self, graph: CompiledBlueprint, node: BlueprintNode, context: _Context, parent: str | None, depth: int
    ) -> NodeOutcome:
        self._counter += 1
        if self._counter > int(cast(int, self.blueprint.limits["max_activations"])):
            raise BlueprintExecutionError("ACTIVATION_BUDGET", "Mission exceeded its activation budget")
        if depth > int(cast(int, self.blueprint.limits["max_depth"])):
            raise BlueprintExecutionError("DEPTH_BUDGET", "Mission exceeded its execution nesting budget")
        invocation = f"node-{self._counter:08d}"
        if context.inputs_ref is None:
            context.inputs_ref = self._store_value("inputs", context.inputs, maximum=_TOTAL_VALUE_BYTES)
        record: dict[str, object] = {
            "invocation_id": invocation,
            "parent_invocation_id": parent,
            "node_id": node.id,
            "node_key": "/".join((*context.graph_path, node.id)),
            "kind": node.kind,
            "state": "ready",
            "inputs": context.inputs_ref,
            "locals": self._store_value(f"node/{invocation}/locals", context.locals),
            "started_monotonic_s": time.monotonic(),
        }
        if context.domain is not None:
            record["domain_id"] = context.domain.id
        self._records[invocation] = record
        self._emit(
            "node.created", **{key: value for key, value in record.items() if key != "kind"}, node_kind=node.kind
        )
        task = asyncio.create_task(
            self._node(graph, node, context, record, depth), name=f"mission-blueprint:{invocation}"
        )
        self._tasks[invocation] = task
        try:
            return await asyncio.shield(task)
        except asyncio.CancelledError:
            parent_task = asyncio.current_task()
            if parent_task is not None and parent_task.cancelling():
                await self._drain_tasks((task,), cancel=True)
                if graph.schema == "mission-blueprint/2" and not task.cancelled():
                    settled = task.result()
                    if settled.status == "failed":
                        error = _mapping(settled.outputs["error"], "settlement error")
                        raise BlueprintExecutionError(
                            settled.error_code, str(error.get("message", "cleanup failed"))
                        ) from None
                raise
            return _outcome("cancelled", code="CANCELLED", message="scope was cancelled")
        finally:
            self._tasks.pop(invocation, None)

    async def _permission(self, record: dict[str, object], *, consume: bool) -> None:
        invocation = str(record["invocation_id"])
        async with self._gate:
            await self._gate.wait_for(lambda: not self._paused or invocation in self._step_permits)
            if consume:
                self._step_permits.discard(invocation)

    async def _node(
        self, graph: CompiledBlueprint, node: BlueprintNode, context: _Context, record: dict[str, object], depth: int
    ) -> NodeOutcome:
        invocation = str(record["invocation_id"])
        if record["node_key"] in self._breakpoints:
            self._paused = True
            self._state = "paused" if self._active_leaves == 0 else "pausing"
            self._emit("breakpoint.reached", invocation_id=invocation, state=self._state)
        timeout_s = float(cast(float, node.config.get("timeout_s", self.blueprint.limits["timeout_s"])))
        deadline = min(self._deadline, asyncio.get_running_loop().time() + timeout_s)
        try:
            async with asyncio.timeout_at(deadline):
                if graph.schema == "mission-blueprint/2":
                    from fastsim_plugin_mission.blueprint.runtime_v2 import execute_with_lifecycle

                    outcome = await execute_with_lifecycle(self, graph, node, context, record, depth, deadline)
                else:
                    outcome = await self._dispatch_node(graph, node, context, record, depth, deadline)
        except TimeoutError:
            outcome = _outcome("failed", code="NODE_TIMEOUT", message=f"node {node.id!r} exceeded its budget")
        except BlueprintExecutionError as error:
            if error.code in _FATAL_ERRORS:
                self._mark_fatal(error)
            outcome = _outcome("failed", code=error.code, message=error.message)
        except EvaluationReadError as error:
            if error.error.code in _FATAL_ERRORS:
                self._mark_fatal(BlueprintExecutionError(error.error.code, error.error.message))
            outcome = _outcome("failed", code=error.error.code, message=error.error.message)
        except asyncio.CancelledError:
            self._transition(record, "cancelled", finished_monotonic_s=time.monotonic())
            if context.domain is not None:
                context.domain.settle(node.id, _outcome("cancelled", code="CANCELLED", message="node cancelled"))
            raise
        except Exception as error:
            failure = BlueprintExecutionError("NODE_EXECUTION_ERROR", f"node execution raised {type(error).__name__}")
            self._mark_fatal(failure)
            outcome = _outcome("failed", code=failure.code, message=failure.message)
        try:
            output_ref = self._store_value(
                f"node/{invocation}/outputs",
                outcome.outputs,
                maximum=_VALUE_BYTES
                if node.kind in {"action", "motion", "coordinated_motion", "evaluate", "wait", "evaluation"}
                else _TOTAL_VALUE_BYTES,
            )
        except BlueprintExecutionError as error:
            self._mark_fatal(error)
            outcome = _outcome("failed", code=error.code, message=error.message)
            output_ref = {"representation": "inline", "value": outcome.outputs}
        self._transition(record, outcome.status, outputs=output_ref, finished_monotonic_s=time.monotonic())
        if context.domain is not None:
            context.domain.settle(node.id, outcome)
        return outcome

    async def _dispatch_node(
        self, graph: CompiledBlueprint, node: BlueprintNode, context: _Context,
        record: dict[str, object], depth: int, deadline: float,
    ) -> NodeOutcome:
        invocation = str(record["invocation_id"])
        await self._permission(record, consume=False)
        if node.kind in {"action", "motion", "coordinated_motion", "evaluate", "wait", "evaluation"}:
            config = self._materialize(node, context)
            arguments = self._store_value("arguments", config, maximum=_VALUE_BYTES)
            record["arguments"] = arguments
            self._emit("node.arguments", invocation_id=invocation, node_id=node.id, arguments=arguments)
            resources = (
                self.driver.resources(node, config)
                if node.kind in {"action", "motion", "coordinated_motion"}
                else ()
            )
            async with (
                self._resources.reserve(
                    invocation, resources, on_wait=lambda wait: self._resource_wait(record, wait)
                ),
                nullcontext()
                if graph.schema == "mission-blueprint/2" and node.kind in {"evaluate", "wait", "evaluation"}
                else self._parallel,
            ):
                resource_ref = self._store_value(f"node/{invocation}/resources", resources)
                self._transition(record, "ready", resources=resource_ref)
                await self._permission(record, consume=True)
                if context.domain is not None:
                    from fastsim_plugin_mission.blueprint.runtime_v2 import ensure_dispatchable

                    ensure_dispatchable(node, context.domain)
                self._active_leaves += 1
                self._transition(record, "running")
                try:
                    if node.kind == "evaluation":
                        from fastsim_plugin_mission.blueprint.runtime_v2 import evaluate_node

                        outcome = await evaluate_node(self, node, config, context, invocation, deadline)
                    else:
                        outcome = await self._leaf(
                            node, config, invocation, deadline, evaluation_pool=graph.schema == "mission-blueprint/2"
                        )
                finally:
                    self._active_leaves -= 1
                    if self._paused and self._active_leaves == 0:
                        self._state = "paused"
                        self._emit("dispatcher.paused")
        else:
            await self._permission(record, consume=True)
            if context.domain is not None:
                from fastsim_plugin_mission.blueprint.runtime_v2 import ensure_dispatchable

                ensure_dispatchable(node, context.domain)
            self._transition(record, "running")
            outcome = await self._container(graph, node, context, invocation, depth + 1)
        return outcome

    def _mark_fatal(self, error: BlueprintExecutionError) -> None:
        if self._fatal_error is None:
            self._fatal_error = error
            self._paused = True
            self._state = "cancelling"
            if self._root_task is not None:
                self._root_task.cancel()

    def _resource_wait(self, record: dict[str, object], wait: ResourceWait) -> None:
        invocation = str(record["invocation_id"])
        resources = self._store_value(f"node/{invocation}/resources", wait.resources)
        blockers = self._store_value(f"node/{invocation}/blockers", wait.blocked_by)
        self._transition(record, "waiting_resources", resources=resources, blocked_by=blockers)

    @staticmethod
    def _materialize(node: BlueprintNode, context: _Context) -> Mapping[str, object]:
        config = cast(dict[str, object], thaw_value(node.config))
        for binding in _sequence(config.get("bindings", ()), "bindings"):
            spec = _mapping(binding, "binding")
            value = _resolve(spec["value"], context)
            if not _matches(value, str(spec["type"])):
                raise BlueprintExecutionError("BINDING_TYPE", "resolved binding does not match its declared type")
            target: object = config["action"] if node.kind == "action" else config["motion"]
            path = _sequence(spec["path"], "binding path")
            for part in path[:-1]:
                if isinstance(target, dict):
                    target = target[str(part)]
                elif isinstance(target, list):
                    target = target[cast(int, part)]
                else:
                    raise BlueprintExecutionError("BINDING_PATH", "binding path is no longer valid")
            last = path[-1]
            if isinstance(target, dict):
                target[str(last)] = value
            elif isinstance(target, list):
                target[cast(int, last)] = value
            else:
                raise BlueprintExecutionError("BINDING_PATH", "binding target is not a container")
        return config

    async def _leaf(
        self, node: BlueprintNode, config: Mapping[str, object], invocation: str, deadline: float,
        *, evaluation_pool: bool = False,
    ) -> NodeOutcome:
        if node.kind in {"action", "motion", "coordinated_motion"}:
            try:
                physical_result = await self.driver.execute(node, config, invocation)
                if not isinstance(physical_result, Mapping):
                    raise BlueprintExecutionError("OUTPUT_INVALID", "physical adapter results must be mappings")
                self._portable_bytes(physical_result)
            except BlueprintExecutionError as error:
                if error.code in _FATAL_ERRORS:
                    self._mark_fatal(error)
                raise
            except asyncio.CancelledError:
                raise
            except Exception as error:
                failure = BlueprintExecutionError("ADAPTER_ERROR", f"physical adapter raised {type(error).__name__}")
                self._mark_fatal(failure)
                raise failure from error
            return _outcome("succeeded", thaw_value(physical_result))
        if self.evaluation is None:
            raise BlueprintExecutionError("EVALUATION_UNAVAILABLE", "metric node requires the Mission evaluator")
        metric_id = str(config["metric_id"])
        stable_required = int(cast(int, config.get("stable_ticks", 1)))
        stable = 0
        previous: EvidenceStamp | None = None
        while True:
            async with self._evaluation_parallel if evaluation_pool else nullcontext():
                result = await self.evaluation.evaluate(metric_id)
            if result.validity != "valid":
                evaluation_error = result.error
                raise BlueprintExecutionError(
                    "EVALUATION_UNAVAILABLE" if evaluation_error is None else evaluation_error.code,
                    "metric has no valid evidence" if evaluation_error is None else evaluation_error.message,
                )
            if result.evidence is None or result.evidence.run_id != self.identity.run_id:
                raise BlueprintExecutionError("EVIDENCE_IDENTITY", "metric evidence belongs to a different Mission")
            self._check_generation(result.evidence.generation)
            if node.kind == "evaluate":
                document = result.to_document()
                return NodeOutcome("succeeded", {**document, "status": "succeeded", "error": {}, "result": document})
            if result.evidence is None or result.passed is None:
                raise BlueprintExecutionError(
                    "PREDICATE_UNAVAILABLE", "wait metric requires evidence and an explicit pass criterion"
                )
            evidence = result.evidence
            if previous is not None and (
                evidence.run_id != previous.run_id
                or evidence.generation != previous.generation
                or evidence.sim_tick <= previous.sim_tick
                or evidence.sequence <= previous.sequence
            ):
                raise BlueprintExecutionError(
                    "WAIT_EVIDENCE_INVALID", "wait requires newer evidence from the same execution generation"
                )
            consecutive = previous is None or evidence.sim_tick == previous.sim_tick + 1
            stable = (stable + 1 if consecutive else 1) if result.passed else 0
            if stable >= stable_required:
                document = result.to_document()
                return NodeOutcome("succeeded", {**document, "status": "succeeded", "error": {}, "result": document})
            previous = evidence
            await self.evaluation.next_evidence(evidence, max(0.0, deadline - asyncio.get_running_loop().time()))

    async def _container(
        self, graph: CompiledBlueprint, node: BlueprintNode, context: _Context, parent: str, depth: int
    ) -> NodeOutcome:
        config = node.config
        if node.kind == "join":
            if context.join_result is None:
                raise BlueprintExecutionError("JOIN_SCOPE", "join requires results from its owned fork")
            return context.join_result
        local = context.fork()
        if node.kind == "success":
            return _outcome("succeeded")
        if node.kind == "fail":
            return _outcome("failed", code=str(config["code"]), message=str(config.get("message", "explicit failure")))
        if node.kind == "sequence":
            results: list[object] = []
            for child in _sequence(config["children"], "children"):
                outcome = await self._flow(graph, str(child), local, parent, depth)
                results.append(outcome.outputs)
                if outcome.status != "succeeded":
                    context.outputs.update(local.outputs)
                    return outcome
            context.outputs.update(local.outputs)
            return _outcome("succeeded", {"children": results})
        if node.kind == "branch":
            condition = _resolve(config["condition"], context)
            if type(condition) is not bool:
                raise BlueprintExecutionError("CONDITION_TYPE", "branch requires an explicit boolean result")
            selected = str(config["if_true" if condition else "if_false"])
            self._emit("branch.selected", invocation_id=parent, condition=condition, selected=selected)
            outcome = await self._flow(graph, selected, local, parent, depth)
            context.outputs.update(local.outputs)
            return outcome
        if node.kind == "parallel":
            outcome = await self._parallel_children(graph, node, local, parent, depth)
            context.outputs.update(local.outputs)
            return outcome
        if node.kind == "retry":
            attempts = int(cast(int, config["max_attempts"]))
            retry_on = frozenset(str(code) for code in _sequence(config["retry_on"], "retry_on"))
            for attempt in range(1, attempts + 1):
                attempt_context = context.fork()
                attempt_context.locals["attempt"] = attempt
                self._emit("retry.attempt", invocation_id=parent, attempt=attempt, max_attempts=attempts)
                outcome = await self._flow(graph, str(config["body"]), attempt_context, parent, depth)
                if outcome.status != "failed" or outcome.error_code not in retry_on or attempt == attempts:
                    return outcome
                if "recover" in config:
                    recovery_context = attempt_context.fork()
                    recovery_context.locals.update(error=outcome.outputs["error"], attempt=attempt)
                    recovery = await self._flow(graph, str(config["recover"]), recovery_context, parent, depth)
                    if recovery.status != "succeeded":
                        return recovery
            raise AssertionError("compiler admitted an empty retry budget")
        if node.kind == "loop":
            check_after = config.get("check", "before") == "after"
            iterations = int(cast(int, config["max_iterations"]))
            for iteration in range(iterations):
                local = context.fork()
                local.locals["index"] = iteration
                if not check_after:
                    condition = _resolve(config["condition"], local)
                    if type(condition) is not bool:
                        raise BlueprintExecutionError("CONDITION_TYPE", "loop requires an explicit boolean condition")
                    if not condition:
                        return _outcome("succeeded", {"iterations": iteration})
                outcome = await self._flow(graph, str(config["body"]), local, parent, depth)
                if outcome.status != "succeeded":
                    return outcome
                if check_after:
                    condition = _resolve(config["condition"], local)
                    if type(condition) is not bool:
                        raise BlueprintExecutionError("CONDITION_TYPE", "loop requires an explicit boolean condition")
                    if not condition:
                        return _outcome("succeeded", {"iterations": iteration + 1})
            raise BlueprintExecutionError("LOOP_BUDGET", "loop condition did not stop within max_iterations")
        if node.kind == "foreach":
            items = _sequence(_resolve(config["items"], context), "foreach items")
            if len(items) > int(cast(int, config["max_items"])):
                raise BlueprintExecutionError("ITEM_BUDGET", "foreach input exceeds max_items")
            results = []
            for index, item in enumerate(items):
                if not _matches(item, str(config["item_type"])):
                    raise BlueprintExecutionError("ITEM_TYPE", "foreach item does not match its declared type")
                iteration_context = context.fork()
                iteration_context.locals.update(item=item, index=index)
                outcome = await self._flow(graph, str(config["body"]), iteration_context, parent, depth)
                results.append(outcome.outputs)
                if outcome.status != "succeeded":
                    return outcome
            return _outcome("succeeded", {"iterations": len(items), "items": results})
        if node.kind == "subgraph":
            name = str(config["graph"])
            child = graph.subgraphs[name]
            supplied = _mapping(_resolve(config.get("inputs", {}), context), "subgraph inputs")
            child_context = _Context(self._admit_inputs(child, dict(supplied)), graph_path=(*context.graph_path, name))
            outcome = await self._flow(child, child.entry, child_context, parent, depth)
            if outcome.status != "succeeded":
                return outcome
            outputs = {name: _resolve(value, child_context) for name, value in child.outputs.items()}
            return NodeOutcome("succeeded", {"status": "succeeded", "error": {}, "result": outputs, **outputs})
        raise BlueprintExecutionError("NODE_UNSUPPORTED", f"node kind {node.kind!r} has no runtime implementation")

    async def _parallel_children(
        self, graph: CompiledBlueprint, node: BlueprintNode, context: _Context, parent: str, depth: int
    ) -> NodeOutcome:
        branches = tuple(str(child) for child in _sequence(node.config["branches"], "branches"))
        branch_contexts = [context.fork() for _ in branches]

        async def branch_flow(index: int, child: str) -> NodeOutcome:
            try:
                return await self._flow(graph, child, branch_contexts[index], parent, depth)
            except BlueprintExecutionError as error:
                if error.code in _FATAL_ERRORS:
                    self._mark_fatal(error)
                return _outcome("failed", code=error.code, message=error.message)

        tasks = [asyncio.create_task(branch_flow(index, child)) for index, child in enumerate(branches)]
        results: dict[int, NodeOutcome] = {}
        pending = set(tasks)
        join = str(node.config["join"])
        chosen: NodeOutcome | None = None
        try:
            while pending:
                done, pending = await asyncio.wait(pending, return_when=asyncio.FIRST_COMPLETED)
                for task in sorted(done, key=tasks.index):
                    index = tasks.index(task)
                    result = task.result()
                    results[index] = result
                    if join == "all" and result.status != "succeeded" and chosen is None:
                        chosen = result
                    if join == "any_success" and result.status == "succeeded" and chosen is None:
                        chosen = result
                if chosen is not None:
                    await self._drain_tasks(tuple(pending), cancel=True)
                    pending.clear()
        finally:
            await self._drain_tasks(tuple(tasks), cancel=True)
        for index, task in enumerate(tasks):
            if index in results:
                continue
            results[index] = (
                _outcome("cancelled", code="CANCELLED", message="parallel scope settled")
                if task.cancelled()
                else task.result()
            )
        summary = {branches[index]: result.outputs for index, result in sorted(results.items())}
        if join in {"all", "all_settled"}:
            for branch_context in branch_contexts:
                context.outputs.update(branch_context.outputs)
        elif chosen is not None and chosen.status == "succeeded":
            winner = next(index for index, result in results.items() if result is chosen)
            context.outputs.update(branch_contexts[winner].outputs)
        if join == "all_settled":
            return _outcome("succeeded", {"branches": summary})
        if chosen is not None:
            return NodeOutcome(chosen.status, {**chosen.outputs, "result": {"branches": summary}})
        failed = next((result for _, result in sorted(results.items()) if result.status != "succeeded"), None)
        if failed is not None:
            return NodeOutcome(failed.status, {**failed.outputs, "result": {"branches": summary}})
        return _outcome("succeeded", {"branches": summary})

    @staticmethod
    async def _drain_tasks(tasks: tuple[asyncio.Task[NodeOutcome], ...], *, cancel: bool) -> None:
        current = asyncio.current_task()
        selected = tuple(task for task in tasks if task is not current)
        if cancel:
            for task in selected:
                if not task.done() and not task.cancelling():
                    task.cancel()
        if selected:
            settled = asyncio.gather(*selected, return_exceptions=True)
            cancellation: asyncio.CancelledError | None = None
            while not settled.done():
                try:
                    await asyncio.shield(settled)
                except asyncio.CancelledError as error:
                    cancellation = error
            results = settled.result()
            for result in results:
                if isinstance(result, BaseException) and not isinstance(result, asyncio.CancelledError):
                    raise result
            if cancellation is not None:
                raise cancellation


__all__ = ("BlueprintExecutionError", "BlueprintRuntime", "EvaluationPort", "ExecutionDriver", "NodeOutcome")
