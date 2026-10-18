"""Scheduling derived routes, owned forks, and evaluation lifecycles."""

from __future__ import annotations

import asyncio
from collections.abc import Callable, Mapping
from contextlib import suppress
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, TypeVar, cast

from fastsim_plugin_mission.blueprint.model import BlueprintNode, CompiledBlueprint
from fastsim_plugin_mission.blueprint.runtime import (
    BlueprintExecutionError,
    BlueprintRuntime,
    NodeOutcome,
    _Context,
    _mapping,
    _outcome,
    _sequence,
)
from fastsim_plugin_mission.evaluation.models import EvidenceStamp, MetricResult

if TYPE_CHECKING:
    from fastsim_plugin_mission.blueprint.model import BlueprintEdge, BlueprintJoin

_T = TypeVar("_T")


@dataclass(slots=True)
class _Lifecycle:
    ready: asyncio.Event = field(default_factory=asyncio.Event)
    settled: asyncio.Event = field(default_factory=asyncio.Event)
    outcome: NodeOutcome | None = None
    sample: MetricResult | None = None
    stable: int = 0


class _Selection:
    """Claim once, then fence the winner until all other candidates have drained."""

    def __init__(self, entries: Mapping[str, str], notify: Callable[[str], None]) -> None:
        self.slots = {node: slot for slot, node in entries.items()}
        self.notify = notify
        self.winner: str | None = None
        self.released = asyncio.Event()

    async def claim(self, node_id: str) -> None:
        if node_id not in self.slots:
            return
        slot = self.slots[node_id]
        if self.winner is None:
            self.winner = slot
            self.notify(slot)
        if self.winner != slot:
            raise asyncio.CancelledError
        await self.released.wait()


class FlowDomain:
    """One flow/fork activation; never shared between retries or subgraph calls."""

    def __init__(self, runtime: BlueprintRuntime, facts: dict[str, _Lifecycle] | None = None) -> None:
        runtime._domain_counter += 1
        self.id = f"flow-{runtime._domain_counter:08d}"
        self.runtime = runtime
        self.nodes: dict[str, _Lifecycle] = {}
        self.facts = {} if facts is None else facts
        self.selection: _Selection | None = None

    async def select(self, node_id: str) -> None:
        if self.selection is not None:
            await self.selection.claim(node_id)

    async def after(self, node_id: str) -> None:
        state = self.facts.setdefault(node_id, _Lifecycle())
        await state.settled.wait()
        if state.outcome is None or state.outcome.status != "succeeded":
            raise BlueprintExecutionError("AFTER_DEPENDENCY_FAILED", f"node {node_id!r} did not succeed")

    def node(self, node_id: str) -> _Lifecycle:
        return self.nodes.setdefault(node_id, _Lifecycle())

    def settle(self, node_id: str, outcome: NodeOutcome) -> None:
        state = self.node(node_id)
        if state.settled.is_set():
            raise BlueprintExecutionError("LIFECYCLE_SCOPE", "node settled twice in one activation domain")
        state.outcome = outcome
        state.settled.set()
        fact = self.facts.setdefault(node_id, _Lifecycle())
        fact.outcome = outcome
        fact.settled.set()
        self.runtime._emit("node.settled", domain_id=self.id, node_id=node_id, status=outcome.status)

    def ready(self, node_id: str) -> None:
        state = self.node(node_id)
        if not state.ready.is_set() and not state.settled.is_set():
            state.ready.set()
            self.runtime._emit("evaluation.ready", domain_id=self.id, node_id=node_id)


@dataclass(slots=True)
class _BranchResult:
    outcome: NodeOutcome
    arrived: bool = False


class GraphExecution:
    """Walk edges inside compiler-proven branch regions and drain every owned fork."""

    def __init__(self, runtime: BlueprintRuntime, graph: CompiledBlueprint, parent: str | None, depth: int) -> None:
        self.runtime = runtime
        self.graph = graph
        self.parent = parent
        self.depth = depth
        indexed: dict[tuple[str, str], list[BlueprintEdge]] = {
            (node.id, port): [] for node in graph.nodes.values() for port in node.control_ports
        }
        for edge in graph.edges:
            indexed[(edge.from_node, edge.from_port)].append(edge)
        self.edges = {key: tuple(values) for key, values in indexed.items()}
        self.joins = {(join.fork_node, join.fork_port): join for join in graph.joins.values()}

    async def run(self, entry: str, context: _Context) -> NodeOutcome:
        domain = FlowDomain(self.runtime)
        result = await self._walk(entry, context, domain)
        return result.outcome

    async def _walk(
        self, entry: str, context: _Context, domain: FlowDomain,
        stop_join: str | None = None, input_slot: str | None = None, depth: int | None = None,
        initial_outcome: NodeOutcome | None = None, initial_port: str | None = None,
    ) -> _BranchResult:
        depth = self.depth if depth is None else depth
        current = entry
        while True:
            if self.runtime._fatal_error is not None:
                raise self.runtime._fatal_error
            context.domain = domain
            node = self.graph.nodes[current]
            if node.kind == "join":
                raise BlueprintExecutionError("JOIN_SCOPE", "join cannot execute without its fork's branch results")
            generation = self.runtime._evidence_generation
            if initial_outcome is None:
                outcome = await self.runtime._invoke(self.graph, node, context, self.parent, depth)
            else:
                outcome, initial_outcome = initial_outcome, None
            context.outputs[current] = outcome.outputs
            selection = domain.selection
            if (selection is not None and current in selection.slots
                    and selection.winner != selection.slots[current]):
                # Failure before the entry's feedback closes this candidate;
                # it cannot run a recovery continuation without having been selected.
                return _BranchResult(outcome)
            if generation is not None and self.runtime._evidence_generation != generation:
                domain = FlowDomain(self.runtime)
                restored = _Lifecycle(outcome=outcome)
                restored.settled.set()
                domain.facts[current] = restored
            if self.runtime._fatal_error is not None:
                raise self.runtime._fatal_error
            if outcome.status == "cancelled":
                return _BranchResult(outcome)
            while True:
                ports = (initial_port,) if initial_port is not None else outcome.ports
                initial_port = None
                if len(ports) > 1:
                    return await self._dispatch_ports(current, ports, outcome, context, domain, depth)
                port = ports[0] if ports else "success" if outcome.status == "succeeded" else "failure"
                if port not in self.graph.nodes[current].control_ports:
                    raise BlueprintExecutionError("CONTROL_PORT_INVALID", "node activated an undeclared outlet")
                edges = self.edges[(current, port)]
                self.runtime._emit(
                    "edges.selected", domain_id=domain.id, node_id=current, port=port,
                    edges=self.runtime._store_value(f"flow/{domain.id}/edges", [edge.id for edge in edges]),
                )
                if not edges:
                    return _BranchResult(outcome)
                if len(edges) == 1:
                    edge = edges[0]
                    if edge.to_node == stop_join:
                        if edge.to_input != input_slot:
                            raise BlueprintExecutionError("JOIN_SCOPE", "branch arrived at another input slot")
                        return _BranchResult(outcome, True)
                    if edge.id in self.graph.back_edges:
                        members = self.graph.back_edges[edge.id]
                        for member in members:
                            context.outputs.pop(member, None)
                            domain.facts.pop(member, None)
                        previous = domain.id
                        domain = FlowDomain(self.runtime, domain.facts)
                        self.runtime._emit("cycle.reentered", from_domain_id=previous, domain_id=domain.id,
                                           node_id=edge.to_node)
                    current = edge.to_node
                    break
                join = self.joins.get((current, port))
                fork_context = context.fork()
                result = await self._fork(tuple(edge.to_node for edge in edges), fork_context, join, depth, outcome)
                context.outputs.update(fork_context.outputs)
                if join is None:
                    return _BranchResult(result)
                current = join.node_id
                context.domain = domain
                context.join_result = result
                try:
                    outcome = await self.runtime._invoke(
                        self.graph, self.graph.nodes[current], context, self.parent, depth,
                    )
                finally:
                    context.join_result = None
                context.outputs[current] = outcome.outputs
                if self.runtime._fatal_error is not None:
                    raise self.runtime._fatal_error
                if outcome.status == "cancelled":
                    return _BranchResult(outcome)

    async def _dispatch_ports(
        self, node_id: str, ports: tuple[str, ...], outcome: NodeOutcome,
        context: _Context, domain: FlowDomain, depth: int,
    ) -> _BranchResult:
        contexts = [context.fork() for _ in ports]
        tasks = tuple(asyncio.create_task(self._walk(
            node_id, child, domain, depth=depth + 1, initial_outcome=outcome, initial_port=port,
        )) for port, child in zip(ports, contexts, strict=True))
        pending = set(tasks)
        failed: _BranchResult | None = None
        try:
            while pending:
                done, pending = await asyncio.wait(pending, return_when=asyncio.FIRST_COMPLETED)
                for task in done:
                    result = task.result()
                    if result.outcome.status != "succeeded":
                        failed = result
                if failed is not None:
                    break
        finally:
            await _drain(tasks, cancel=True)
        for child in contexts:
            context.outputs.update(child.outputs)
        return failed or _BranchResult(_outcome("succeeded"))

    async def _fork(
        self, entries: tuple[str, ...], context: _Context, join: BlueprintJoin | None, depth: int,
        source_outcome: NodeOutcome,
    ) -> NodeOutcome:
        domain = FlowDomain(self.runtime, None if context.domain is None else context.domain.facts)
        slots = entries if join is None else join.inputs
        entries = entries if join is None else tuple(join.branches[slot] for slot in slots)
        branch_contexts = {slot: context.fork() for slot in slots}
        mode = "and" if join is None else join.mode
        self.runtime._emit(
            "fork.created", domain_id=domain.id, parent_invocation_id=self.parent,
            join=None if join is None else join.node_id, mode=mode,
            input_slots=self.runtime._store_value(f"flow/{domain.id}/input_slots", list(slots)),
        )
        completed: asyncio.Queue[tuple[str, asyncio.Task[_BranchResult] | None]] = asyncio.Queue()
        tasks: dict[str, asyncio.Task[_BranchResult]] = {}
        if mode == "choice":
            assert join is not None
            domain.selection = _Selection(
                join.branches,
                lambda slot: completed.put_nowait((slot, None)),
            )

        async def branch(slot: str, entry: str) -> _BranchResult:
            if join is not None and entry == join.node_id:
                return _BranchResult(source_outcome, True)
            return await self._walk(
                entry, branch_contexts[slot], domain, None if join is None else join.node_id, slot, depth + 1,
            )

        for slot, entry in zip(slots, entries, strict=True):
            task = asyncio.create_task(
                branch(slot, entry),
                name=f"mission-blueprint:{domain.id}:{slot}",
            )
            tasks[slot] = task
            def finished(value: asyncio.Task[_BranchResult], key: str = slot) -> None:
                completed.put_nowait((key, value))

            task.add_done_callback(finished)
        results: dict[str, NodeOutcome] = {}
        chosen: NodeOutcome | None = None
        winner: str | None = None
        try:
            while len(results) < len(tasks):
                slot, finished_task = await completed.get()
                if finished_task is None:
                    winner = slot
                    self.runtime._emit("choice.selected", domain_id=domain.id, winner=winner,
                                       node_id=entries[slots.index(slot)])
                    # An entry may have settled with an ordinary failure while its
                    # shielded invocation is still returning. Let that return finish:
                    # cancelling it would misclassify the business failure as cleanup.
                    closed = []
                    for key, entry in zip(slots, entries, strict=True):
                        entry_outcome = domain.node(entry).outcome
                        if key != winner and entry_outcome is not None and entry_outcome.status != "succeeded":
                            closed.append(tasks[key])
                    await _drain(tuple(closed), cancel=False)
                    await _drain(tuple(value for key, value in tasks.items()
                                       if key != winner and value not in closed), cancel=True)
                    if self.runtime._fatal_error is not None:
                        raise self.runtime._fatal_error
                    assert domain.selection is not None
                    domain.selection.released.set()
                    continue
                if finished_task.cancelled():
                    result = _outcome("cancelled", code="CANCELLED", message="branch was cancelled")
                else:
                    arrival = finished_task.result()
                    result = arrival.outcome
                    if join is not None and not arrival.arrived and result.status == "succeeded":
                        result = _outcome("failed", code="BRANCH_CLOSED", message="branch closed before its join")
                    if mode == "choice" and result.status == "succeeded" and slot != winner:
                        result = _outcome("failed", code="CHOICE_NOT_SELECTED",
                                          message="branch reached its join without successful feedback")
                results[slot] = result
                self.runtime._emit(
                    "fork.branch_settled", domain_id=domain.id, input=slot, status=result.status,
                    error_code=result.error_code if result.status != "succeeded" else "",
                )
                if mode == "or" and result.status == "succeeded":
                    chosen, winner = result, slot
                    break
                if mode == "choice" and slot == winner:
                    chosen = result
                    break
                if mode == "and" and result.status != "succeeded":
                    chosen = result
                    break
        finally:
            await _drain(tuple(tasks.values()), cancel=True)
        # Observe every terminal result, including cancellation cleanup failures.
        for slot, task in tasks.items():
            if slot in results:
                continue
            if task.cancelled():
                result = _outcome("cancelled", code="CANCELLED", message="fork decision cancelled this branch")
            else:
                result = task.result().outcome
            results[slot] = result
        if self.runtime._fatal_error is not None:
            raise self.runtime._fatal_error
        if mode in {"and", "all_settled"}:
            for branch_context in branch_contexts.values():
                context.outputs.update(branch_context.outputs)
        elif winner is not None:
            context.outputs.update(branch_contexts[winner].outputs)
        summary: dict[str, object] = {
            "domain_id": domain.id,
            "mode": mode,
            "winner": winner,
            "branches": {slot: results[slot].outputs for slot in slots},
        }
        if mode == "all_settled":
            chosen = _outcome("succeeded")
        if chosen is None:
            chosen = next(
                (results[slot] for slot in slots if results[slot].status != "succeeded"), _outcome("succeeded")
            )
        self.runtime._emit("fork.decided", domain_id=domain.id, mode=mode, winner=winner, status=chosen.status)
        return NodeOutcome(chosen.status, {**chosen.outputs, "result": summary, "winner": winner})


async def _drain(tasks: tuple[asyncio.Task[_T], ...], *, cancel: bool) -> None:
    """Keep ownership during repeated cancellation and surface settlement errors."""
    selected = tuple(task for task in tasks if task is not asyncio.current_task())
    if cancel:
        for task in selected:
            if not task.done() and not task.cancelling():
                task.cancel()
    if not selected:
        return
    settled = asyncio.gather(*selected, return_exceptions=True)
    cancellation: asyncio.CancelledError | None = None
    while not settled.done():
        try:
            await asyncio.shield(settled)
        except asyncio.CancelledError as error:
            cancellation = error
    for result in settled.result():
        if isinstance(result, BaseException) and not isinstance(result, asyncio.CancelledError):
            raise result
    if cancellation is not None:
        raise cancellation


async def _wait_ready(domain: FlowDomain, source: str) -> None:
    state = domain.node(source)
    ready = asyncio.create_task(state.ready.wait())
    settled = asyncio.create_task(state.settled.wait())
    try:
        await asyncio.wait((ready, settled), return_when=asyncio.FIRST_COMPLETED)
        if state.outcome is not None and state.outcome.status != "succeeded":
            raise BlueprintExecutionError("READY_DEPENDENCY_FAILED", f"node {source!r} failed during readiness")
        if state.ready.is_set() or (state.outcome is not None and state.outcome.status == "succeeded"):
            return
        raise BlueprintExecutionError("READY_DEPENDENCY_FAILED", f"node {source!r} ended before becoming ready")
    finally:
        await _drain((ready, settled), cancel=True)


class _LogicalDeadline(BlueprintExecutionError):
    def __init__(self) -> None:
        super().__init__("NODE_DEADLINE", "referenced node reached its logical completion")


def _at_boundary(node: BlueprintNode, domain: FlowDomain) -> NodeOutcome:
    state = domain.node(node.id)
    if node.kind == "evaluation" and node.config["mode"] == "maintain" and state.sample is not None:
        if state.stable >= int(cast(int, node.config.get("stable_ticks", 1))):
            return _metric_outcome(state.sample, True)
        return _outcome("failed", code="EVALUATION_STABILITY", message="stable evidence window was not completed")
    error = _LogicalDeadline()
    return _outcome("failed", code=error.code, message=error.message)


def ensure_dispatchable(node: BlueprintNode, domain: FlowDomain) -> None:
    """Recheck lifecycle fences after dispatch/resource queues and before work."""
    stop_config = node.config.get("stop_when")
    if stop_config is not None and domain.node(str(_mapping(stop_config, "stop_when")["node"])).settled.is_set():
        raise _LogicalDeadline()
    for source in _sequence(node.config.get("ready_after", ()), "ready_after"):
        state = domain.node(str(source))
        if state.outcome is not None and state.outcome.status != "succeeded":
            raise BlueprintExecutionError("READY_DEPENDENCY_FAILED", f"node {source!r} failed before dispatch")


async def execute_with_lifecycle(
    runtime: BlueprintRuntime, graph: CompiledBlueprint, node: BlueprintNode, context: _Context,
    record: dict[str, object], depth: int, deadline: float,
) -> NodeOutcome:
    if context.domain is None:
        raise BlueprintExecutionError("LIFECYCLE_SCOPE", "v2 node requires its activation domain")
    domain = context.domain
    stop_config = node.config.get("stop_when")
    stop: asyncio.Task[bool] | None = None
    stop_state: _Lifecycle | None = None
    if stop_config is not None:
        relation = _mapping(stop_config, "stop_when")
        if relation.get("boundary") != "logical_completion":
            raise BlueprintExecutionError("CAPABILITY_UNAVAILABLE", "strict physical boundaries are unavailable")
        stop_state = domain.node(str(relation["node"]))
        stop = asyncio.create_task(stop_state.settled.wait())

    async def dispatch() -> NodeOutcome:
        prerequisites = tuple(asyncio.create_task(domain.after(str(source)))
                              for source in _sequence(node.config.get("after", ()), "after"))
        try:
            await asyncio.gather(*prerequisites)
        finally:
            await _drain(prerequisites, cancel=True)
        for source in _sequence(node.config.get("ready_after", ()), "ready_after"):
            await _wait_ready(domain, str(source))
        ensure_dispatchable(node, domain)
        outcome = await runtime._dispatch_node(graph, node, context, record, depth, deadline)
        if stop_state is not None and stop_state.settled.is_set():
            raise _LogicalDeadline()
        if outcome.status == "succeeded" and node.config.get("feedback") is True:
            await domain.select(node.id)
        return outcome

    operation = asyncio.create_task(dispatch())
    try:
        if stop is None:
            outcome = await operation
            if operation.cancelling():
                raise asyncio.CancelledError
            return outcome
        await asyncio.wait((operation, stop), return_when=asyncio.FIRST_COMPLETED)
        # Accepted node completion is ordered against the source's settled flag.
        # The flag represents a logical scheduler boundary, never a physical tick.
        if operation.done():
            try:
                return operation.result()
            except _LogicalDeadline:
                return _at_boundary(node, domain)
        # A read already in flight may return during cancellation. Its fenced
        # late sample cannot replace the evidence accepted before the boundary.
        with suppress(_LogicalDeadline):
            await _drain((operation,), cancel=True)
        return _at_boundary(node, domain)
    finally:
        if stop is not None:
            await _drain((stop,), cancel=True)
        if not operation.done():
            await _drain((operation,), cancel=True)


def _metric_outcome(result: MetricResult, passed: bool) -> NodeOutcome:
    document = result.to_document()
    status = "succeeded" if passed else "failed"
    error = {} if passed else {"code": "EVALUATION_FAILED", "message": "evaluation criterion was not satisfied"}
    return NodeOutcome(status, {**document, "status": status, "error": error, "result": document})


async def evaluate_node(
    runtime: BlueprintRuntime, node: BlueprintNode, config: Mapping[str, object], context: _Context,
    invocation: str, deadline: float,
) -> NodeOutcome:
    if runtime.evaluation is None:
        raise BlueprintExecutionError("EVALUATION_UNAVAILABLE", "evaluation node requires the Mission evaluator")
    if context.domain is None:
        raise BlueprintExecutionError("LIFECYCLE_SCOPE", "evaluation requires its activation domain")
    domain = context.domain
    mode = str(config["mode"])
    if mode == "measure":
        return await runtime._leaf(node, config, invocation, deadline, evaluation_pool=True)
    stable_required = int(cast(int, config.get("stable_ticks", 1)))
    stable = 0
    previous: EvidenceStamp | None = None
    stop_config = config.get("stop_when")
    stop_state = None if stop_config is None else domain.node(str(_mapping(stop_config, "stop_when")["node"]))
    while True:
        async with runtime._evaluation_parallel:
            result = await runtime.evaluation.evaluate(str(config["metric_id"]))
        if stop_state is not None and stop_state.settled.is_set():
            raise _LogicalDeadline()
        if result.validity != "valid":
            if mode == "await" and result.error is not None and result.error.code in {
                "EVIDENCE_STALE", "STATE_UNAVAILABLE",
            }:
                # A transient read cannot satisfy the predicate, but it also
                # must not kill a waiting stage while physics publishes again.
                # The enclosing node deadline still bounds this retry.
                remaining = deadline - asyncio.get_running_loop().time()
                if remaining <= 0:
                    raise TimeoutError("evaluation evidence deadline expired")
                await asyncio.sleep(min(0.05, remaining))
                continue
            raise BlueprintExecutionError(
                "EVALUATION_UNAVAILABLE" if result.error is None else result.error.code,
                "metric has no valid evidence" if result.error is None else result.error.message,
            )
        evidence = result.evidence
        if evidence is None or evidence.run_id != runtime.identity.run_id:
            raise BlueprintExecutionError("EVIDENCE_IDENTITY", "metric belongs to a different Mission")
        runtime._check_generation(evidence.generation)
        if result.passed is None:
            raise BlueprintExecutionError("PREDICATE_UNAVAILABLE", "evaluation control requires an explicit criterion")
        if previous is not None and (
            evidence.generation != previous.generation
            or evidence.sim_tick <= previous.sim_tick
            or evidence.sequence <= previous.sequence
        ):
            raise BlueprintExecutionError("WAIT_EVIDENCE_INVALID", "evaluation requires newer evidence")
        consecutive = previous is None or evidence.sim_tick == previous.sim_tick + 1
        if mode == "maintain" and not consecutive:
            raise BlueprintExecutionError("EVALUATION_COVERAGE_GAP", "maintain evidence skipped a simulation tick")
        domain.node(node.id).sample = result
        reference = runtime._store_value(f"node/{invocation}/sample", result.to_document())
        runtime._emit("evaluation.sample", invocation_id=invocation, node_id=node.id, sample=reference)
        stable = (stable + 1 if consecutive else 1) if result.passed else 0
        domain.node(node.id).stable = stable
        if mode == "check":
            return _metric_outcome(result, result.passed)
        if mode == "maintain" and not result.passed:
            return _metric_outcome(result, False)
        if mode == "await" and stable >= stable_required:
            return _metric_outcome(result, True)
        previous = evidence
        ready_called = False

        def ready() -> None:
            nonlocal ready_called
            ready_called = True
            domain.ready(node.id)

        await runtime.evaluation.next_evidence(
            evidence, max(0.0, deadline - asyncio.get_running_loop().time()), on_ready=ready,
        )
        if not ready_called:
            raise BlueprintExecutionError("EVIDENCE_READY_MISSING", "evaluator did not acknowledge its subscription")
