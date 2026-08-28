from __future__ import annotations

import asyncio
import os
import threading
from dataclasses import FrozenInstanceError, replace

import pytest
from fastsim.api import (
    ControlAxisDescriptor,
    ControlCommandSpaceDescriptor,
    ControlControllerExecutionDescriptor,
    ControlTargetDescriptor,
)
from fastsim.control import (
    ChunkExecutionPolicy,
    ChunkResult,
    ChunkStatus,
    ChunkTicket,
    ControlContext,
    ControlOperationTicket,
    ControlSessionState,
    TerminalPolicy,
    TrackResult,
    WorldDependencyStamp,
)
from fastsim.plan import FrozenDict, freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices
from fastsim.runtime import ObservationSnapshot, WorldStateSnapshot
from fastsim_control_producer import (
    BoundedExecutionOwner,
    CandidateFrame,
    ControlCandidate,
    ControlChunkBuilder,
    ControlProducerKernel,
    GenerationFence,
    HeartbeatSupervisor,
    ProducerCleanupError,
    ProducerKernelCleanupError,
    ProducerKernelOptions,
    ProducerLifecycle,
    ProducerState,
    TrackCandidate,
)


def _context(generation: int = 1, *, sequence: int = 1) -> ControlContext:
    world = WorldStateSnapshot(
        "run-1",
        generation,
        sequence - 1,
        float(sequence - 1) / 100.0,
        sequence,
        sequence,
        "fastsim-world-state/1",
        {},
    )
    observation = ObservationSnapshot(
        "run-1",
        generation,
        sequence - 1,
        float(sequence - 1) / 100.0,
        sequence,
        sequence,
        "fastsim-observation/1",
        {},
    )
    return ControlContext(
        "run-1",
        generation,
        world,
        observation,
        WorldDependencyStamp(generation, f"scene-{generation}", f"collision-{generation}"),
        (),
    )


def _target(*, alternative_units: bool = False) -> ControlTargetDescriptor:
    units = ("deg", "rad") if alternative_units else ("rad",)
    command = ControlCommandSpaceDescriptor(
        command_space_id="joint.position@1",
        controller_ids=("joint.passthrough@1",),
        axes=(ControlAxisDescriptor("joint1", units), ControlAxisDescriptor("joint2", units)),
        frame_requirement="forbidden",
        allowed_frames=None,
        default_frame=None,
        required_semantics={},
        unit_rule="uniform" if alternative_units else "exact",
        supports_linear=True,
    )
    return ControlTargetDescriptor(
        binding_role="robot",
        entity_id="robots.franka",
        resource_group="arm",
        controller_ids=("joint.passthrough@1",),
        controller_executions=(
            ControlControllerExecutionDescriptor(
                "joint.passthrough@1",
                (TerminalPolicy.HOLD.value,),
                False,
            ),
        ),
        command_space_ids=("joint.position@1",),
        command_spaces=(command,),
        max_command_rate_hz=100.0,
    )


class _TargetService:
    service_id = "fastsim.control.targets@1"

    def __init__(self, target: ControlTargetDescriptor) -> None:
        self._target = target

    @property
    def descriptors(self) -> tuple[ControlTargetDescriptor, ...]:
        return (self._target,)

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        if (binding_role, resource_group) != ("robot", "arm"):
            raise KeyError((binding_role, resource_group))
        return self._target


def _candidate(*, units: tuple[str, ...] | None = None) -> ControlCandidate:
    return ControlCandidate(
        candidate_id="candidate-1",
        basis=_context(),
        tracks=(
            TrackCandidate(
                track_id="arm",
                binding_role="robot",
                resource_group="arm",
                controller_id="joint.passthrough@1",
                command_space_id="joint.position@1",
                frames=(CandidateFrame(0.0, (0.1, -0.2), units),),
            ),
        ),
        producer="tests",
        producer_version="0.1.0",
        produced_at_monotonic_ns=123,
    )


def _different_resource_chunk(chunk, *, chunk_id: str = "candidate-2"):
    track = chunk.tracks[0]
    return replace(
        chunk,
        chunk_id=chunk_id,
        tracks=(
            replace(
                track,
                track_id="arm-second",
                resource=replace(track.resource, entity_id="robots.second"),
            ),
        ),
    )


def test_lifecycle_is_strict_and_idempotent_only_for_cleanup() -> None:
    lifecycle = ProducerLifecycle()
    assert lifecycle.snapshot.state is ProducerState.CREATED
    lifecycle.prepared()
    lifecycle.started()
    lifecycle.stopped()
    lifecycle.stopped()
    lifecycle.closed()
    lifecycle.closed()
    assert lifecycle.snapshot.state is ProducerState.CLOSED
    assert lifecycle.snapshot.transition_count == 4
    with pytest.raises(RuntimeError, match="cannot transition"):
        ProducerLifecycle().started()


def test_generation_fence_rejects_old_results_and_run_changes() -> None:
    fence = GenerationFence()
    first = fence.update(_context(1)).token
    assert fence.accepts(first)
    update = fence.update(_context(2, sequence=2))
    assert update.changed
    assert not fence.accepts(first)
    fence.require_current(update.token)
    with pytest.raises(RuntimeError, match="rollback"):
        fence.update(_context(1, sequence=3))


def test_generation_tokens_are_immutable() -> None:
    token = GenerationFence().update(_context()).token
    with pytest.raises(FrozenInstanceError):
        token.generation = 2  # type: ignore[misc]


def test_chunk_builder_is_deterministic_and_uses_descriptor_axes() -> None:
    builder = ControlChunkBuilder(_TargetService(_target()))
    candidate = _candidate()
    first = builder.build(candidate, session_id="session-1")
    second = builder.build(candidate, session_id="session-1")
    assert first == second
    assert first.tracks[0].frames[0].axes == ("joint1", "joint2")
    assert first.tracks[0].frames[0].units == ("rad", "rad")
    assert first.produced_at_monotonic_ns == 123
    assert first.observation == candidate.basis.observation_ref


def test_chunk_builder_requires_explicit_units_for_alternatives() -> None:
    builder = ControlChunkBuilder(_TargetService(_target(alternative_units=True)))
    with pytest.raises(ValueError, match="select units"):
        builder.build(_candidate(), session_id="session-1")
    chunk = builder.build(_candidate(units=("rad", "rad")), session_id="session-1")
    assert chunk.tracks[0].frames[0].units == ("rad", "rad")


def test_chunk_builder_rejects_ungranted_controller() -> None:
    candidate = _candidate()
    wrong = TrackCandidate(
        track_id="arm",
        binding_role="robot",
        resource_group="arm",
        controller_id="other.controller@1",
        command_space_id="joint.position@1",
        frames=candidate.tracks[0].frames,
    )
    candidate = ControlCandidate(
        candidate_id="candidate-2",
        basis=candidate.basis,
        tracks=(wrong,),
        producer="tests",
        producer_version="0.1.0",
        produced_at_monotonic_ns=124,
    )
    with pytest.raises(ValueError, match="not allowed"):
        ControlChunkBuilder(_TargetService(_target())).build(candidate, session_id="session-1")


def test_chunk_builder_rejects_unsupported_terminal_policy() -> None:
    source = _candidate()
    candidate = ControlCandidate(
        candidate_id="candidate-terminal",
        basis=source.basis,
        tracks=source.tracks,
        producer="tests",
        producer_version="0.1.0",
        produced_at_monotonic_ns=125,
        execution=ChunkExecutionPolicy(terminal=TerminalPolicy.ZERO),
    )
    with pytest.raises(ValueError, match="terminal policy"):
        ControlChunkBuilder(_TargetService(_target())).build(candidate, session_id="session-1")


def test_candidate_metadata_is_deeply_immutable() -> None:
    details = {"nested": {"request": "one"}}
    source = _candidate()
    candidate = ControlCandidate(
        candidate_id="candidate-immutable",
        basis=source.basis,
        tracks=source.tracks,
        producer="tests",
        producer_version="0.1.0",
        produced_at_monotonic_ns=126,
        details=details,
    )
    details["nested"]["request"] = "changed"
    assert candidate.details["nested"]["request"] == "one"
    with pytest.raises(TypeError):
        candidate.details["new"] = "value"  # type: ignore[index]


class _Ticket:
    def __init__(self, value: object = None) -> None:
        self.value = value

    async def async_result(self, timeout: float | None = None) -> object:
        del timeout
        return self.value


class _Submission:
    def __init__(self, result: ChunkResult | None = None) -> None:
        self.result = result

    async def wait_admitted_async(self, timeout: float | None = None) -> object:
        del timeout
        return object()

    async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
        del timeout
        assert self.result is not None
        return self.result


class _ProgressSubmission(_Submission):
    def __init__(self, execution: ChunkTicket) -> None:
        super().__init__()
        self.execution = execution


class _TimeoutSubmission(_Submission):
    async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
        del timeout
        raise TimeoutError("caller wait expired")


def _terminal_result(chunk, *, chunk_id: str | None = None, session_id: str | None = None) -> ChunkResult:
    return ChunkResult(
        chunk_id=chunk.chunk_id if chunk_id is None else chunk_id,
        session_id=chunk.session_id if session_id is None else session_id,
        status=ChunkStatus.CANCELLED,
        accepted_sequence=1,
        accepted_tick=0,
        started_tick=None,
        finished_tick=0,
        planned_frames=chunk.planned_frame_count,
        applied_batches=0,
        applied_frames=0,
        track_results=(TrackResult("arm", 1, 0, 0, None),),
        final_observation=None,
    )


class _Session:
    session_id = "session-1"
    run_id = "run-1"
    source_id = "source-1"

    def __init__(self) -> None:
        self.closed = False
        self.heartbeats = 0
        self.cancelled: list[str] = []
        self.submissions: list[object] = []

    @property
    def state(self) -> ControlSessionState:
        return ControlSessionState.CLOSED if self.closed else ControlSessionState.OPEN

    async def submit(self, chunk):
        result = _terminal_result(chunk)
        submission = _Submission(result)
        self.submissions.append(submission)
        return submission

    async def cancel(self, chunk_id: str, timeout: float | None = None):
        del timeout
        self.cancelled.append(chunk_id)
        return _Ticket(True)

    async def heartbeat(self, timeout: float | None = None):
        del timeout
        self.heartbeats += 1
        return _Ticket()

    async def observe(self, timeout: float | None = None):
        del timeout
        return _context()

    async def query(self, chunk_id: str, timeout: float | None = None):
        del chunk_id, timeout
        raise NotImplementedError

    async def close(self, timeout: float | None = None) -> None:
        del timeout
        self.closed = True


def test_execution_owner_is_single_flight_per_resource_and_cleans_up() -> None:
    async def scenario() -> None:
        session = _Session()
        owner = BoundedExecutionOwner(max_inflight=2)
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id="session-1")
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(RuntimeError, match="already owned"):
            await owner.submit(session, chunk, admission_timeout_s=0.1)
        result = await owner.wait_terminal(handle, timeout_s=0.1)
        assert result.status is ChunkStatus.CANCELLED
        assert owner.handles == ()

    asyncio.run(scenario())


def test_execution_owner_waits_on_core_applied_frame_event() -> None:
    class ProgressSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.execution: ChunkTicket | None = None

        async def submit(self, chunk):
            execution = ChunkTicket(
                chunk_id=chunk.chunk_id,
                session_id=chunk.session_id,
                generation=chunk.generation,
                planned_frames=chunk.planned_frame_count,
            )
            execution._mark_queued(accepted_sequence=1, accepted_tick=0)
            execution._mark_scheduled(scheduled_tick=1)
            execution._mark_running(started_tick=1)
            self.execution = execution
            submission = _ProgressSubmission(execution)
            self.submissions.append(submission)
            return submission

    async def scenario() -> None:
        session = ProgressSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        waiter = asyncio.create_task(owner.wait_for_applied_frames(handle, 1, timeout_s=0.5))
        await asyncio.sleep(0)
        assert session.execution is not None
        session.execution._record_applied(tick=2, newly_applied_frames=1)
        progress = await waiter
        assert progress.chunk_id == handle.chunk_id
        assert progress.applied_frames == 1
        session.closed = True
        owner.release_after_session_close(session)

    asyncio.run(scenario())


def test_concurrent_same_resource_submit_is_rejected_before_second_session_call() -> None:
    class BlockingSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.entered = asyncio.Event()
            self.release = asyncio.Event()

        async def submit(self, chunk):
            self.entered.set()
            await self.release.wait()
            return await super().submit(chunk)

    async def scenario() -> None:
        session = BlockingSession()
        owner = BoundedExecutionOwner(max_inflight=2)
        first = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        first_task = asyncio.create_task(owner.submit(session, first, admission_timeout_s=0.1))
        await session.entered.wait()
        second = replace(first, chunk_id="candidate-2")
        with pytest.raises(RuntimeError, match="already owns an execution for this resource"):
            await owner.submit(session, second, admission_timeout_s=0.1)
        assert len(session.submissions) == 0
        session.release.set()
        handle = await first_task
        assert len(session.submissions) == 1
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()
        assert handle.chunk_id == first.chunk_id

    asyncio.run(scenario())


def test_concurrent_different_resource_submit_respects_global_bound() -> None:
    class BlockingSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.entered = asyncio.Event()
            self.release = asyncio.Event()

        async def submit(self, chunk):
            self.entered.set()
            await self.release.wait()
            return await super().submit(chunk)

    async def scenario() -> None:
        session = BlockingSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        first = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        second = _different_resource_chunk(first)
        first_task = asyncio.create_task(owner.submit(session, first, admission_timeout_s=0.1))
        await session.entered.wait()
        with pytest.raises(RuntimeError, match="bound is full"):
            await owner.submit(session, second, admission_timeout_s=0.1)
        session.release.set()
        await first_task
        assert len(session.submissions) == 1
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_concurrent_different_resources_can_fill_distinct_reserved_slots() -> None:
    class BlockingSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.entered_count = 0
            self.all_entered = asyncio.Event()
            self.release = asyncio.Event()

        async def submit(self, chunk):
            self.entered_count += 1
            if self.entered_count == 2:
                self.all_entered.set()
            await self.release.wait()
            return await super().submit(chunk)

    async def scenario() -> None:
        session = BlockingSession()
        owner = BoundedExecutionOwner(max_inflight=2)
        first = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        second = _different_resource_chunk(first)
        first_task = asyncio.create_task(owner.submit(session, first, admission_timeout_s=0.1))
        second_task = asyncio.create_task(owner.submit(session, second, admission_timeout_s=0.1))
        await session.all_entered.wait()
        assert tuple(handle.chunk_id for handle in owner.handles) == ("candidate-1", "candidate-2")
        session.release.set()
        first_handle, second_handle = await asyncio.gather(first_task, second_task)
        assert owner.handles == (first_handle, second_handle)
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_concurrent_duplicate_chunk_id_is_rejected_even_for_a_different_resource() -> None:
    class BlockingSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.entered = asyncio.Event()
            self.release = asyncio.Event()

        async def submit(self, chunk):
            self.entered.set()
            await self.release.wait()
            return await super().submit(chunk)

    async def scenario() -> None:
        session = BlockingSession()
        owner = BoundedExecutionOwner(max_inflight=2)
        first = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        duplicate = _different_resource_chunk(first, chunk_id=first.chunk_id)
        first_task = asyncio.create_task(owner.submit(session, first, admission_timeout_s=0.1))
        await session.entered.wait()
        with pytest.raises(RuntimeError, match="chunk ID is already owned"):
            await owner.submit(session, duplicate, admission_timeout_s=0.1)
        session.release.set()
        await first_task
        assert len(session.submissions) == 1
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_submit_exception_retains_reserved_ownership_until_session_close() -> None:
    class FailingSubmitSession(_Session):
        async def submit(self, chunk):
            del chunk
            raise RuntimeError("submit failed")

    async def scenario() -> None:
        session = FailingSubmitSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        with pytest.raises(RuntimeError, match="submit failed"):
            await owner.submit(session, chunk, admission_timeout_s=0.1)
        assert tuple(handle.chunk_id for handle in owner.handles) == (chunk.chunk_id,)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_submit_error_cleanup_preserves_new_caller_cancellation() -> None:
    class DelayedQuerySession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.query_entered = asyncio.Event()

        async def submit(self, chunk):
            del chunk
            raise RuntimeError("submit failed")

        async def query(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            self.query_entered.set()
            await asyncio.Future()

    async def scenario() -> None:
        session = DelayedQuerySession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        submit_task = asyncio.create_task(owner.submit(session, chunk, admission_timeout_s=1.0))
        await session.query_entered.wait()
        submit_task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await submit_task
        assert tuple(handle.chunk_id for handle in owner.handles) == (chunk.chunk_id,)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_admission_error_cleanup_preserves_new_caller_cancellation() -> None:
    class DelayedTerminalSubmission(_Submission):
        def __init__(self, result: ChunkResult, result_entered: asyncio.Event) -> None:
            super().__init__(result)
            self._result_entered = result_entered

        async def wait_admitted_async(self, timeout: float | None = None) -> object:
            del timeout
            raise RuntimeError("admission failed")

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            self._result_entered.set()
            await asyncio.Future()

    class DelayedTerminalSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.result_entered = asyncio.Event()

        async def submit(self, chunk):
            submission = DelayedTerminalSubmission(_terminal_result(chunk), self.result_entered)
            self.submissions.append(submission)
            return submission

    async def scenario() -> None:
        session = DelayedTerminalSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        submit_task = asyncio.create_task(owner.submit(session, chunk, admission_timeout_s=1.0))
        await session.result_entered.wait()
        submit_task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await submit_task
        assert tuple(handle.chunk_id for handle in owner.handles) == (chunk.chunk_id,)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_submit_caller_cancellation_retains_reserved_ownership_until_session_close() -> None:
    class CancelledSubmitSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.entered = asyncio.Event()
            self.release = asyncio.Event()

        async def submit(self, chunk):
            del chunk
            self.entered.set()
            await self.release.wait()
            raise AssertionError("cancelled submit unexpectedly resumed")

    async def scenario() -> None:
        session = CancelledSubmitSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        task = asyncio.create_task(owner.submit(session, chunk, admission_timeout_s=0.1))
        await session.entered.wait()
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert tuple(handle.chunk_id for handle in owner.handles) == (chunk.chunk_id,)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_execution_owner_cancel_all_is_explicit() -> None:
    async def scenario() -> None:
        session = _Session()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id="session-1")
        await owner.submit(session, chunk, admission_timeout_s=0.1)
        await owner.cancel_all(session, timeout_s=0.1)
        assert session.cancelled == ["candidate-1"]
        assert owner.handles == ()

    asyncio.run(scenario())


@pytest.mark.parametrize("field", ("chunk_id", "session_id"))
def test_execution_owner_rejects_mismatched_terminal_identity_without_releasing(field: str) -> None:
    class IdentitySession(_Session):
        async def submit(self, chunk):
            submission = await super().submit(chunk)
            assert submission.result is not None
            value = "foreign-chunk" if field == "chunk_id" else "foreign-session"
            submission.result = replace(submission.result, **{field: value})
            return submission

    async def scenario() -> None:
        session = IdentitySession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(RuntimeError, match=f"{field.removesuffix('_id')} identity mismatch"):
            await owner.wait_terminal(handle, timeout_s=0.1)
        assert owner.handles == (handle,)
        with pytest.raises(ProducerCleanupError):
            await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == (handle,)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_execution_owner_rejects_chunk_for_a_different_session_before_submit() -> None:
    async def scenario() -> None:
        session = _Session()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id="foreign-session")
        with pytest.raises(RuntimeError, match="chunk session differs"):
            await owner.submit(session, chunk, admission_timeout_s=0.1)
        assert session.submissions == []
        assert owner.handles == ()

    asyncio.run(scenario())


def test_execution_owner_rejects_a_foreign_session_before_submit() -> None:
    async def scenario() -> None:
        owner = BoundedExecutionOwner()
        session = _Session()
        foreign = _Session()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        second = _different_resource_chunk(chunk)
        with pytest.raises(RuntimeError, match="different scoped control session"):
            await owner.submit(foreign, second, admission_timeout_s=0.1)
        assert foreign.submissions == []
        assert owner.handles == (handle,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_execution_owner_rejects_foreign_cancel_without_touching_either_session() -> None:
    async def scenario() -> None:
        owner = BoundedExecutionOwner()
        session = _Session()
        foreign = _Session()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(RuntimeError, match="different scoped control session"):
            await owner.cancel_all(foreign, timeout_s=0.1)
        assert foreign.cancelled == []
        assert session.cancelled == []
        assert owner.handles == (handle,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_execution_owner_rejects_foreign_closed_session_release() -> None:
    async def scenario() -> None:
        owner = BoundedExecutionOwner()
        session = _Session()
        foreign = _Session()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        await foreign.close(0.1)
        with pytest.raises(RuntimeError, match="different scoped control session"):
            owner.release_after_session_close(foreign)
        assert owner.handles == (handle,)
        assert not session.closed
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_execution_owner_rejects_foreign_object_even_with_the_same_session_id() -> None:
    async def scenario() -> None:
        owner = BoundedExecutionOwner()
        session = _Session()
        same_id_foreign = _Session()
        assert same_id_foreign.session_id == session.session_id
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(RuntimeError, match="different scoped control session"):
            await owner.cancel_all(same_id_foreign, timeout_s=0.1)
        await same_id_foreign.close(0.1)
        with pytest.raises(RuntimeError, match="different scoped control session"):
            owner.release_after_session_close(same_id_foreign)
        assert same_id_foreign.cancelled == []
        assert owner.handles == (handle,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_execution_wait_timeout_retains_handle_until_explicit_cancel() -> None:
    class TimeoutSession(_Session):
        async def submit(self, chunk):
            del chunk
            submission = _TimeoutSubmission()
            self.submissions.append(submission)
            return submission

    async def scenario() -> None:
        session = TimeoutSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id="session-1")
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(TimeoutError, match="caller wait expired"):
            await owner.wait_terminal(handle, timeout_s=0.1)
        assert owner.handles == (handle,)
        with pytest.raises(ProducerCleanupError):
            await owner.cancel_all(session, timeout_s=0.1)
        assert session.cancelled == ["candidate-1"]
        assert owner.handles == (handle,)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_admission_failure_with_uncertain_cancel_retains_submission_ownership() -> None:
    class AdmissionFailure(_Submission):
        def __init__(self, result: ChunkResult) -> None:
            super().__init__(result)
            self.waits = 0

        async def wait_admitted_async(self, timeout: float | None = None) -> object:
            del timeout
            raise TimeoutError("admission wait expired")

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            self.waits += 1
            if self.waits == 1:
                raise TimeoutError("terminal status uncertain")
            assert self.result is not None
            return self.result

    class AdmissionSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.cancel_fails = True

        async def submit(self, chunk):
            base = await super().submit(chunk)
            submission = AdmissionFailure(base.result)
            self.submissions[-1] = submission
            return submission

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            if self.cancel_fails:
                raise TimeoutError("cancel uncertain")
            return await super().cancel(chunk_id, timeout)

    async def scenario() -> None:
        session = AdmissionSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id="session-1")
        with pytest.raises(TimeoutError, match="admission wait expired"):
            await owner.submit(session, chunk, admission_timeout_s=0.1)
        assert tuple(handle.chunk_id for handle in owner.handles) == ("candidate-1",)
        session.cancel_fails = False
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_admission_caller_cancellation_retains_uncertain_submission_then_retry_releases() -> None:
    class CancelledAdmission(_Submission):
        def __init__(self, result: ChunkResult) -> None:
            super().__init__(result)
            self.result_waits = 0

        async def wait_admitted_async(self, timeout: float | None = None) -> object:
            del timeout
            raise asyncio.CancelledError

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            self.result_waits += 1
            if self.result_waits == 1:
                raise TimeoutError("terminal status uncertain")
            assert self.result is not None
            return self.result

    class CancelledAdmissionSession(_Session):
        async def submit(self, chunk):
            submission = CancelledAdmission(_terminal_result(chunk))
            self.submissions.append(submission)
            return submission

    async def scenario() -> None:
        session = CancelledAdmissionSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        with pytest.raises(asyncio.CancelledError):
            await owner.submit(session, chunk, admission_timeout_s=0.1)
        assert tuple(handle.chunk_id for handle in owner.handles) == (chunk.chunk_id,)
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_terminal_wait_caller_cancellation_retains_handle_then_retry_releases() -> None:
    class CancelledWait(_Submission):
        def __init__(self, result: ChunkResult) -> None:
            super().__init__(result)
            self.result_waits = 0

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            self.result_waits += 1
            if self.result_waits == 1:
                raise asyncio.CancelledError
            assert self.result is not None
            return self.result

    class CancelledWaitSession(_Session):
        async def submit(self, chunk):
            submission = CancelledWait(_terminal_result(chunk))
            self.submissions.append(submission)
            return submission

    async def scenario() -> None:
        session = CancelledWaitSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(asyncio.CancelledError):
            await owner.wait_terminal(handle, timeout_s=0.1)
        assert owner.handles == (handle,)
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_cancel_false_and_terminal_timeout_retain_handle_for_retry() -> None:
    class RetrySubmission(_Submission):
        def __init__(self, result: ChunkResult) -> None:
            super().__init__(result)
            self.waits = 0

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            self.waits += 1
            if self.waits == 1:
                raise TimeoutError("terminal wait expired")
            assert self.result is not None
            return self.result

    class RetrySession(_Session):
        async def submit(self, chunk):
            base = await super().submit(chunk)
            submission = RetrySubmission(base.result)
            self.submissions[-1] = submission
            return submission

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            return _Ticket(False)

    async def scenario() -> None:
        session = RetrySession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id="session-1")
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(ProducerCleanupError) as caught:
            await owner.cancel_all(session, timeout_s=0.1)
        assert caught.value.chunk_ids == ("candidate-1",)
        assert owner.handles == (handle,)
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_cancel_exception_retains_handle_for_retry() -> None:
    class RetrySubmission(_Submission):
        def __init__(self, result: ChunkResult) -> None:
            super().__init__(result)
            self.waits = 0

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            self.waits += 1
            if self.waits == 1:
                raise TimeoutError("terminal not confirmed")
            assert self.result is not None
            return self.result

    class RetrySession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.cancel_attempts = 0

        async def submit(self, chunk):
            base = await super().submit(chunk)
            submission = RetrySubmission(base.result)
            self.submissions[-1] = submission
            return submission

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            self.cancel_attempts += 1
            if self.cancel_attempts == 1:
                raise TimeoutError("cancel failed")
            return await super().cancel(chunk_id, timeout)

    async def scenario() -> None:
        session = RetrySession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id="session-1")
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        with pytest.raises(ProducerCleanupError):
            await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == (handle,)
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_cancel_all_releases_only_the_terminal_handle_when_two_outcomes_differ() -> None:
    class MixedSession(_Session):
        async def submit(self, chunk):
            if chunk.chunk_id == "candidate-2":
                submission = _TimeoutSubmission()
            else:
                submission = _Submission(_terminal_result(chunk))
            self.submissions.append(submission)
            return submission

    async def scenario() -> None:
        session = MixedSession()
        owner = BoundedExecutionOwner(max_inflight=2)
        first = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        first_track = first.tracks[0]
        second = replace(
            first,
            chunk_id="candidate-2",
            tracks=(
                replace(
                    first_track,
                    track_id="arm-second",
                    resource=replace(first_track.resource, entity_id="robots.second"),
                ),
            ),
        )
        first_handle = await owner.submit(session, first, admission_timeout_s=0.1)
        second_handle = await owner.submit(session, second, admission_timeout_s=0.1)
        with pytest.raises(ProducerCleanupError) as caught:
            await owner.cancel_all(session, timeout_s=0.1)
        assert caught.value.chunk_ids == ("candidate-2",)
        assert first_handle not in owner.handles
        assert owner.handles == (second_handle,)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


@pytest.mark.parametrize("cancel_outcome", ("accepted", "rejected", "error"))
@pytest.mark.parametrize("terminal_outcome", ("canonical", "timeout", "foreign"))
def test_cancel_ownership_fault_matrix(cancel_outcome: str, terminal_outcome: str) -> None:
    class MatrixSubmission(_Submission):
        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            if terminal_outcome == "timeout":
                raise TimeoutError("terminal status uncertain")
            assert self.result is not None
            if terminal_outcome == "foreign":
                return replace(self.result, session_id="foreign-session")
            return self.result

    class MatrixSession(_Session):
        async def submit(self, chunk):
            submission = MatrixSubmission(_terminal_result(chunk))
            self.submissions.append(submission)
            return submission

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            if cancel_outcome == "error":
                raise TimeoutError("cancel status uncertain")
            return _Ticket(cancel_outcome == "accepted")

    async def scenario() -> None:
        session = MatrixSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await owner.submit(session, chunk, admission_timeout_s=0.1)
        if terminal_outcome == "canonical":
            await owner.cancel_all(session, timeout_s=0.1)
            assert owner.handles == ()
        else:
            with pytest.raises(ProducerCleanupError):
                await owner.cancel_all(session, timeout_s=0.1)
            assert owner.handles == (handle,)
            await session.close(0.1)
            owner.release_after_session_close(session)
            assert owner.handles == ()

    asyncio.run(scenario())


@pytest.mark.parametrize("cancel_outcome", ("accepted", "rejected", "error"))
@pytest.mark.parametrize("terminal_outcome", ("canonical", "timeout"))
def test_admission_ownership_fault_matrix(cancel_outcome: str, terminal_outcome: str) -> None:
    class MatrixSubmission(_Submission):
        async def wait_admitted_async(self, timeout: float | None = None) -> object:
            del timeout
            raise TimeoutError("admission status uncertain")

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            if terminal_outcome == "timeout":
                raise TimeoutError("terminal status uncertain")
            assert self.result is not None
            return self.result

    class MatrixSession(_Session):
        async def submit(self, chunk):
            submission = MatrixSubmission(_terminal_result(chunk))
            self.submissions.append(submission)
            return submission

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            if cancel_outcome == "error":
                raise TimeoutError("cancel status uncertain")
            return _Ticket(cancel_outcome == "accepted")

    async def scenario() -> None:
        session = MatrixSession()
        owner = BoundedExecutionOwner()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        with pytest.raises(TimeoutError, match="admission status uncertain"):
            await owner.submit(session, chunk, admission_timeout_s=0.1)
        if terminal_outcome == "canonical":
            assert owner.handles == ()
        else:
            assert tuple(handle.chunk_id for handle in owner.handles) == (chunk.chunk_id,)
            await session.close(0.1)
            owner.release_after_session_close(session)
            assert owner.handles == ()

    asyncio.run(scenario())


def _kernel_binding() -> PluginBinding:
    blocks = {
        "component": {
            "identity": "plugin://reference/kernel",
            "version": "0.1.0",
            "variant": "default",
            "manifest_sha256": "a" * 64,
        },
        "requirements": {},
        "bindings": {},
        "access": {},
        "session": {},
        "config": {},
    }
    frozen = {name: freeze(value) for name, value in blocks.items()}
    assert all(isinstance(value, FrozenDict) for value in frozen.values())
    return PluginBinding(
        instance="source",
        component=frozen["component"],  # type: ignore[arg-type]
        role="control_producer",
        requirements=frozen["requirements"],  # type: ignore[arg-type]
        bindings=frozen["bindings"],  # type: ignore[arg-type]
        access=frozen["access"],  # type: ignore[arg-type]
        session=frozen["session"],  # type: ignore[arg-type]
        config=frozen["config"],  # type: ignore[arg-type]
    )


def test_kernel_terminal_wait_uses_execution_timeout_not_short_operation_timeout() -> None:
    class DelayedSubmission(_Submission):
        def __init__(self) -> None:
            super().__init__()
            self.observed_timeout_s: float | None = None

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            self.observed_timeout_s = timeout
            await asyncio.sleep(0.01)
            assert self.result is not None
            return self.result

    class DelayedSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.submission = DelayedSubmission()

        async def submit(self, chunk):
            self.submission.result = _terminal_result(chunk)
            self.submissions.append(self.submission)
            return self.submission

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = DelayedSession()
        binding = _kernel_binding()
        context = PluginRuntimeContext(
            "run-1",
            "b" * 64,
            binding,
            PluginServices(
                {
                    "control": ControlService(session),
                    "control.targets": _TargetService(_target()),
                }
            ),
        )
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(
                operation_timeout_s=0.001,
                execution_timeout_s=0.05,
                cleanup_timeout_s=0.1,
                heartbeat_interval_s=None,
            ),
        )
        kernel.prepare(context)
        await kernel.start()
        basis, update = await kernel.observe()
        chunk = kernel.build(replace(_candidate(), basis=basis), generation_token=update.token)
        handle = await kernel.submit(chunk)
        result = await kernel.wait_terminal(handle)
        assert result.chunk_id == chunk.chunk_id
        assert session.submission.observed_timeout_s == 0.05
        await kernel.stop()
        await kernel.close()

    asyncio.run(scenario())


def test_kernel_close_timeout_retains_stopping_session_then_retry_succeeds() -> None:
    class CloseRetrySession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.close_attempts = 0

        async def close(self, timeout: float | None = None) -> None:
            del timeout
            self.close_attempts += 1
            if self.close_attempts == 1:
                raise TimeoutError("close timeout")
            self.closed = True

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = CloseRetrySession()
        binding = _kernel_binding()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, binding, services)
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(heartbeat_interval_s=None, cleanup_timeout_s=0.1),
        )
        kernel.prepare(context)
        await kernel.start()
        with pytest.raises(ProducerKernelCleanupError) as caught:
            await kernel.stop()
        assert caught.value.failures == ("session:TimeoutError", "session:not_closed")
        assert kernel.state is ProducerState.STOPPING
        assert kernel.session is session
        await kernel.stop()
        assert kernel.state is ProducerState.STOPPED
        assert kernel.session is None
        assert session.close_attempts == 2
        await kernel.close()
        assert kernel.state is ProducerState.CLOSED

    asyncio.run(scenario())


def test_kernel_direct_close_failure_does_not_mark_closed_and_second_close_converges() -> None:
    class CloseRetrySession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.close_attempts = 0

        async def close(self, timeout: float | None = None) -> None:
            del timeout
            self.close_attempts += 1
            if self.close_attempts == 1:
                raise TimeoutError("close status uncertain")
            self.closed = True

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = CloseRetrySession()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(heartbeat_interval_s=None, cleanup_timeout_s=0.1),
        )
        kernel.prepare(context)
        await kernel.start()
        with pytest.raises(ProducerKernelCleanupError):
            await kernel.close()
        assert kernel.state is ProducerState.STOPPING
        assert kernel.session is session
        await kernel.close()
        assert kernel.state is ProducerState.CLOSED
        assert kernel.session is None
        assert session.close_attempts == 2
        await kernel.close()
        assert session.close_attempts == 2

    asyncio.run(scenario())


@pytest.mark.parametrize("cancel_outcome", ("accepted", "rejected", "error"))
@pytest.mark.parametrize("terminal_outcome", ("canonical", "timeout", "foreign"))
@pytest.mark.parametrize("close_outcome", ("success", "retry"))
def test_kernel_stop_ownership_fault_matrix(
    cancel_outcome: str,
    terminal_outcome: str,
    close_outcome: str,
) -> None:
    class MatrixSubmission(_Submission):
        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            if terminal_outcome == "timeout":
                raise TimeoutError("terminal status uncertain")
            assert self.result is not None
            if terminal_outcome == "foreign":
                return replace(self.result, chunk_id="foreign-chunk")
            return self.result

    class MatrixSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.close_attempts = 0

        async def submit(self, chunk):
            submission = MatrixSubmission(_terminal_result(chunk))
            self.submissions.append(submission)
            return submission

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            if cancel_outcome == "error":
                raise TimeoutError("cancel status uncertain")
            return _Ticket(cancel_outcome == "accepted")

        async def close(self, timeout: float | None = None) -> None:
            del timeout
            self.close_attempts += 1
            if close_outcome == "retry" and self.close_attempts == 1:
                raise TimeoutError("session close uncertain")
            self.closed = True

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = MatrixSession()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(heartbeat_interval_s=None, cleanup_timeout_s=0.1),
        )
        kernel.prepare(context)
        await kernel.start()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await kernel.submit(chunk)
        if close_outcome == "retry":
            with pytest.raises(ProducerKernelCleanupError):
                await kernel.stop()
            assert kernel.state is ProducerState.STOPPING
            assert kernel.session is session
            if terminal_outcome == "canonical":
                assert kernel.execution_handles == ()
            else:
                assert kernel.execution_handles == (handle,)
            await kernel.stop()
        else:
            await kernel.stop()
        assert kernel.state is ProducerState.STOPPED
        assert kernel.session is None
        assert kernel.execution_handles == ()
        assert session.closed
        await kernel.close()

    asyncio.run(scenario())


def test_kernel_stop_caller_cancellation_retains_all_ownership_then_retry_converges() -> None:
    class CancelledStopSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.cancel_attempts = 0

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            self.cancel_attempts += 1
            if self.cancel_attempts == 1:
                raise asyncio.CancelledError
            return await super().cancel(chunk_id, timeout)

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = CancelledStopSession()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(heartbeat_interval_s=None, cleanup_timeout_s=0.1),
        )
        kernel.prepare(context)
        await kernel.start()
        chunk = ControlChunkBuilder(_TargetService(_target())).build(_candidate(), session_id=session.session_id)
        handle = await kernel.submit(chunk)
        with pytest.raises(asyncio.CancelledError):
            await kernel.stop()
        assert kernel.state is ProducerState.STOPPING
        assert kernel.session is session
        assert kernel.execution_handles == (handle,)
        assert not session.closed
        await kernel.stop()
        assert kernel.state is ProducerState.STOPPED
        assert kernel.execution_handles == ()
        assert session.closed
        await kernel.close()

    asyncio.run(scenario())


def test_heartbeat_supervisor_runs_and_stops_without_residual_task() -> None:
    async def scenario() -> None:
        session = _Session()
        supervisor = HeartbeatSupervisor(interval_s=0.001, operation_timeout_s=0.1)
        supervisor.start(session, task_name="heartbeat-test")
        await asyncio.sleep(0.01)
        assert session.heartbeats > 1
        assert supervisor.running
        await supervisor.stop(timeout_s=0.1)
        assert supervisor.task is None

    asyncio.run(scenario())


def test_heartbeat_supervisor_cannot_restart_after_clean_stop() -> None:
    async def scenario() -> None:
        session = _Session()
        supervisor = HeartbeatSupervisor(interval_s=1.0, operation_timeout_s=0.1)
        supervisor.start(session, task_name="heartbeat-one-shot")
        await supervisor.stop(timeout_s=0.1)
        assert supervisor.task is None
        with pytest.raises(RuntimeError, match="start only once"):
            supervisor.start(session, task_name="heartbeat-restart")

    asyncio.run(scenario())


def test_heartbeat_stop_preserves_caller_cancellation_and_owned_task_for_retry() -> None:
    class DelayedCancellationSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.started = asyncio.Event()
            self.cancel_seen = asyncio.Event()
            self.release = asyncio.Event()

        async def heartbeat(self, timeout: float | None = None):
            del timeout
            self.started.set()
            try:
                await asyncio.Future()
            except asyncio.CancelledError:
                self.cancel_seen.set()
                await self.release.wait()
                raise

    async def scenario() -> None:
        session = DelayedCancellationSession()
        supervisor = HeartbeatSupervisor(interval_s=1.0, operation_timeout_s=0.1)
        supervisor.start(session, task_name="heartbeat-caller-cancel")
        heartbeat_task = supervisor.task
        assert heartbeat_task is not None
        await session.started.wait()
        stop_task = asyncio.create_task(supervisor.stop(timeout_s=1.0))
        await session.cancel_seen.wait()
        stop_task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await stop_task
        assert supervisor.task is heartbeat_task
        assert not heartbeat_task.done()
        session.release.set()
        await supervisor.stop(timeout_s=0.1)
        assert supervisor.task is None

    asyncio.run(scenario())


def test_heartbeat_stop_timeout_retains_nonterminal_task_then_retry_converges() -> None:
    class DelayedCancellationSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.started = asyncio.Event()
            self.cancel_seen = asyncio.Event()
            self.release = asyncio.Event()

        async def heartbeat(self, timeout: float | None = None):
            del timeout
            self.started.set()
            try:
                await asyncio.Future()
            except asyncio.CancelledError:
                self.cancel_seen.set()
                await self.release.wait()
                raise

    async def scenario() -> None:
        session = DelayedCancellationSession()
        supervisor = HeartbeatSupervisor(interval_s=1.0, operation_timeout_s=0.1)
        supervisor.start(session, task_name="heartbeat-delayed-cancel")
        heartbeat_task = supervisor.task
        assert heartbeat_task is not None
        await session.started.wait()
        with pytest.raises(TimeoutError, match="did not terminate"):
            await supervisor.stop(timeout_s=0.001)
        assert session.cancel_seen.is_set()
        assert supervisor.task is heartbeat_task
        assert not heartbeat_task.done()
        session.release.set()
        await supervisor.stop(timeout_s=0.1)
        assert supervisor.task is None

    asyncio.run(scenario())


def test_heartbeat_supervisor_surfaces_failure_and_stop_converges() -> None:
    class FailingSession(_Session):
        async def heartbeat(self, timeout: float | None = None):
            del timeout
            raise RuntimeError("heartbeat failed")

    async def scenario() -> None:
        supervisor = HeartbeatSupervisor(interval_s=0.001, operation_timeout_s=0.1)
        supervisor.start(FailingSession(), task_name="heartbeat-failure")
        await asyncio.sleep(0)
        with pytest.raises(RuntimeError, match="heartbeat failed"):
            supervisor.raise_if_failed()
        await supervisor.stop(timeout_s=0.1)
        assert supervisor.task is None
        assert isinstance(supervisor.failure, RuntimeError)

    asyncio.run(scenario())


def test_kernel_heartbeat_terminal_error_still_converges_to_stopped() -> None:
    class FailingSession(_Session):
        async def heartbeat(self, timeout: float | None = None):
            del timeout
            raise RuntimeError("heartbeat failed")

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = FailingSession()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(heartbeat_interval_s=0.001, cleanup_timeout_s=0.1),
        )
        kernel.prepare(context)
        await kernel.start()
        await asyncio.sleep(0)
        with pytest.raises(RuntimeError, match="heartbeat failed"):
            kernel.raise_if_failed()
        await kernel.stop()
        assert kernel.state is ProducerState.STOPPED
        assert kernel.session is None
        assert session.closed
        await kernel.close()

    asyncio.run(scenario())


def test_kernel_stop_preserves_caller_cancellation_while_heartbeat_is_nonterminal() -> None:
    class DelayedCancellationSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.started = asyncio.Event()
            self.cancel_seen = asyncio.Event()
            self.release = asyncio.Event()
            self.close_attempts = 0

        async def heartbeat(self, timeout: float | None = None):
            del timeout
            self.started.set()
            try:
                await asyncio.Future()
            except asyncio.CancelledError:
                self.cancel_seen.set()
                await self.release.wait()
                raise

        async def close(self, timeout: float | None = None) -> None:
            self.close_attempts += 1
            await super().close(timeout)

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = DelayedCancellationSession()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(heartbeat_interval_s=1.0, cleanup_timeout_s=1.0),
        )
        kernel.prepare(context)
        await kernel.start()
        await session.started.wait()
        stop_task = asyncio.create_task(kernel.stop())
        await session.cancel_seen.wait()
        stop_task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await stop_task
        assert kernel.state is ProducerState.STOPPING
        assert kernel.session is session
        assert not session.closed
        assert session.close_attempts == 0
        session.release.set()
        await kernel.stop()
        assert kernel.state is ProducerState.STOPPED
        assert kernel.session is None
        assert session.closed
        assert session.close_attempts == 1
        await kernel.close()

    asyncio.run(scenario())


def test_kernel_heartbeat_stop_timeout_retains_ownership_then_retry_converges() -> None:
    class DelayedCancellationSession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.started = asyncio.Event()
            self.cancel_seen = asyncio.Event()
            self.release = asyncio.Event()
            self.close_attempts = 0

        async def heartbeat(self, timeout: float | None = None):
            del timeout
            self.started.set()
            try:
                await asyncio.Future()
            except asyncio.CancelledError:
                self.cancel_seen.set()
                await self.release.wait()
                raise

        async def close(self, timeout: float | None = None) -> None:
            self.close_attempts += 1
            await super().close(timeout)

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        session = DelayedCancellationSession()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(
            binding_instance="source",
            options=ProducerKernelOptions(heartbeat_interval_s=1.0, cleanup_timeout_s=0.001),
        )
        kernel.prepare(context)
        await kernel.start()
        await session.started.wait()
        with pytest.raises(ProducerKernelCleanupError) as caught:
            await kernel.stop()
        assert caught.value.failures == ("heartbeat:TimeoutError",)
        assert session.cancel_seen.is_set()
        assert kernel.state is ProducerState.STOPPING
        assert kernel.session is session
        assert session.closed
        assert session.close_attempts == 1
        session.release.set()
        await kernel.stop()
        assert kernel.state is ProducerState.STOPPED
        assert kernel.session is None
        assert session.close_attempts == 1
        await kernel.close()

    asyncio.run(scenario())


def test_kernel_start_heartbeat_failure_closes_opened_session(monkeypatch: pytest.MonkeyPatch) -> None:
    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    def fail_start(self, session, *, task_name: str) -> None:
        del self, session, task_name
        raise RuntimeError("heartbeat start failed")

    monkeypatch.setattr("fastsim_control_producer.producer.HeartbeatSupervisor.start", fail_start)

    async def scenario() -> None:
        session = _Session()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(binding_instance="source")
        kernel.prepare(context)
        with pytest.raises(RuntimeError, match="heartbeat start failed"):
            await kernel.start()
        assert session.closed
        assert kernel.session is None
        assert kernel.state is ProducerState.STOPPED
        await kernel.close()
        assert kernel.state is ProducerState.CLOSED

    asyncio.run(scenario())


def test_kernel_start_heartbeat_and_first_close_failure_retain_session_for_retry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    class CloseRetrySession(_Session):
        def __init__(self) -> None:
            super().__init__()
            self.close_attempts = 0

        async def close(self, timeout: float | None = None) -> None:
            del timeout
            self.close_attempts += 1
            if self.close_attempts == 1:
                raise TimeoutError("close status uncertain")
            self.closed = True

    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    def fail_start(self, session, *, task_name: str) -> None:
        del self, session, task_name
        raise RuntimeError("heartbeat start failed")

    monkeypatch.setattr("fastsim_control_producer.producer.HeartbeatSupervisor.start", fail_start)

    async def scenario() -> None:
        session = CloseRetrySession()
        services = PluginServices(
            {
                "control": ControlService(session),
                "control.targets": _TargetService(_target()),
            }
        )
        context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
        kernel = ControlProducerKernel(binding_instance="source")
        kernel.prepare(context)
        with pytest.raises(RuntimeError, match="heartbeat start failed"):
            await kernel.start()
        assert kernel.state is ProducerState.STOPPING
        assert kernel.session is session
        assert not session.closed
        await kernel.stop()
        assert kernel.state is ProducerState.STOPPED
        assert kernel.session is None
        assert session.closed
        assert session.close_attempts == 2
        await kernel.close()

    asyncio.run(scenario())


def test_kernel_100_cycle_stress_leaves_no_tasks_threads_or_file_descriptors() -> None:
    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _Session) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    async def scenario() -> None:
        current = asyncio.current_task()
        task_baseline = asyncio.all_tasks() - ({current} if current is not None else set())
        thread_baseline = threading.active_count()
        descriptor_root = "/proc/self/fd"
        descriptor_baseline = len(os.listdir(descriptor_root)) if os.path.isdir(descriptor_root) else None
        for _ in range(100):
            session = _Session()
            services = PluginServices(
                {
                    "control": ControlService(session),
                    "control.targets": _TargetService(_target()),
                }
            )
            context = PluginRuntimeContext("run-1", "b" * 64, _kernel_binding(), services)
            kernel = ControlProducerKernel(
                binding_instance="source",
                options=ProducerKernelOptions(heartbeat_interval_s=1.0, cleanup_timeout_s=0.1),
            )
            kernel.prepare(context)
            await kernel.start()
            await asyncio.sleep(0)
            await kernel.stop()
            await kernel.stop()
            await kernel.close()
            await kernel.close()
            assert kernel.state is ProducerState.CLOSED
            assert kernel.execution_handles == ()
            assert session.closed
        await asyncio.sleep(0)
        tasks_after = asyncio.all_tasks() - ({current} if current is not None else set())
        assert tasks_after == task_baseline
        assert threading.active_count() == thread_baseline
        if descriptor_baseline is not None:
            assert len(os.listdir(descriptor_root)) == descriptor_baseline

    asyncio.run(scenario())


def test_heartbeat_supervisor_surfaces_unexpected_cancellation() -> None:
    async def scenario() -> None:
        session = _Session()
        supervisor = HeartbeatSupervisor(interval_s=1.0, operation_timeout_s=0.1)
        supervisor.start(session, task_name="heartbeat-cancelled")
        task = supervisor.task
        assert task is not None
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        with pytest.raises(RuntimeError, match="cancelled unexpectedly"):
            supervisor.raise_if_failed()
        await supervisor.stop(timeout_s=0.1)

    asyncio.run(scenario())


def test_operation_ticket_public_shape_used_by_fake_is_compatible() -> None:
    ticket: ControlOperationTicket[None] = ControlOperationTicket("test")
    assert not ticket.done
