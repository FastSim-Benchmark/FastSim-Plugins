from __future__ import annotations

import asyncio
from contextlib import suppress
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api import ScopedControlSession
from fastsim.control import (
    ActuatorResource,
    AuthorityActuationPort,
    ChunkExecutionPolicy,
    ChunkProgress,
    ChunkResult,
    ChunkStatus,
    ChunkTicket,
    CommandSpaceId,
    ControlAuthorityDriver,
    ControlChunk,
    ControlChunkExecutor,
    ControlFrame,
    ControllerId,
    ControlService,
    ControlTrack,
    PreemptionPolicy,
    ResourceSet,
    SessionPolicy,
    TerminalPolicy,
    TrackResult,
    WorldDependencyStamp,
    default_passthrough_registry,
)
from fastsim.plan import FrozenDict, freeze
from fastsim.plugins import PluginBinding, PluginRuntimeContext, PluginServices
from fastsim.runtime import BackendTick, RuntimeKernel
from fastsim_control_producer import (
    BoundedExecutionOwner,
    ControlProducerKernel,
    ExecutionReplacement,
    ProducerKernelOptions,
)

_ARM = ActuatorResource("robots.droid", "arm")
_GRIPPER = ActuatorResource("robots.droid", "gripper")


def _chunk(
    chunk_id: str,
    *,
    resource: ActuatorResource = _ARM,
    session_id: str = "session-1",
    run_id: str = "run-1",
    preemption: PreemptionPolicy = PreemptionPolicy.ALLOW,
) -> ControlChunk:
    from fastsim.control import ControlObservationRef

    dependency = WorldDependencyStamp(1, "scene-1", "collision-1")
    observation = ControlObservationRef(run_id, 1, 0, 0.0, 1, 1, "fastsim-observation/1")
    return ControlChunk(
        run_id=run_id,
        chunk_id=chunk_id,
        session_id=session_id,
        generation=1,
        dependency=dependency,
        observation=observation,
        tracks=(
            ControlTrack(
                track_id=str(resource.group),
                resource=resource,
                controller=ControllerId("joint.passthrough@1"),
                command_space=CommandSpaceId("joint.position@1"),
                frames=(
                    ControlFrame(0.0, ("joint1",), (0.1,), ("rad",)),
                    ControlFrame(1.0, ("joint1",), (0.2,), ("rad",)),
                ),
            ),
        ),
        execution=ChunkExecutionPolicy(preemption=preemption),
    )


def _result(chunk: ControlChunk, status: ChunkStatus) -> ChunkResult:
    applied = 2 if status is ChunkStatus.SUCCEEDED else int(status is ChunkStatus.PREEMPTED)
    return ChunkResult(
        chunk_id=chunk.chunk_id,
        session_id=chunk.session_id,
        status=status,
        accepted_sequence=1,
        accepted_tick=0,
        started_tick=1 if applied else None,
        finished_tick=1,
        planned_frames=chunk.planned_frame_count,
        applied_batches=applied,
        applied_frames=applied,
        track_results=(TrackResult(chunk.tracks[0].track_id, 2, applied, applied, applied - 1 if applied else None),),
        final_observation=None,
    )


class _Ticket:
    def __init__(self, value: object) -> None:
        self._value = value

    async def async_result(self, timeout: float | None = None) -> object:
        del timeout
        return self._value


class _PendingSubmission:
    def __init__(self, chunk: ControlChunk) -> None:
        self.chunk = chunk
        self.execution = ChunkTicket(
            chunk_id=chunk.chunk_id,
            session_id=chunk.session_id,
            generation=chunk.generation,
            planned_frames=chunk.planned_frame_count,
        )
        self.admitted = asyncio.Event()
        self.admitted.set()
        self.result_wait_entered = asyncio.Event()
        self.terminal: asyncio.Future[ChunkResult] = asyncio.get_running_loop().create_future()

    async def wait_admitted_async(self, timeout: float | None = None) -> object:
        await asyncio.wait_for(self.admitted.wait(), timeout)
        return object()

    async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
        self.result_wait_entered.set()
        return await asyncio.wait_for(asyncio.shield(self.terminal), timeout)


class _PreemptingSession:
    session_id = "session-1"
    run_id = "run-1"
    source_id = "source-1"

    def __init__(self, *, preempt_on_successor: bool = True) -> None:
        self.closed = False
        self.preempt_on_successor = preempt_on_successor
        self.submissions: dict[str, _PendingSubmission] = {}
        self.submit_calls: list[str] = []
        self.cancel_calls: list[str] = []
        assert isinstance(self, ScopedControlSession)

    @property
    def state(self):
        from fastsim.control import ControlSessionState

        return ControlSessionState.CLOSED if self.closed else ControlSessionState.OPEN

    async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
        del planning_submission
        self.submit_calls.append(chunk.chunk_id)
        submission = _PendingSubmission(chunk)
        self.submissions[chunk.chunk_id] = submission
        if self.preempt_on_successor and len(self.submit_calls) > 1:
            predecessor = self.submissions[self.submit_calls[-2]]
            if not predecessor.terminal.done():
                predecessor.terminal.set_result(_result(predecessor.chunk, ChunkStatus.PREEMPTED))
        return submission

    async def cancel(self, chunk_id: str, timeout: float | None = None):
        del timeout
        self.cancel_calls.append(chunk_id)
        submission = self.submissions[chunk_id]
        if not submission.terminal.done():
            submission.terminal.set_result(_result(submission.chunk, ChunkStatus.CANCELLED))
        return _Ticket(True)

    async def heartbeat(self, timeout: float | None = None):
        del timeout
        return _Ticket(None)

    async def observe(self, timeout: float | None = None):
        del timeout
        raise NotImplementedError

    async def query(self, chunk_id: str, timeout: float | None = None):
        del chunk_id, timeout
        raise NotImplementedError

    async def close(self, timeout: float | None = None) -> None:
        del timeout
        self.closed = True


def test_replace_collects_preempted_predecessor_and_keeps_only_successor() -> None:
    async def scenario() -> None:
        session = _PreemptingSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        old = _chunk("old")
        old_handle = await owner.submit(session, old, admission_timeout_s=0.1)

        outcome = await owner.replace(session, old_handle, _chunk("new"), timeout_s=0.1)

        assert isinstance(outcome, ExecutionReplacement)
        assert outcome.replaced is old_handle
        assert outcome.replacement.chunk_id == "new"
        assert outcome.replaced_result.status is ChunkStatus.PREEMPTED
        assert owner.handles == (outcome.replacement,)
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_replace_preserves_natural_predecessor_completion_as_a_truthful_outcome() -> None:
    class NaturalCompletionSession(_PreemptingSession):
        async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
            submission = await super().submit(chunk, planning_submission=planning_submission)
            if len(self.submit_calls) > 1:
                predecessor = self.submissions[self.submit_calls[-2]]
                if predecessor.terminal.done():
                    predecessor.terminal = asyncio.get_running_loop().create_future()
                predecessor.terminal.set_result(_result(predecessor.chunk, ChunkStatus.SUCCEEDED))
            return submission

    async def scenario() -> None:
        session = NaturalCompletionSession(preempt_on_successor=False)
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)

        outcome = await owner.replace(session, old_handle, _chunk("new"), timeout_s=0.1)

        assert outcome.replaced_result.status is ChunkStatus.SUCCEEDED
        assert owner.handles == (outcome.replacement,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_replace_uses_one_deadline_for_admission_and_predecessor_collection() -> None:
    class TimedSubmission(_PendingSubmission):
        def __init__(self, chunk: ControlChunk, *, admission_delay_s: float = 0.0) -> None:
            super().__init__(chunk)
            self.admission_delay_s = admission_delay_s
            self.admission_budget: float | None = None
            self.result_budget: float | None = None

        async def wait_admitted_async(self, timeout: float | None = None) -> object:
            self.admission_budget = timeout
            await asyncio.sleep(self.admission_delay_s)
            return object()

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            self.result_budget = timeout
            return await super().wait_result_async(timeout)

    class TimedSession(_PreemptingSession):
        async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
            del planning_submission
            self.submit_calls.append(chunk.chunk_id)
            submission = TimedSubmission(chunk, admission_delay_s=0.02 if self.submissions else 0.0)
            self.submissions[chunk.chunk_id] = submission
            if len(self.submit_calls) > 1:
                predecessor = self.submissions[self.submit_calls[-2]]
                predecessor.terminal.set_result(_result(predecessor.chunk, ChunkStatus.PREEMPTED))
            return submission

    async def scenario() -> None:
        session = TimedSession(preempt_on_successor=False)
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.2)
        outcome = await owner.replace(session, old_handle, _chunk("new"), timeout_s=0.2)
        successor = session.submissions["new"]
        predecessor = session.submissions["old"]
        assert successor.admission_budget is not None
        assert predecessor.result_budget is not None
        assert predecessor.result_budget < successor.admission_budget
        assert outcome.replaced_result.status is ChunkStatus.PREEMPTED
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_repeated_replacements_never_accumulate_transient_execution_records() -> None:
    async def scenario() -> None:
        session = _PreemptingSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        handle = await owner.submit(session, _chunk("chunk-0"), admission_timeout_s=0.1)
        for index in range(1, 101):
            replacing = asyncio.create_task(owner.replace(session, handle, _chunk(f"chunk-{index}"), timeout_s=0.1))
            await asyncio.sleep(0)
            assert len(owner.handles) <= 2
            outcome = await replacing
            assert outcome.replaced_result.status is ChunkStatus.PREEMPTED
            handle = outcome.replacement
            assert owner.handles == (handle,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_control_producer_kernel_exposes_the_same_bounded_replacement_contract() -> None:
    class ControlService:
        service_id = "fastsim.control@1"

        def __init__(self, session: _PreemptingSession) -> None:
            self.session = session

        async def open_session(self, timeout: float | None = None):
            del timeout
            return self.session

    class TargetService:
        service_id = "fastsim.control.targets@1"

        @property
        def descriptors(self):
            return ()

        def get(self, binding_role: str, resource_group: str):
            del binding_role, resource_group
            raise KeyError("unused by this direct canonical-chunk test")

    def binding() -> PluginBinding:
        blocks = {
            "component": {
                "identity": "plugin://reference/model",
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
            instance="model",
            component=frozen["component"],  # type: ignore[arg-type]
            role="control_producer",
            requirements=frozen["requirements"],  # type: ignore[arg-type]
            bindings=frozen["bindings"],  # type: ignore[arg-type]
            access=frozen["access"],  # type: ignore[arg-type]
            session=frozen["session"],  # type: ignore[arg-type]
            config=frozen["config"],  # type: ignore[arg-type]
        )

    async def scenario() -> None:
        session = _PreemptingSession()
        plugin_binding = binding()
        context = PluginRuntimeContext(
            "run-1",
            "b" * 64,
            plugin_binding,
            PluginServices(
                {
                    "control": ControlService(session),
                    "control.targets": TargetService(),
                }
            ),
        )
        kernel = ControlProducerKernel(
            binding_instance="model",
            options=ProducerKernelOptions(
                operation_timeout_s=0.1,
                cleanup_timeout_s=0.1,
                heartbeat_interval_s=None,
                max_inflight=1,
            ),
        )
        kernel.prepare(context)
        await kernel.start()
        old_handle = await kernel.submit(_chunk("old"))
        progress = kernel.progress(old_handle)
        assert isinstance(progress, ChunkProgress)
        assert progress.chunk_id == old_handle.chunk_id
        assert progress.planned_frames == 2
        outcome = await kernel.replace(old_handle, _chunk("new"))
        assert outcome.replaced_result.status is ChunkStatus.PREEMPTED
        assert kernel.execution_handles == (outcome.replacement,)
        cancelled = await kernel.cancel(outcome.replacement)
        assert cancelled.status is ChunkStatus.CANCELLED
        assert not session.closed
        assert kernel.execution_handles == ()
        await kernel.stop()
        await kernel.close()
        assert session.closed

    asyncio.run(scenario())


def test_progress_reads_only_the_exact_owned_canonical_ticket() -> None:
    async def scenario() -> None:
        session = _PreemptingSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)

        progress = owner.progress(handle)
        assert type(progress) is ChunkProgress
        assert progress.chunk_id == "old"
        assert progress.session_id == session.session_id
        assert progress.planned_frames == 2
        assert progress.applied_frames == 0
        with pytest.raises(RuntimeError, match="handle is not owned"):
            owner.progress(replace(handle))

        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_cancel_one_owned_execution_preserves_session_for_a_new_submission() -> None:
    async def scenario() -> None:
        session = _PreemptingSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        first = await owner.submit(session, _chunk("first"), admission_timeout_s=0.1)

        result = await owner.cancel(session, first, timeout_s=0.1)

        assert result.status is ChunkStatus.CANCELLED
        assert owner.handles == ()
        assert not session.closed
        second = await owner.submit(session, _chunk("second"), admission_timeout_s=0.1)
        assert owner.handles == (second,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_cancel_timeout_retains_ownership_for_a_truthful_retry() -> None:
    class UncertainCancelSession(_PreemptingSession):
        def __init__(self) -> None:
            super().__init__(preempt_on_successor=False)
            self.uncertain = True

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            if self.uncertain:
                del chunk_id, timeout
                raise TimeoutError("cancel transport uncertain")
            return await super().cancel(chunk_id, timeout)

    async def scenario() -> None:
        session = UncertainCancelSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)

        with pytest.raises(TimeoutError):
            await owner.cancel(session, handle, timeout_s=0.01)
        assert owner.handles == (handle,)
        assert not session.closed

        session.uncertain = False
        result = await owner.cancel(session, handle, timeout_s=0.1)
        assert result.status is ChunkStatus.CANCELLED
        assert owner.handles == ()

    asyncio.run(scenario())


def test_pending_cancel_blocks_replacement_until_control_confirms_terminal() -> None:
    class BlockingCancelSession(_PreemptingSession):
        def __init__(self) -> None:
            super().__init__(preempt_on_successor=False)
            self.cancel_entered = asyncio.Event()
            self.release_cancel = asyncio.Event()

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            self.cancel_entered.set()
            await self.release_cancel.wait()
            return await super().cancel(chunk_id, timeout)

    async def scenario() -> None:
        session = BlockingCancelSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)
        cancelling = asyncio.create_task(owner.cancel(session, handle, timeout_s=1.0))
        await session.cancel_entered.wait()

        with pytest.raises(RuntimeError, match="pending cancellation"):
            await owner.replace(session, handle, _chunk("new"), timeout_s=0.1)
        with pytest.raises(RuntimeError, match="cancellation is pending"):
            await owner.wait_terminal(handle, timeout_s=0.1)

        session.release_cancel.set()
        result = await cancelling
        assert result.status is ChunkStatus.CANCELLED
        assert owner.handles == ()

    asyncio.run(scenario())


def test_replace_reserves_one_transient_slot_before_await_and_rejects_a_chain() -> None:
    class BlockingSuccessorSession(_PreemptingSession):
        def __init__(self) -> None:
            super().__init__(preempt_on_successor=False)
            self.successor_entered = asyncio.Event()
            self.release_successor = asyncio.Event()

        async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
            if self.submit_calls:
                self.submit_calls.append(chunk.chunk_id)
                self.successor_entered.set()
                await self.release_successor.wait()
                submission = _PendingSubmission(chunk)
                self.submissions[chunk.chunk_id] = submission
                predecessor = self.submissions[self.submit_calls[-2]]
                predecessor.terminal.set_result(_result(predecessor.chunk, ChunkStatus.PREEMPTED))
                return submission
            return await super().submit(chunk, planning_submission=planning_submission)

    async def scenario() -> None:
        session = BlockingSuccessorSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)
        replacing = asyncio.create_task(owner.replace(session, old_handle, _chunk("new"), timeout_s=1.0))
        await session.successor_entered.wait()
        assert tuple(handle.chunk_id for handle in owner.handles) == ("new", "old")
        assert session.submit_calls == ["old", "new"]
        new_handle = next(handle for handle in owner.handles if handle.chunk_id == "new")
        with pytest.raises(RuntimeError, match="pending replacement"):
            await owner.wait_terminal(new_handle, timeout_s=0.1)
        with pytest.raises(RuntimeError, match="pending replacement cannot itself be replaced"):
            await owner.replace(session, new_handle, _chunk("newer"), timeout_s=0.1)
        with pytest.raises(RuntimeError, match="already has a pending replacement"):
            await owner.replace(session, old_handle, _chunk("other"), timeout_s=0.1)
        assert session.submit_calls == ["old", "new"]
        session.release_successor.set()
        outcome = await replacing
        assert outcome.replaced_result.status is ChunkStatus.PREEMPTED
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("mutation", "message"),
    (
        ("different_resource", "identical resources"),
        ("incumbent_denies", "denies preemption"),
        ("successor_denies", "allow future preemption"),
        ("different_run", "run differs"),
    ),
)
def test_replace_rejects_ineligible_handoffs_before_the_second_submit(mutation: str, message: str) -> None:
    async def scenario() -> None:
        session = _PreemptingSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        old = _chunk(
            "old",
            preemption=PreemptionPolicy.DENY if mutation == "incumbent_denies" else PreemptionPolicy.ALLOW,
        )
        old_handle = await owner.submit(session, old, admission_timeout_s=0.1)
        successor = _chunk("new")
        if mutation == "different_resource":
            successor = _chunk("new", resource=_GRIPPER)
        elif mutation == "successor_denies":
            successor = _chunk("new", preemption=PreemptionPolicy.DENY)
        elif mutation == "different_run":
            successor = _chunk("new", run_id="run-2")
        with pytest.raises(RuntimeError, match=message):
            await owner.replace(session, old_handle, successor, timeout_s=0.1)
        assert session.submit_calls == ["old"]
        assert owner.handles == (old_handle,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_replace_rejects_forged_handle_and_foreign_session_object_before_submit() -> None:
    async def scenario() -> None:
        session = _PreemptingSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)
        forged = replace(old_handle)
        with pytest.raises(RuntimeError, match="handle is not owned"):
            await owner.replace(session, forged, _chunk("new"), timeout_s=0.1)
        same_id_foreign = _PreemptingSession()
        assert same_id_foreign.session_id == session.session_id
        with pytest.raises(RuntimeError, match="different scoped control session"):
            await owner.replace(same_id_foreign, old_handle, _chunk("new"), timeout_s=0.1)
        assert session.submit_calls == ["old"]
        assert same_id_foreign.submit_calls == []
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_replace_admission_failure_releases_confirmed_successor_but_not_predecessor() -> None:
    class AdmissionFailure(_PendingSubmission):
        async def wait_admitted_async(self, timeout: float | None = None) -> object:
            del timeout
            raise RuntimeError("admission failed")

    class AdmissionFailureSession(_PreemptingSession):
        async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
            del planning_submission
            self.submit_calls.append(chunk.chunk_id)
            submission = _PendingSubmission(chunk) if len(self.submit_calls) == 1 else AdmissionFailure(chunk)
            self.submissions[chunk.chunk_id] = submission
            return submission

    async def scenario() -> None:
        session = AdmissionFailureSession(preempt_on_successor=False)
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)
        with pytest.raises(RuntimeError, match="admission failed"):
            await owner.replace(session, old_handle, _chunk("new"), timeout_s=0.1)
        assert session.cancel_calls == ["new"]
        assert owner.handles == (old_handle,)
        await owner.cancel_all(session, timeout_s=0.1)

    asyncio.run(scenario())


def test_replace_uncertain_admission_and_cancel_retain_both_records_until_session_close() -> None:
    class UncertainAdmission(_PendingSubmission):
        async def wait_admitted_async(self, timeout: float | None = None) -> object:
            del timeout
            raise TimeoutError("admission uncertain")

        async def wait_result_async(self, timeout: float | None = None) -> ChunkResult:
            del timeout
            raise TimeoutError("terminal uncertain")

    class UncertainSession(_PreemptingSession):
        async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
            del planning_submission
            self.submit_calls.append(chunk.chunk_id)
            submission = _PendingSubmission(chunk) if len(self.submit_calls) == 1 else UncertainAdmission(chunk)
            self.submissions[chunk.chunk_id] = submission
            return submission

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            raise TimeoutError("cancel uncertain")

    async def scenario() -> None:
        session = UncertainSession(preempt_on_successor=False)
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)
        with pytest.raises(TimeoutError, match="admission uncertain"):
            await owner.replace(session, old_handle, _chunk("new"), timeout_s=0.1)
        assert tuple(handle.chunk_id for handle in owner.handles) == ("new", "old")
        with pytest.raises(RuntimeError, match="already has a pending replacement"):
            await owner.replace(session, old_handle, _chunk("newer"), timeout_s=0.1)
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_replace_submit_caller_cancellation_retains_the_reserved_successor() -> None:
    class BlockingSubmitSession(_PreemptingSession):
        def __init__(self) -> None:
            super().__init__(preempt_on_successor=False)
            self.successor_entered = asyncio.Event()

        async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
            if self.submit_calls:
                self.submit_calls.append(chunk.chunk_id)
                self.successor_entered.set()
                await asyncio.Future()
            return await super().submit(chunk, planning_submission=planning_submission)

    async def scenario() -> None:
        session = BlockingSubmitSession()
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)
        replacing = asyncio.create_task(owner.replace(session, old_handle, _chunk("new"), timeout_s=1.0))
        await session.successor_entered.wait()
        replacing.cancel()
        with pytest.raises(asyncio.CancelledError):
            await replacing
        assert tuple(handle.chunk_id for handle in owner.handles) == ("new", "old")
        await session.close(0.1)
        owner.release_after_session_close(session)
        assert owner.handles == ()

    asyncio.run(scenario())


def test_replace_caller_cancellation_after_admission_retains_both_owned_records() -> None:
    async def scenario() -> None:
        session = _PreemptingSession(preempt_on_successor=False)
        owner = BoundedExecutionOwner(max_inflight=1)
        old_handle = await owner.submit(session, _chunk("old"), admission_timeout_s=0.1)
        replacing = asyncio.create_task(owner.replace(session, old_handle, _chunk("new"), timeout_s=10.0))
        await session.submissions["old"].result_wait_entered.wait()
        replacing.cancel()
        with pytest.raises(asyncio.CancelledError):
            await replacing
        assert tuple(handle.chunk_id for handle in owner.handles) == ("new", "old")
        with pytest.raises(RuntimeError, match="pending replacement"):
            await owner.wait_terminal(old_handle, timeout_s=0.1)
        await owner.cancel_all(session, timeout_s=0.1)
        assert owner.handles == ()

    asyncio.run(scenario())


class _Backend:
    def __init__(self) -> None:
        self.tick = 0
        self.sim_time = 0.0

    def prepare(self, plan: object, *, seed: int) -> BackendTick:
        del plan, seed
        return BackendTick(0, 0.0)

    def reset(self, *, seed: int) -> BackendTick:
        del seed
        self.tick = 0
        self.sim_time = 0.0
        return BackendTick(0, 0.0)

    def step(self) -> BackendTick:
        self.tick += 1
        self.sim_time += 0.01
        return BackendTick(self.tick, self.sim_time)

    def read_observation(self, entity_id: str, provider_key: str) -> object:
        raise AssertionError(f"unexpected observation read {entity_id}:{provider_key}")

    def close(self) -> None:
        pass


class _DependencyProvider:
    def current(self, *, generation: int, scopes: tuple[str, ...]) -> WorldDependencyStamp:
        return WorldDependencyStamp(
            generation,
            "scene-static",
            "collision-static",
            tuple((scope, f"revision-{scope}") for scope in scopes),
        )


class _Actuation(AuthorityActuationPort):
    def apply_control(self, frame) -> None:
        del frame

    def apply_terminal(self, resources: ResourceSet, policy: TerminalPolicy) -> None:
        del resources, policy

    def controller_converged(self, controller: ControllerId, resource: ActuatorResource) -> bool:
        del controller, resource
        return False


class _AsyncSession:
    def __init__(self, root) -> None:
        self._root = root
        assert isinstance(self, ScopedControlSession)

    @property
    def session_id(self) -> str:
        return self._root.session_id

    @property
    def run_id(self) -> str:
        return self._root.run_id

    @property
    def source_id(self) -> str:
        return self._root.source_id

    @property
    def closed(self) -> bool:
        return self._root.closed

    @property
    def state(self):
        return self._root.state

    async def submit(self, chunk: ControlChunk, *, planning_submission: object | None = None):
        return await self._root.submit_async(chunk, planning_submission=planning_submission)

    async def cancel(self, chunk_id: str, timeout: float | None = None):
        return await self._root.cancel_async(chunk_id, timeout)

    async def heartbeat(self, timeout: float | None = None):
        return await self._root.heartbeat_async(timeout)

    async def observe(self, timeout: float | None = None):
        return await self._root.observe_async(timeout)

    async def query(self, chunk_id: str, timeout: float | None = None):
        return await self._root.query_async(chunk_id, timeout)

    async def close(self, timeout: float | None = None) -> None:
        await self._root.close_async(timeout)


def test_real_core_executor_self_preempts_at_authority_boundary() -> None:
    async def scenario() -> None:
        backend = _Backend()
        holder: dict[str, RuntimeKernel] = {}
        executor = ControlChunkExecutor(
            "run-1",
            controller_registry=default_passthrough_registry(),
            dependency_provider=_DependencyProvider(),
            authority_submitter=lambda command, **kwargs: holder["runtime"].submit_authority(command, **kwargs),
        )
        runtime = RuntimeKernel(
            SimpleNamespace(runtime={"seed": 7, "physics_hz": 100.0}),
            backend,
            run_id="run-1",
            authority_participants=(ControlAuthorityDriver(executor, _Actuation()).participant_spec(),),
        )
        holder["runtime"] = runtime
        executor.request_start().result(1.0)
        runtime.prepare(timeout=1.0)
        runtime.start(timeout=1.0)
        runtime.pause(timeout=1.0)
        runtime.reset(timeout=1.0)
        root = (
            ControlService(executor)
            .bind_session_factory(
                SessionPolicy(
                    principal_id="plugin:model",
                    source_id="model",
                    allowed_resources=ResourceSet((_ARM,)),
                    observation_channels=(),
                    precedence_tier=0,
                    may_preempt=True,
                )
            )
            .open_session()
        )
        session = _AsyncSession(root)
        owner = BoundedExecutionOwner(max_inflight=1)
        try:
            context = await session.observe(1.0)
            old = replace(
                _chunk("old", session_id=session.session_id),
                generation=context.generation,
                dependency=context.dependency,
                observation=context.observation_ref,
            )
            old_handle = await owner.submit(session, old, admission_timeout_s=1.0)
            await asyncio.to_thread(runtime.single_step, timeout=1.0)
            old_progress = owner.progress(old_handle)
            assert old_progress.applied_frames == 1
            assert old_progress.status is ChunkStatus.RUNNING
            context = await session.observe(1.0)
            new = replace(
                _chunk("new", session_id=session.session_id),
                generation=context.generation,
                dependency=context.dependency,
                observation=context.observation_ref,
            )
            replacing = asyncio.create_task(owner.replace(session, old_handle, new, timeout_s=1.0))
            for _ in range(100):
                waiters = executor.arbitration_snapshot.waiters
                if waiters:
                    break
                await asyncio.sleep(0.001)
            assert len(executor.arbitration_snapshot.waiters) == 1
            assert executor.arbitration_snapshot.waiters[0].waiting_reason == "waiting_for_self_preemption_boundary"
            await asyncio.to_thread(runtime.single_step, timeout=1.0)
            outcome = await replacing
            assert outcome.replaced_result.status is ChunkStatus.PREEMPTED
            assert owner.handles == (outcome.replacement,)
            cancelled = await owner.cancel(session, outcome.replacement, timeout_s=1.0)
            assert cancelled.status is ChunkStatus.CANCELLED
            assert not session.closed
            assert owner.handles == ()
        finally:
            with suppress(Exception):
                await session.close(1.0)
            with suppress(Exception):
                await asyncio.to_thread(runtime.close, timeout=1.0)
            with suppress(Exception):
                await asyncio.to_thread(executor.request_close().result, 1.0)

    asyncio.run(scenario())
