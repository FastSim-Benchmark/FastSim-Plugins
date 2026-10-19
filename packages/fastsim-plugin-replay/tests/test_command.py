from __future__ import annotations

import asyncio
from pathlib import Path
from types import SimpleNamespace

import pytest
from _replay_fixtures import (
    CONTRACT_DIGEST,
    FakeArtifact,
    FakeControl,
    FakeLifecycle,
    FakeSession,
    make_chunk,
    replay_binding,
    runtime_context,
    target_descriptor,
    write_recording,
)
from fastsim.control import CompletionPolicy, InterpolationMode, TerminalPolicy

import fastsim_plugin_replay.command as command_module
from fastsim_plugin_replay.command import (
    CommandReplayRunner,
    ReplayExecutionConfig,
    load_authored_commands,
    verify_simulation_contract,
)
from fastsim_plugin_replay.errors import (
    ReplayCancelled,
    ReplayCompatibilityError,
    ReplayControlError,
    ReplayInputError,
)
from fastsim_plugin_replay.offline import ReplayReader
from fastsim_plugin_replay.plugin import ReplayPlugin, _parse_config


@pytest.mark.asyncio
async def test_sequential_replay_uses_fresh_authority_and_waits_each_result(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    log: list[str] = []
    session = FakeSession(log)
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    summary = await runner.run()
    assert summary.submitted == summary.terminal == 2
    assert log[:-1] == [
        "submit:replay-00000001-" + commands[0].source_digest[:16],
        "admit:replay-00000001-" + commands[0].source_digest[:16],
        "result:replay-00000001-" + commands[0].source_digest[:16],
        "submit:replay-00000002-" + commands[1].source_digest[:16],
        "admit:replay-00000002-" + commands[1].source_digest[:16],
        "result:replay-00000002-" + commands[1].source_digest[:16],
    ]
    assert session.closed is True
    for index, chunk in enumerate(session.chunks, 1):
        assert chunk.run_id == "target-run"
        assert chunk.session_id == "fresh-session"
        assert chunk.generation == 9
        assert chunk.dependency.scene_revision == "fresh-scene"
        assert chunk.observation.run_id == "target-run"
        assert chunk.tracks[0].resource.entity_id.value == "target.robot"
        assert chunk.tracks[0].frames[0].axes == ("joint_a", "joint_b")
        assert chunk.tracks[0].frames[0].values == (index + 0.1, index + 0.2)
        assert chunk.provenance.details["original_chunk_id"] == f"source-chunk-{index}"


@pytest.mark.asyncio
async def test_session_heartbeat_continues_while_waiting_for_a_chunk_result(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    entered = asyncio.Event()
    release = asyncio.Event()

    class SlowSession(FakeSession):
        async def submit(self, chunk, *, planning_submission=None):
            base = await super().submit(chunk, planning_submission=planning_submission)

            class SlowSubmission:
                async def wait_admitted_async(self, timeout: float):
                    return await base.wait_admitted_async(timeout)

                async def wait_result_async(self, timeout: float):
                    entered.set()
                    await release.wait()
                    return await base.wait_result_async(timeout)

            return SlowSubmission()

    monkeypatch.setattr(command_module, "_HEARTBEAT_INTERVAL_S", 0.005)
    session = SlowSession([])
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    task = asyncio.create_task(runner.run())
    await asyncio.wait_for(entered.wait(), timeout=1.0)
    await asyncio.sleep(0.04)
    assert session.heartbeats >= 3
    assert set(session.heartbeat_timeouts) == {0.5}
    release.set()
    summary = await asyncio.wait_for(task, timeout=1.0)
    assert summary.submitted == summary.terminal == 2
    assert session.closed is True
    assert runner._keepalive_task is None


@pytest.mark.asyncio
async def test_session_heartbeat_failure_aborts_replay_and_closes_the_session(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    entered = asyncio.Event()

    class FailingSession(FakeSession):
        async def submit(self, chunk, *, planning_submission=None):
            base = await super().submit(chunk, planning_submission=planning_submission)

            class SlowSubmission:
                async def wait_admitted_async(self, timeout: float):
                    return await base.wait_admitted_async(timeout)

                async def wait_result_async(self, timeout: float):
                    entered.set()
                    await asyncio.Event().wait()
                    raise AssertionError("unreachable")

            return SlowSubmission()

        async def heartbeat(self, timeout: float | None = None):
            raise RuntimeError("heartbeat transport failed")

    session = FailingSession([])
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    with pytest.raises(ReplayControlError, match="heartbeat failed"):
        await asyncio.wait_for(runner.run(), timeout=1.0)
    assert entered.is_set()
    assert session.closed is True


@pytest.mark.asyncio
async def test_recorded_preemption_admits_all_before_waiting_results(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    log: list[str] = []
    session = FakeSession(log, statuses=("preempted", "succeeded"))
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("recorded_sim_time", 1.0, "recorded_preemption", 2.0),
    )
    await runner.run()
    first_result = next(index for index, value in enumerate(log) if value.startswith("result:"))
    second_admission = max(index for index, value in enumerate(log) if value.startswith("admit:"))
    assert second_admission < first_result
    assert session.chunks[0].timing.start_mode.value == "next_control_tick"
    assert session.chunks[1].timing.start_mode.value == "absolute_sim_time"
    assert session.chunks[1].timing.start_sim_time_s == pytest.approx(1.2)


@pytest.mark.asyncio
async def test_recorded_preemption_bounds_active_submissions(tmp_path: Path) -> None:
    chunks = tuple(make_chunk(index) for index in range(1, 11))
    path = write_recording(tmp_path / "bounded.fsr", chunks=chunks)
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)

    class TrackingSession(FakeSession):
        def __init__(self) -> None:
            super().__init__([])
            self.active = 0
            self.max_active = 0

        async def submit(self, chunk, *, planning_submission=None):
            base = await super().submit(chunk, planning_submission=planning_submission)
            self.active += 1
            self.max_active = max(self.max_active, self.active)
            owner = self

            class TrackingSubmission:
                async def wait_admitted_async(self, timeout: float):
                    return await base.wait_admitted_async(timeout)

                async def wait_result_async(self, timeout: float):
                    try:
                        return await base.wait_result_async(timeout)
                    finally:
                        owner.active -= 1

            return TrackingSubmission()

    session = TrackingSession()
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "recorded_preemption", 2.0, max_in_flight=3),
    )

    summary = await runner.run()

    assert summary.submitted == summary.terminal == 10
    assert session.max_active == 3
    assert session.active == 0


@pytest.mark.asyncio
async def test_recorded_preemption_window_one_rejects_unexplained_preemption(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "window-one.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    runner = CommandReplayRunner(
        control=FakeControl(FakeSession([], statuses=("preempted",))),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig(
            "as_fast_as_valid",
            1.0,
            "recorded_preemption",
            2.0,
            max_in_flight=1,
        ),
    )

    with pytest.raises(ReplayControlError, match="status='preempted'"):
        await runner.run()


@pytest.mark.asyncio
async def test_cancel_uses_one_deadline_and_bounded_concurrency(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)

    class StalledCancelSession(FakeSession):
        def __init__(self) -> None:
            super().__init__([])
            self.active_cancels = 0
            self.max_active_cancels = 0
            self.cancel_calls = 0

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            self.cancel_calls += 1
            self.active_cancels += 1
            self.max_active_cancels = max(self.max_active_cancels, self.active_cancels)
            try:
                await asyncio.Event().wait()
            finally:
                self.active_cancels -= 1

    session = StalledCancelSession()
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "recorded_preemption", 2.0, max_in_flight=4),
    )
    runner._session = session
    runner._submitted = {f"chunk-{index}": object() for index in range(50)}

    started = asyncio.get_running_loop().time()
    await runner.cancel(timeout_s=0.08)
    elapsed = asyncio.get_running_loop().time() - started

    assert elapsed < 0.15
    assert session.max_active_cancels <= 4
    assert session.cancel_calls <= 4
    assert session.closed is True


@pytest.mark.asyncio
async def test_cancellation_resistant_ticket_cannot_extend_absolute_deadline(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    release = asyncio.Event()

    class ResistantTicket:
        async def async_result(self, timeout: float):
            del timeout
            while not release.is_set():
                try:
                    await release.wait()
                except asyncio.CancelledError:
                    continue
            return None

    class ResistantTicketSession(FakeSession):
        async def cancel(self, chunk_id: str, timeout: float | None = None):
            del chunk_id, timeout
            return ResistantTicket()

    session = ResistantTicketSession([])
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "recorded_preemption", 2.0),
    )
    runner._session = session
    runner._submitted = {"stubborn-ticket": object()}

    started = asyncio.get_running_loop().time()
    await runner.cancel(timeout_s=0.08)
    elapsed = asyncio.get_running_loop().time() - started

    assert elapsed < 0.15
    assert session.closed is True
    assert runner._cleanup_tasks
    release.set()
    await asyncio.sleep(0)
    await asyncio.sleep(0)
    assert not runner._cleanup_tasks


@pytest.mark.asyncio
async def test_cancellation_resistant_close_is_tracked_for_retry_without_deadline_overrun(
    tmp_path: Path,
) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    release = asyncio.Event()

    class ResistantCloseSession(FakeSession):
        async def close(self, timeout: float | None = None):
            del timeout
            while not release.is_set():
                try:
                    await release.wait()
                except asyncio.CancelledError:
                    continue
            self.closed = True

    session = ResistantCloseSession([])
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    runner._session = session

    started = asyncio.get_running_loop().time()
    with pytest.raises(TimeoutError, match="closing Replay control session"):
        await runner.cancel(timeout_s=0.08)
    elapsed = asyncio.get_running_loop().time() - started

    assert elapsed < 0.15
    assert runner._session is session
    assert runner._session_close_task is not None

    release.set()
    await runner.cancel(timeout_s=0.08)
    assert runner._session is None
    assert runner._session_close_task is None


@pytest.mark.asyncio
async def test_cancel_tracks_and_bounds_session_open_race(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    release = asyncio.Event()
    started_open = asyncio.Event()
    session = FakeSession([])

    class ResistantOpenControl(FakeControl):
        async def open_session(self, timeout: float | None = None):
            del timeout
            started_open.set()
            while not release.is_set():
                try:
                    await release.wait()
                except asyncio.CancelledError:
                    continue
            return session

    runner = CommandReplayRunner(
        control=ResistantOpenControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    run_task = asyncio.create_task(runner.run())
    await started_open.wait()

    started = asyncio.get_running_loop().time()
    with pytest.raises(TimeoutError, match="stopping Replay session opening"):
        await runner.cancel(timeout_s=0.08)
    elapsed = asyncio.get_running_loop().time() - started

    assert elapsed < 0.15
    assert runner._opening_task is not None
    release.set()
    with pytest.raises(ReplayCancelled):
        await run_task
    assert session.closed is True
    assert runner._opening_task is None


@pytest.mark.asyncio
async def test_cancellation_resistant_operation_cannot_starve_session_close(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    session = FakeSession([])
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    release = asyncio.Event()

    async def ignore_cancellation() -> int:
        while not release.is_set():
            try:
                await release.wait()
            except asyncio.CancelledError:
                continue
        return 0

    operation = asyncio.create_task(ignore_cancellation())
    runner._operation_task = operation
    runner._session = session
    await asyncio.sleep(0)

    started = asyncio.get_running_loop().time()
    with pytest.raises(TimeoutError, match="stopping Replay command operation"):
        await runner.cancel(timeout_s=0.08)
    elapsed = asyncio.get_running_loop().time() - started

    assert elapsed < 0.15
    assert session.closed is True
    assert runner._session is None
    assert runner._operation_task is operation

    release.set()
    await operation
    await runner.cancel(timeout_s=0.08)
    assert runner._operation_task is None


@pytest.mark.asyncio
async def test_failed_background_tasks_clear_handles_and_cancel_remains_idempotent(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    session = FakeSession([])
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )

    async def fail_operation() -> int:
        raise ReplayControlError("injected operation failure")

    async def fail_keepalive() -> None:
        raise ReplayControlError("injected keepalive failure")

    runner._operation_task = asyncio.create_task(fail_operation())
    runner._keepalive_task = asyncio.create_task(fail_keepalive())
    runner._session = session
    await asyncio.sleep(0)

    with pytest.raises(ReplayControlError, match="operation failure"):
        await runner.cancel(timeout_s=0.08)

    assert runner._operation_task is None
    assert runner._keepalive_task is None
    assert runner._session is None
    assert session.closed is True
    await runner.cancel(timeout_s=0.08)


@pytest.mark.asyncio
async def test_failed_session_close_retains_handle_for_idempotent_retry(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)

    class RetryCloseSession(FakeSession):
        def __init__(self) -> None:
            super().__init__([])
            self.close_calls = 0

        async def close(self, timeout: float | None = None):
            self.close_calls += 1
            if self.close_calls == 1:
                raise TimeoutError("injected close timeout")
            await super().close(timeout)

    session = RetryCloseSession()
    runner = CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    runner._session = session

    with pytest.raises(TimeoutError, match="injected close timeout"):
        await runner.cancel(timeout_s=0.1)
    assert runner._session is session
    assert session.closed is False

    await runner.cancel(timeout_s=0.1)
    assert runner._session is None
    assert session.closed is True
    assert session.close_calls == 2


@pytest.mark.asyncio
async def test_cross_generation_authored_control_is_rejected_before_session_open(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "multi-generation.fsr", authored_generations=(1, 2))
    binding = replay_binding(path)
    control = FakeControl(FakeSession([]))
    context, _, _ = runtime_context(path, binding, control)

    with pytest.raises(ReplayInputError, match="multiple source generations"):
        await ReplayPlugin(binding).prepare(context)

    assert control.open_calls == 0


@pytest.mark.asyncio
async def test_plugin_cleanup_and_completion_flags_advance_only_after_success(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    binding = replay_binding(path)
    context, _, _ = runtime_context(path, binding, FakeControl(FakeSession([])))

    class FailOnceLifecycle(FakeLifecycle):
        def __init__(self) -> None:
            super().__init__()
            self.calls = 0
            self.attempts = []

        async def request_completion(self, request):
            self.calls += 1
            self.attempts.append(request)
            if self.calls == 1:
                raise TimeoutError("injected completion timeout")
            return await super().request_completion(request)

    lifecycle = FailOnceLifecycle()
    context.services.values["run.lifecycle"] = lifecycle
    plugin = ReplayPlugin(binding)
    await plugin.prepare(context)
    retained_runner = plugin._runner

    with pytest.raises(TimeoutError, match="injected completion timeout"):
        await plugin.close()
    assert plugin._stopped is False
    assert plugin._closed is False
    assert plugin._completion_requested is False
    assert plugin._pending_completion is not None
    assert plugin._runner is retained_runner

    await plugin.close()
    assert plugin._stopped is True
    assert plugin._closed is True
    assert plugin._completion_requested is True
    assert plugin._pending_completion is None
    assert lifecycle.calls == 2
    assert len(lifecycle.requests) == 1
    assert [request.outcome for request in lifecycle.attempts] == ["cancelled", "cancelled"]
    assert [request.request_id for request in lifecycle.attempts] == [
        "replay-cancelled",
        "replay-cancelled",
    ]


@pytest.mark.asyncio
async def test_plugin_retries_session_close_after_runner_task_has_finished(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    binding = replay_binding(path)

    class RetryCloseSession(FakeSession):
        def __init__(self) -> None:
            super().__init__([])
            self.close_calls = 0

        async def close(self, timeout: float | None = None):
            self.close_calls += 1
            if self.close_calls == 1:
                raise TimeoutError("injected first close failure")
            await super().close(timeout)

    session = RetryCloseSession()
    context, lifecycle, _ = runtime_context(path, binding, FakeControl(session))
    plugin = ReplayPlugin(binding)
    await plugin.prepare(context)
    await plugin.start()
    assert plugin._task is not None
    await plugin._task

    assert session.closed is False
    assert plugin._runner is not None
    assert plugin._runner._session is session
    assert lifecycle.requests[0].outcome == "failed"

    await plugin.close()

    assert session.close_calls == 2
    assert session.closed is True
    assert plugin._stopped is True
    assert plugin._closed is True


@pytest.mark.asyncio
async def test_failed_fresh_result_fails_replay(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(path) as reader:
        commands = load_authored_commands(reader)
    runner = CommandReplayRunner(
        control=FakeControl(FakeSession([], statuses=("failed",))),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 2.0),
    )
    with pytest.raises(ReplayControlError, match="fresh ChunkResult failed"):
        await runner.run()


def test_applied_frames_are_never_accepted_as_commands(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "applied.fsr", include_control=False, applied_only=True)
    with ReplayReader.open(path) as reader, pytest.raises(ReplayInputError, match="applied frames"):
        load_authored_commands(reader)


@pytest.mark.parametrize("bad_digest", ["g" * 64, "A" * 64, True])
def test_simulation_contract_rejects_noncanonical_source_digest(bad_digest: object) -> None:
    target = SimpleNamespace(simulation_contract_digest=CONTRACT_DIGEST)
    with pytest.raises(ReplayCompatibilityError, match="source FSR manifest"):
        verify_simulation_contract({"simulation_contract_digest": bad_digest}, target)


@pytest.mark.parametrize("bad_digest", ["g" * 64, "A" * 64, True])
def test_simulation_contract_rejects_noncanonical_target_digest(bad_digest: object) -> None:
    target = SimpleNamespace(simulation_contract_digest=bad_digest)
    with pytest.raises(ReplayCompatibilityError, match="target run manifest"):
        verify_simulation_contract({"simulation_contract_digest": CONTRACT_DIGEST}, target)


def test_simulation_contract_prefers_replay_contract_digest() -> None:
    source = {
        "simulation_contract_digest": "b" * 64,
        "replay_contract_digest": CONTRACT_DIGEST,
    }
    target = SimpleNamespace(
        simulation_contract_digest="c" * 64,
        replay_contract_digest=CONTRACT_DIGEST,
    )

    verify_simulation_contract(source, target)


def test_simulation_contract_rejects_replay_contract_difference() -> None:
    source = {
        "simulation_contract_digest": CONTRACT_DIGEST,
        "replay_contract_digest": "b" * 64,
    }
    target = SimpleNamespace(
        simulation_contract_digest=CONTRACT_DIGEST,
        replay_contract_digest="c" * 64,
    )

    with pytest.raises(ReplayCompatibilityError, match="replay contracts differ"):
        verify_simulation_contract(source, target)


@pytest.mark.parametrize("missing_side", ["source", "target"])
def test_simulation_contract_rejects_one_sided_replay_contract(missing_side: str) -> None:
    source = {"simulation_contract_digest": CONTRACT_DIGEST, "replay_contract_digest": "b" * 64}
    target = SimpleNamespace(
        simulation_contract_digest=CONTRACT_DIGEST,
        replay_contract_digest="b" * 64,
    )
    if missing_side == "source":
        del source["replay_contract_digest"]
    else:
        delattr(target, "replay_contract_digest")

    with pytest.raises(ReplayCompatibilityError, match=f"{missing_side} .* replay_contract_digest"):
        verify_simulation_contract(source, target)


def test_historical_source_does_not_require_physics_integration_contract() -> None:
    source = {"simulation_contract_digest": CONTRACT_DIGEST, "rates": {"physics_hz": 60}}
    target = SimpleNamespace(
        simulation_contract_digest=CONTRACT_DIGEST,
        rates={"physics_integration_contract_digest": "b" * 64},
    )

    verify_simulation_contract(source, target)


def test_physics_integration_contract_matches() -> None:
    source = {
        "simulation_contract_digest": CONTRACT_DIGEST,
        "rates": {"physics_integration_contract_digest": "b" * 64},
    }
    target = SimpleNamespace(
        simulation_contract_digest=CONTRACT_DIGEST,
        rates={"physics_integration_contract_digest": "b" * 64},
    )

    verify_simulation_contract(source, target)


@pytest.mark.parametrize("target_rates", [None, {}, {"physics_integration_contract_digest": "c" * 64}])
def test_declared_physics_integration_contract_requires_matching_target(target_rates: object) -> None:
    source = {
        "simulation_contract_digest": CONTRACT_DIGEST,
        "rates": {"physics_integration_contract_digest": "b" * 64},
    }
    target = SimpleNamespace(simulation_contract_digest=CONTRACT_DIGEST, rates=target_rates)

    with pytest.raises(ReplayCompatibilityError, match="physics integration"):
        verify_simulation_contract(source, target)


@pytest.mark.parametrize("bad_digest", ["g" * 64, "A" * 64, True])
def test_physics_integration_contract_rejects_noncanonical_source(bad_digest: object) -> None:
    source = {
        "simulation_contract_digest": CONTRACT_DIGEST,
        "rates": {"physics_integration_contract_digest": bad_digest},
    }
    target = SimpleNamespace(simulation_contract_digest=CONTRACT_DIGEST, rates={})

    with pytest.raises(ReplayCompatibilityError, match="source FSR manifest"):
        verify_simulation_contract(source, target)


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "case",
    [
        "resource_group",
        "ambiguous_binding",
        "frame_required",
        "frame_forbidden",
        "frame_allowed",
        "interpolation",
        "required_semantics",
        "terminal_policy",
        "controller_convergence",
    ],
)
async def test_every_target_contract_mismatch_fails_before_session_open(tmp_path: Path, case: str) -> None:
    chunks = None
    descriptors: tuple[object, ...]
    if case == "resource_group":
        descriptors = (target_descriptor(resource_group="gripper"),)
    elif case == "ambiguous_binding":
        descriptors = (
            target_descriptor(entity_id="target.left"),
            target_descriptor(entity_id="target.right"),
        )
    elif case == "frame_required":
        descriptors = (target_descriptor(frame_requirement="required", allowed_frames=("world",)),)
    elif case == "frame_forbidden":
        chunks = (make_chunk(1, frame_name="world"),)
        descriptors = (target_descriptor(),)
    elif case == "frame_allowed":
        chunks = (make_chunk(1, frame_name="map"),)
        descriptors = (target_descriptor(frame_requirement="optional", allowed_frames=("world",)),)
    elif case == "interpolation":
        chunks = (make_chunk(1, interpolation=InterpolationMode.LINEAR),)
        descriptors = (target_descriptor(supports_linear=False),)
    elif case == "required_semantics":
        descriptors = (target_descriptor(required_semantics={"projection_model": ("planar",)}),)
    elif case == "terminal_policy":
        chunks = (make_chunk(1, terminal=TerminalPolicy.ZERO),)
        descriptors = (target_descriptor(terminal_policies=("hold",)),)
    elif case == "controller_convergence":
        chunks = (make_chunk(1, completion=CompletionPolicy.CONTROLLER_DONE),)
        descriptors = (target_descriptor(supports_convergence=False),)
    else:  # pragma: no cover - pytest parameter list is closed above
        raise AssertionError(case)

    source = write_recording(tmp_path / f"{case}.fsr", chunks=chunks)
    binding = replay_binding(source)
    control = FakeControl(FakeSession([]))
    context, _, _ = runtime_context(source, binding, control, descriptors=descriptors)
    with pytest.raises(ReplayCompatibilityError):
        await ReplayPlugin(binding).prepare(context)
    assert control.open_calls == 0


@pytest.mark.asyncio
async def test_managed_plugin_requests_success_exactly_once(tmp_path: Path) -> None:
    path = write_recording(tmp_path / "source.fsr")
    binding = replay_binding(path)
    control = FakeControl(FakeSession([]))
    context, lifecycle, events = runtime_context(path, binding, control)
    plugin = ReplayPlugin(binding)
    await plugin.prepare(context)
    assert control.open_calls == 0
    await plugin.start()
    assert plugin._task is not None
    await plugin._task
    assert control.open_calls == 1
    assert len(lifecycle.requests) == 1
    assert lifecycle.requests[0].outcome == "succeeded"
    assert events.values[-1][0] == "completed"
    await plugin.stop("completed")
    await plugin.stop("completed")
    await plugin.close()
    await plugin.close()
    assert len(lifecycle.requests) == 1


@pytest.mark.asyncio
async def test_oversize_and_corrupt_inputs_fail_before_any_control_call(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr")
    for artifact in (
        FakeArtifact(source, size_bytes=source.stat().st_size + 100),
        FakeArtifact(source, digest="b" * 64),
    ):
        binding = replay_binding(source, max_bytes=source.stat().st_size)
        control = FakeControl(FakeSession([]))
        context, _, _ = runtime_context(source, binding, control, artifact=artifact)
        with pytest.raises(ValueError):
            await ReplayPlugin(binding).prepare(context)
        assert control.open_calls == 0

    corrupt = tmp_path / "corrupt.fsr"
    corrupt.write_bytes(source.read_bytes()[:-1])
    binding = replay_binding(corrupt)
    control = FakeControl(FakeSession([]))
    context, _, _ = runtime_context(corrupt, binding, control)
    with pytest.raises(ReplayInputError):
        await ReplayPlugin(binding).prepare(context)
    assert control.open_calls == 0


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "descriptor",
    [
        target_descriptor(axes_names=("wrong",)),
        target_descriptor(controller="other.controller@1"),
        target_descriptor(unit="m"),
    ],
)
async def test_target_incompatibility_fails_prepare_before_session_open(tmp_path: Path, descriptor: object) -> None:
    source = write_recording(tmp_path / "source.fsr")
    binding = replay_binding(source)
    control = FakeControl(FakeSession([]))
    context, _, _ = runtime_context(source, binding, control, descriptor=descriptor)
    with pytest.raises(ReplayCompatibilityError):
        await ReplayPlugin(binding).prepare(context)
    assert control.open_calls == 0


@pytest.mark.parametrize("bad", [True, "1", float("nan"), float("inf")])
def test_config_rejects_non_exact_or_non_finite_numbers(tmp_path: Path, bad: object) -> None:
    source = write_recording(tmp_path / "source.fsr")
    binding = replay_binding(source)
    binding.config["timing"]["speed"] = bad
    with pytest.raises((ValueError, ReplayInputError)):
        _parse_config(binding.config)
    binding.config["timing"]["speed"] = 1.0
    binding.config["execution"]["chunk_timeout_s"] = bad
    with pytest.raises((ValueError, ReplayInputError)):
        _parse_config(binding.config)


@pytest.mark.parametrize("bad", [True, 0, 1025, 1.0, "32"])
def test_config_rejects_invalid_max_in_flight(tmp_path: Path, bad: object) -> None:
    source = write_recording(tmp_path / "source.fsr")
    binding = replay_binding(source)
    binding.config["execution"]["max_in_flight"] = bad

    with pytest.raises(ReplayInputError, match="max_in_flight"):
        _parse_config(binding.config)


def test_unverified_offline_path_substitution_is_detected(tmp_path: Path) -> None:
    from fastsim_plugin_replay.offline import ReplayReader
    import hashlib

    source = write_recording(tmp_path / "source.fsr")
    expected = hashlib.sha256(source.read_bytes()).hexdigest()
    replacement = write_recording(tmp_path / "replacement.fsr")
    assert replacement.read_bytes() != source.read_bytes()
    replacement.replace(source)
    # Offline inputs remain independently verified. Runtime inputs are already
    # pinned by artifact admission and intentionally avoid a second full scan.
    with pytest.raises(ReplayInputError, match="pinned FSR input digest"):
        ReplayReader.open(source, expected_sha256=expected)


@pytest.mark.asyncio
async def test_managed_failure_and_cancel_each_request_one_terminal_outcome(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr")
    failed_binding = replay_binding(source)
    failed_control = FakeControl(FakeSession([], statuses=("failed",)))
    failed_context, failed_lifecycle, _ = runtime_context(source, failed_binding, failed_control)
    failed = ReplayPlugin(failed_binding)
    await failed.prepare(failed_context)
    await failed.start()
    assert failed._task is not None
    await failed._task
    assert len(failed_lifecycle.requests) == 1
    assert failed_lifecycle.requests[0].outcome == "failed"

    entered = asyncio.Event()
    release = asyncio.Event()

    class SlowSession(FakeSession):
        async def submit(self, chunk, *, planning_submission=None):
            base = await super().submit(chunk, planning_submission=planning_submission)

            class SlowSubmission:
                async def wait_admitted_async(self, timeout: float):
                    entered.set()
                    return await base.wait_admitted_async(timeout)

                async def wait_result_async(self, timeout: float):
                    await release.wait()
                    return await base.wait_result_async(timeout)

            return SlowSubmission()

        async def cancel(self, chunk_id: str, timeout: float | None = None):
            await asyncio.sleep(0.02)
            return await super().cancel(chunk_id, timeout)

    for _iteration in range(100):
        entered.clear()
        cancelled_binding = replay_binding(source)
        cancelled_control = FakeControl(SlowSession([]))
        cancelled_context, cancelled_lifecycle, _ = runtime_context(source, cancelled_binding, cancelled_control)
        cancelled = ReplayPlugin(cancelled_binding)
        await cancelled.prepare(cancelled_context)
        await cancelled.start()
        await entered.wait()
        await asyncio.sleep(0)
        await cancelled.stop("superseded")
        await cancelled.stop("superseded")
        await cancelled.close()
        assert len(cancelled_lifecycle.requests) == 1
        assert cancelled_lifecycle.requests[0].outcome == "cancelled"
