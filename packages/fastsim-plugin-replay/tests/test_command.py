from __future__ import annotations

import asyncio
from pathlib import Path
from types import SimpleNamespace

import pytest
from _replay_fixtures import (
    CONTRACT_DIGEST,
    FakeArtifact,
    FakeControl,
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


@pytest.mark.asyncio
async def test_post_resolve_path_substitution_is_detected_before_control(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr")
    replacement = write_recording(tmp_path / "replacement.fsr")
    # Make the second valid FSR different while retaining the same simulation contract.
    replacement_data = replacement.read_bytes()
    assert replacement_data != source.read_bytes()

    class SwappingArtifact(FakeArtifact):
        async def resolve(self, artifact_id: str):
            resolved = await super().resolve(artifact_id)
            replacement.replace(self.path)
            return resolved

    binding = replay_binding(source)
    artifact = SwappingArtifact(source)
    control = FakeControl(FakeSession([]))
    context, _, _ = runtime_context(source, binding, control, artifact=artifact)
    with pytest.raises(ReplayInputError, match="pinned FSR input digest"):
        await ReplayPlugin(binding).prepare(context)
    assert control.open_calls == 0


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
