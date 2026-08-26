from __future__ import annotations

import asyncio
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from _replay_fixtures import (
    FakeControl,
    FakeSession,
    replay_binding,
    runtime_context,
    target_descriptor,
    write_recording,
)

import fastsim_plugin_replay.command as command_module
from fastsim_plugin_replay.command import (
    CommandReplayRunner,
    ReplayExecutionConfig,
    load_authored_commands,
    load_source_terminal_sim_time,
)
from fastsim_plugin_replay.errors import ReplayCancelled, ReplayControlError, ReplayInputError
from fastsim_plugin_replay.offline import ReplayReader
from fastsim_plugin_replay.plugin import ReplayPlugin


def test_terminal_time_comes_from_formal_lifecycle_cut(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr", terminal_sim_time_s=2.25)
    with ReplayReader.open(source) as reader:
        commands = load_authored_commands(reader)
        terminal = load_source_terminal_sim_time(reader, commands)
        lifecycle = tuple(reader.iter_records("run.lifecycle"))

    assert terminal == 2.25
    assert len(lifecycle) == 1
    assert lifecycle[0].decoded["event_kind"] == "terminal_semantic_cut"


def test_older_fsr_without_lifecycle_cut_keeps_previous_behavior(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "old-source.fsr")
    with ReplayReader.open(source) as reader:
        commands = load_authored_commands(reader)
        assert load_source_terminal_sim_time(reader, commands) is None


def test_terminal_cut_before_last_authored_command_is_rejected(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "invalid-source.fsr", terminal_sim_time_s=0.5)
    with ReplayReader.open(source) as reader:
        commands = load_authored_commands(reader)
        with pytest.raises(ReplayInputError, match="precedes the final authored command"):
            load_source_terminal_sim_time(reader, commands)


@pytest.mark.asyncio
@pytest.mark.parametrize("execution_mode", ["sequential", "recorded_preemption"])
@pytest.mark.parametrize("speed,target_terminal_time", [(1.0, 1.7), (2.0, 1.0)])
async def test_recorded_timing_waits_for_mapped_source_terminal_cut(
    tmp_path: Path,
    execution_mode: str,
    speed: float,
    target_terminal_time: float,
) -> None:
    source = write_recording(tmp_path / "source.fsr", terminal_sim_time_s=1.5)
    with ReplayReader.open(source) as reader:
        commands = load_authored_commands(reader)
        terminal = load_source_terminal_sim_time(reader, commands)
    session = FakeSession([])
    summary = await CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("recorded_sim_time", speed, execution_mode, 2.0),
        source_terminal_sim_time_s=terminal,
    ).run()

    last_observed_time = 0.2 + session._observe_count * 0.1
    assert last_observed_time >= target_terminal_time
    assert summary.submitted == summary.terminal == 2


@pytest.mark.asyncio
async def test_as_fast_as_valid_does_not_apply_recorded_terminal_timing(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr", terminal_sim_time_s=100.0)
    with ReplayReader.open(source) as reader:
        commands = load_authored_commands(reader)
    session = FakeSession([])
    await CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("as_fast_as_valid", 1.0, "sequential", 0.1),
        source_terminal_sim_time_s=100.0,
    ).run()

    assert session._observe_count == 2


class _PausedSession(FakeSession):
    def __init__(self, *, resumed_time_s: float | None = None) -> None:
        super().__init__([])
        self.tail_wait_entered = asyncio.Event()
        self.resume = asyncio.Event()
        self.resumed_time_s = resumed_time_s

    async def observe(self, timeout: float | None = None):
        context = await super().observe(timeout)
        if self._observe_count >= 2:
            self.tail_wait_entered.set()
        sim_time_s = 0.3
        if self.resume.is_set() and self.resumed_time_s is not None:
            sim_time_s = self.resumed_time_s
        return SimpleNamespace(
            run_id=context.run_id,
            generation=context.generation,
            dependency=context.dependency,
            observation_ref=replace(context.observation_ref, sim_time_s=sim_time_s),
        )


def _one_command_runner(
    source: Path,
    session: FakeSession,
    *,
    timeout_s: float,
) -> CommandReplayRunner:
    with ReplayReader.open(source) as reader:
        commands = load_authored_commands(reader)[:1]
        terminal = load_source_terminal_sim_time(reader, commands)
    return CommandReplayRunner(
        control=FakeControl(session),
        target_descriptors=(target_descriptor(),),
        commands=commands,
        config=ReplayExecutionConfig("recorded_sim_time", 1.0, "sequential", timeout_s),
        source_terminal_sim_time_s=terminal,
    )


@pytest.mark.asyncio
async def test_paused_simulation_tail_wait_is_bounded(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr", terminal_sim_time_s=1.0)
    session = _PausedSession()
    runner = _one_command_runner(source, session, timeout_s=0.03)

    with pytest.raises(ReplayControlError, match="timed out waiting for recorded simulation time"):
        await asyncio.wait_for(runner.run(), timeout=0.5)
    assert session.tail_wait_entered.is_set()
    assert session.closed is True


@pytest.mark.asyncio
async def test_tail_wait_keeps_heartbeat_alive_and_resumes_after_pause(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    source = write_recording(tmp_path / "source.fsr", terminal_sim_time_s=1.0)
    session = _PausedSession(resumed_time_s=1.2)
    runner = _one_command_runner(source, session, timeout_s=1.0)
    monkeypatch.setattr(command_module, "_HEARTBEAT_INTERVAL_S", 0.005)

    task = asyncio.create_task(runner.run())
    await asyncio.wait_for(session.tail_wait_entered.wait(), timeout=0.5)
    await asyncio.sleep(0.03)
    assert session.heartbeats >= 3
    session.resume.set()
    summary = await asyncio.wait_for(task, timeout=0.5)

    assert summary.submitted == summary.terminal == 1
    assert session.closed is True


@pytest.mark.asyncio
async def test_tail_wait_can_be_cancelled_without_leaking_session(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr", terminal_sim_time_s=1.0)
    session = _PausedSession()
    runner = _one_command_runner(source, session, timeout_s=1.0)

    task = asyncio.create_task(runner.run())
    await asyncio.wait_for(session.tail_wait_entered.wait(), timeout=0.5)
    await runner.cancel()
    with pytest.raises(ReplayCancelled):
        await asyncio.wait_for(task, timeout=0.5)

    assert session.closed is True
    assert runner._keepalive_task is None


@pytest.mark.asyncio
async def test_managed_plugin_passes_terminal_cut_to_runner(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr", terminal_sim_time_s=1.5)
    binding = replay_binding(source)
    binding.config["timing"]["mode"] = "recorded_sim_time"
    session = FakeSession([])
    context, lifecycle, _ = runtime_context(source, binding, FakeControl(session))
    plugin = ReplayPlugin(binding)

    await plugin.prepare(context)
    await plugin.start()
    assert plugin._task is not None
    await plugin._task

    assert 0.2 + session._observe_count * 0.1 >= 1.7
    assert len(lifecycle.requests) == 1
    assert lifecycle.requests[0].outcome == "succeeded"
    await plugin.close()
