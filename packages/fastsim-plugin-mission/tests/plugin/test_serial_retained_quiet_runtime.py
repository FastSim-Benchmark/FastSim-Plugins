"""Known-zero C1 quiet retry keeps one sealed candidate without solver replay."""

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions.door_execution import _DeferredDoorQuietCommand

from . import test_serial_command_revalidation as runtime
from . import test_serial_quiet_pause_runtime as ticks


async def run_quiet(monkeypatch, tmp_path, mode="complete"):
    configure = runtime._configured_plugin
    original_thread = mission_module.MissionPlugin._run_retained_thread
    evidence = {"waits": [], "pauses": [], "validated": [], "captures": [], "owner": object()}

    async def configured(*args, **kwargs):
        values = await configure(*args, **kwargs)
        plugin, _, lease, _, _ = values
        capture = plugin._capture_wholebody_step

        async def captured(**kwargs):
            result = await capture(**kwargs)
            evidence["captures"].append(result)
            if evidence["waits"]:
                view = result.validated_at
                if mode == "cancel_capture":
                    raise asyncio.CancelledError("cancel quiet recapture")
                if mode == "same_capture":
                    view.capture_id = evidence["waits"][-1][0].capture_id
                elif mode == "same_tick":
                    view.publication.sim_tick = evidence["waits"][-1][0].publication.sim_tick
                elif mode == "same_observation_time":
                    view.observation_ref = replace(view.observation_ref, sim_time_s=evidence["waits"][-1][1].timestamp)
                elif mode == "generation":
                    view.generation += 1
                elif mode == "grant":
                    view.targets = ()
                elif mode == "seal":
                    result.submission = None
            return result

        async def wait(after, pause, *, session_id):
            assert lease.closed and lease.revalidation.closed
            assert session_id == plugin._session.session_id
            assert pause.prepared is evidence["owner"]
            assert pause.phase_deadline_s == 9. and pause.tracking_deadline_s == 8.
            evidence["waits"].append((after, pause))
            event = plugin._events.events[-1]
            assert event[0] == "mission.revolute_door.preflight"
            assert event[1]["reason"] == "retained_door_quiet_budget"
            assert event[1]["quiet_recaptures"] == len(evidence["waits"])
            assert event[1]["sdk_zero_applied"] is True
            assert len(plugin._session.submissions) == 1
            if mode == "cancel_wait":
                raise asyncio.CancelledError("cancel quiet wait")
            if mode == "changed_session":
                plugin._session = SimpleNamespace(session_id="changed")

        plugin._capture_wholebody_step = captured
        plugin._wait_for_door_quiet_tick = wait
        return values

    async def threaded(plugin, label, function, *args, **kwargs):
        result = await original_thread(plugin, label, function, *args, **kwargs)
        if label.startswith("wholebody-fresh-state:") and evidence["waits"] and mode == "same_state_time":
            return replace(result, timestamp=evidence["waits"][-1][1].timestamp)
        if not label.startswith("wholebody-revalidate:"):
            return result
        execution, state = args[:2]
        evidence["validated"].append((state, args[2:]))
        assert execution.steps == execution.solver_steps == execution.path_index == execution.tracker_index == 2
        assert execution.resets == 0
        execution._prepared_command = evidence["owner"]
        count = len(evidence["validated"])
        quiet = count <= 2
        if mode == "cross_sdk_budget":
            quiet = count != 2
        elif mode == "exhausted":
            quiet = True
        if not quiet:
            return result
        if mode == "target":
            first = next(iter(result.positions))
            result = replace(result, positions={**result.positions, first: result.positions[first]+.001})
        pause = _DeferredDoorQuietCommand(
            object() if mode == "owner" else evidence["owner"], result,
            state.timestamp, 9., 8., result.phase, {"reason": "retained_door_quiet_budget"},
        )
        evidence["pauses"].append(pause)
        return pause

    monkeypatch.setattr(runtime, "_configured_plugin", configured)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    runtime_mode = {"cross_sdk_budget": "exhausted", "missing_ack": "lost_reference",
                    "changed_ack": "changed_reference",
                    "partial": "partial", "unknown": "undrained_stale", "guard": "guard"}.get(mode, "complete")
    result = await runtime.run_case(monkeypatch, tmp_path, runtime_mode)
    return result, evidence


def test_quiet_recaptures_never_submit_or_replay_and_keep_frozen_22_axis_literals(monkeypatch, tmp_path):
    run, evidence = asyncio.run(run_quiet(monkeypatch, tmp_path))
    assert run.failure is None and run.result is not None
    assert len(evidence["waits"]) == 2 and len(evidence["validated"]) == 3
    assert len(run.attempts) == 3 and len(run.session.submissions) == 2
    assert run.attempts[1][0].tracks[0].frames == run.attempts[2][0].tracks[0].frames
    assert len(run.captures) == 6 and all(seal.closed for seal in run.seals)
    execution, = run.executions
    assert execution.prepared_calls == 1 and execution.resets == 0
    assert execution.steps == 3 and execution.solver_steps == execution.path_index == execution.tracker_index == 2
    frozen = [rows for _, rows in execution.revalidations]
    assert frozen == [frozen[0]]*3
    events = [data for topic, data in run.plugin._events.events
              if topic == "mission.revolute_door.command_revalidated"]
    assert len(events) == 1


@pytest.mark.parametrize("mode,waits,validations,attempts", [
    ("exhausted", 2, 3, 2), ("cross_sdk_budget", 2, 4, 3),
])
def test_quiet_count_is_bounded_across_same_candidate_sdk_retries(
    monkeypatch, tmp_path, mode, waits, validations, attempts,
):
    run, evidence = asyncio.run(run_quiet(monkeypatch, tmp_path, mode))
    assert isinstance(run.failure, RuntimeError) and "bounded quiet recaptures" in str(run.failure)
    assert len(evidence["waits"]) == waits and len(evidence["validated"]) == validations
    assert len(run.attempts) == attempts and len(run.session.submissions) == 1
    assert run.executions[0].solver_steps == 2 and not run.jaw_calls


@pytest.mark.parametrize("mode", ["owner", "target", "missing_ack", "changed_ack"])
def test_quiet_result_requires_same_candidate_owner_literals_and_actual_ack(monkeypatch, tmp_path, mode):
    run, evidence = asyncio.run(run_quiet(monkeypatch, tmp_path, mode))
    assert isinstance(run.failure, PluginContractError) and not evidence["waits"]
    assert len(run.attempts) == 2 and len(run.session.submissions) == 1


@pytest.mark.parametrize("mode", ["same_capture", "same_tick", "same_observation_time", "same_state_time",
                                   "generation", "grant", "seal", "changed_session"])
def test_quiet_recapture_requires_new_identity_time_grant_and_seal(monkeypatch, tmp_path, mode):
    run, evidence = asyncio.run(run_quiet(monkeypatch, tmp_path, mode))
    assert isinstance(run.failure, PluginContractError) and len(evidence["waits"]) == 1
    assert len(evidence["validated"]) == 1 and len(run.attempts) == 2


@pytest.mark.parametrize("mode", ["cancel_wait", "cancel_capture"])
def test_cancel_closes_pending_quiet_capture_without_fake_ack_or_history_commit(monkeypatch, tmp_path, mode):
    run, evidence = asyncio.run(run_quiet(monkeypatch, tmp_path, mode))
    assert isinstance(run.failure, asyncio.CancelledError) and len(evidence["waits"]) == 1
    assert all(seal.closed for seal in run.seals) and run.executions[0].closed
    assert len(run.attempts) == 2 and len(run.session.submissions) == 1 and not run.jaw_calls
    assert run.executions[0].solver_steps == 2


@pytest.mark.parametrize("mode", ["partial", "unknown", "guard"])
def test_unknown_partial_and_nonquiet_failure_never_enter_quiet_wait(monkeypatch, tmp_path, mode):
    run, evidence = asyncio.run(run_quiet(monkeypatch, tmp_path, mode))
    assert run.failure is not None and not evidence["waits"] and not evidence["pauses"]
    assert len(run.attempts) == 2 and len(run.session.submissions) == 1


@pytest.mark.parametrize("mode", ["phase", "tracking", "cancel", "generation", "session"])
def test_private_quiet_wait_preserves_existing_deadline_and_cancel_contract(mode):
    plugin, after, original, subscription = ticks.wait_fixture(mode)
    pause = _DeferredDoorQuietCommand(object(), None, original.timestamp, original.phase_deadline_s,
                                      original.tracking_deadline_s, original.phase, {})
    expected = (asyncio.CancelledError if mode == "cancel" else RuntimeError
                if mode in {"phase", "tracking"} else PluginContractError)
    with pytest.raises(expected):
        asyncio.run(plugin._wait_for_door_quiet_tick(after, pause, session_id="session"))
    assert subscription.closed


@pytest.mark.parametrize("changed_inner", [False, True])
def test_quiet_window_keeps_all_physical_frames_pending_until_one_full_ack(monkeypatch, tmp_path, changed_inner):
    from . import test_reference_window_runtime as window_runtime

    original_thread = mission_module.MissionPlugin._run_retained_thread
    original_capture = mission_module.MissionPlugin._capture_wholebody_step
    pauses = []
    owner = object()

    async def captured(plugin, **kwargs):
        result = await original_capture(plugin, **kwargs)
        view = result.validated_at
        view.publication = SimpleNamespace(sim_tick=view.observation_ref.sim_tick)
        return result

    async def threaded(plugin, label, function, *args, **kwargs):
        result = await original_thread(plugin, label, function, *args, **kwargs)
        if label.startswith("wholebody-revalidate:") and not pauses:
            execution, state = args[:2]
            execution._prepared_command = owner
            if changed_inner:
                window = result.reference_window
                frames = list(window.frames)
                row = dict(frames[1].positions)
                name = next(iter(row))
                row[name] += .001
                frames[1] = replace(frames[1], positions=row)
                result = replace(result, reference_window=replace(window, frames=tuple(frames)))
            pause = _DeferredDoorQuietCommand(owner, result, state.timestamp, 5., None, result.phase, {})
            pauses.append(pause)
            return pause
        return result

    monkeypatch.setattr(mission_module.MissionPlugin, "_capture_wholebody_step", captured)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    run = asyncio.run(window_runtime.window_run(monkeypatch, tmp_path, "stale"))
    assert len(pauses) == 1 and not run.restores and not run.drains
    if changed_inner:
        assert isinstance(run.failure, PluginContractError) and not run.waits and not run.acknowledgments
        assert len(run.attempts) == 2
    else:
        assert run.failure is None and len(run.waits) == len(run.acknowledgments) == 1
        assert run.execution.revalidations == 2 and run.execution.steps == 3
        assert len(run.attempts) == 3
        assert run.attempts[1][0].tracks[0].frames == run.attempts[2][0].tracks[0].frames
