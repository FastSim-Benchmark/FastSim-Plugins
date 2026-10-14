"""The physical host cancels only a drained, unapplied entry transaction."""

import asyncio
from dataclasses import replace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions.door_execution import _DeferredDoorEntryCommand, _EntryCommandTransaction
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

from . import test_serial_command_revalidation as runtime


async def run_deferred(monkeypatch, tmp_path, mode):
    original_configure = runtime._configured_plugin
    original_thread = mission_module.MissionPlugin._run_retained_thread
    evidence = {"deferred": [], "restored": [], "waits": [], "acks": [], "callbacks": []}

    async def configure(*args, **kwargs):
        values = await original_configure(*args, **kwargs)
        plugin, _, lease, _, _ = values

        async def wait(after, deferred, *, session_id):
            assert lease.closed and lease.revalidation.closed
            assert session_id == plugin._session.session_id
            assert evidence["restored"] and not evidence["acks"]
            assert len(plugin._session.submissions) == 1
            event = plugin._events.events[-1]
            assert event[0] == "mission.revolute_door.preflight"
            assert event[1]["next"] == "fresh_capture" and event[1]["sdk_zero_applied"] is True
            assert event[1]["reason"] == "entry_steady_drive_reserve"
            assert event[1]["capture_id"] == after.capture_id
            assert event[1]["diagnostics"]["sim_time_s"] == deferred.timestamp
            evidence["waits"].append((after.capture_id, deferred.timestamp))
            if mode == "cancel_wait":
                raise asyncio.CancelledError("cancel public tick wait")

        plugin._wait_for_door_quiet_tick = wait
        return values

    async def threaded(plugin, label, function, *args, **kwargs):
        if label.startswith("wholebody-step:"):
            execution, state = args

            def acknowledge():
                assert len(plugin._session.submissions) == 2
                assert execution.path_index == execution.tracker_index == 2
                evidence["acks"].append(execution.prepared)

            execution._acknowledge_entry_command = acknowledge
            if evidence["restored"]:
                if not evidence["acks"]:
                    # The fixture counts numerical calls separately from the
                    # restored committed path/tracker cursor. It does not model
                    # physics or the production geometry guards.
                    execution.steps += 1
                    execution.solver_steps += 1
                    execution.path_index += 1
                    execution.tracker_index += 1
                    previous = execution.prepared[2]
                    candidate = {name: value+.005 for name, value in previous.items()}
                    candidate["inactive_jaw"] = state.positions["inactive_jaw"]
                    execution.prepared = candidate.copy(), candidate.copy(), previous.copy()
                    return WholeBodyCommand(candidate, False, .2, .01, 0., 0., phase="enter")
                execution.steps += 1
                return WholeBodyCommand(state.positions, True, .8, .01, 0., 0., phase="finish")
            result = await original_thread(plugin, label, function, *args, **kwargs)
            return replace(result, phase="enter") if execution.steps == 2 and not result.done else result
        if label.startswith("wholebody-revalidate:"):
            execution, state = args[:2]
            result = await original_thread(plugin, label, function, *args, **kwargs)
            evidence["callbacks"].append(result)
            if mode == "guard_error":
                raise RuntimeError("original hard scene rejection")
            deferred = _DeferredDoorEntryCommand(
                state.timestamp, state.timestamp+5., None,
                _EntryCommandTransaction(None, None, execution, None, None),
                {"serial_entry_command_deferred": True, "sim_time_s": state.timestamp,
                 "reason": "entry_steady_drive_reserve", "raw_model_positions": dict(state.positions)},
            )
            evidence["deferred"].append(deferred)

            def restore(value, fresh, previous):
                assert value is deferred and fresh is state
                assert execution.path_index == execution.tracker_index == 2 and execution.resets == 0
                assert not execution.closed and len(plugin._session.submissions) == 1
                assert fresh.timestamp == deferred.timestamp
                execution.path_index = execution.tracker_index = 1
                execution.prepared = previous.copy(), previous.copy(), previous.copy()
                execution.diagnostics = dict(deferred.diagnostics)
                evidence["restored"].append(previous.copy())

            execution._restore_deferred_entry_command = restore
            if mode == "changed_session":
                plugin._session = object()
            return deferred
        return await original_thread(plugin, label, function, *args, **kwargs)

    monkeypatch.setattr(runtime, "_configured_plugin", configure)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    runtime_mode = {"missing_ack": "lost_reference", "changed_ack": "changed_reference",
                    "undrained": "undrained_stale", "identity": "generation",
                    "cancel_callback": "cancel_guard"}.get(mode, "complete")
    result = await runtime.run_case(monkeypatch, tmp_path, runtime_mode)
    return result, evidence


def test_zero_applied_entry_defer_restores_then_waits_and_recomputes_a_fresh_c0(monkeypatch, tmp_path):
    result, evidence = asyncio.run(run_deferred(monkeypatch, tmp_path, "complete"))
    assert result.failure is None and len(evidence["deferred"]) == len(evidence["restored"]) == 1
    assert len(evidence["waits"]) == len(evidence["acks"]) == 1
    assert len(result.attempts) == 3 and len(result.session.submissions) == 2
    assert result.attempts[1][0].tracks[0].frames[-1].values != result.attempts[2][0].tracks[0].frames[-1].values
    assert all(seal.closed for seal in result.seals) and not result.jaw_calls
    execution, = result.executions
    assert execution.resets == 0 and execution.solver_steps == 3
    assert execution.path_index == execution.tracker_index == 2


@pytest.mark.parametrize("mode", ["missing_ack", "changed_ack", "changed_session"])
def test_no_rollback_without_current_owned_applied_reference(monkeypatch, tmp_path, mode):
    result, evidence = asyncio.run(run_deferred(monkeypatch, tmp_path, mode))
    assert isinstance(result.failure, PluginContractError)
    assert evidence["deferred"] and not evidence["restored"] and not evidence["waits"] and not evidence["acks"]
    assert len(result.session.submissions) == 1 and not result.jaw_calls


@pytest.mark.parametrize("mode", ["undrained", "identity", "cancel_callback", "guard_error"])
def test_original_fatal_or_cancel_path_is_not_softened(monkeypatch, tmp_path, mode):
    result, evidence = asyncio.run(run_deferred(monkeypatch, tmp_path, mode))
    assert result.failure is not None and not evidence["restored"] and not evidence["waits"]
    assert not evidence["acks"] and len(result.session.submissions) == 1 and not result.jaw_calls
    if mode == "cancel_callback":
        assert isinstance(result.failure, asyncio.CancelledError)
    elif mode == "guard_error":
        assert str(result.failure) == "original hard scene rejection"


def test_cancel_during_public_tick_wait_does_not_apply_the_abandoned_candidate(monkeypatch, tmp_path):
    result, evidence = asyncio.run(run_deferred(monkeypatch, tmp_path, "cancel_wait"))
    assert isinstance(result.failure, asyncio.CancelledError) and evidence["restored"] and evidence["waits"]
    assert not evidence["acks"] and len(result.session.submissions) == 1
    assert len(result.attempts) == 2 and all(seal.closed for seal in result.seals) and not result.jaw_calls
