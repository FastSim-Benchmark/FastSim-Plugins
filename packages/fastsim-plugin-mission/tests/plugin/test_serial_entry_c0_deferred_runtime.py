"""C0 recovery is never submitted; existing SDK ACK authority stays required.

This executes the production physical-host loop with the existing public-SDK
fixture. Its task execution is synthetic; real owned control history is tested
separately in test_serial_entry_c0_deferred_command.py.
"""

import asyncio
from dataclasses import replace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions.door_execution import _EntryCommandTransaction, _UnsubmittedDoorEntryCommand
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

from . import test_serial_command_revalidation as runtime


async def run_unsubmitted(monkeypatch, tmp_path, mode="complete"):
    configure_original = runtime._configured_plugin
    threaded_original = mission_module.MissionPlugin._run_retained_thread
    evidence = {"deferred": [], "restore": [], "wait": [], "ack": [], "fresh_capture": []}

    async def configure(*args, **kwargs):
        values = await configure_original(*args, **kwargs)
        plugin, target, lease, _, _ = values
        submit_original = plugin._session.submit
        # The fixture calls the physical adapter directly, outside lifecycle prepare.
        plugin._run_id = lease.revalidation.validated_at.run_id
        plugin._plan_digest = lease.revalidation.validated_at.plan_digest

        async def wait(after, deferred, *, session_id):
            assert lease.closed and lease.revalidation.closed
            assert session_id == plugin._session.session_id
            assert evidence["restore"] and not evidence["ack"]
            # One previous successful chunk exists; this C0 has no submission.
            assert len(plugin._session.submissions) == 1
            topic, event = plugin._events.events[-1]
            assert topic == "mission.revolute_door.preflight"
            assert event["next"] == "fresh_capture"
            assert event["origin"] == "C0" and event["never_submitted"] is True
            assert "sdk_zero_applied" not in event
            assert event["capture_id"] == after.capture_id
            assert event["diagnostics"]["sim_time_s"] == deferred.timestamp
            evidence["wait"].append(after.publication.sim_tick)
            if mode == "cancel_wait":
                raise asyncio.CancelledError("cancel authoritative new tick")
            # The generic revalidation fixture forces its second submission
            # stale. This test instead allows the subsequent fresh C0 to submit
            # normally, without an artificial late-revalidation branch.
            plugin._session.submit = submit_original

        plugin._wait_for_door_quiet_tick = wait
        evidence["plugin"], evidence["target"], evidence["lease"] = plugin, target, lease
        return values

    async def threaded(plugin, label, function, *args, **kwargs):
        if label.startswith("wholebody-entry-restore-c0:"):
            execution = evidence["deferred"][-1].transaction.tracker
            before = execution.path_index, execution.tracker_index
            result = await threaded_original(plugin, label, function, *args, **kwargs)
            assert before == (2, 2) and execution.path_index == execution.tracker_index == 1
            return result
        if not label.startswith("wholebody-step:"):
            return await threaded_original(plugin, label, function, *args, **kwargs)
        execution, state = args
        if evidence["restore"]:
            if evidence["ack"]:
                execution.steps += 1
                return WholeBodyCommand(state.positions, True, .8, .01, 0., 0., phase="finish")
            assert state.timestamp > evidence["deferred"][-1].timestamp
            evidence["fresh_capture"].append(state.timestamp)
            execution.steps += 1
            execution.solver_steps += 1
            execution.path_index += 1
            execution.tracker_index += 1
            candidate = {name: value+.002 for name, value in state.positions.items()}
            candidate["inactive_jaw"] = state.positions["inactive_jaw"]

            def ack():
                assert len(plugin._session.submissions) == 2
                assert execution.path_index == execution.tracker_index == 2
                evidence["ack"].append(True)

            execution._acknowledge_entry_command = ack
            return WholeBodyCommand(candidate, False, .2, .01, 0., 0., phase="enter")
        command = await threaded_original(plugin, label, function, *args, **kwargs)
        if execution.steps != 2:
            return command
        previous = execution.prepared[2].copy()
        transaction = _EntryCommandTransaction(None, None, execution, None, previous)
        diagnostics = {"origin": "C0", "never_submitted": True, "sim_time_s": state.timestamp}
        if mode == "missing_marker":
            diagnostics.pop("never_submitted")
        if mode == "false_marker":
            diagnostics["never_submitted"] = False
        deferred = _UnsubmittedDoorEntryCommand(state.timestamp, state.timestamp+5., None, transaction, diagnostics)
        if mode == "wrong_origin":
            deferred = replace(deferred, origin="C1")
        execution._command_positions = lambda coordinates, _state: dict(coordinates)

        def restore(value, fresh, applied):
            assert value is deferred and fresh is state
            assert not execution.closed and len(plugin._session.submissions) == 1
            execution.path_index = execution.tracker_index = 1
            execution.prepared = applied.copy(), applied.copy(), applied.copy()
            execution.diagnostics = {**diagnostics, "entry_cursor_restored": True}
            evidence["restore"].append(applied.copy())

        execution._restore_deferred_entry_command = restore
        evidence["deferred"].append(deferred)
        if mode == "missing_ack":
            plugin._control_references.clear()
        elif mode == "changed_ack":
            target = evidence["target"]
            name = target.joint_ids[0]
            view = evidence["lease"].revalidation.validated_at
            plugin._control_references.record_completed_positions(
                view.run_id, view.generation, plugin._session.session_id, target.entity_id,
                {name: previous[name]+.001},
            )
        elif mode == "session":
            plugin._session = object()
        elif mode == "run":
            plugin._run_id = "other-run"
        elif mode == "plan":
            plugin._plan_digest = "b"*64
        elif mode == "grant":
            evidence["lease"].revalidation.validated_at.targets = ()
        elif mode == "generation":
            evidence["lease"].revalidation.validated_at.generation += 1
        elif mode == "cancel_callback":
            raise asyncio.CancelledError("cancel C0 recovery callback")
        return deferred

    monkeypatch.setattr(runtime, "_configured_plugin", configure)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    result = await runtime.run_case(monkeypatch, tmp_path)
    return result, evidence


def test_never_submitted_c0_restores_before_close_and_wait_then_fresh_command_ack(monkeypatch, tmp_path):
    result, evidence = asyncio.run(run_unsubmitted(monkeypatch, tmp_path))
    assert result.failure is None
    assert len(evidence["deferred"]) == len(evidence["restore"]) == len(evidence["wait"]) == 1
    assert len(evidence["fresh_capture"]) == len(evidence["ack"]) == 1
    assert len(result.session.submissions) == 2 and len(result.attempts) == 1
    assert not result.rejected and not result.jaw_calls and all(seal.closed for seal in result.seals)
    execution, = result.executions
    assert execution.resets == 0 and execution.path_index == execution.tracker_index == 2


@pytest.mark.parametrize("mode", ["missing_ack", "changed_ack", "session", "run", "plan", "grant",
                                  "generation", "wrong_origin", "missing_marker", "false_marker"])
def test_owned_prior_ack_identity_and_explicit_never_submitted_markers_are_required(monkeypatch, tmp_path, mode):
    result, evidence = asyncio.run(run_unsubmitted(monkeypatch, tmp_path, mode))
    assert isinstance(result.failure, PluginContractError)
    assert evidence["deferred"] and not evidence["restore"] and not evidence["wait"] and not evidence["ack"]
    assert len(result.session.submissions) == 1 and not result.jaw_calls


@pytest.mark.parametrize("mode", ["cancel_callback", "cancel_wait"])
def test_cancel_never_applies_the_unsubmitted_candidate(monkeypatch, tmp_path, mode):
    result, evidence = asyncio.run(run_unsubmitted(monkeypatch, tmp_path, mode))
    assert isinstance(result.failure, asyncio.CancelledError)
    assert len(result.session.submissions) == 1 and not evidence["ack"] and not result.jaw_calls
    assert bool(evidence["restore"]) is (mode == "cancel_wait")
    assert all(seal.closed for seal in result.seals)
