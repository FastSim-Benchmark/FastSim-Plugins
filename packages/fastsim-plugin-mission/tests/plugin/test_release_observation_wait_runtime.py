"""Command-free release observation uses fresh Host authority and closes leases.

The outer Host, sealed captures and synthetic SDK ACK ledger are real runtime
fixtures. The fake policy only chooses pause/plan/action; the companion task
tests exercise RobotModel geometry, strict limits and Execution receipt cleanup.
"""

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired
from fastsim_plugin_mission.task.motions.serial_handoff import _SerialDoorQuietPause

from . import test_serial_command_revalidation as runtime


def release_observation_run(monkeypatch, tmp_path, mode="complete"):
    configured = runtime._configured_plugin
    retained = mission_module.MissionPlugin._run_retained_thread
    names = tuple(f"joint{index}" for index in range(1, 23))
    # The first real fixture ACK is .32 on this synthetic bounded coordinate.
    upper, outside = .32004, .32008
    captures, receipts, pauses, waits, plans, actions = [], [], [], [], [], []
    owners = []

    async def configure(*args, **kwargs):
        result = await configured(*args, **kwargs)
        plugin, _, source, _, _ = result
        view = source.revalidation.validated_at
        plugin._run_id, plugin._plan_digest = view.run_id, view.plan_digest

        async def wait(after, pause, *, session_id):
            assert source.closed and source.revalidation.closed
            assert len(plugin._session.submissions) == 1
            assert session_id == plugin._session.session_id
            execution, = owners
            assert execution.release_reference is None
            assert execution.solver_steps == execution.path_index == execution.tracker_index == 1
            assert not plans and len(actions) == 1
            topic, payload = plugin._events.events[-1]
            assert topic == "mission.revolute_door.preflight"
            assert payload["next"] == "state_pause" and payload["handoff_phase"] == "release"
            assert payload["capture_id"] == after.capture_id
            assert pause.phase_deadline_s == 5.2
            waits.append((after.capture_id, after.publication.sim_tick, pause.timestamp))
            if mode == "cancel_wait":
                raise asyncio.CancelledError("cancel release observation")

        plugin._wait_for_door_quiet_tick = wait
        return result

    async def threaded(self, label, function, *args, **kwargs):
        if label.startswith("wholebody-capture-model:"):
            owner = await retained(self, label, function, *args, **kwargs)
            captures.append(owner)
            return owner
        if label.startswith("wholebody-state:"):
            state = await retained(self, label, function, *args, **kwargs)
            if owners and not pauses:
                # This is a new sealed capture, not a fabricated ACK reference.
                state = replace(state, positions={**state.positions, names[-1]: outside})
                if mode == "missing_reference":
                    self._control_references.clear()
                elif mode == "changed_reference":
                    view = args[0]
                    self._control_references.record_completed_positions(
                        view.run_id, view.generation, self._session.session_id,
                        view.targets[0].entity_id, {names[-1]: upper+.001},
                    )
                elif mode == "session":
                    self._session = SimpleNamespace(session_id="different-session")
                elif mode == "plan":
                    self._plan_digest = "different-plan"
            return state
        if not label.startswith("wholebody-step:"):
            return await retained(self, label, function, *args, **kwargs)
        execution, state = args
        owner, = captures
        if execution.steps == 0:
            command = await retained(self, label, function, *args, **kwargs)
            owners.append(execution)
            execution.handoff._release_drive_preparation_enabled = True
            execution.handoff._release_reserve_pending = False
            execution.robot = SimpleNamespace(independent=(*names, "inactive_jaw"))
            # The shared fake deliberately rebases its model chart on capture 3.
            # Its command storage here is physical; decode through that capture's
            # normal converter so Host still compares the exact SDK literal.
            execution.command_q = dict(execution.previous_physical)
            execution._command_positions = lambda q, _state: owner.solver_positions(q)
            execution.release_reference = None

            def capture_reference(captured, positions):
                assert execution.handoff.phase == "release"
                assert set(positions) == set(execution.robot.independent)
                physical = owner.physical_positions(positions)
                ledger = self._control_references.positions(
                    self._run_id, args_view[0].generation,
                    self._session.session_id, args_view[0].targets[0].entity_id,
                )
                assert all(physical[name] == ledger[name] for name in names)
                assert positions["inactive_jaw"] == captured.positions["inactive_jaw"]
                execution.release_reference = captured, dict(positions)
                receipts.append((captured.timestamp, dict(positions)))

            execution._capture_release_observation_reference = capture_reference
            actions.append(command.positions)
            return command
        prior = (execution.steps, execution.solver_steps, execution.path_index, execution.tracker_index)
        original_step = execution.step

        def fresh_step(captured_state):
            assert captured_state is state
            captured, reference = execution.release_reference
            assert captured is state and receipts[-1][0] == state.timestamp
            if not pauses:
                assert state.positions[names[-1]] > upper >= reference[names[-1]]
                pauses.append((state.timestamp, dict(reference)))
                raise _SerialDoorQuietPause("release", state.timestamp, 5.2, None)
            assert waits and state.timestamp > waits[0][2]
            assert state.positions[names[-1]] <= upper
            if not plans:
                plans.append((state.timestamp, dict(reference)))
                # A legal fresh planning capture is discarded before action.
                raise DoorRevalidationRequired("synthetic fresh compound completed")
            command = original_step(captured_state)
            execution.command_q = dict(execution.previous_physical)
            if not command.done:
                actions.append(command.positions)
            return command

        execution.step = fresh_step
        try:
            return await retained(self, label, function, *args, **kwargs)
        finally:
            execution.step = original_step
            # The fake policy mirrors real Execution's one-capture revocation;
            # its actual finally is verified by the companion task tests.
            execution.release_reference = None
            if not plans or len(actions) == 1:
                assert (execution.steps, execution.solver_steps,
                        execution.path_index, execution.tracker_index) == prior

    # Keep the current validated public view available to the synthetic setter.
    args_view = [None]
    original_capture = mission_module.MissionPlugin._capture_wholebody_step

    async def capture_step(self, *args, **kwargs):
        result = await original_capture(self, *args, **kwargs)
        args_view[0] = result.validated_at
        return result

    monkeypatch.setattr(runtime, "_configured_plugin", configure)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    monkeypatch.setattr(mission_module.MissionPlugin, "_capture_wholebody_step", capture_step)
    run = asyncio.run(runtime.run_case(monkeypatch, tmp_path))
    return run, receipts, pauses, waits, plans, actions


def test_release_observation_closes_before_wait_and_fresh_legal_plan_precedes_action(monkeypatch, tmp_path):
    run, receipts, pauses, waits, plans, actions = release_observation_run(monkeypatch, tmp_path)
    assert run.failure is None
    assert len(pauses) == len(waits) == len(plans) == 1
    assert len(actions) == len(run.session.submissions) == 2
    assert len(run.attempts) == 3 and len(run.rejected) == 1
    assert len(run.captures) == 6
    assert pauses[0][0] < plans[0][0] < run.captures[-1].observation_ref.sim_time_s
    assert len({time for time, _ in receipts}) == len(receipts) == 4
    execution, = run.executions
    assert execution.solver_steps == execution.path_index == execution.tracker_index == 2
    assert execution.resets == 0 and execution.release_reference is None and execution.closed
    assert not run.jaw_calls and all(seal.closed for seal in run.seals)


@pytest.mark.parametrize("mode", ["missing_reference", "changed_reference", "session", "plan"])
def test_release_observation_cannot_replace_lost_ledger_or_identity_with_cached_command(
    monkeypatch, tmp_path, mode,
):
    run, receipts, pauses, waits, plans, actions = release_observation_run(monkeypatch, tmp_path, mode)
    assert isinstance(run.failure, PluginContractError)
    assert not receipts and not pauses and not waits and not plans
    assert len(actions) == len(run.attempts) == len(run.session.submissions) == 1
    execution, = run.executions
    assert execution.solver_steps == execution.path_index == execution.tracker_index == 1
    assert execution.release_reference is None and execution.closed
    assert all(seal.closed for seal in run.seals) and not run.jaw_calls


def test_cancelled_release_observation_closes_without_a_new_command_or_history(monkeypatch, tmp_path):
    run, receipts, pauses, waits, plans, actions = release_observation_run(monkeypatch, tmp_path, "cancel_wait")
    assert isinstance(run.failure, asyncio.CancelledError)
    assert len(receipts) == len(pauses) == len(waits) == len(actions) == 1
    assert not plans and not run.jaw_calls
    assert len(run.attempts) == len(run.session.submissions) == 1
    execution, = run.executions
    assert execution.solver_steps == execution.path_index == execution.tracker_index == 1
    assert execution.release_reference is None and execution.closed
    assert all(seal.closed for seal in run.seals)
