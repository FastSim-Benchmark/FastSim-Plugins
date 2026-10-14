"""State-only door waiting closes its seal and waits on public tick authority."""

import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution
from fastsim_plugin_mission.task.motions.serial_handoff import _SerialDoorQuietPause
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

from . import test_serial_command_revalidation as runtime


@pytest.mark.parametrize("mode", ["complete", "jaw_once", "missing_reference", "changed_session"])
def test_pause_has_no_body_or_jaw_submission_and_closes_before_wait(monkeypatch, tmp_path, mode):
    configured = runtime._configured_plugin
    original_thread = mission_module.MissionPlugin._run_retained_thread
    pauses, waits, jaw_calls = [], [], []

    async def configure(*args, **kwargs):
        result = await configured(*args, **kwargs)
        plugin, _, lease, _, _ = result

        async def wait(after, pause, *, session_id):
            assert lease.closed and lease.revalidation.closed
            assert session_id == plugin._session.session_id
            waits.append((after.publication.sim_tick, pause.timestamp))
            events = plugin._events.events
            assert events[-1][0] == "mission.revolute_door.preflight"
            assert events[-1][1]["next"] == "state_pause"
            assert not jaw_calls

        plugin._wait_for_door_quiet_tick = wait
        return result

    async def threaded(self, label, function, *args, **kwargs):
        if label.startswith("wholebody-step:") and args[0].steps == 1 and not pauses:
            execution, state = args
            prior = (execution.solver_steps, execution.path_index, execution.tracker_index)
            execution.robot = SimpleNamespace(positions=lambda q: dict(q))
            execution.command_q = execution.prepared[0].copy()
            execution._command_positions = lambda q, _state: dict(q)
            execution.handoff.release_targets = {"jaw_driver": .005}
            if mode == "jaw_once":
                async def apply_jaw(_client, **request):
                    assert len(self._session.submissions) == 2
                    assert request["physical_hold_joint_ids"] == ("inactive_jaw",)
                    jaw_calls.append(request)

                self._submit_captured_motion_bounded = apply_jaw
            if mode == "missing_reference":
                self._control_references.clear()
            elif mode == "changed_session":
                self._session = SimpleNamespace(session_id="changed-session")
            step = execution.step

            def pause(_state):
                pauses.append(prior)
                raise _SerialDoorQuietPause("withdraw", state.timestamp, state.timestamp+5., None)

            execution.step = pause
            try:
                result = await original_thread(self, label, function, *args, **kwargs)
                assert (execution.solver_steps, execution.path_index, execution.tracker_index) == prior
                return result
            finally:
                execution.step = step
        return await original_thread(self, label, function, *args, **kwargs)

    monkeypatch.setattr(runtime, "_configured_plugin", configure)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    run = asyncio.run(runtime.run_case(monkeypatch, tmp_path, "jaw_once" if mode == "jaw_once" else "complete"))
    assert len(pauses) == 1 and all(seal.closed for seal in run.seals)
    execution, = run.executions
    if mode in {"complete", "jaw_once"}:
        assert run.failure is None and len(waits) == 1
        assert len(run.session.submissions) == 2 and len(run.attempts) == 3
        assert execution.solver_steps == execution.path_index == execution.tracker_index == 2
        assert len(jaw_calls) == (1 if mode == "jaw_once" else 0)
    else:
        assert isinstance(run.failure, PluginContractError) and not waits
        assert len(run.attempts) == len(run.session.submissions) == 1 and not run.jaw_calls


def wait_fixture(mode):
    plugin = object.__new__(mission_module.MissionPlugin)
    plugin._motion_timeout_s = 1.
    plugin._run_id, plugin._plan_digest = "run", "plan"
    plugin._session = SimpleNamespace(session_id="session")
    after = SimpleNamespace(run_id="run", generation=1, plan_digest="plan",
                            publication=SimpleNamespace(sim_tick=10))
    pause = _SerialDoorQuietPause("withdraw", 1., 2., 1.8 if mode == "tracking" else None)
    states = [SimpleNamespace(run_id="run", generation=1, sim_tick=10, sim_time_s=1.)]
    subscription = SimpleNamespace(closed=False, calls=0)

    async def get_async(**kwargs):
        subscription.calls += 1
        assert kwargs["timeout"] > 0.
        if mode == "cancel":
            raise asyncio.CancelledError("cancel tick wait")
        if mode == "timeout":
            raise TimeoutError("public notification timeout")
        if mode == "stale" and subscription.calls == 1:
            return SimpleNamespace(run_id="run", generation=1, sim_tick=9, sim_time_s=.9)
        current = SimpleNamespace(run_id="run", generation=1, sim_tick=11, sim_time_s=1.1)
        if mode == "generation":
            current.generation = 2
        elif mode == "run":
            current.run_id = "changed"
        elif mode == "plan":
            plugin._plan_digest = "changed"
        elif mode == "session":
            plugin._session = SimpleNamespace(session_id="changed")
        elif mode == "phase":
            current.sim_time_s = 2.01
        elif mode == "tracking":
            current.sim_time_s = 1.8
        elif mode == "same_time":
            current.sim_time_s = 1.
            if subscription.calls == 2:
                current.sim_time_s = 1.1
        states.append(current)
        return current

    subscription.get_async = get_async
    subscription.close = lambda: setattr(subscription, "closed", True)
    plugin._door_tick_observations = SimpleNamespace(subscribe=lambda **kwargs: subscription)
    # No scene subscription is used: a perfectly static scene still has ticks.
    plugin._blueprint_scene_query = SimpleNamespace(state=lambda: states[-1])
    return plugin, after, pause, subscription


@pytest.mark.parametrize("mode,reads", [("complete", 1), ("stale", 2), ("same_time", 2)])
def test_wait_requires_strictly_new_authoritative_tick_and_time(mode, reads):
    plugin, after, pause, subscription = wait_fixture(mode)
    asyncio.run(plugin._wait_for_door_quiet_tick(after, pause, session_id="session"))
    assert subscription.closed and subscription.calls == reads


@pytest.mark.parametrize("mode,error", [
    ("cancel", asyncio.CancelledError), ("timeout", PluginContractError),
    ("generation", PluginContractError), ("run", PluginContractError), ("plan", PluginContractError),
    ("session", PluginContractError), ("phase", RuntimeError), ("tracking", RuntimeError),
])
def test_tick_wait_preserves_identity_cancel_and_original_deadlines(mode, error):
    plugin, after, pause, subscription = wait_fixture(mode)
    with pytest.raises(error):
        asyncio.run(plugin._wait_for_door_quiet_tick(after, pause, session_id="session"))
    assert subscription.closed and subscription.calls == 1


@pytest.mark.parametrize("issued_turns", [1, 2])
def test_pause_ack_uses_real_continuous_winding_and_rejects_a_different_literal_drive(
    monkeypatch, tmp_path, issued_turns,
):
    """Only the ACK representation changes; no modulo comparison is permitted."""
    RobotModel = pytest.importorskip("fastsim_wholebody_qp").RobotModel
    names = tuple(f"joint{index}" for index in range(1, 23))
    links = ['<link name="base"/>']
    for index, name in enumerate(names, start=1):
        parent = "base" if index == 1 else f"link{index-1}"
        kind = "continuous" if index == 1 else "revolute"
        limits = 'effort="10" velocity="1"' if index == 1 else 'lower="-1" upper="1" effort="10" velocity="1"'
        links.append(f'<link name="link{index}"/><joint name="{name}" type="{kind}">'
                     f'<parent link="{parent}"/><child link="link{index}"/>'
                     f'<axis xyz="0 0 1"/><limit {limits}/></joint>')
    path = tmp_path/"continuous-body.urdf"
    path.write_text('<robot name="continuous_body">'+''.join(links)+'</robot>')
    robot = RobotModel(path, "link22")
    configured = runtime._configured_plugin
    original_thread = mission_module.MissionPlugin._run_retained_thread
    paused, waits, first_q = [], [], []

    async def configure(*args, **kwargs):
        result = await configured(*args, **kwargs)
        plugin, _, lease, _, _ = result

        async def wait(after, pause, *, session_id):
            assert lease.closed and lease.revalidation.closed
            waits.append(after.publication.sim_tick)

        plugin._wait_for_door_quiet_tick = wait
        return result

    async def threaded(self, label, function, *args, **kwargs):
        if label.startswith("wholebody-state:"):
            state = await original_thread(self, label, function, *args, **kwargs)
            return replace(state, positions={**state.positions, names[0]: state.positions[names[0]]+2*math.pi})
        if label.startswith("wholebody-step:"):
            execution, state = args
            if execution.steps == 0:
                command = await original_thread(self, label, function, *args, **kwargs)
                # The first real fake-SDK chunk carries this literal winding;
                # its normal successful helper ACK populates the reference cache.
                first_q.append(robot.configuration({name: command.positions[name] for name in names}))
                return replace(command, positions={**command.positions,
                               names[0]: command.positions[names[0]]+issued_turns*2*math.pi})
            if not paused:
                execution.robot = robot
                execution.command_q = first_q[0].copy()
                execution._command_positions = RevoluteDoorExecution._command_positions.__get__(execution)
                canonical = robot.positions(execution.command_q)[names[0]]
                unwrapped = execution._command_positions(execution.command_q, state)[names[0]]
                assert unwrapped-canonical == pytest.approx(2*math.pi)

                def pause(_state):
                    paused.append(state.timestamp)
                    raise _SerialDoorQuietPause("withdraw", state.timestamp, state.timestamp+5., None)

                execution.step = pause
            else:
                execution.step = lambda fresh: WholeBodyCommand(
                    fresh.positions, True, .8, .01, 0., 0., phase="finish",
                )
        return await original_thread(self, label, function, *args, **kwargs)

    monkeypatch.setattr(runtime, "_configured_plugin", configure)
    monkeypatch.setattr(mission_module.MissionPlugin, "_run_retained_thread", threaded)
    run = asyncio.run(runtime.run_case(monkeypatch, tmp_path))
    assert len(paused) == len(run.session.submissions) == len(run.attempts) == 1
    literal = run.attempts[0][0].tracks[0].frames[-1].values[0]
    assert literal == pytest.approx(.11+issued_turns*2*math.pi)
    if issued_turns == 1:
        assert run.failure is None and len(waits) == 1
    else:
        assert isinstance(run.failure, PluginContractError) and not waits
        assert "acknowledged applied drive reference" in str(run.failure)
