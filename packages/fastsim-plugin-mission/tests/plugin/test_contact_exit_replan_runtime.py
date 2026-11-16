"""The Host consumes bounded replans only before a new sealed submission."""
import asyncio

import pytest

from fastsim_plugin_mission import _contact_exit_runtime as runtime
from tests.plugin.test_contact_exit_runtime import Harness
from tests.plugin.test_contact_exit_runtime import factory as _factory

factory = _factory


def request_after_acks(monkeypatch, h, *, repeat=False, resting=True):
    original = runtime.ContactExitPlayback.propose
    original_plan = runtime.build_contact_exit_plan
    calls = []
    guards = []
    fired = False
    from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
    original_advance = TimedJointPath._advance

    def advance(timed, *args, **kwargs):
        # Establish three real, checked and acknowledged resting references.
        # A moving reference's failed jerk entry is tested separately.
        if resting and h.submits < 3:
            kwargs['allow_advance'] = False
        return original_advance(timed, *args, **kwargs)

    monkeypatch.setattr(TimedJointPath, '_advance', advance)

    def propose(playback, state):
        nonlocal fired
        value = original(playback, state)
        if value is not None and h.submits >= 3 and (repeat or not fired):
            # An independent real-geometry unit test establishes the typed
            # trigger. Inject it here only after measured validation and exact
            # rollback, so this exercises the Host's transaction boundary.
            playback.discard_unapplied()
            fired = True
            raise runtime.MeasuredReplanRequired('future contact regression')
        return value

    def plan(*args, **kwargs):
        calls.append(kwargs.get('max_duration_s'))
        guard = kwargs.get('measured_guard')
        if guard is not None:
            guards.append(guard)
        return original_plan(*args, **kwargs)

    monkeypatch.setattr(runtime.ContactExitPlayback, 'propose', propose)
    monkeypatch.setattr(runtime, 'build_contact_exit_plan', plan)
    return calls, guards


def test_enabled_replan_keeps_target_history_budget_and_reacquires(monkeypatch, factory):
    h = Harness(monkeypatch, factory)
    h.motion.contact_exit.max_measured_replans = 1
    calls, guards = request_after_acks(monkeypatch, h)
    outcome = asyncio.run(h.run())
    assert outcome.postprocess_payload['all_declared_contacts_clear']
    assert len(calls) == 2 and calls[1] < calls[0]
    assert len(guards) == 1 and guards[0]._last
    assert h.events.count('mission.contact_exit.replanned') == 1
    assert h.captures > h.submits+1 and h.numerical.closed


@pytest.mark.parametrize('count', [0, 1, 3])
def test_replan_count_exhaustion_never_submits_a_rejected_candidate(monkeypatch, factory, count):
    h = Harness(monkeypatch, factory)
    h.motion.contact_exit.max_measured_replans = count
    calls, guards = request_after_acks(monkeypatch, h, repeat=True)
    with pytest.raises(runtime.MeasuredReplanRequired):
        asyncio.run(h.run())
    assert h.submits == 3 and len(calls) == count+1
    assert len({id(guard) for guard in guards}) <= 1
    assert h.numerical.closed and len(h.closed) == h.captures


@pytest.mark.parametrize('failure,error', [
    ('partial', RuntimeError), ('cancel', asyncio.CancelledError),
    ('references', runtime.PluginContractError), ('stale_forever', RuntimeError),
])
def test_opt_in_does_not_turn_unknown_application_or_stale_into_replan(monkeypatch, factory, failure, error):
    h = Harness(monkeypatch, factory, failure)
    h.motion.contact_exit.max_measured_replans = 3
    with pytest.raises(error):
        asyncio.run(h.run())
    assert 'mission.contact_exit.replanned' not in h.events
    assert h.numerical.closed


def test_moving_reference_cannot_hide_a_jerk_entry_jump(monkeypatch, factory):
    h = Harness(monkeypatch, factory)
    h.motion.contact_exit.max_measured_replans = 1
    request_after_acks(monkeypatch, h, resting=False)
    with pytest.raises(ValueError, match=r'entry exceeds.*jerk'):
        asyncio.run(h.run())
    assert h.submits == 3 and 'mission.contact_exit.replanned' not in h.events


def test_failed_full_replan_never_executes_its_prefix(monkeypatch, factory):
    h = Harness(monkeypatch, factory)
    h.motion.contact_exit.max_measured_replans = 1
    request_after_acks(monkeypatch, h)
    original = runtime.build_contact_exit_plan

    def reject(*args, **kwargs):
        if kwargs.get('measured_guard') is not None:
            raise ValueError('replacement full path rejected')
        return original(*args, **kwargs)

    monkeypatch.setattr(runtime, 'build_contact_exit_plan', reject)
    with pytest.raises(ValueError, match='replacement full path rejected'):
        asyncio.run(h.run())
    assert h.submits == 3 and h.numerical.closed
