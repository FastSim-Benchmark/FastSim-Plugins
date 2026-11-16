"""Replacement plans cannot erase contact or entry-derivative evidence."""
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest
from tests.task.test_contact_exit_plan import context
from tests.task.test_contact_exit_playback import factory as _factory
from tests.task.test_contact_exit_playback import prepared

from fastsim_plugin_mission.task.motions.contact_exit_entry import ContactExitEntryHistory
from fastsim_plugin_mission.task.motions.contact_exit_guard import ContactSeparationRegression
from fastsim_plugin_mission.task.motions.contact_exit_plan import build_contact_exit_plan
from fastsim_plugin_mission.task.motions.contact_exit_playback import ContactExitPlayback, MeasuredReplanRequired

factory = _factory


def test_only_unsent_measured_future_regression_requests_replan(factory):
    playback, obstacles = prepared(factory)
    playback.allow_measured_replan = True
    actual = playback.robot.q0.copy()
    proposed = playback.propose(NS(q=actual, obstacles=obstacles, sim_time_s=0.))
    playback.acknowledge()
    actual = proposed.copy()
    actual[0] -= .0001
    before = playback.plan.timed.current_q.copy()
    with pytest.raises(MeasuredReplanRequired, match='deepened'):
        playback.propose(NS(q=actual, obstacles=obstacles, sim_time_s=.05))
    np.testing.assert_array_equal(playback.plan.timed.current_q, before)
    assert playback._pending is None and playback.acknowledged_commands == 1
    best = dict(playback.measured_guard._last)
    actual[0] += .000003
    # The measurement is now itself regressed; it is never a replan request.
    with pytest.raises(ContactSeparationRegression) as error:
        playback.propose(NS(q=actual, obstacles=obstacles, sim_time_s=.1))
    assert not isinstance(error.value, MeasuredReplanRequired)
    assert playback.measured_guard._last == best


def test_replacement_full_plan_retains_best_gap_and_same_target(factory):
    backend, numerical, robot, button, limits = context(factory)
    from tests.task.test_bounded_frame_plan import pose
    obstacles = (button,)
    initial = build_contact_exit_plan(robot, numerical, backend.config, robot.q0, 'tool_a', pose(-.02),
                                      obstacles, ('button',), ('tool_a',), {}, limits)
    playback = ContactExitPlayback(initial, backend.config, {})
    actual = robot.q0.copy()
    playback.propose(NS(q=actual, obstacles=obstacles, sim_time_s=0.))
    playback.acknowledge()
    actual[0] -= .0001
    playback.allow_measured_replan = True
    with pytest.raises(MeasuredReplanRequired):
        playback.propose(NS(q=actual, obstacles=obstacles, sim_time_s=.05))
    history = playback.measured_guard
    before = dict(history._last)
    # Reuse the admitted robot, solver and original fixed target.
    plan = build_contact_exit_plan(robot, numerical, playback.config, actual, playback.plan.ee,
                                  playback.plan.target, obstacles, ('button',), ('tool_a',), {}, limits,
                                  measured_guard=history)
    playback.replace_measured_plan(plan)
    assert playback.measured_guard is history and history._last == before
    sample = plan.geometry._sample(actual)
    assert history._current(sample) is sample  # Equal new topology stays dense, with live numeric distances.
    with pytest.raises(ValueError, match='target'):
        changed = plan.target.copy()
        changed.translation[0] -= .001
        playback.replace_measured_plan(replace(plan, target=changed))


def entry_history(playback):
    robot = playback.robot
    limits = {kind: {name: .5 for name in robot.independent}
              for kind in ('velocity', 'acceleration', 'jerk')}
    history = ContactExitEntryHistory(robot, .05, limits, {})
    q = robot.q0.copy()
    for t in (0., .05, .1, .15):
        history.observe(q, t)
    history.acknowledge(q, q)
    history.acknowledge(q, q)
    return history


def test_entry_history_accepts_resting_continuity_but_does_not_invent_history(factory):
    playback, _ = prepared(factory)
    history = entry_history(playback)
    history.validate(playback.plan.timed)
    history.acceleration = None
    with pytest.raises(ValueError, match='lacks'):
        history.validate(playback.plan.timed)


@pytest.mark.parametrize('kind', ['velocity', 'acceleration', 'jerk'])
def test_entry_rejects_each_admitted_derivative_limit(factory, kind):
    playback, _ = prepared(factory)
    history = entry_history(playback)
    history.limits[kind] = {name: 1e-14 for name in history.names}
    with pytest.raises(ValueError, match=kind):
        history.validate(playback.plan.timed)


def test_repeated_timestamp_and_measured_discontinuity_cannot_be_hidden(factory):
    playback, _ = prepared(factory)
    history = entry_history(playback)
    actual = playback.robot.q0.copy()
    actual[0] += .01
    with pytest.raises(ValueError, match='repeated timestamp'):
        history.observe(actual, .15)
    history.observe(actual, .2)
    with pytest.raises(ValueError, match='entry exceeds'):
        history.validate(playback.plan.timed)


def test_new_dense_topology_never_retires_or_reintroduces_a_contact():
    from fastsim_plugin_mission.task.motions._contact_exit_distances import _DistanceInventory, _DistanceSample
    from fastsim_plugin_mission.task.motions.contact_exit_guard import UnilateralContactGuard

    pair, ordinary = ('finger', 'button'), ('arm', 'wall')
    initial = _DistanceSample(_DistanceInventory((pair, ordinary)), np.array([-.001, .1]))
    guard = UnilateralContactGuard(initial, frozenset({pair}))
    guard.validate(_DistanceSample(initial.inventory, np.array([.006, .1])))
    next_sample = _DistanceSample(_DistanceInventory((pair, ordinary)), np.array([-.0001, .1]))
    before = dict(guard._last), guard._separated
    guard._rebind_equivalent_inventory(next_sample)
    with pytest.raises(ValueError, match='outside an active contact'):
        guard.validate(next_sample)
    assert (guard._last, guard._separated) == before
    changed = _DistanceSample(_DistanceInventory((pair, ('arm', 'other'))), np.array([.006, .1]))
    with pytest.raises(ValueError, match='inventory changed'):
        guard._rebind_equivalent_inventory(changed)
