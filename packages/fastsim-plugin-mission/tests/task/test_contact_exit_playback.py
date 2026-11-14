"""Future contact clearance cannot substitute for a real measured final capture."""
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_bounded_frame_plan import pose

from fastsim_plugin_mission.task.motions.contact_exit_plan import build_contact_exit_plan
from fastsim_plugin_mission.task.motions.contact_exit_playback import ContactExitPlayback

coal = pytest.importorskip('coal')
Obstacle = pytest.importorskip('fastsim_wholebody_qp').Obstacle
factory = _factory


def prepared(factory):
    backend, numerical = factory()
    robot = backend._robot
    obstacles = (Obstacle('button', coal.Sphere(.01), pose(.019), allowed_frames=frozenset({'tool_a'})),)
    limits = {q: {n: .5 for n in robot.independent} for q in ['velocity','acceleration','jerk']}
    plan = build_contact_exit_plan(robot,numerical,backend.config,robot.q0,'tool_a',pose(-.02),
                                   obstacles,('button',),('tool_a',),{},limits)
    return ContactExitPlayback(plan, backend.config, {}), obstacles


def test_complete_only_after_actual_target_and_contact_clearance(factory):
    playback, obstacles = prepared(factory)
    actual = playback.robot.q0.copy()
    for index in range(4096):
        proposed = playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=index*.05))
        if proposed is None:
            assert playback.measured_guard.all_contacts_clear
            assert playback.position_error_m <= playback.config.alignment_tolerance_m
            assert playback.plan.timed.complete
            break
        playback.acknowledge()
        actual = proposed
    else:
        pytest.fail('bounded exact-tracking playback never completed')


def test_unacknowledged_future_cannot_advance_or_clear_measured_history(factory):
    playback, obstacles = prepared(factory)
    state = SimpleNamespace(q=playback.robot.q0, obstacles=obstacles, sim_time_s=0.)
    original = playback.plan.timed.current_q.copy()
    assert playback.propose(state) is not None
    assert not playback.measured_guard.all_contacts_clear
    with pytest.raises(RuntimeError, match='acknowledgement'):
        playback.propose(state)
    playback.discard_unapplied()
    np.testing.assert_array_equal(playback.plan.timed.current_q, original)
    playback.propose(SimpleNamespace(q=state.q, obstacles=obstacles, sim_time_s=.05))
    playback.acknowledge()


def test_not_following_a_reference_fails_tracking_instead_of_reporting_future_success(factory):
    playback, obstacles = prepared(factory)
    with pytest.raises(RuntimeError, match='tracking timeout'):
        for index in range(1000):
            proposed = playback.propose(SimpleNamespace(q=playback.robot.q0, obstacles=obstacles, sim_time_s=index*.05))
            assert proposed is not None
            playback.acknowledge()
    assert not playback.measured_guard.all_contacts_clear


def test_measured_penetration_beyond_two_millimetres_rejected(factory):
    playback, obstacles = prepared(factory)
    actual = playback.robot.q0.copy()
    actual[0] = .0011
    with pytest.raises(ValueError, match='2 mm'):
        playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=.05))


@pytest.mark.parametrize('drift_source', ['robot', 'world'])
@pytest.mark.parametrize('direction', [-1., 1.])
def test_planning_wait_drift_uses_fresh_measured_start_before_first_command(factory, drift_source, direction):
    playback, obstacles = prepared(factory)
    # No reference was submitted while the frozen path was being planned.
    actual = playback.robot.q0.copy()
    if drift_source == 'robot':
        actual[0] = direction*.000009
    else:
        obstacles = (replace(obstacles[0], pose=pose(.019-direction*.000009)),)
    proposed = playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=446.))
    assert proposed is not None
    assert not playback.measured_guard.all_contacts_clear
    playback.acknowledge()
    # Once execution starts, even a small inward change still fails.
    regressed = actual.copy()
    regressed[0] += .000003
    with pytest.raises(ValueError, match='deepened'):
        playback.propose(SimpleNamespace(q=regressed, obstacles=obstacles, sim_time_s=446.05))


def test_discarding_an_unapplied_reference_does_not_reset_measured_start(factory):
    playback, obstacles = prepared(factory)
    actual = playback.robot.q0.copy()
    actual[0] = .000009
    playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=446.))
    playback.discard_unapplied()
    actual[0] += .000003
    with pytest.raises(ValueError, match='deepened'):
        playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=446.05))


def test_outward_tracking_drift_after_acknowledgement_keeps_measured_regression_guard(factory):
    playback, obstacles = prepared(factory)
    actual = playback.robot.q0.copy()
    proposed = playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=0.))
    playback.acknowledge()
    actual = proposed.copy()
    actual[0] -= .000009
    assert playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=.05)) is not None
    playback.discard_unapplied()
    actual[0] += .000003
    with pytest.raises(ValueError, match='deepened'):
        playback.propose(SimpleNamespace(q=actual, obstacles=obstacles, sim_time_s=.1))
