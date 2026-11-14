"""Future contact clearance cannot substitute for a real measured final capture."""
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
