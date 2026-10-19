"""Timed reference proposals use one real capture and settle only on full ACK."""

from dataclasses import FrozenInstanceError, replace

import pytest
from tests.task import test_timed_joint_path as timing

from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = timing.np
setup = timing.setup


def make_path(setup, *, period=None):
    robot, config, limits = setup
    period = config.dt if period is None else period
    path = TimedJointPath._with_reference_period(
        robot, timing.plan(timing.q_at(robot), timing.q_at(robot, slide=.02)), limits, config,
        reference_period_s=period,
    )
    path._activate(0.)
    return path, timing.RecordingPlanner(robot)


def preview(path, planner, timestamp, *, actual=None, duration=None, held=None, **kwargs):
    return path._preview_reference_window(
        path.current_q if actual is None else actual, ("whole_scene",), {} if held is None else held,
        planner, timestamp, duration_s=path._reference_window_limit_s if duration is None else duration,
        **kwargs,
    )


def test_preview_stages_reference_and_retains_real_observation_until_complete_ack(setup):
    path, planner = make_path(setup)
    before = path.current_q.copy()
    token = preview(path, planner, path._dt)
    assert path.index == 0 and path._last_advance is None and not path.complete
    assert path.full_reference_q is None
    np.testing.assert_array_equal(path.current_q, before)
    assert path._last_timestamp == token.basis_timestamp_s == path._dt
    assert token.index_before == 0 and token.index_after == 1
    assert token.duration_s == path._dt
    for q in (token.start_q, token.target_q, token.full_reference_q):
        assert not q.flags.writeable
    with pytest.raises(FrozenInstanceError):
        token.index_after = 5
    with pytest.raises(ValueError, match="read-only"):
        token.target_q[0] = 1.
    path._validate_reference_window(token)
    assert path.index == 0
    path._commit_reference_window(token)
    assert path.index == 1 and path._last_advance == path._dt
    np.testing.assert_array_equal(path.current_q, token.target_q)
    np.testing.assert_array_equal(path.full_reference_q, token.full_reference_q)
    assert path._last_timestamp == path._dt
    with pytest.raises(ValueError, match="current path transaction"):
        path._commit_reference_window(token)


def test_not_due_preview_holds_and_elapsed_time_never_skips_samples(setup):
    path, planner = make_path(setup)
    token = preview(path, planner, 0.)
    assert token.index_after == 0
    np.testing.assert_array_equal(token.start_q, token.target_q)
    path._commit_reference_window(token)
    assert path._last_advance is None
    token = preview(path, planner, 1000.)
    assert token.index_after == 1
    assert path.index == 0
    path._commit_reference_window(token)
    assert path.index == 1 and path._last_advance == 1000.


def test_zero_application_discards_only_stage_without_rewinding_capture_or_activation(setup):
    path, planner = make_path(setup)
    token = preview(path, planner, path._dt)
    path._restore_reference_window(token, zero_applied=True)
    assert path.index == 0 and path._last_advance is None
    assert path._activation_time_s == 0. and path._last_timestamp == path._dt
    repeated = preview(path, planner, path._dt)
    assert repeated.index_after == 0
    path._restore_reference_window(repeated, zero_applied=True)
    fresh = preview(path, planner, 2 * path._dt)
    assert fresh.index_after == 1
    path._commit_reference_window(fresh)


def test_repeated_zero_discards_do_not_renew_original_tracking_timeout(setup):
    path, planner = make_path(setup)
    planner.error = .005
    for timestamp in (0., path._tracking_timeout - .01):
        token = preview(path, planner, timestamp)
        assert token.index_after == 0 and path._waiting_since == 0.
        path._restore_reference_window(token, zero_applied=True)
    with pytest.raises(RuntimeError, match="tracking timeout"):
        preview(path, planner, path._tracking_timeout)
    assert path.index == 0 and path._waiting_since == 0.
    assert path._last_timestamp == path._tracking_timeout
    assert path._reference_window_pending is None


@pytest.mark.parametrize("duration", [True, 0., -.1, float("nan"), float("inf"), .1])
def test_invalid_window_duration_does_not_accept_an_observation(setup, duration):
    path, planner = make_path(setup)
    with pytest.raises(ValueError, match="window duration"):
        preview(path, planner, path._dt, duration=duration)
    assert path._last_timestamp is None and path._reference_window_pending is None
    assert path.index == 0


def test_window_shorter_than_reference_period_is_explicitly_unsupported(setup):
    path, planner = make_path(setup, period=2 * setup[1].dt)
    with pytest.raises(ValueError, match="shorter than its reference period"):
        preview(path, planner, path._dt, duration=setup[1].dt)
    assert path.index == 0 and path._last_timestamp is None
    assert path._reference_window_pending is None


def test_fresh_full_target_refusal_is_not_hidden_by_hold_or_uncommitted_preview(setup):
    path, planner = make_path(setup)
    path._enable_geometry_reference_steps()
    planner.statuses = iter(("blocked_full",))
    before = path.current_q.copy()
    with pytest.raises(RuntimeError, match="full reference rejected: blocked_full"):
        preview(path, planner, path._dt, allow_advance=False)
    assert path.index == 0 and path._reference_window_pending is None
    np.testing.assert_array_equal(path.current_q, before)
    assert path._last_timestamp == path._dt
    np.testing.assert_allclose(path.robot.pose("wrist").translation, (0., 0., 0.))


def test_held_values_come_from_current_raw_capture_and_all_segments_remain_checked(setup):
    path, planner = make_path(setup)
    actual = timing.q_at(path.robot, jaw=.06)
    token = preview(path, planner, path._dt, actual=actual, held={"jaw": 0.})
    for q in (token.start_q, token.target_q, token.full_reference_q):
        assert path.robot.positions(q)["jaw"] == pytest.approx(.06)
    assert {False, True} <= set(planner.segment_modes)
    assert all(segment[2] == ("whole_scene",) and segment[3] == {"jaw": .06}
               for segment in planner.segments)
    assert path.robot.positions(path.current_q)["jaw"] == 0.
    path._commit_reference_window(token)
    assert path.robot.positions(path.current_q)["jaw"] == pytest.approx(.06)


def test_pending_preview_blocks_ordinary_advance_checkpoint_and_another_preview(setup):
    path, planner = make_path(setup)
    token = preview(path, planner, path._dt)
    with pytest.raises(RuntimeError, match="awaits application"):
        path.advance(path.current_q, (), {}, planner, 2 * path._dt)
    with pytest.raises(RuntimeError, match="awaits application"):
        path._command_checkpoint()
    with pytest.raises(RuntimeError, match="awaits application"):
        preview(path, planner, 2 * path._dt)
    path._restore_reference_window(token, zero_applied=True)


def test_legacy_checkpoint_cannot_overlap_window(setup):
    path, planner = make_path(setup)
    checkpoint = path._command_checkpoint()
    with pytest.raises(RuntimeError, match="legacy command checkpoint"):
        preview(path, planner, path._dt)
    path._restore_unapplied_command(checkpoint)
    token = preview(path, planner, path._dt)
    path._restore_reference_window(token, zero_applied=True)


def test_cross_owner_or_forged_preview_cannot_commit(setup):
    path, planner = make_path(setup)
    other, _ = make_path(setup)
    token = preview(path, planner, path._dt)
    with pytest.raises(ValueError, match="current path transaction"):
        other._commit_reference_window(token)
    with pytest.raises(ValueError, match="current path transaction"):
        path._commit_reference_window(replace(token, index_after=token.index_after + 1))
    assert path.index == other.index == 0
    path._restore_reference_window(token, zero_applied=True)


def test_changed_owner_history_rejects_settlement_without_fake_restore(setup):
    path, planner = make_path(setup)
    token = preview(path, planner, path._dt)
    path._last_advance = .001
    with pytest.raises(RuntimeError, match="owner state changed"):
        path._validate_reference_window(token)
    with pytest.raises(RuntimeError, match="owner state changed"):
        path._restore_reference_window(token, zero_applied=True)
    assert path._last_advance == .001


def test_partial_or_unknown_window_is_poisoned_and_cannot_fake_zero_restore(setup):
    path, planner = make_path(setup)
    token = preview(path, planner, path._dt)
    with pytest.raises(ValueError, match="only zero application"):
        path._restore_reference_window(token, zero_applied=False)
    assert path._reference_window_pending is token
    path._invalidate_reference_window(token)
    assert path.index == 0 and path._reference_window_pending is None
    for operation in (lambda: preview(path, planner, 2 * path._dt), path._command_checkpoint,
                      lambda: path.advance(path.current_q, (), {}, planner, 2 * path._dt)):
        with pytest.raises(RuntimeError, match="partial or unknown"):
            operation()


def test_complete_requires_a_later_real_capture_but_no_new_motion_ack(setup):
    path, planner = make_path(setup)
    for index in range(path.sample_count):
        token = preview(path, planner, (index + 1) * path._dt)
        assert not token.complete_after
        path._commit_reference_window(token)
    assert path.index == path.sample_count and not path.complete
    token = preview(path, planner, (path.sample_count + 1) * path._dt)
    assert token.complete_after and token.index_before == token.index_after
    assert not path.complete
    path._commit_observed_reference_completion(token)
    assert path.complete and path._reference_window_pending is None


def test_observed_completion_cannot_commit_unexecuted_reference_motion(setup):
    path, planner = make_path(setup)
    token = preview(path, planner, path._dt)
    with pytest.raises(RuntimeError, match="unexecuted reference increment"):
        path._commit_observed_reference_completion(token)
    assert path.index == 0 and path._reference_window_pending is token
    path._restore_reference_window(token, zero_applied=True)


def test_replaced_public_playback_cannot_be_bypassed_by_window_preview(setup, monkeypatch):
    path, planner = make_path(setup)
    monkeypatch.setattr(TimedJointPath, "advance", lambda *args, **kwargs: None)
    with pytest.raises(RuntimeError, match="original timed playback methods"):
        preview(path, planner, path._dt)
    assert path.index == 0 and path._last_timestamp is None
