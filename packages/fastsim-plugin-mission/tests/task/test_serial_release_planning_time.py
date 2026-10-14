"""Only host-confirmed release planning can defer one jaw-stall interval."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task.test_serial_handoff import release_scene as _release_scene
from tests.task.test_serial_handoff import scene as _scene
from tests.task.test_serial_handoff import serial_scene as _serial_scene
from tests.task.test_serial_handoff import update
from tests.task.test_serial_release_search_cache import search_case as _search_case

from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")

scene = _scene
release_scene = _release_scene
serial_scene = _serial_scene
search_case = _search_case


@pytest.fixture
def releasing_policy(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = SerialDoorHandoff(backend.config, motion, backend._robot)
    policy.phase = "release"
    policy.started = policy.stage_started = policy.last_progress = observed.timestamp
    policy.hold = policy.robot.pose(policy.pull.frame).copy()
    policy.waiting_world = observed.world_from_model*policy.robot.pose(policy.push.frame)
    policy.withdrawal = np.array([0., 0., -.01])
    policy.certified_angle = observed.measured_angle
    policy.stationary_since = observed.timestamp-1.
    policy.stationary_angle = observed.measured_angle
    policy.release.start(observed)
    policy.planner = SimpleNamespace(planning_runs=0)
    planning = {"enabled": True}

    def planned_exit(*args, **kwargs):
        if planning["enabled"]:
            policy.planner.planning_runs += 1
        return None

    monkeypatch.setattr(policy, "_release_exit", planned_exit)
    yield policy, observed, planning


def first_plan(policy, observed):
    first = replace(observed, timestamp=observed.timestamp+policy.config.dt)
    update(policy, first)
    assert policy._release_planning_capture
    return first


def delayed(policy, observed):
    return replace(observed, timestamp=observed.timestamp+max(5., 100*policy.config.dt)+3.)


def test_host_confirmed_held_plan_preserves_release_progress_budget_once(releasing_policy):
    policy, observed, planning = releasing_policy
    first = first_plan(policy, observed)
    policy.note_planning_capture_held(first.timestamp)
    planning["enabled"] = False
    later = delayed(policy, first)
    angle, hold, raw = policy.certified_angle, policy.hold.homogeneous.copy(), dict(later.positions)
    update(policy, later)
    assert policy.phase == "release"
    assert policy.release.progress_time == pytest.approx(later.timestamp-first.timestamp)
    assert policy.certified_angle == angle and later.positions == raw
    np.testing.assert_array_equal(policy.hold.homogeneous, hold)
    assert policy._pending_held_release_plan is None
    # Subsequent command time remains mechanical time, even after one credit.
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(policy, delayed(policy, later))


def test_numerical_run_without_host_discard_confirmation_still_stalls(releasing_policy):
    policy, observed, planning = releasing_policy
    first = first_plan(policy, observed)
    planning["enabled"] = False
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(policy, delayed(policy, first))
    assert policy.release.progress_time == observed.timestamp


def test_elapsed_time_without_numerical_planning_still_stalls(releasing_policy):
    policy, observed, planning = releasing_policy
    planning["enabled"] = False
    first = replace(observed, timestamp=policy.config.dt)
    update(policy, first)
    policy.note_planning_capture_held(first.timestamp)
    assert policy._pending_held_release_plan is None
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(policy, delayed(policy, first))


def test_held_release_planning_does_not_refresh_door_drift_certificate(releasing_policy):
    policy, observed, _ = releasing_policy
    first = first_plan(policy, observed)
    policy.note_planning_capture_held(first.timestamp)
    later = replace(delayed(policy, first), measured_angle=observed.measured_angle+.1)
    with pytest.raises(RuntimeError, match="door moved beyond the checked release clearance"):
        update(policy, later)
    assert policy.certified_angle == observed.measured_angle


def test_repeated_held_plans_without_measured_progress_cannot_hide_stall(releasing_policy):
    policy, observed, _ = releasing_policy
    first = first_plan(policy, observed)
    policy.note_planning_capture_held(first.timestamp)
    second = delayed(policy, first)
    update(policy, second)
    assert policy._release_planning_capture
    credited = policy.release.progress_time
    policy.note_planning_capture_held(second.timestamp)
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(policy, delayed(policy, second))
    assert policy.release.progress_time == credited


def test_new_measured_jaw_progress_allows_one_new_held_plan_credit(releasing_policy):
    policy, observed, _ = releasing_policy
    first = first_plan(policy, observed)
    policy.note_planning_capture_held(first.timestamp)
    second = replace(delayed(policy, first), positions={**observed.positions, "grip": .0002})
    update(policy, second)
    assert policy.release._progress_positions["grip"] == .0002
    assert policy.release.progress_time == second.timestamp
    policy.note_planning_capture_held(second.timestamp)
    third = delayed(policy, second)
    update(policy, third)
    assert policy.phase == "release" and policy.release.progress_time == third.timestamp


def test_held_plan_requires_matching_and_fresh_capture_timestamp(releasing_policy):
    policy, observed, planning = releasing_policy
    first = first_plan(policy, observed)
    with pytest.raises(ValueError, match="current capture timestamp"):
        policy.note_planning_capture_held(first.timestamp+policy.config.dt)
    policy.note_planning_capture_held(first.timestamp)
    with pytest.raises(ValueError, match="fresh measured states"):
        update(policy, first)
    assert policy.release.progress_time == observed.timestamp
    assert policy._pending_held_release_plan is not None
    planning["enabled"] = False
    update(policy, delayed(policy, first))
    assert policy._pending_held_release_plan is None


def test_late_fresh_actual_jaw_progress_is_observed_before_stall_and_search(releasing_policy, monkeypatch):
    policy, observed, planning = releasing_policy
    planning["enabled"] = False
    later = replace(delayed(policy, observed), positions={**observed.positions, "grip": .0004258277})
    searched = []

    def checked_search(*args, **kwargs):
        searched.append(policy.release.progress_time)
        assert policy.release.progress_time == later.timestamp
        return None

    monkeypatch.setattr(policy, "_release_exit", checked_search)
    update(policy, later)
    assert policy.phase == "release" and searched == [later.timestamp]
    assert policy.release._progress_positions == {"grip": later.positions["grip"]}
    # The same held aperture on a later capture cannot renew another deadline.
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(policy, delayed(policy, later))
    assert searched == [later.timestamp]


@pytest.mark.parametrize("change", [0., .00001, .00003125, -.0002])
def test_late_no_progress_noise_threshold_or_reverse_motion_still_stalls(releasing_policy, monkeypatch, change):
    policy, observed, _ = releasing_policy
    if change < 0:
        observed = replace(observed, positions={**observed.positions, "grip": .001})
        policy.release.start(observed)
    later = replace(delayed(policy, observed), positions={**observed.positions,
                                                         "grip": observed.positions["grip"]+change})
    searched = []
    monkeypatch.setattr(policy, "_release_exit", lambda *args, **kwargs: searched.append(args))
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(policy, later)
    assert policy.release.progress_time == observed.timestamp and not searched
    assert policy.release._progress_positions == {"grip": observed.positions["grip"]}


def test_late_passive_motion_cannot_refresh_the_jaw_stall_deadline(search_case):
    case = search_case
    later = replace(delayed(case.policy, case.observed),
                    positions={**case.observed.positions, "passive_axis": .02})
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        update(case.policy, later)
    assert case.policy.release.progress_time == case.observed.timestamp and not case.calls


def test_model_only_jaw_progress_cannot_replace_the_raw_capture(releasing_policy):
    policy, observed, _ = releasing_policy
    later = replace(delayed(policy, observed), positions={**observed.positions, "grip": .0005})
    policy.robot.update(policy.robot.configuration(later.positions))
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        policy.update(later, later.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                      later.hinge_axis, later.hinge_pose, .01, measured_positions=observed.positions)
    assert policy.release.progress_time == observed.timestamp


def test_release_starts_from_the_raw_capture_and_does_not_reobserve_model_adjustments(releasing_policy):
    policy, observed, planning = releasing_policy
    planning["enabled"] = False
    policy.phase = "settle"
    modeled = replace(observed, timestamp=policy.config.dt,
                      positions={**observed.positions, "grip": .001})
    raw = {**observed.positions, "grip": .0008}
    policy.robot.update(policy.robot.configuration(modeled.positions))
    policy.update(modeled, modeled.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                  modeled.hinge_axis, modeled.hinge_pose, .01, measured_positions=raw)
    assert policy.phase == "release"
    assert policy.release._progress_positions == {"grip": raw["grip"]}
    assert policy.release.progress_time == modeled.timestamp


def test_progress_observation_is_idempotent_and_keeps_an_outward_baseline(releasing_policy):
    policy, observed, _ = releasing_policy
    release = policy.release
    first = replace(observed, timestamp=.02, positions={**observed.positions, "grip": .0002})
    assert release.observe_progress(first)
    assert not release.observe_progress(first)
    assert release.progress_time == first.timestamp
    for timestamp, position in ((.04, .00005), (.06, .0002), (.08, .00021)):
        assert not release.observe_progress(replace(first, timestamp=timestamp,
                                                   positions={**first.positions, "grip": position}))
        assert release.progress_time == first.timestamp
        assert release._progress_positions == {"grip": .0002}
    with pytest.raises(ValueError, match="fresh measured state"):
        release.observe_progress(first)


def test_progress_observation_supports_a_negative_opening_direction(releasing_policy):
    policy, observed, _ = releasing_policy
    release = policy.release
    release.pull = replace(release.pull, open_joints={"grip": 0.})
    initial = replace(observed, positions={**observed.positions, "grip": .001})
    release.start(initial)
    opening = replace(initial, timestamp=.02, positions={**initial.positions, "grip": .0008})
    assert release.observe_progress(opening)
    reverse = replace(opening, timestamp=.04, positions={**initial.positions, "grip": .001})
    assert not release.observe_progress(reverse)
    assert release.progress_time == opening.timestamp and release._progress_positions == {"grip": .0008}


def test_reverse_motion_after_overshooting_the_open_limit_cannot_refresh_progress(releasing_policy):
    policy, observed, _ = releasing_policy
    release = policy.release
    opened = replace(observed, timestamp=.02, positions={**observed.positions, "grip": .0402})
    assert release.observe_progress(opened)
    reverse = replace(opened, timestamp=.04, positions={**observed.positions, "grip": .0399})
    assert not release.observe_progress(reverse)
    assert release.progress_time == opened.timestamp
