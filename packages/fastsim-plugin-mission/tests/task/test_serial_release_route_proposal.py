"""A discarded compound proposes a ray; fresh jaw geometry still decides action."""
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_release_preunload_reserve as reserve
from tests.task import test_serial_release_unloading as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import FramePlanResult

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
unloading_case = fixtures.unloading_case
controller = fixtures.controller


def attest_discarded_compound(policy, observed):
    """Isolate numerical completion metadata; use the real raw geometry/FSM."""
    q = policy.robot.configuration(observed.positions)
    policy.certificate = FramePlanResult(True, "succeeded", (q,), 0, 0., 0., 1, 0., 1)
    policy.inside_path_clear = True
    policy.last_time = policy._release_compound_capture_time = observed.timestamp
    policy._previous_capture_planned = policy._release_planning_capture = True
    policy.note_planning_capture_held(observed.timestamp)
    assert policy._release_route_proposal_pending


def forbid_search(policy, monkeypatch):
    monkeypatch.setattr(policy, "_release_exit", lambda *args, **kwargs: pytest.fail("Must not repeat exit search"))
    monkeypatch.setattr(policy, "_fresh_release_compound",
                        lambda *args, **kwargs: pytest.fail("Not ready for another complete proof"))


@pytest.mark.parametrize("missing", ["host", "inside", "certificate", "current_time"])
def test_only_current_successful_full_compound_and_host_discard_establish_proposal(unloading_case, missing):
    policy, observed = unloading_case
    q = policy.robot.configuration(observed.positions)
    policy.certificate = FramePlanResult(missing != "certificate", "succeeded", (q,), 0, 0., 0., 1, 0., 1)
    policy.inside_path_clear = missing != "inside"
    policy.last_time = observed.timestamp
    policy._release_compound_capture_time = observed.timestamp + (1. if missing == "current_time" else 0.)
    policy._previous_capture_planned = policy._release_planning_capture = True
    if missing != "host":
        policy.note_planning_capture_held(observed.timestamp)
    assert not policy._release_route_proposal_pending


def test_host_confirmed_proposal_uses_fresh_raw_ray_and_reserve_before_new_ik(unloading_case, monkeypatch):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    forbid_search(policy, monkeypatch)
    carrier = dict(policy.carrier_positions)
    hold, waiting = policy.hold.homogeneous.copy(), policy.waiting_world.homogeneous.copy()
    direction = policy.withdrawal.copy()
    fresh = replace(observed, timestamp=policy.config.dt)
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert policy._release_route_proposal_pending and policy._release_reserve_pending
    assert policy._release_reserve_opening and policy.release_targets["grip"] > fresh.positions["grip"]
    assert not policy.release_unloading and not policy.primary_cleared and not policy.release_path_clear
    assert policy.carrier_positions == carrier and not policy.wholebody_withdrawal_certified
    np.testing.assert_array_equal(policy.hold.homogeneous, hold)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    np.testing.assert_array_equal(policy.withdrawal, direction)
    runs, clock = policy.planner.planning_runs, policy.release.progress_time
    later = replace(fresh, timestamp=fresh.timestamp+policy.config.dt)
    fixtures.update(policy, later, fixtures.issued_with_preload(later))
    assert policy.planner.planning_runs == runs and policy.release.progress_time == clock
    assert policy._pending_held_release_plan is None


def test_uncleared_proposal_retains_original_safe_opening_without_numeric_search(unloading_case, monkeypatch):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    forbid_search(policy, monkeypatch)
    # Isolate an unproved retained ray while retaining real current gaps and
    # the original IR opening/correction decisions; never mark it executable.
    monkeypatch.setattr(policy.release, "_translation_clear", lambda *args: False)
    fresh = replace(observed, timestamp=policy.config.dt)
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert not policy.release.path_clear and not policy._release_reserve_pending
    assert policy.release_targets == policy.release._next_opening_targets(fresh)
    assert policy.phase == "release" and not policy.primary_cleared
    assert policy._release_route_proposal_pending and not policy.release_path_clear


def test_original_other_collision_correction_does_not_force_jaw_opening(unloading_case, monkeypatch):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    forbid_search(policy, monkeypatch)
    monkeypatch.setattr(policy.release, "_measure_withdrawal", lambda *args: (
        .0025, .001, [(.001, np.zeros(3), np.array([-.01, 0., 0.]))], False,
    ))
    fresh = replace(observed, timestamp=policy.config.dt)
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert not policy.release_targets and np.linalg.norm(policy.release_pose_offset) > 0.
    assert not policy._release_reserve_pending and not policy.primary_cleared
    assert not policy.release_path_clear


def test_nonstationary_proposal_holds_current_jaw_and_uses_original_deadline(unloading_case, monkeypatch):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    forbid_search(policy, monkeypatch)
    panel = replace(observed.obstacles[0], angular_velocity=np.array([0., .1, 0.]))
    fresh = replace(observed, timestamp=policy.config.dt, obstacles=(panel, observed.obstacles[1]))
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    assert not policy.door_stationary and policy.release_targets == {"grip": fresh.positions["grip"]}
    assert policy._release_route_proposal_pending and not policy._release_reserve_pending
    clock = policy.release.progress_time
    with pytest.raises(RuntimeError, match="gradual release stalled"):
        fixtures.update(policy, replace(fresh, timestamp=clock+max(5., 100*policy.config.dt)+.01),
                        fixtures.issued_with_preload(fresh))
    assert policy.release.progress_time == clock


def test_proposal_never_downgrades_sticky_reserve_after_actual_clearance_loss(unloading_case, monkeypatch):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    forbid_search(policy, monkeypatch)
    fresh = replace(observed, timestamp=policy.config.dt)
    fixtures.update(policy, fresh, fixtures.issued_with_preload(fresh))
    unsafe = reserve.move_handle(replace(fresh, timestamp=fresh.timestamp+policy.config.dt), .001946-.0025)
    with pytest.raises(RuntimeError, match="measured reserve clearance invalidated"):
        fixtures.update(policy, unsafe, fixtures.issued_with_preload(unsafe))
    assert policy._release_reserve_pending and policy._release_route_proposal_pending
    assert not policy._release_reserve_opening and not policy.primary_cleared


@pytest.mark.parametrize("issued_reference", [False, True])
def test_ready_proposal_requires_fresh_compound_and_original_withdraw_replan(
    unloading_case, monkeypatch, issued_reference,
):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    if not issued_reference:
        observed = reserve.move_handle(observed, .002)
    calls = []
    original = policy._fresh_release_compound

    def fresh_proof(*args, **kwargs):
        calls.append(args[0].timestamp)
        return original(*args, **kwargs)

    monkeypatch.setattr(policy, "_fresh_release_compound", fresh_proof)
    first = replace(observed, timestamp=policy.config.dt)
    issued = fixtures.issued_with_preload(first, -.004) if issued_reference else None
    if issued is not None:
        assert policy._issued_release_handle_ready(policy.robot.configuration(issued), first.obstacles)
    fixtures.update(policy, first, issued)
    assert calls == [first.timestamp] and policy._release_compound_capture_time == first.timestamp
    assert policy.primary_cleared and policy.phase == "withdraw" and policy.withdrawal_plan_pending
    assert not policy._release_route_proposal_pending
    assert policy.carrier_positions and not policy.wholebody_withdrawal_certified
    if issued_reference:
        assert policy.handle_clearance == pytest.approx(.0025), "Ready drive does not require a new raw 4 mm reserve"


def test_new_ray_is_measured_after_fresh_proof_without_double_update_or_clock_credit(unloading_case, monkeypatch):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    direction = policy.withdrawal.copy()
    observed = reserve.move_handle(observed, .002)

    def new_unsafe_ray(state, *args):
        policy.withdrawal = -direction
        policy._release_compound_capture_time = state.timestamp
        return (SimpleNamespace(translation=np.zeros(3)),)

    monkeypatch.setattr(policy, "_fresh_release_compound", new_unsafe_ray)
    fresh = replace(observed, timestamp=policy.config.dt)
    with pytest.raises(RuntimeError, match="fresh withdrawal clearance invalidated"):
        fixtures.update(policy, fresh, None)
    assert policy.release._last_time == fresh.timestamp
    assert policy.release._last_observed_time == fresh.timestamp
    assert policy.release.progress_time == fresh.timestamp
    assert not policy.raw_partial_release_clear and not policy.release_path_clear and not policy.primary_cleared


def test_pure_ray_measurement_has_no_release_history_targets_or_shared_fk_side_effect(unloading_case):
    policy, observed = unloading_case
    release = policy.release
    release.targets = {"grip": .013}
    before = (release._last_time, release._last_observed_time, release.progress_time,
              dict(release._progress_positions), dict(release.targets), release.path_clear)
    shared = policy.robot.pose(policy.pull.frame).homogeneous.copy()
    handle, other, _witnesses, clear = release._measure_withdrawal(
        observed.positions, observed.obstacles, policy.withdrawal,
    )
    assert clear and handle == pytest.approx(.0025) and other >= policy.config.safe_distance
    assert before == (release._last_time, release._last_observed_time, release.progress_time,
                      dict(release._progress_positions), dict(release.targets), release.path_clear)
    np.testing.assert_array_equal(policy.robot.pose(policy.pull.frame).homogeneous, shared)


def test_leave_release_and_execution_close_clear_proposal(unloading_case, controller):
    policy, observed = unloading_case
    attest_discarded_compound(policy, observed)
    policy._transition("pull", observed.timestamp)
    assert not policy._release_route_proposal_pending
    execution, controlled, *_ = controller
    controlled._release_route_proposal_pending = True
    execution.close()
    assert execution.closed and not controlled._release_route_proposal_pending
