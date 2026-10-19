"""Window receipts skip only exact basic checks inside one real C0 worker.

The toy model/guards are production code. Explicit ACK calls below are synthetic
host authority, not physical application evidence. Profiling is read-only.
"""

import copy
import sys
from contextlib import contextmanager
from dataclasses import replace

import pytest
from tests.task import test_serial_basic_segment_scope as fixtures

from fastsim_plugin_mission.task.motions import feedback_joint_tracker, reference_window
from fastsim_plugin_mission.task.motions.bounded_frame_plan import _BasicSegmentScope
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyReferenceWindow, WholeBodyState

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
entering = fixtures.entering
physical_entry = fixtures.physical_entry
actual_basic_calls = fixtures.actual_basic_calls


@contextmanager
def actual_frame_guards(policy):
    previous = sys.getprofile()
    code = SerialDoorHandoff._transfer_command_failure.__code__
    calls = []

    def profile(frame, event, argument):
        if previous is not None:
            previous(frame, event, argument)
        if event == "call" and frame.f_code is code:
            active = frame.f_locals.get("self")
            if type(active) is SerialDoorHandoff and active.robot is policy.robot:
                calls.append(frame.f_locals["end_q"].copy())

    sys.setprofile(profile)
    try:
        yield calls
    finally:
        sys.setprofile(previous)


@pytest.fixture
def window_entry(physical_entry):
    execution, policy, state, guards = physical_entry
    started = execution.started_at
    execution.started_at = None
    execution._enable_reference_windows(frame_period_s=execution.config.dt/5, max_window_s=execution.config.dt)
    execution.started_at = started
    path = policy.transfer_path
    raw, goal = execution.robot.configuration(state.positions), path.configurations[-1].copy()
    raw.setflags(write=False)
    goal.setflags(write=False)
    path.configurations, path.sample_count, path.index = (raw, goal), 1, 0
    path._current_q, path._full_reference_q = raw, None
    return execution, policy, state, guards


@pytest.fixture
def scope_case(window_entry):
    execution, policy, state, _ = window_entry
    scope = execution._basic_segment_scope(state)
    assert isinstance(scope, _BasicSegmentScope)
    raw = execution.robot.configuration(state.positions)
    end = policy.transfer_path.configurations[-1]
    held = policy._body_holds(state.positions)
    try:
        yield execution, policy, state, raw, end, held, scope
    finally:
        scope.close()


def test_real_window_reuses_basic_passes_but_runs_every_original_frame_guard(window_entry):
    execution, policy, state, _ = window_entry
    raw = execution.robot.configuration(state.positions)
    with actual_basic_calls(policy.planner) as basic, actual_frame_guards(policy) as guards:
        command = execution.step(state)
    assert command.reference_window is not None
    assert execution.diagnostics["transfer_basic_scope_enabled"] is True
    assert execution.diagnostics["transfer_basic_guard_reuses"] > 0
    endpoint = execution.robot.configuration(command.positions)
    exact = [row for row in basic if row[3] and np.array_equal(row[0], raw) and np.array_equal(row[1], endpoint)]
    # Preview admission and the subsequently frozen complete target have
    # distinct owner contexts. Each is checked once, never merged by endpoint.
    assert len(exact) == 2
    for frame in command.reference_window.frames:
        assert any(np.array_equal(q, execution.robot.configuration(frame.positions)) for q in guards)
    assert not any("scope" in name for name in vars(execution._prepared_command.policy))


def test_identical_window_context_skips_one_real_basic_call_and_restores_start(scope_case):
    execution, policy, state, raw, end, held, scope = scope_case
    execution.robot.update(raw)
    before = execution.robot.pose(policy.push.frame).homogeneous.copy()
    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        execution.robot.update(end)
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 1 and scope.checks == scope.reuses == 1 and scope.trusted
    np.testing.assert_array_equal(execution.robot.pose(policy.push.frame).homogeneous, before)


@pytest.mark.parametrize("change", ["partial", "held", "measured", "root", "full", "scene", "limits", "config"])
def test_window_segment_and_context_mutations_require_real_revalidation(scope_case, change):
    execution, policy, state, raw, end, held, scope = scope_case
    start, candidate, held, measured = raw.copy(), end.copy(), dict(held), True
    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(start, candidate, state.obstacles, held, measured_start=measured) is None
        if change == "partial":
            candidate = .5*(raw+end)
        elif change == "held":
            held["grip"] += 1e-7
        elif change == "measured":
            measured = False
        elif change == "root":
            state.world_from_model.translation[0] += 1e-7
        elif change == "full":
            policy._entry_full_reference_q = end.copy()
            policy._entry_full_reference_q.setflags(write=False)
        elif change == "scene":
            state.obstacles[-1].pose.translation[0] += 1e-7
        elif change == "limits":
            execution.robot.model.upperPositionLimit[0] -= 1e-7
        else:
            policy.planner.config = replace(
                policy.planner.config, safe_distance=policy.planner.config.safe_distance*1.01,
            )
        scope.check(start, candidate, state.obstacles, held, measured_start=measured)
    assert len(calls) == 2 and scope.reuses == 0


@pytest.mark.parametrize("callback", [
    "execution", "serial", "preview", "copy_hook", "copy_registry", "tracker_factory", "interpolate", "dto",
    "path_state", "state_getter",
])
def test_unknown_window_callbacks_disable_an_old_basic_pass(scope_case, monkeypatch, callback):
    execution, policy, state, raw, end, held, scope = scope_case
    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        if callback in {"execution", "serial", "preview"}:
            owner, name = {"execution": (execution, "_window_samples"),
                           "serial": (policy, "_reference_window_failure"),
                           "preview": (policy.transfer_path, "_preview_reference_window")}[callback]
            original = getattr(owner, name)
            monkeypatch.setattr(owner, name, lambda *a, **k: original(*a, **k))
        elif callback == "copy_hook":
            monkeypatch.setattr(policy.transfer_path, "__copy__", lambda: policy.transfer_path, raising=False)
        elif callback == "copy_registry":
            monkeypatch.setitem(copy.dispatch_table, type(policy.transfer_path), lambda value: ())
        elif callback == "tracker_factory":
            original = feedback_joint_tracker.FeedbackJointTracker.__init__
            monkeypatch.setattr(feedback_joint_tracker.FeedbackJointTracker, "__init__",
                                lambda *a, **k: original(*a, **k))
        elif callback == "interpolate":
            original = reference_window._interpolate_reference_window
            monkeypatch.setattr(reference_window, "_interpolate_reference_window", lambda *a, **k: original(*a, **k))
        elif callback == "path_state":
            class UnknownState(dict):
                pass

            monkeypatch.setattr(policy.transfer_path, "__dict__", UnknownState(vars(policy.transfer_path)))
        elif callback == "state_getter":
            original = WholeBodyState.__getattribute__
            monkeypatch.setattr(WholeBodyState, "__getattribute__", lambda *a, **k: original(*a, **k))
        else:
            original = WholeBodyReferenceWindow.__post_init__
            monkeypatch.setattr(WholeBodyReferenceWindow, "__post_init__", lambda *a, **k: original(*a, **k))
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 2 and scope.reuses == 0 and not scope.trusted and not scope._passes


def test_readonly_array_subclass_is_not_an_owned_plain_timing_buffer(scope_case):
    _, policy, state, raw, end, held, scope = scope_case

    class UnknownArray(np.ndarray):
        pass

    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        policy.transfer_path._current_q = policy.transfer_path.current_q.view(UnknownArray)
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 2 and not scope.trusted and not scope._passes


def test_rejection_and_owner_context_exception_clear_prior_success_and_restore_start(scope_case, monkeypatch):
    execution, policy, state, raw, end, held, scope = scope_case
    execution.robot.update(raw)
    expected_pose = execution.robot.pose(policy.push.frame).homogeneous.copy()
    with actual_basic_calls(policy.planner) as calls:
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        bad_held = {**held, "grip": held["grip"]+.001}
        assert scope.check(raw, end, state.obstacles, bad_held, measured_start=True) == "held_position_mismatch"
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
        original = scope.owner_context

        def failed():
            execution.robot.update(end)
            raise RuntimeError("synthetic window owner context failure")

        monkeypatch.setattr(scope, "owner_context", failed)
        with pytest.raises(RuntimeError, match="owner context failure"):
            scope.check(raw, end, state.obstacles, held, measured_start=True)
        assert not scope._passes
        np.testing.assert_array_equal(execution.robot.pose(policy.push.frame).homogeneous, expected_pose)
        monkeypatch.setattr(scope, "owner_context", original)
        assert scope.check(raw, end, state.obstacles, held, measured_start=True) is None
    assert len(calls) == 4


def test_c1_and_a_new_capture_never_consume_c0_window_basic_receipts(window_entry):
    execution, policy, state, _ = window_entry
    command = execution.step(state)
    candidate, reference, previous = execution._prepared_revalidation_positions()
    fresh = replace(state, timestamp=state.timestamp+execution.config.dt)
    with actual_basic_calls(policy.planner) as checks, actual_frame_guards(policy) as guards:
        retained = execution._revalidate_prepared_command(
            fresh, candidate_positions=candidate, reference_positions=reference, previous_positions=previous,
            reference_window=command.reference_window,
        )
    assert retained.reference_window is not None and checks
    assert len(guards) == len(command.reference_window.frames)
    assert "transfer_basic_guard_reuses" not in execution.diagnostics
    execution._acknowledge_reference_window()
    first = execution._basic_segment_scope(fresh)
    first.close()
    second = execution._basic_segment_scope(fresh)
    assert second is not first and not second._passes
    second.close()


def test_unsafe_full_reference_is_not_replaced_by_a_cached_basic_pass(window_entry):
    execution, policy, state, _ = window_entry
    raw = execution.robot.configuration(state.positions)
    execution.robot.update(raw)
    expected_pose = execution.robot.pose(policy.push.frame).homogeneous.copy()
    joint = execution.robot.model.frames[execution.robot.model.getFrameId(policy.pull.frame)].parentJoint
    name = execution.robot.model.names[joint]
    unsafe = execution.robot.configuration({**state.positions, name: state.positions[name]+.003})
    unsafe.setflags(write=False)
    policy.transfer_path.configurations = (policy.transfer_path.configurations[0], unsafe)
    with actual_basic_calls(policy.planner) as calls, pytest.raises(RuntimeError, match="steady_frame_pose"):
        execution.step(state)
    assert calls and execution.closed
    np.testing.assert_array_equal(execution.robot.pose(policy.push.frame).homogeneous, expected_pose)
