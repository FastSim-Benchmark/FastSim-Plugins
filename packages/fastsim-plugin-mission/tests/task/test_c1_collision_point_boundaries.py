"""Collision receipts never replace current limits, holds or C1 ownership.

These use native geometric checks with synthetic captures and ACK inputs. They
do not replay a recorded capture or establish native runtime activation.
"""

import math
import sys
from contextlib import contextmanager
from dataclasses import replace

import pytest
from tests.task import test_c1_collision_point_scope as fixtures

from fastsim_plugin_mission.task.motions import door_execution
from fastsim_plugin_mission.task.motions.bounded_frame_plan import _BasicCollisionPointScope

np = fixtures.np
coal = pytest.importorskip("coal")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
entering = fixtures.entering
window = fixtures.window


@pytest.fixture
def point_case(window):
    execution, policy, state, _command = window
    q = execution.robot.configuration(state.positions)
    execution.robot.update(q)
    pose = pin.SE3.Identity()
    pose.translation[0] = 10.
    far = Obstacle("point-boundary-far", coal.Sphere(.01), pose)
    obstacles = (*state.obstacles, far)
    scope = _BasicCollisionPointScope(policy.planner, state, enabled=True)
    assert scope.check(q, q, obstacles, {}) is None
    assert scope.trusted and scope.checks == 1 and scope.reuses == 1
    assert len(scope._passes) == 1
    try:
        yield execution, policy, state, q, obstacles, scope
    finally:
        scope.close()
        execution.robot.update(q)


def scalar(execution, q):
    for name in execution.robot.independent:
        joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
        if (joint.nq == 1 and float(q[joint.idx_q])
                > float(execution.robot.model.lowerPositionLimit[joint.idx_q])+.001):
            return name, joint
    raise AssertionError("the native toy requires a finite scalar with inward room")


@contextmanager
def created_scopes():
    constructor = _BasicCollisionPointScope.__init__.__code__
    previous = sys.getprofile()
    scopes = []

    def profile(frame, event, argument):
        if previous is not None:
            previous(frame, event, argument)
        if frame.f_code is constructor and event == "return":
            scopes.append(frame.f_locals["self"])

    sys.setprofile(profile)
    try:
        yield scopes
    finally:
        sys.setprofile(previous)


def test_cached_collision_does_not_exempt_a_new_held_mismatch(point_case):
    execution, policy, _state, q, obstacles, scope = point_case
    name, joint = scalar(execution, q)
    before = scope.checks, scope.reuses
    with fixtures.original_checks(policy.planner) as (calls, _):
        failure = scope.check(q, q, obstacles, {name: float(q[joint.idx_q])+.002})
    assert failure == "held_position_mismatch"
    assert calls["_state_status"] == 1 and calls["_joint_limit_status"] >= 1
    assert calls["_collision_status"] == 0
    assert (scope.checks, scope.reuses) == before
    assert not scope._passes and scope._context is None


def test_measured_start_collision_pass_cannot_legalize_the_same_strict_state(point_case):
    execution, policy, _state, q, obstacles, scope = point_case
    _name, joint = scalar(execution, q)
    bound = float(q[joint.idx_q])-2e-5
    execution.robot.model.upperPositionLimit[joint.idx_q] = bound
    legal = q.copy()
    legal[joint.idx_q] = bound-2e-5
    assert scope.check(q, legal, obstacles, {}, measured_start=True) is None
    assert scope._passes
    before = scope.checks, scope.reuses
    with fixtures.original_checks(policy.planner) as (calls, _):
        failure = scope.check(q, q, obstacles, {}, measured_start=False)
    assert failure is not None and failure.startswith("joint_limit:")
    assert calls["_collision_status"] == 0 and calls["_joint_limit_status"] >= 1
    assert (scope.checks, scope.reuses) == before
    assert not scope._passes and scope._context is None


@pytest.mark.parametrize("changed", ["scene_pose", "permissions", "root", "model_bound", "placement"])
def test_changed_point_context_recomputes_collision_before_any_new_pass(point_case, changed):
    execution, policy, state, q, obstacles, scope = point_case
    if changed == "scene_pose":
        obstacles[-1].pose.translation[0] += 1.
    elif changed == "permissions":
        obstacles = (*obstacles[:-1], replace(obstacles[-1], allowed_frames=frozenset((policy.pull.frame,))))
    elif changed == "root":
        state.world_from_model.translation[0] += .001
    elif changed == "model_bound":
        _name, joint = scalar(execution, q)
        execution.robot.model.upperPositionLimit[joint.idx_q] = float(q[joint.idx_q])+.1
    else:
        execution.robot.geometry.geometryObjects[0].placement.translation[0] += 1e-5
    with fixtures.original_checks(policy.planner) as (calls, _):
        scope.check(q, q, obstacles, {})
    # A new pass may be reused for the second identical endpoint, but the old
    # context must never remove the first collision computation.
    assert calls["_collision_status"] >= 1


@pytest.mark.parametrize("changed", ["planner_method", "bound_inputs", "bound_point_context", "bound_callback"])
def test_unknown_actual_methods_use_original_public_segments_without_point_passes(point_case, monkeypatch, changed):
    _execution, policy, _state, q, obstacles, scope = point_case
    if changed == "planner_method":
        original = policy.planner._collision_status

        def delegated(*args):
            return original(*args)

        monkeypatch.setattr(policy.planner, "_collision_status", delegated)
    else:
        name = {"bound_inputs": "_inputs", "bound_point_context": "_point_context",
                "bound_callback": "_collision_check"}[changed]

        def unknown(*args):
            pytest.fail("an unknown point callback cannot be invoked")

        monkeypatch.setattr(scope, name, unknown)
    before = scope.checks, scope.reuses
    with fixtures.original_checks(policy.planner) as (calls, _):
        assert scope.check(q, q, obstacles, {}) is None
    assert calls["_collision_status"] == calls["_state_status"] == 2
    assert (scope.checks, scope.reuses) == before
    assert not scope.trusted and not scope._passes and scope._context is None


def test_collision_failure_and_exception_clear_receipts_and_restore_start_fk(point_case, monkeypatch):
    execution, policy, _state, q, obstacles, scope = point_case
    expected = execution.robot.pose(policy.pull.frame).homogeneous.copy()
    geometry = execution.robot.geometry.geometryObjects[0]
    blocker_pose = execution.robot.data.oMi[geometry.parentJoint]*geometry.placement
    blocker = Obstacle("point-boundary-blocker", coal.Sphere(.1), blocker_pose)
    failure = scope.check(q, q, (*obstacles, blocker), {})
    assert failure == "scene_collision" and not scope._passes and scope._context is None
    np.testing.assert_array_equal(execution.robot.pose(policy.pull.frame).homogeneous, expected)
    assert scope.check(q, q, obstacles, {}) is None and scope._passes

    def broken(*args):
        raise RuntimeError("collision-boundary-error")

    with monkeypatch.context() as changed:
        changed.setattr(policy.planner, "_collision_status", broken)
        with pytest.raises(RuntimeError, match="collision-boundary-error"):
            scope.check(q, q, obstacles, {})
    assert not scope._passes and scope._context is None and not scope.trusted
    np.testing.assert_array_equal(execution.robot.pose(policy.pull.frame).homogeneous, expected)


def test_closed_scope_cannot_create_a_receipt_through_a_retained_callback(point_case):
    _execution, _policy, _state, q, obstacles, scope = point_case
    callback = scope._collision_check
    scope.close()
    assert not scope._passes and scope._context is None
    with pytest.raises(RuntimeError, match="closed"):
        scope.check(q, q, obstacles, {})
    with pytest.raises(RuntimeError, match="closed"):
        callback(q, obstacles, {})
    assert not scope._passes and scope._context is None


def test_point_receipts_are_bounded_and_close_drops_all_geometry_context(point_case):
    execution, _policy, _state, q, obstacles, scope = point_case
    _name, joint = scalar(execution, q)
    for index in range(34):
        point = q.copy()
        point[joint.idx_q] -= index*1e-6
        assert scope.check(point, point, obstacles, {}) is None
        assert len(scope._passes) <= 32
    scope.close()
    assert not scope._passes and scope._context is None


def test_a_supported_but_unknown_shape_type_keeps_original_collision_checks(point_case):
    _execution, policy, _state, q, obstacles, scope = point_case

    class OtherSphere(coal.Sphere):
        pass

    unknown = replace(obstacles[-1], shape=OtherSphere(.01))
    with fixtures.original_checks(policy.planner) as (calls, _):
        assert scope.check(q, q, (*obstacles[:-1], unknown), {}) is None
    assert calls["_collision_status"] == calls["_state_status"] == 2
    assert not scope.trusted and not scope._passes and scope._context is None


def test_context_changed_after_collision_cannot_store_the_old_point_pass(point_case):
    _execution, policy, _state, q, obstacles, scope = point_case
    scope._passes.clear()
    collision_code = type(policy.planner)._collision_status.__code__
    previous = sys.getprofile()
    changed = []

    def profile(frame, event, argument):
        if previous is not None:
            previous(frame, event, argument)
        if (frame.f_code is collision_code and event == "return"
                and frame.f_locals.get("self") is policy.planner and not changed):
            obstacles[-1].pose.translation[0] += .01
            changed.append(True)

    sys.setprofile(profile)
    try:
        with fixtures.original_checks(policy.planner) as (calls, _):
            assert scope.check(q, q, obstacles, {}) is None
    finally:
        sys.setprofile(previous)
    assert changed and calls["_collision_status"] == 2


def test_owner_exception_clears_points_and_restores_fk(point_case):
    execution, policy, state, q, obstacles, _scope = point_case
    expected = execution.robot.pose(policy.pull.frame).homogeneous.copy()

    def broken(_native):
        execution.robot.update(q+np.zeros_like(q))
        raise RuntimeError("point-owner-error")

    with_scope = _BasicCollisionPointScope(policy.planner, state, enabled=True, owner_context=broken)
    try:
        with pytest.raises(RuntimeError, match="point-owner-error"):
            with_scope.check(q, q, obstacles, {})
        assert not with_scope._passes and with_scope._context is None and not with_scope.trusted
        assert with_scope.authority_wall_s >= 0.0
        np.testing.assert_array_equal(execution.robot.pose(policy.pull.frame).homogeneous, expected)
    finally:
        with_scope.close()
    assert with_scope._point_owner_context is None and with_scope._native_context_in_progress is None


def test_each_fresh_c1_starts_cold_and_keeps_old_c0_counter_semantics(window):
    execution, policy, state, _command = window
    original = (policy.transfer_path.index, policy.last_progress, execution._transfer_tracker.command_q.copy())
    observed = []
    for offset in (.1, .2):
        with created_scopes() as scopes, fixtures.original_checks(policy.planner) as (calls, _):
            result = fixtures.fixtures.fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+offset))
        assert result.reference_window is not None and len(scopes) == 1
        assert scopes[0]._closed and not scopes[0]._passes and scopes[0]._context is None
        assert scopes[0]._point_owner_context is None and scopes[0]._native_context_in_progress is None
        data = execution.diagnostics["c1_collision_points"]
        assert data["enabled"] is True and data["point_checks"] == calls["_collision_status"] > 0
        assert data["point_reuses"] > 0
        assert "transfer_basic_guard_checks" not in execution.diagnostics
        assert "transfer_basic_guard_reuses" not in execution.diagnostics
        assert "transfer_basic_scope_enabled" not in execution.diagnostics
        assert "transfer_nominal_guard_checks" not in execution.diagnostics
        assert "transfer_nominal_guard_reuses" not in execution.diagnostics
        assert policy.transfer_path.index == original[0] and policy.last_progress == original[1]
        np.testing.assert_array_equal(execution._transfer_tracker.command_q, original[2])
        for name in ("authority_wall_s", "collision_wall_s"):
            assert math.isfinite(data[name]) and data[name] >= 0.0
        observed.append({name: data[name] for name in ("enabled", "point_checks", "point_reuses")})
    assert observed[0] == observed[1]


def test_unadmitted_fresh_c1_reports_false_zero_without_inheriting_c0_counts(window, monkeypatch):
    execution, _policy, state, _command = window
    execution.diagnostics.update(transfer_basic_guard_checks=999, transfer_basic_guard_reuses=999,
                                 transfer_nominal_guard_checks=999, transfer_nominal_guard_reuses=999)
    monkeypatch.setattr(door_execution, "_C1_COLLISION_SCOPE", object)
    result = fixtures.fixtures.fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+.1))
    assert result.reference_window is not None
    assert execution.diagnostics["c1_collision_points"] == {
        "enabled": False, "point_checks": 0, "point_reuses": 0,
        "authority_wall_s": 0.0, "collision_wall_s": 0.0,
    }
    assert not any(name in execution.diagnostics for name in (
        "transfer_basic_guard_checks", "transfer_basic_guard_reuses", "transfer_basic_scope_enabled",
        "transfer_nominal_guard_checks", "transfer_nominal_guard_reuses",
    ))


def test_even_unprepared_c1_entry_clears_the_previous_capture_metric(window):
    execution, _policy, state, _command = window
    execution.diagnostics["c1_collision_points"] = {"enabled": True, "point_checks": 999, "point_reuses": 999}
    candidate, reference, previous = execution._prepared_revalidation_positions()
    execution._prepared_command = None
    with pytest.raises(RuntimeError, match="no retained preparation"):
        execution._revalidate_prepared_command(
            state, candidate_positions=candidate, reference_positions=reference, previous_positions=previous,
        )
    assert "c1_collision_points" not in execution.diagnostics
