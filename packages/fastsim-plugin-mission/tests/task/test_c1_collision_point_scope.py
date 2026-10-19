"""A fresh C1 may reuse collision-only point PASS, never state admission.

Original methods are counted by profiling. Toy geometric results and synthetic
ACK authority are not native replay, timing guarantees or physical evidence.
"""

import json
import sys
import time
from collections import Counter
from contextlib import contextmanager
from dataclasses import replace

import pytest
from tests.task import test_c1_nominal_guard_reuse as fixtures

from fastsim_plugin_mission.task.motions import cartesian_frame_plan
from fastsim_plugin_mission.task.motions.bounded_frame_plan import (
    BoundedFramePlanner,
    FramePlanResult,
    _BasicSegmentScope,
)
from fastsim_plugin_mission.task.motions.serial_handoff import _BASIC_SERIAL_FUNCTIONS, SerialDoorHandoff
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
entering = fixtures.entering


@pytest.fixture(params=["withdraw", "enter"])
def window(entering, monkeypatch, request):
    execution, policy, state, _calls = entering
    execution.config = replace(execution.config, dt=.1)
    policy.config = policy.planner.config = execution.config
    started = execution.started_at
    execution.started_at = None
    execution._enable_entry_command_transactions()
    execution._enable_reference_windows(frame_period_s=.05, max_window_s=.1)
    execution.started_at = started
    raw, goal = execution.robot.configuration(state.positions), policy.transfer_path.configurations[-1].copy()
    plan = FramePlanResult(True, "succeeded", (raw, goal), 1, 0., 0., 1, 0., 0)
    path = TimedJointPath(execution.robot, plan, execution._transfer_limits, execution.config)
    path.configurations = (raw.copy(), goal.copy())
    path.sample_count, path.index = 1, 0
    path._current_q, path._full_reference_q = raw.copy(), None
    path._reference_period_s = path._dt = .1
    policy.transfer_path = path
    policy.phase, policy.withdrawal_strategy, policy.retreat_complete = request.param, "whole_body", False
    monkeypatch.setattr(SerialDoorHandoff, "_transfer_command_failure",
                        dict(_BASIC_SERIAL_FUNCTIONS)["_transfer_command_failure"])
    command = execution.step(state)
    assert len(command.reference_window.frames) == 3
    frozen = execution._prepared_command.policy
    full = execution.robot.positions(frozen._entry_full_reference_q)
    name = execution.robot.model.names[execution.robot.model.frames[
        execution.robot.model.getFrameId(policy.push.frame)].parentJoint]
    full[name] += .0001
    frozen._entry_full_reference_q = execution.robot.configuration(full)
    assert name not in frozen._body_holds(state.positions)
    checked_full = {**full, **frozen._body_holds(state.positions)}
    nominal = execution.robot.configuration(execution._prepared_revalidation_positions()[1])
    assert not np.array_equal(execution.robot.configuration(checked_full), nominal)
    return execution, policy, state, command


@contextmanager
def original_checks(planner):
    codes = {getattr(BoundedFramePlanner, name).__code__: name
             for name in ("_collision_status", "_state_status", "_joint_limit_status")}
    other = {_BasicSegmentScope._inputs.__code__: "native_inputs",
             SerialDoorHandoff._transfer_nominal_failure.__code__: "nominal_checks",
             SerialDoorHandoff._transfer_command_failure.__code__: "frame_checks",
             cartesian_frame_plan._checked_path.__code__: "cartesian_checks"}
    counts = Counter()
    points = Counter()
    original = sys.getprofile()

    def profile(frame, event, argument):
        if original is not None:
            original(frame, event, argument)
        if event != "call":
            return
        if frame.f_code in other:
            counts[other[frame.f_code]] += 1
        if frame.f_code not in codes or frame.f_locals.get("self") is not planner:
            return
        name = codes[frame.f_code]
        counts[name] += 1
        if name == "_collision_status":
            parent = frame.f_back
            while parent is not None and "q" not in parent.f_locals:
                parent = parent.f_back
            assert parent is not None
            q = np.asarray(parent.f_locals["q"])
            points[(q.shape, q.dtype.str, q.tobytes())] += 1

    sys.setprofile(profile)
    try:
        yield counts, points
    finally:
        sys.setprofile(original)


def test_full_and_partial_targets_still_check_each_state_but_reuse_identical_collision_points(window):
    execution, policy, state, _command = window
    fresh = replace(state, timestamp=state.timestamp+.1)
    with original_checks(policy.planner) as (counts, points):
        result = fixtures.fixtures.revalidate(execution, fresh)
    assert result.reference_window is not None
    metrics = execution.diagnostics["c1_collision_points"]
    assert metrics["enabled"] is True
    assert metrics["point_checks"] == counts["_collision_status"]
    assert metrics["point_reuses"] > 0
    assert metrics["authority_wall_s"] >= 0.0
    assert metrics["collision_wall_s"] >= 0.0
    assert counts["_collision_status"] < counts["_state_status"]
    assert counts["_joint_limit_status"] >= counts["_state_status"]
    assert max(points.values()) == 1


def test_original_and_point_scope_workload_counts_and_unprofiled_wall(window, monkeypatch):
    from fastsim_plugin_mission.task.motions import door_execution

    execution, policy, state, _ = window
    measurements = {}
    offset = 0
    for enabled in (False, True):
        with monkeypatch.context() as disabled:
            if not enabled:
                disabled.setattr(door_execution, "_C1_COLLISION_SCOPE", object)
            offset += 1
            with original_checks(policy.planner) as (counts, _points):
                fixtures.fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+offset*.1))
            elapsed = []
            for _ in range(3):
                offset += 1
                started = time.perf_counter()
                fixtures.fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+offset*.1))
                elapsed.append(time.perf_counter()-started)
            measurements[str(enabled)] = {"counts": dict(counts), "unprofiled_wall_s": elapsed}
    assert measurements["False"]["counts"]["nominal_checks"] == measurements["True"]["counts"]["nominal_checks"]
    assert measurements["False"]["counts"]["_state_status"] == measurements["True"]["counts"]["_state_status"]
    assert (measurements["False"]["counts"]["_joint_limit_status"]
            == measurements["True"]["counts"]["_joint_limit_status"])
    assert measurements["False"]["counts"]["cartesian_checks"] == measurements["True"]["counts"]["cartesian_checks"] > 0
    assert measurements["False"]["counts"]["frame_checks"] == measurements["True"]["counts"]["frame_checks"] == 3
    assert measurements["True"]["counts"]["_collision_status"] < measurements["False"]["counts"]["_collision_status"]
    print(json.dumps({"phase": policy.phase, "synthetic_toy_only": True, "measurements": measurements}))
