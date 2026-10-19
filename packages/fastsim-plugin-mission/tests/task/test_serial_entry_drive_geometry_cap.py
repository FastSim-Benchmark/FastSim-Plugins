"""Entry caps complete-model actuator endpoint changes, not physical motion."""

from dataclasses import replace

import pytest
from tests.task import test_serial_entry_hold_reserve_c1 as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = fixtures.np
pin = fixtures.pin
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared


def coordinates(case, displacement, *, old_grip=None, current_grip=None):
    execution, policy, original, _, _ = case
    robot = execution.robot
    parent = robot.model.frames[robot.model.getFrameId(policy.push.frame)].parentJoint
    name = robot.model.names[parent]
    positions = dict(original.positions)
    if current_grip is not None:
        positions["grip"] = current_grip
    state = replace(original, positions=positions)
    previous = {**positions, "grip": positions["grip"] if old_grip is None else old_grip}
    end = {**positions, name: positions[name]+displacement}
    raw, prior, candidate = (robot.configuration(mapping) for mapping in (positions, previous, end))
    policy._release_search_positions = dict(positions)
    robot.update(raw)
    return state, raw, prior, candidate, name


def check(case, displacement, **kwargs):
    _, policy, _, _, _ = case
    state, raw, previous, candidate, _ = coordinates(case, displacement, **kwargs)
    before = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    try:
        return policy._transfer_command_failure(
            state, raw, candidate, state.hinge_pose, state.hinge_axis, state.obstacles,
            reference_q=candidate, previous_command_q=previous,
        )
    finally:
        for expected, pose in zip(before, policy.robot.data.oMi, strict=True):
            np.testing.assert_array_equal(pose.homogeneous, expected)


@pytest.mark.parametrize("displacement,admitted", [(.0019, True), (.0021, False)])
def test_real_fullbody_endpoint_distance_admission(entry_prepared, displacement, admitted):
    reason = check(entry_prepared, displacement)
    assert (reason is None) is admitted
    if not admitted:
        assert reason.endswith(": entry_drive_geometry_step")


def test_exact_reported_two_mm_bound_is_not_relaxed_or_excluded(entry_prepared, monkeypatch):
    _, policy, _, _, _ = entry_prepared
    measured = []

    def boundary(previous, candidate):
        measured.append((previous.copy(), candidate.copy()))
        return policy.config.alignment_tolerance_m

    monkeypatch.setattr(policy.planner, "geometry_deviation", boundary)
    assert check(entry_prepared, .0001) is None and len(measured) == 1


def test_zero_body_increment_synchronizes_fresh_inactive_without_a_false_cap(entry_prepared, monkeypatch):
    _, policy, _, _, _ = entry_prepared
    monkeypatch.setattr(policy.planner, "geometry_deviation",
                        lambda *args: pytest.fail("inactive-only geometry does not create a body increment"))
    assert check(entry_prepared, 0., old_grip=.009, current_grip=.03) is None


@pytest.mark.parametrize("invalid", [float("nan"), float("inf"), -.001])
def test_invalid_metric_cannot_certify_an_entry_increment(entry_prepared, monkeypatch, invalid):
    _, policy, _, _, _ = entry_prepared
    monkeypatch.setattr(policy.planner, "geometry_deviation", lambda *args: invalid)
    assert check(entry_prepared, .0001).endswith(": invalid_entry_drive_geometry_step")


def test_rotating_far_body_collider_is_counted_even_when_the_held_wrist_is_close(entry_prepared, tmp_path):
    from fastsim_wholebody_qp import RobotModel

    _, original, state, _, _ = entry_prepared
    source = original.robot.urdf.read_text()
    extra = ('<link name="base"><collision><origin xyz="50 -3 0"/>'
             '<geometry><box size=".02 .02 .02"/></geometry></collision></link>')
    assert '<link name="base"/>' in source
    path = tmp_path/"far_body.urdf"
    path.write_text(source.replace('<link name="base"/>', extra, 1))
    robot = RobotModel(path, tool_frames=(original.pull.frame, original.push.frame))
    policy = SerialDoorHandoff(original.config, original.motion, robot)
    policy.phase, policy.withdrawal_strategy = "enter", "whole_body"
    policy.wholebody_withdrawal_certified = policy.primary_cleared = policy.retreat_complete = True
    policy.swept_obstacle_names = original.swept_obstacle_names
    policy.withdrawal = original.withdrawal
    policy.planner = BoundedFramePlanner(robot, original.planner.execution, original.config)
    raw = robot.configuration(state.positions)
    robot.update(raw)
    policy.hold = robot.pose(policy.pull.frame).copy()
    end = robot.configuration({**state.positions, "carrier_yaw": state.positions["carrier_yaw"]+.0001})
    robot.update(end)
    assert np.linalg.norm(robot.pose(policy.pull.frame).translation-policy.hold.translation) < .0005
    assert policy.planner.geometry_deviation(raw, end) > .002
    reason = policy._transfer_command_failure(
        state, raw, end, state.hinge_pose, state.hinge_axis, state.obstacles,
        reference_q=end, previous_command_q=raw,
    )
    assert reason.endswith(": entry_drive_geometry_step")


def test_real_feedback_halves_only_the_new_command_and_preserves_full_nominal_and_holds(entry_prepared):
    execution, policy, _, _, _ = entry_prepared
    state, raw, previous, reference, name = coordinates(entry_prepared, .016, current_grip=.03)
    prior_positions = execution.robot.positions(previous)
    prior_positions[name] += .001
    prior_positions["grip"] = .009
    previous = execution.robot.configuration(prior_positions)
    tracker = FeedbackJointTracker(execution.robot, execution.config,
                                  dict.fromkeys(execution.robot.independent, 1.), previous, raw)
    reasons = []

    def guard(candidate):
        failure = policy._transfer_command_failure(
            state, raw, candidate, state.hinge_pose, state.hinge_axis, state.obstacles,
            reference_q=reference, previous_command_q=previous,
        )
        reasons.append(failure)
        return failure

    accepted = tracker.step(reference, raw, policy._body_holds(state.positions), policy.planner,
                            state.obstacles, command_guard=guard)
    assert reasons[0].endswith(": entry_drive_geometry_step") and reasons[1] is None and reasons[-1] is None
    assert 3 <= len(reasons) <= 10
    positions = execution.robot.positions(accepted)
    assert 0. < positions[name]-prior_positions[name] <= .002
    assert positions["grip"] == state.positions["grip"]
    np.testing.assert_array_equal(tracker.reference_q, reference)
    np.testing.assert_array_equal(tracker.command_q, accepted)


def test_original_left_reserve_reason_has_priority_over_the_body_cap(entry_prepared, monkeypatch):
    execution, policy, _, _, _ = entry_prepared
    state, raw, previous, end, _ = coordinates(entry_prepared, .004)
    parent = execution.robot.model.frames[execution.robot.model.getFrameId(policy.pull.frame)].parentJoint
    positions = execution.robot.positions(end)
    positions[execution.robot.model.names[parent]] += .0006
    end = execution.robot.configuration(positions)
    monkeypatch.setattr(policy.planner, "geometry_deviation", lambda *args: pytest.fail("old left rejection is first"))
    assert policy._transfer_command_failure(
        state, raw, end, state.hinge_pose, state.hinge_axis, state.obstacles,
        reference_q=end, previous_command_q=previous,
    ).endswith(": entry_steady_drive_reserve")


def test_c1_checks_the_fresh_body_cap_and_does_not_soften_its_new_reason(entry_prepared):
    execution, policy, _, _, _ = entry_prepared
    state, _raw, previous, end, _ = coordinates(entry_prepared, .004)
    command = WholeBodyCommand(execution.robot.positions(end), False, state.measured_angle, .1, 0., None, phase="enter")
    execution.command_q = previous.copy()
    execution._remember_prepared_command(state, command, end, end, previous,
                                         state.obstacles, policy._body_holds(state.positions))
    history = fixtures.history(policy)
    with pytest.raises(RuntimeError, match="entry_drive_geometry_step"):
        fixtures.parking.retained.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt))
    assert fixtures.history(policy) == history
    np.testing.assert_array_equal(execution.command_q, previous)


def test_all_eight_positive_rejections_preserve_tracker_history(entry_prepared, monkeypatch):
    execution, policy, _, _, _ = entry_prepared
    state, raw, previous, reference, _ = coordinates(entry_prepared, .016)
    tracker = FeedbackJointTracker(execution.robot, execution.config,
                                  dict.fromkeys(execution.robot.independent, 1.), previous, raw)
    # Isolate the finite search budget with a conservative refusing metric;
    # real complete-model admission and halving are exercised above.
    monkeypatch.setattr(policy.planner, "geometry_deviation", lambda *args: .0021)
    reasons = []

    def guard(candidate):
        reason = policy._transfer_command_failure(
            state, raw, candidate, state.hinge_pose, state.hinge_axis, state.obstacles,
            reference_q=reference, previous_command_q=previous,
        )
        reasons.append(reason)
        return reason

    with pytest.raises(RuntimeError, match=r"admission budget exhausted.*entry_drive_geometry_step"):
        tracker.step(reference, raw, policy._body_holds(state.positions), policy.planner,
                     state.obstacles, command_guard=guard)
    assert len(reasons) == 10 and reasons[1] is None
    np.testing.assert_array_equal(tracker.reference_q, raw)
    np.testing.assert_array_equal(tracker.command_q, previous)
