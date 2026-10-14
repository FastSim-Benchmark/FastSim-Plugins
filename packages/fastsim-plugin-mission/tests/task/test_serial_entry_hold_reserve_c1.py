"""Prepared entry commands preserve world holds and fresh reserve admission.

The fixture supplies synthetic acknowledged coordinates to a real RobotModel
and the production geometry guards. It is not native SDK application evidence.
"""

from dataclasses import replace

import pytest
from tests.task import test_serial_parking_c1 as parking

from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

np = parking.np
pin = parking.pin
coal = parking.coal
Obstacle = parking.Obstacle
scene = parking.scene
release_scene = parking.release_scene
serial_scene = parking.serial_scene
shared_carrier_scene = parking.shared_carrier_scene
controller = parking.controller
parking_prepared = parking.parking_prepared


@pytest.fixture
def entry_prepared(parking_prepared):
    execution, policy, observed, calls, baseline = parking_prepared
    policy.phase = "enter"
    policy.retreat_complete = True
    policy._reset_parking()
    policy.entry_waiting_world = None
    return execution, policy, observed, calls, baseline


def prepare(case, *, raw_offset=0., previous_offset=0., candidate_offset=0.):
    execution, policy, original, _, _ = case
    robot = execution.robot
    joint = robot.model.frames[robot.model.getFrameId(policy.pull.frame)].parentJoint
    name = robot.model.names[joint]
    raw = {**original.positions, name: original.positions[name]+raw_offset}
    nominal = robot.configuration(original.positions)
    previous = robot.configuration({**original.positions, name: original.positions[name]+previous_offset})
    candidate = robot.configuration({**original.positions, name: original.positions[name]+candidate_offset})
    state = replace(original, positions=raw)
    policy._release_search_positions = dict(raw)
    policy._issued_positions = robot.positions(previous)
    policy.transfer_command_q = nominal.copy()
    execution.command_q = previous.copy()
    command = WholeBodyCommand(robot.positions(candidate), False, state.measured_angle, .1, 0., None, phase="enter")
    execution._remember_prepared_command(
        state, command, candidate, nominal, previous, state.obstacles, policy._body_holds(raw),
    )
    robot.update(robot.configuration(raw))
    return state, name


def history(policy):
    path = policy.transfer_path
    return {
        "phase": policy.phase, "last_time": policy.last_time, "last_progress": policy.last_progress,
        "started": policy.stage_started, "retreat_complete": policy.retreat_complete,
        "entry_waiting": policy.entry_waiting_world, "parking_pending": policy._parking_pending,
        "parking_reference": policy._parking_reference_world,
        "parking_window_samples": policy._parking_window_samples,
        "planning_runs": policy.planner.planning_runs, "held": dict(policy.held_positions),
        "carrier": dict(policy.carrier_positions), "issued": dict(policy._issued_positions),
        "hold": policy.hold.homogeneous.tolist(), "reference_world": policy.reference_world.homogeneous.tolist(),
        "path": (path.index, path.complete, path._last_timestamp, path._last_advance, path._waiting_since),
        "nominal": policy.transfer_command_q.tolist(),
    }


def revalidate(case, state, mappings=None):
    execution, policy, _, calls, baseline = case
    before = history(policy)
    q = execution.robot.configuration(state.positions)
    execution.robot.update(q)
    poses = tuple(pose.homogeneous.copy() for pose in execution.robot.data.oMi)
    try:
        return parking.retained.revalidate(execution, state, mappings)
    finally:
        assert history(policy) == before and len(calls) == baseline
        for expected, actual in zip(poses, execution.robot.data.oMi, strict=True):
            np.testing.assert_array_equal(actual.homogeneous, expected)


def test_fresh_entry_inactive_geometry_and_safe_increment_leave_frozen_history_unchanged(entry_prepared):
    execution, policy, _, _, _ = entry_prepared
    observed, name = prepare(entry_prepared, previous_offset=.003, candidate_offset=.0032)
    frozen = execution._prepared_revalidation_positions()
    target = (policy.reference_world*policy.hold).homogeneous.copy()
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, "grip": observed.positions["grip"]+.00001})
    result = revalidate(entry_prepared, fresh)
    assert result.positions[name] == frozen[0][name]
    assert result.positions["grip"] == fresh.positions["grip"]
    assert result.phase == "enter" and not result.done
    assert execution._prepared_revalidation_positions() == frozen
    np.testing.assert_array_equal((policy.reference_world*policy.hold).homogeneous, target)


def test_same_safe_preload_zero_increment_does_not_have_to_match_nominal_quarter(entry_prepared):
    execution, _, _, _, _ = entry_prepared
    observed, name = prepare(entry_prepared, previous_offset=.003, candidate_offset=.003)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    result = revalidate(entry_prepared, fresh)
    assert result.positions[name] == observed.positions[name]+.003


@pytest.mark.parametrize("increment", [.0005, -.0005])
def test_c1_nonzero_entry_increment_at_quarter_boundary_is_admitted(entry_prepared, increment):
    execution, policy, original, _, _ = entry_prepared
    name = execution.robot.model.names[
        execution.robot.model.frames[execution.robot.model.getFrameId(policy.pull.frame)].parentJoint
    ]
    previous_value = original.positions[name]+.003
    # The rotated fixture's negative endpoint can round just beyond the strict
    # norm boundary. Use its next inward representable coordinate, not epsilon
    # in the production quarter comparison.
    endpoint = float(np.nextafter(previous_value+increment, previous_value))
    observed, name = prepare(entry_prepared, previous_offset=.003,
                             candidate_offset=endpoint-original.positions[name])
    result = revalidate(entry_prepared, replace(observed, timestamp=observed.timestamp+execution.config.dt))
    assert result.positions[name] == endpoint


def test_c1_fresh_actual_change_rejects_an_existing_candidate_crossing_quarter(entry_prepared):
    execution, _, _, _, _ = entry_prepared
    observed, name = prepare(entry_prepared, previous_offset=.003, candidate_offset=.0034)
    old = execution.command_q.copy()
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions={**observed.positions, name: observed.positions[name]+.0002})
    with pytest.raises(RuntimeError, match="entry_steady_drive_reserve"):
        revalidate(entry_prepared, fresh)
    np.testing.assert_array_equal(execution.command_q, old)


def test_c1_quarter_exhausted_actual_can_only_accept_a_strict_inward_correction(entry_prepared):
    execution, _, _, _, _ = entry_prepared
    observed, name = prepare(entry_prepared, raw_offset=.0008, previous_offset=.003, candidate_offset=.0026)
    result = revalidate(entry_prepared, replace(observed, timestamp=observed.timestamp+execution.config.dt))
    assert result.positions[name] == pytest.approx(observed.positions[name]+.0018)


def test_c1_quarter_exhausted_actual_rejects_outward_correction_without_committing(entry_prepared):
    execution, _, _, _, _ = entry_prepared
    observed, _ = prepare(entry_prepared, raw_offset=.0008, previous_offset=.003, candidate_offset=.0031)
    old = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="entry_steady_drive_reserve"):
        revalidate(entry_prepared, replace(observed, timestamp=observed.timestamp+execution.config.dt))
    np.testing.assert_array_equal(execution.command_q, old)


def test_c1_position_improvement_cannot_spend_the_other_rotation_channel(entry_prepared):
    execution, policy, observed, _, _ = entry_prepared
    robot = execution.robot
    joint = robot.model.frames[robot.model.getFrameId(policy.pull.frame)].parentJoint
    name = robot.model.names[joint]
    nominal_positions = {**observed.positions, name: .2}
    nominal = robot.configuration(nominal_positions)
    robot.update(nominal)
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.transfer_path._current_q = nominal.copy()
    policy.transfer_command_q = nominal.copy()
    raw = {**nominal_positions, name: .2008}
    previous = robot.configuration({**nominal_positions, name: .203})
    candidate = robot.configuration({**nominal_positions, name: .2023,
                                     "carrier_yaw": nominal_positions["carrier_yaw"]+.0026})
    state = replace(observed, positions=raw)
    policy._release_search_positions = dict(raw)
    policy._issued_positions = robot.positions(previous)
    execution.command_q = previous.copy()
    command = WholeBodyCommand(robot.positions(candidate), False, state.measured_angle, .1, 0., None, phase="enter")
    execution._remember_prepared_command(
        state, command, candidate, nominal, previous, state.obstacles, policy._body_holds(raw),
    )
    robot.update(robot.configuration(raw))
    actual = robot.pose(policy.pull.frame).copy()
    robot.update(previous)
    servo_target = robot.pose(policy.pull.frame)*actual.inverse()*policy.hold
    robot.update(candidate)
    proposed = robot.pose(policy.pull.frame).copy()
    assert np.linalg.norm(proposed.translation-servo_target.translation) < .0008
    assert .0025 < np.linalg.norm(pin.log3(servo_target.rotation.T@proposed.rotation)) < .01
    with pytest.raises(RuntimeError, match="entry_steady_drive_reserve"):
        revalidate(entry_prepared, replace(state, timestamp=state.timestamp+execution.config.dt))
    np.testing.assert_array_equal(execution.command_q, previous)


def test_c1_original_hard_world_hold_failure_precedes_the_new_reserve(entry_prepared):
    execution, _, _, _, _ = entry_prepared
    observed, _ = prepare(entry_prepared, raw_offset=.0021, previous_offset=.003, candidate_offset=.0026)
    old = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="reference rejected: steady_frame_pose"):
        revalidate(entry_prepared, replace(observed, timestamp=observed.timestamp+execution.config.dt))
    np.testing.assert_array_equal(execution.command_q, old)


def test_recharted_c1_keeps_original_left_world_target_and_reserved_increment(entry_prepared):
    execution, policy, _, _, _ = entry_prepared
    observed, _ = prepare(entry_prepared, previous_offset=.003, candidate_offset=.0032)
    offset = .0002
    root = observed.world_from_model.copy()
    root.translation[0] += offset
    positions = {**observed.positions, "carrier_x": observed.positions["carrier_x"]-offset}
    obstacles = []
    for obstacle in observed.obstacles:
        pose = obstacle.pose.copy()
        pose.translation[0] -= offset
        obstacles.append(replace(obstacle, pose=pose))
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    positions=positions, world_from_model=root, obstacles=tuple(obstacles))
    target = (policy.reference_world*policy.hold).homogeneous.copy()
    mappings = execution._prepared_revalidation_positions()
    for mapping in mappings:
        mapping["carrier_x"] -= offset
    result = revalidate(entry_prepared, fresh, mappings)
    assert result.positions["carrier_x"] == positions["carrier_x"]
    np.testing.assert_array_equal((policy.reference_world*policy.hold).homogeneous, target)
