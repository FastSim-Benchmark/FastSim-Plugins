"""Numerical zero-speed holds and physical carrier references stay distinct."""

from dataclasses import replace

import pytest
from tests.task import test_serial_exit_safety as fixtures
from tests.task.test_serial_carrier_command_safety import controller as _controller
from tests.task.test_serial_prepared_command import history

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = _controller


@pytest.fixture
def prepared_carrier(controller, monkeypatch):
    execution, policy, observed, calls, baseline, _ = controller
    robot = execution.robot
    robot.update(robot.configuration(observed.positions))
    policy.phase = "release"
    policy.reference_world = observed.world_from_model.copy()
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    policy.door_stationary = True
    policy.release.start(observed)
    qw, qx, qy, qz = observed.secondary_goals[0].quaternion
    normal = (observed.world_from_model.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
    _, surface = policy._contact(observed.obstacles[0], normal, observed.hinge_pose, observed.hinge_axis, 1.)
    policy.region_point = observed.world_from_model.act(surface)
    current = replace(observed, timestamp=execution.config.dt,
                      positions={**observed.positions, "carrier_x": observed.positions["carrier_x"]+.0005})
    command = execution.step(current)
    mappings = execution._prepared_revalidation_positions()
    assert mappings is not None
    assert calls[-1].held_positions["carrier_x"] == current.positions["carrier_x"]
    assert mappings[1]["carrier_x"] == current.positions["carrier_x"]
    assert command.positions["carrier_x"] == policy.carrier_positions["carrier_x"] == observed.positions["carrier_x"]
    assert len(calls) == baseline+1
    fresh = replace(current, timestamp=current.timestamp+execution.config.dt)

    def forbidden(*_args, **_kwargs):
        pytest.fail("Retained validation must not step, reset, or advance policy history")

    monkeypatch.setattr(execution.solver, "step", forbidden)
    monkeypatch.setattr(execution.solver, "reset", forbidden)
    monkeypatch.setattr(policy, "update", forbidden)
    return execution, policy, observed, command, mappings, fresh, calls, baseline


def test_fresh_revalidation_keeps_numerical_carrier_hold_separate_from_physical_reference(prepared_carrier):
    execution, policy, observed, command, mappings, fresh, calls, baseline = prepared_carrier
    before = history(policy)
    # Reusing the physical carrier hold for the numerical reference is the
    # original bug: its otherwise admissible endpoint has a different carrier q.
    reference = execution.robot.configuration(mappings[1])
    physical_holds = {name: mappings[0][name] for name in execution._prepared_command.held_names}
    physical_holds.update(policy.carrier_positions)
    assert policy.planner.validate_segment(execution.robot.configuration(fresh.positions), reference,
        fresh.obstacles, physical_holds, measured_start=True) == "held_position_mismatch"
    retained = execution._revalidate_prepared_command(
        fresh, candidate_positions=mappings[0], reference_positions=mappings[1], previous_positions=mappings[2],
    )
    assert retained.positions["carrier_x"] == command.positions["carrier_x"]
    assert policy.carrier_positions["carrier_x"] == observed.positions["carrier_x"]
    assert len(calls) == baseline+1
    assert history(policy) == before


@pytest.mark.parametrize("change", ["physical_target", "actual_drift"])
def test_numerical_hold_separation_cannot_change_the_physical_carrier_anchor(prepared_carrier, change):
    execution, policy, observed, _, mappings, fresh, calls, baseline = prepared_carrier
    before = history(policy)
    previous = execution.command_q.copy()
    if change == "physical_target":
        mappings[0]["carrier_x"] += .0002
        reason = "fresh drive increment rejected: held_position_mismatch"
    else:
        fresh = replace(fresh, positions={**fresh.positions,
            "carrier_x": observed.positions["carrier_x"]+execution.config.alignment_tolerance_m+.0001})
        reason = "shared carrier drift exceeded tolerance"
    with pytest.raises(RuntimeError, match=reason):
        execution._revalidate_prepared_command(
            fresh, candidate_positions=mappings[0], reference_positions=mappings[1], previous_positions=mappings[2],
        )
    assert policy.carrier_positions["carrier_x"] == observed.positions["carrier_x"]
    assert len(calls) == baseline+1 and history(policy) == before
    np.testing.assert_array_equal(execution.command_q, previous)
