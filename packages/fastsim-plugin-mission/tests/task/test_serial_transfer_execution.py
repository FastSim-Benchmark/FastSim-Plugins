"""Door execution preserves checked joint references and controller boundaries."""

from dataclasses import replace
from math import ceil
from types import SimpleNamespace

import pytest
from tests.task.test_revolute_door_motion import start_door
from tests.task.test_serial_handoff import release_scene as _release_scene
from tests.task.test_serial_handoff import scene as _scene
from tests.task.test_serial_handoff import serial_scene as _serial_scene

from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

np = pytest.importorskip("numpy")

scene = _scene
release_scene = _release_scene
serial_scene = _serial_scene


@pytest.fixture
def transfer_execution(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    execution = start_door(backend, motion)
    policy = execution.handoff
    monkeypatch.setattr(policy, "_plan_entry", lambda *args: False)
    execution.step(observed)
    execution.command_q = backend._robot.configuration(observed.positions)
    policy.transfer_path = SimpleNamespace(
        index=1, sample_count=20, last_tracking_error_m=0.,
        configurations=(backend._robot.configuration(observed.positions),),
    )
    policy.phase = "enter"
    next_sample = [None]

    def schedule(state, goal, current, axis, hinge, delta, **kwargs):
        # Stage scheduling is isolated; the real DoorExecution must select its
        # direct trajectory/hold/QP branch and preserve native joint coordinates.
        policy.transfer_command_q = next_sample[0]
        policy.frame_targets = {policy.pull.frame: current.copy()}
        policy.hold = current.copy()
        return current.copy(), (), state.obstacles

    monkeypatch.setattr(policy, "update", schedule)
    try:
        yield execution, observed, next_sample
    finally:
        execution.close()


@pytest.mark.parametrize("phase", ["withdraw", "enter"])
def test_checked_sample_is_sent_without_a_new_live_qp_solve(transfer_execution, monkeypatch, phase):
    execution, observed, next_sample = transfer_execution
    execution.handoff.phase = phase
    positions = {**observed.positions, "right_x": .009, "left_x": .207}
    next_sample[0] = execution.robot.configuration(positions)

    def unexpected_solve(problem):
        pytest.fail("Executing a certified sample must not solve again toward its distant endpoint.")

    monkeypatch.setattr(execution.solver, "step", unexpected_solve)
    command = execution.step(replace(observed, timestamp=execution.config.dt))
    assert command.positions == pytest.approx(positions)
    np.testing.assert_array_equal(execution.command_q, next_sample[0])
    assert command.phase == phase and not command.done
    assert execution.diagnostics["timed_path_sample"] == 1
    assert execution.diagnostics["collision_validation"] == "full_robot_sampled_segment"


@pytest.mark.parametrize("rejection", [None, "obstacle_collision"])
def test_waiting_transfer_holds_last_reference_but_revalidates_the_segment(
    transfer_execution, monkeypatch, rejection,
):
    execution, observed, next_sample = transfer_execution
    prior = {**observed.positions, "right_x": .001, "left_x": .206, "grip": .009}
    execution.command_q = execution.robot.configuration(prior)
    assert next_sample[0] is None
    checked = []

    def validate(start, end, obstacles, held, *, measured_start=False):
        assert measured_start
        checked.append((start.copy(), end.copy(), obstacles, dict(held)))
        return rejection

    monkeypatch.setattr(execution.handoff.planner, "validate_segment", validate)
    monkeypatch.setattr(execution.solver, "step", lambda problem: pytest.fail("A timed hold must not invoke QP."))
    current = replace(observed, timestamp=execution.config.dt)
    if rejection:
        with pytest.raises(RuntimeError, match="timed transfer hold rejected: obstacle_collision"):
            execution.step(current)
    else:
        command = execution.step(current)
        assert command.positions == pytest.approx({**prior, "grip": observed.positions["grip"]})
    assert len(checked) == (1 if rejection else 2)  # Hold plus final raw geometry on success.
    start, end, obstacles, held = checked[0]
    np.testing.assert_allclose(start, execution.robot.configuration(observed.positions))
    assert execution.robot.positions(end) == pytest.approx({**prior, "grip": observed.positions["grip"]})
    assert obstacles == observed.obstacles and held["grip"] == observed.positions["grip"]


def test_contact_qp_is_reset_once_from_actual_state_after_timed_transfer(transfer_execution, monkeypatch):
    execution, observed, next_sample = transfer_execution
    positions = {**observed.positions, "right_x": .001, "left_x": .201}
    next_sample[0] = execution.robot.configuration(positions)
    resets, solves = [], []
    reset, solve = execution.solver.reset, execution.solver.step

    def measured_reset(*, posture):
        resets.append(posture.copy())
        return reset(posture=posture)

    def live_step(problem):
        solves.append(problem)
        return solve(problem)

    monkeypatch.setattr(execution.solver, "reset", measured_reset)
    monkeypatch.setattr(execution.solver, "step", live_step)
    execution.step(replace(observed, timestamp=execution.config.dt))
    assert not resets and not solves
    execution.handoff.phase = "contact"
    execution.handoff.transfer_path = None
    next_sample[0] = None
    reached = replace(observed, positions=positions)
    execution.step(replace(reached, timestamp=2*execution.config.dt))
    assert len(resets) == len(solves) == 1
    np.testing.assert_allclose(resets[0], execution.robot.configuration(positions))
    assert execution.diagnostics["controller_transition"] == "timed_path_to_contact_qp"
    execution.step(replace(reached, timestamp=3*execution.config.dt))
    assert len(resets) == 1 and len(solves) == 2
    assert "controller_transition" not in execution.diagnostics


def test_timed_path_switch_preserves_the_existing_actuator_preload(transfer_execution):
    execution, observed, next_sample = transfer_execution
    prior = {**observed.positions, "right_x": .001, "left_x": .202}
    execution.command_q = execution.robot.configuration(prior)
    next_sample[0] = execution.robot.configuration({**observed.positions, "right_x": .003, "left_x": .204})
    command = execution.step(replace(observed, timestamp=execution.config.dt))
    # The initial planned reference is measured q. Its first displacement is
    # added to the existing actuator target, retaining the load-supporting bias.
    assert command.positions["right_x"] == pytest.approx(.004)
    assert command.positions["left_x"] == pytest.approx(.206)


def test_contact_switch_keeps_validated_load_bias_while_resetting_velocity_history(
    transfer_execution, monkeypatch,
):
    execution, observed, _ = transfer_execution
    prior = {**observed.positions, "right_x": .001, "left_x": .202}
    execution.command_q = execution.robot.configuration(prior)
    execution._using_transfer_path = True
    execution.handoff.phase = "contact"
    execution.handoff.transfer_path = None
    monkeypatch.setattr(execution.solver, "step", lambda problem: SimpleNamespace(
        velocity=np.zeros(execution.robot.model.nv), status="solved", closest_pair=None,
        minimum_distance=float("inf"),
    ))
    command = execution.step(replace(observed, timestamp=execution.config.dt))
    assert command.positions == pytest.approx(prior)
    assert execution.diagnostics["controller_transition"] == "timed_path_to_contact_qp"


def test_new_entry_certificate_reinitializes_reference_without_losing_drive_bias(transfer_execution):
    execution, observed, next_sample = transfer_execution
    execution.command_q = execution.robot.configuration({**observed.positions, "right_x": .001, "left_x": .202})
    first = {**observed.positions, "right_x": .003, "left_x": .204}
    next_sample[0] = execution.robot.configuration(first)
    execution.step(replace(observed, timestamp=execution.config.dt))
    old_tracker = execution._transfer_tracker
    execution.handoff.transfer_path = SimpleNamespace(
        index=1, sample_count=15, last_tracking_error_m=0.,
        configurations=(execution.robot.configuration(first),),
    )
    next_sample[0] = execution.robot.configuration({**first, "right_x": .005, "left_x": .205})
    command = execution.step(replace(observed, positions=first, timestamp=2*execution.config.dt))
    assert execution._transfer_tracker is not old_tracker
    assert command.positions["right_x"] == pytest.approx(.006)
    assert command.positions["left_x"] == pytest.approx(.207)


def test_real_execution_rejects_transfer_without_complete_motion_limits(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    execution = RevoluteDoorExecution(backend.config, motion, backend._robot, backend.start(), backend._solver_config)
    policy = execution.handoff

    def admitted_preflight(*args):
        policy._time_plan(SimpleNamespace(success=True))
        return True

    monkeypatch.setattr(policy, "_plan_entry", admitted_preflight)
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *args: ((backend._robot.pose(policy.push.frame),),))
    try:
        with pytest.raises(ValueError, match="velocity, acceleration and jerk limits"):
            for step in range(ceil(max(.2, 2*backend.config.dt)/backend.config.dt)+5):
                execution.step(replace(observed, timestamp=observed.timestamp+step*backend.config.dt))
        assert execution.closed
    finally:
        execution.close()
