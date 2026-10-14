"""Near-stop carrier prediction stays separate from its physical reference."""

from dataclasses import replace
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
from tests.task import test_serial_carrier_command_safety as fixtures
from tests.task import test_serial_prepared_command as retained

from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
wholebody = pytest.importorskip("fastsim_wholebody_qp")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
base_shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller

# Recorded native-entry-margin body2 positions, reproduced on a synthetic
# shared revolute carrier so this regression needs no private robot assets.
REFERENCE = -9.880357538349926e-5
MEASURED = -8.061440894380212e-5
LOWER = -.0001


@pytest.fixture
def shared_carrier_scene(base_shared_carrier_scene, tmp_path):
    original, motion, observed = base_shared_carrier_scene
    path = tmp_path / "near-stop-carrier.urdf"
    source = ET.fromstring(Path(original.config.urdf_path).read_text())
    joint = source.find("joint[@name='carrier_yaw']")
    joint.find("limit").set("lower", str(LOWER))
    path.write_text(ET.tostring(source, encoding="unicode"))
    backend = WholeBodyQPBackend(replace(original.config, urdf_path=str(path), dt=.1))
    observed = replace(observed, positions={**observed.positions, "carrier_yaw": REFERENCE})
    backend._robot.update(backend._robot.configuration(observed.positions))
    try:
        yield backend, motion, observed
    finally:
        backend.close()


def public_solver(robot, config):
    return wholebody.WholeBodyQP(robot, 0, config=replace(config, geometry_backend="cpu"),
                                obstacle_capacity=8, fixed_workspace=True)


def test_public_qp_rejects_legal_exact_hold_but_accepts_current_numerical_hold(shared_carrier_scene):
    backend, _, observed = shared_carrier_scene
    robot = backend._robot
    actual = {**observed.positions, "carrier_yaw": MEASURED}
    q = robot.configuration(actual)
    joint = robot.model.joints[robot.model.getJointId("carrier_yaw")]
    assert robot.model.lowerPositionLimit[joint.idx_q] == LOWER
    assert LOWER < REFERENCE < MEASURED < robot.model.upperPositionLimit[joint.idx_q]
    required = (REFERENCE-MEASURED)/backend.config.dt
    lower_velocity = min(4., 1/backend.config.dt)*(LOWER-MEASURED)
    assert required < lower_velocity
    solver = public_solver(robot, backend._solver_config)
    try:
        robot.update(q)
        targets = {frame: robot.pose(frame).copy() for frame in robot.tool_frames}
        solver.set_held_positions({"carrier_yaw": REFERENCE})
        refused = solver.step(q, frame_targets=targets)
        assert refused.velocity is None and refused.status == "infeasible_joint_bounds"
        solver.set_held_positions({"carrier_yaw": MEASURED})
        accepted = solver.step(q, frame_targets=targets)
        assert accepted.velocity is not None
        assert abs(accepted.velocity[joint.idx_v]) < 1e-9
        assert robot.positions(pin.integrate(robot.model, q, accepted.velocity*backend.config.dt))[
            "carrier_yaw"] == pytest.approx(MEASURED, abs=1e-10)
    finally:
        solver.close()


@pytest.fixture
def physical_command(controller, monkeypatch):
    execution, policy, observed, calls, _, _ = controller
    robot = execution.robot
    policy.phase = "settle"
    policy.reference_world = observed.world_from_model.copy()
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy.frame_targets = {policy.push.frame: observed.world_from_model.inverse()*policy.waiting_world}
    solver = public_solver(robot, execution.solver_config)
    numerical = []

    def step(problem):
        numerical.append(problem)
        solver.set_held_positions(problem.held_positions)
        return solver.step(problem.q, problem.target, problem.obstacles, frame_targets=problem.frame_targets,
                           point_tasks=problem.point_tasks, joint_targets=problem.joint_targets)

    monkeypatch.setattr(execution._prepared_solver, "step", step)
    fresh = replace(observed, timestamp=execution.config.dt,
                    positions={**observed.positions, "carrier_yaw": MEASURED})
    checked = []
    validate = policy.planner.validate_segment

    def inspect(start, end, obstacles, held, **kwargs):
        checked.append((robot.positions(start), robot.positions(end), dict(held), obstacles, kwargs))
        return validate(start, end, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", inspect)
    before = dict(fresh.positions)
    try:
        command = execution.step(fresh)
        yield execution, policy, fresh, command, numerical, checked, calls
        assert fresh.positions == before
    finally:
        solver.close()


def test_actual_qp_prediction_retains_original_physical_carrier_and_raw_checks(physical_command):
    execution, policy, fresh, command, numerical, checked, _ = physical_command
    assert len(numerical) == 1 and numerical[0].held_positions["carrier_yaw"] == MEASURED
    assert command.positions["carrier_yaw"] == policy.carrier_positions["carrier_yaw"] == REFERENCE
    assert checked and checked[-1][0]["carrier_yaw"] == MEASURED
    assert checked[-1][1]["carrier_yaw"] == checked[-1][2]["carrier_yaw"] == REFERENCE
    assert checked[-1][3] == fresh.obstacles and checked[-1][4] == {"measured_start": True}
    assert execution.handoff.planner.planning_runs == 0
    maps = execution._prepared_revalidation_positions()
    assert maps[0]["carrier_yaw"] == maps[2]["carrier_yaw"] == REFERENCE
    assert maps[1]["carrier_yaw"] == pytest.approx(MEASURED, abs=1e-9)
    with pytest.raises(RuntimeError, match="shared carrier drift exceeded tolerance"):
        policy._check_carrier(replace(fresh, positions={**fresh.positions, "carrier_yaw": REFERENCE+.020001}))


def test_stale_fresh_check_preserves_the_nominal_and_physical_carrier_split(physical_command, monkeypatch):
    execution, policy, observed, original, numerical, _, calls = physical_command
    maps = execution._prepared_revalidation_positions()
    before = retained.history(policy)
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("fresh validation must not solve"))
    monkeypatch.setattr(execution.solver, "reset", lambda **kwargs: pytest.fail("fresh validation must not reset"))
    fresh = replace(observed, timestamp=observed.timestamp+.1)
    result = retained.revalidate(execution, fresh)
    assert result.positions["carrier_yaw"] == original.positions["carrier_yaw"] == REFERENCE
    assert execution._prepared_revalidation_positions() == maps
    assert policy.carrier_positions["carrier_yaw"] == REFERENCE
    assert len(numerical) == 1 and retained.history(policy) == before
    assert calls
