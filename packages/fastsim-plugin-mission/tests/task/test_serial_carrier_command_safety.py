"""Final carrier drive restoration checks the raw full-scene recovery segment."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_exit_safety as fixtures
from tests.task.test_revolute_door_motion import start_door

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene


@pytest.fixture
def controller(shared_carrier_scene, monkeypatch):
    backend, motion, observed = shared_carrier_scene
    robot = backend._robot
    robot.update(robot.configuration(observed.positions))
    handle = replace(observed.obstacles[1], pose=pin.SE3(np.eye(3),
                     robot.pose(motion.ee).translation+np.array([0., -.006, 0.])))
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.07])))
    observed = replace(observed, obstacles=(panel, handle))
    execution = start_door(backend, motion)
    policy = execution.handoff
    # Isolate command assembly and its real segment validator. Geometric stage
    # transitions and actual contact observation have separate native tests.
    monkeypatch.setattr(policy, "update", lambda state, goal, current, *args, **kwargs: (current, (), state.obstacles))
    monkeypatch.setattr(execution._contact_witness, "observe", lambda *args: {
        "established": True, "retained": True, "gaps_m": {},
    })
    calls = []
    velocities = [np.zeros(robot.model.nv)]

    def step(problem):
        calls.append(problem)
        return SimpleNamespace(velocity=velocities[0].copy(), status="solved", minimum_distance=.1, closest_pair=None)

    monkeypatch.setattr(execution._prepared_solver, "step", step)
    execution.step(observed)
    policy.carrier_positions = {name: observed.positions[name] for name in policy.carrier_joints}
    policy._carrier_measured_positions = dict(policy.carrier_positions)
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.certified_angle = observed.measured_angle
    execution.command_q = robot.configuration(observed.positions)
    baseline = len(calls)
    try:
        yield execution, policy, observed, calls, baseline, velocities
    finally:
        execution.close()


@pytest.mark.parametrize("phase", ["settle", "release"])
def test_small_carrier_recovery_preserves_raw_observation_and_planning_history(controller, monkeypatch, phase):
    execution, policy, observed, calls, baseline, _ = controller
    policy.phase = phase
    robot = execution.robot
    changed = replace(observed, timestamp=execution.config.dt,
                      positions={**observed.positions, "carrier_x": observed.positions["carrier_x"]+.0015,
                                 "grip": .001})
    original_positions = dict(changed.positions)
    validation = policy.planner.validate_segment
    inspected = []

    def check(start, end, obstacles, held, *, measured_start=False):
        inspected.append((robot.positions(start), robot.positions(end), obstacles, dict(held), measured_start))
        return validation(start, end, obstacles, held, measured_start=measured_start)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    monkeypatch.setattr(policy.planner.execution, "step", lambda *args: pytest.fail("recovery must not solve again"))
    monkeypatch.setattr(policy.planner.execution, "reset",
                        lambda **kwargs: pytest.fail("recovery must not reset history"))
    command = execution.step(changed)
    assert len(calls) == baseline+1 and policy.planner.planning_runs == 0
    assert len(inspected) == 1
    start, end, obstacles, held, measured_start = inspected[0]
    assert measured_start and start["carrier_x"] == original_positions["carrier_x"]
    assert start["grip"] == .001 and end["grip"] == (.001 if phase == "release" else 0.)
    assert held == {**policy.carrier_positions, "grip": .001 if phase == "release" else 0.}
    assert obstacles == changed.obstacles
    assert command.positions["carrier_x"] == observed.positions["carrier_x"]
    assert changed.positions == original_positions
    np.testing.assert_allclose(robot.pose(policy.pull.frame).homogeneous,
                               pin.SE3(pin.rpy.rpyToMatrix(0., 0., changed.positions["carrier_yaw"]),
                                       np.array([changed.positions["carrier_x"], 0., 0.])).homogeneous)


@pytest.mark.parametrize("phase", ["settle", "release"])
def test_mid_recovery_collision_rejects_before_command_publication_even_if_qp_window_omits_it(
    controller, monkeypatch, phase,
):
    execution, policy, observed, calls, baseline, velocities = controller
    policy.phase = phase
    robot = execution.robot
    measured = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "carrier_yaw": observed.positions["carrier_yaw"]+.009})
    start = robot.configuration(measured.positions)
    end = robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.1})
    velocities[0][robot.model.joints[robot.model.getJointId("left_x")].idx_v] = .1/execution.config.dt
    middle = pin.interpolate(robot.model, start, end, .5)
    robot.update(middle)
    blocker = Obstacle("middle-carrier-recovery", coal.Sphere(.004), robot.pose(policy.push.frame).copy())
    measured = replace(measured, obstacles=(*measured.obstacles, blocker))
    from fastsim_wholebody_qp.model import distance

    item = next(item for item in policy.push_body_geometry
                if robot.model.frames[item.parentFrame].name == policy.push.frame)
    placement = robot.data.oMi[item.parentJoint]*item.placement
    assert distance(item.geometry, placement, blocker.shape, blocker.pose)[0] < 0.
    assert policy.planner.validate_segment(middle, middle, measured.obstacles, {}) == "scene_collision"
    assert policy.planner.validate_segment(start, start, measured.obstacles, {}) is None
    assert policy.planner.validate_segment(end, end, measured.obstacles, {}) is None
    assert policy.planner.validate_segment(start, end, measured.obstacles,
                                          policy.carrier_positions, measured_start=True) == "scene_collision"
    # The final gate must use the full captured scene, independently of the
    # live QP's near-field obstacle window and numerical result.
    monkeypatch.setattr(execution._obstacle_window, "select", lambda obstacles, center: observed.obstacles)
    monkeypatch.setattr(execution._robot_obstacle_window, "select", lambda *args: observed.obstacles)
    monkeypatch.setattr(policy.planner.execution, "step", lambda *args: pytest.fail("recovery must not solve again"))
    monkeypatch.setattr(policy.planner.execution, "reset",
                        lambda **kwargs: pytest.fail("recovery must not reset history"))
    validation = policy.planner.validate_segment

    def final_check(actual, candidate, obstacles, held, **kwargs):
        assert robot.positions(candidate)["left_x"] == pytest.approx(.3)
        assert blocker in obstacles
        return validation(actual, candidate, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", final_check)
    prior_command = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="serial carrier command recovery rejected: scene_collision"):
        execution.step(measured)
    assert len(calls) == baseline+1 and policy.planner.planning_runs == 0
    np.testing.assert_array_equal(execution.command_q, prior_command)
    expected = robot.pose(policy.push.frame).copy()
    # validate_segment restores the raw measured FK even on rejection.
    carrier = pin.SE3(
        pin.rpy.rpyToMatrix(0., 0., measured.positions["carrier_yaw"]),
        np.array([measured.positions["carrier_x"], 0., 0.]),
    )
    np.testing.assert_allclose(expected.homogeneous,
                               (carrier*pin.SE3(np.eye(3), np.array([.2, 1., 0.]))).homogeneous)


def test_raw_joint_roundoff_is_not_clipped_to_admit_a_carrier_recovery(controller, monkeypatch):
    execution, policy, observed, calls, baseline, _ = controller
    policy.phase = "release"
    robot = execution.robot
    changed = replace(observed, timestamp=execution.config.dt,
                      positions={**observed.positions, "grip": .040001})
    validation = policy.planner.validate_segment
    starts = []

    def check(start, *args, **kwargs):
        starts.append(robot.positions(start))
        return validation(start, *args, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    prior = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="serial carrier command recovery rejected: joint_limit:grip"):
        execution.step(changed)
    assert starts[0]["grip"] == .040001 and changed.positions["grip"] == .040001
    assert execution.diagnostics["joint_limit_roundoff_adjustments"]["grip"]["model"] == .04
    assert len(calls) == baseline+1
    np.testing.assert_array_equal(execution.command_q, prior)


@pytest.mark.parametrize("phase", ["withdraw", "enter"])
def test_timed_carrier_recovery_checks_obstacle_only_visible_at_the_raw_measured_start(
    controller, monkeypatch, phase,
):
    execution, policy, observed, calls, baseline, _ = controller
    policy.phase = phase
    policy.primary_cleared = True
    policy.release_positions = {"grip": .04}
    policy.transfer_path = SimpleNamespace(index=0, sample_count=1, last_tracking_error_m=0.)
    policy.transfer_command_q = None
    robot = execution.robot
    changed = replace(observed, timestamp=execution.config.dt,
                      positions={**observed.positions, "right_x": -.2, "grip": .040003})
    raw = robot.configuration(changed.positions)
    bounded = robot.configuration({**changed.positions, "grip": .04})
    execution.command_q = bounded.copy()
    robot.update(raw)
    measured_finger = robot.pose("finger").copy()
    direction = pin.rpy.rpyToMatrix(0., 0., observed.positions["carrier_yaw"]) @ np.array([0., 1., 0.])
    obstacle_pose = robot.pose("finger").copy()
    obstacle_pose.translation += direction*(.004-1e-6)
    rim = Obstacle("raw-finger-only", coal.Sphere(.001), obstacle_pose)
    obstacles = (*policy._without_grasp(observed.obstacles), rim)
    changed = replace(changed, obstacles=obstacles)
    # ULP model alignment can make the bounded state appear clear. The raw
    # collision must still reject the final timed carrier recovery command.
    assert policy.planner.validate_segment(bounded, bounded, obstacles, {}) is None
    assert policy.planner.validate_segment(raw, bounded, obstacles, {}, measured_start=True) == "scene_collision"
    validation = policy.planner.validate_segment
    starts = []

    def check(start, *args, **kwargs):
        starts.append(robot.positions(start)["grip"])
        return validation(start, *args, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    monkeypatch.setattr(policy.planner.execution, "step", lambda *args: pytest.fail("recovery must not solve again"))
    monkeypatch.setattr(policy.planner.execution, "reset",
                        lambda **kwargs: pytest.fail("recovery must not reset history"))
    prior_command = execution.command_q.copy()
    with pytest.raises(RuntimeError, match="timed transfer carrier hold rejected: scene_collision"):
        execution.step(changed)
    assert starts == [.04, .040003]
    assert changed.positions["grip"] == .040003 and policy.planner.planning_runs == 0
    assert len(calls) == baseline
    np.testing.assert_array_equal(execution.command_q, prior_command)
    np.testing.assert_allclose(robot.pose("finger").homogeneous, measured_finger.homogeneous)
