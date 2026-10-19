"""Only explicitly selected serial curves replace the legacy timed polyline.

The fixtures use real Pinocchio geometry and production path admission. They
provide synthetic captures, not native application or contact evidence.
"""

import pytest
from tests.task import test_serial_wholebody_withdrawal as serial
from tests.task import test_timed_joint_path as timing

from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
from fastsim_plugin_mission.trajectory import TrajectoryError

np = timing.np
pin = timing.pin
coal = timing.coal
setup = timing.setup
scene = serial.scene
release_scene = serial.release_scene
serial_scene = serial.serial_scene
shared_carrier_scene = serial.shared_carrier_scene
body_policy = serial.body_policy
controller = serial.controller


def joint_limits(robot):
    return {kind: dict.fromkeys(robot.independent, value)
            for kind, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}


@pytest.mark.parametrize("entry", [False, True])
def test_private_curve_unwraps_and_holds_without_changing_legacy_timing(setup, entry):
    robot, config, limits = setup
    points = (timing.q_at(robot, yaw=3.12, jaw=.01),
              timing.q_at(robot, slide=.02, yaw=-3.13, jaw=.01),
              timing.q_at(robot, slide=.04, yaw=-3.10, jaw=.01))
    plan = timing.plan(*points)
    legacy = TimedJointPath(robot, plan, limits, config)
    repeated = TimedJointPath(robot, plan, limits, config)
    curve = TimedJointPath._with_continuous_reference(
        robot, plan, limits, config,
        reference_period_s=2*config.dt if entry else None,
    )
    assert legacy._timing_backend == repeated._timing_backend == "ruckig-scalar-polyline/1"
    assert curve._timing_backend == "quintic-continuous/1"
    for first, second in zip(legacy.configurations, repeated.configurations, strict=True):
        np.testing.assert_array_equal(first, second)
    np.testing.assert_allclose(curve.configurations[0], points[0], atol=1e-14, rtol=0)
    np.testing.assert_allclose(curve.configurations[-1], points[-1], atol=1e-14, rtol=0)
    values = [robot.positions(q) for q in curve.configurations]
    assert all(value["jaw"] == .01 for value in values)
    angles = np.unwrap([value["yaw"] for value in values])
    assert 0 < angles[-1]-angles[0] < .1
    assert all(pin.isNormalized(robot.model, q, 1e-12) and not q.flags.writeable
               for q in curve.configurations)
    assert curve._requires_activation is entry
    assert curve._certificate_motion_steps >= legacy.sample_count
    assert curve._certificate_motion_steps >= curve._reference_duration_s/config.dt-1e-12
    if entry:
        old_entry = TimedJointPath._with_reference_period(
            robot, plan, limits, config, reference_period_s=2*config.dt,
        )
        assert curve._certificate_motion_steps >= old_entry._certificate_motion_steps


@pytest.mark.parametrize("phase", ["pull", "release", "withdraw", "enter"])
def test_factories_are_selected_by_explicit_purpose_not_phase(body_policy, phase):
    policy, observed, _ = body_policy
    q = policy.robot.configuration(observed.positions)
    plan = timing.plan(q, policy.robot.configuration({**observed.positions, "left_x": -.005}))
    policy.phase = phase
    calls = []
    original = policy.transfer_factory

    def factory(kind, result):
        calls.append(kind)
        return original(result)

    policy.transfer_factory = lambda result: factory("ordinary", result)
    policy._exit_transfer_factory = lambda result: factory("exit", result)
    policy._entry_transfer_factory = lambda result: factory("entry", result)
    prior_path = policy.transfer_path
    policy._time_plan(plan)
    policy._time_plan(plan, purpose="body_exit")
    policy._time_plan(plan, purpose="body_entry")
    assert calls == ["ordinary", "exit", "entry"]
    assert policy.transfer_path is prior_path
    with pytest.raises(ValueError, match=r"unknown.*purpose"):
        policy._time_plan(plan, purpose="exit")


def test_execution_factories_keep_ordinary_default_and_entry_activation(controller):
    execution, _policy, observed, *_ = controller
    robot = execution.robot
    plan = timing.plan(robot.configuration(observed.positions),
                       robot.configuration({**observed.positions, "left_x": -.005}))
    execution._transfer_limits = joint_limits(robot)
    execution._entry_reference_period_s = 2*execution.config.dt
    ordinary = execution._timed_transfer(plan)
    exit_path = execution._timed_exit_transfer(plan)
    entry_path = execution._timed_entry_transfer(plan)
    assert ordinary._timing_backend == "ruckig-scalar-polyline/1"
    assert exit_path._timing_backend == entry_path._timing_backend == "quintic-continuous/1"
    assert not exit_path._requires_activation and entry_path._requires_activation
    assert entry_path._activation_time_s is None
    assert entry_path._reference_period_s == 2*execution.config.dt


def test_continuous_backend_failure_is_not_a_legacy_playback_fallback(setup, monkeypatch):
    from fastsim_plugin_mission.trajectory import _continuous

    robot, config, limits = setup
    plan = timing.plan(timing.q_at(robot), timing.q_at(robot, slide=.01))
    failure = TrajectoryError("INVALID_INPUT", "injected curve failure")

    def refused(_request):
        raise failure

    monkeypatch.setattr(_continuous, "_parameterize_continuous", refused)
    with pytest.raises(TrajectoryError) as caught:
        TimedJointPath._with_continuous_reference(robot, plan, limits, config)
    assert caught.value is failure
    assert TimedJointPath(robot, plan, limits, config)._timing_backend == "ruckig-scalar-polyline/1"


@pytest.mark.parametrize("fault", ["waiting", "collision"])
def test_final_timed_path_is_recertified_and_failure_cannot_commit(body_policy, fault):
    policy, observed, _ = body_policy
    robot = policy.robot
    limits = joint_limits(robot)
    raw = robot.configuration(observed.positions)
    initial_fk = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    carrier = dict(policy.carrier_positions)
    original_entry = policy.entry_transfer_path
    original_path = policy.transfer_path
    supplied = []
    obstacles = policy._without_grasp(observed.obstacles)
    pull_chain = []
    joint_id = robot.model.frames[robot.model.getFrameId(policy.pull.frame)].parentJoint
    held = policy._body_holds(observed.positions)
    while joint_id:
        name = robot.model.names[joint_id]
        if name in robot.independent and name not in held and name not in policy.carrier_joints:
            pull_chain.append(name)
        joint_id = robot.model.parents[joint_id]
    assert pull_chain
    pull_joint = pull_chain[0]
    if fault == "collision":
        bad = robot.configuration({**observed.positions, pull_joint: observed.positions[pull_joint]+.1})
        robot.update(bad)
        geometry = policy.pull_body_geometry[0]
        blocker_pose = robot.data.oMi[geometry.parentJoint]*geometry.placement
        robot.update(raw)
        obstacles = (*obstacles, serial.Obstacle("new-curve-blocker", coal.Sphere(.004), blocker_pose))

    def unsafe_factory(plan):
        path = TimedJointPath._with_continuous_reference(robot, plan, limits, policy.config)
        if fault == "waiting":
            name = policy.carrier_joints[0]
            bad = robot.configuration({**observed.positions, name: observed.positions[name]+.004})
        else:
            bad = robot.configuration({**observed.positions, pull_joint: observed.positions[pull_joint]+.1})
        bad.setflags(write=False)
        # Exercise the factory boundary with a complete but unsafe new interior
        # configuration. The production final validator must inspect it itself.
        path.configurations = (path.configurations[0], bad, path.configurations[-1])
        path.sample_count = 2
        supplied.append(path)
        return path

    policy._exit_transfer_factory = unsafe_factory
    waiting = observed.world_from_model.inverse()*policy.waiting_world
    goal = robot.pose(policy.pull.frame).copy()
    goal.translation -= goal.rotation@np.array([.005, 0., 0.])
    result = policy._cartesian_plan(raw, ({policy.pull.frame: goal, policy.push.frame: waiting},),
                                    obstacles, policy._body_holds(observed.positions),
                                    {policy.push.frame: waiting}, purpose="body_exit")
    assert supplied and result is None
    assert ("steady_frame_pose" in policy.plan_status if fault == "waiting"
            else "collision" in policy.plan_status or "clearance" in policy.plan_status)
    assert policy.carrier_positions == carrier and policy.entry_transfer_path is original_entry
    assert policy.transfer_path is original_path and not policy.wholebody_withdrawal_certified
    for expected, actual in zip(initial_fk, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected)


def test_timing_budget_failure_keeps_compound_references_and_original_clock(body_policy):
    policy, observed, _ = body_policy
    before = (dict(policy.carrier_positions), policy.entry_transfer_path, policy.last_progress)
    calls = []

    def exhausted(plan):
        calls.append(plan)
        raise TrajectoryError("BUDGET_EXCEEDED", "continuous timing budget")

    policy._exit_transfer_factory = exhausted
    assert serial.body_plan(policy, observed) is None
    assert calls and policy.plan_status == "cartesian_timing_budget_exceeded"
    assert (policy.carrier_positions, policy.entry_transfer_path, policy.last_progress) == before
    assert not policy.wholebody_withdrawal_certified and policy._body_withdrawal_path is None


def test_curve_partial_transaction_restores_cursor_not_activation_or_observation(setup):
    robot, config, limits = setup
    start, goal = timing.q_at(robot), timing.q_at(robot, slide=.02)
    path = TimedJointPath._with_continuous_reference(
        robot, timing.plan(start, goal), limits, config, reference_period_s=2*config.dt,
    )
    path._activate(1.)
    path._enable_geometry_reference_steps()
    planner = timing.RecordingPlanner(robot)
    checkpoint = path._command_checkpoint()
    path.advance(start, (), {"jaw": 0.}, planner, 1.+2*config.dt)
    assert not np.array_equal(path.current_q, checkpoint.current_q)
    path._restore_unapplied_command(checkpoint)
    np.testing.assert_array_equal(path.current_q, start)
    assert path.index == 0 and path._activation_time_s == 1.
    assert path._last_timestamp == 1.+2*config.dt and path._last_advance is None
    with pytest.raises(RuntimeError, match="cannot be reset"):
        path._activate(2.)
