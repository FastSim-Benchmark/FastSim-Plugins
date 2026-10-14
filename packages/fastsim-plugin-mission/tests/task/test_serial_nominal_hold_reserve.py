"""Reference holding precision leaves the physical admission budgets unchanged."""
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task.test_serial_wholebody_withdrawal import (
    body_policy as _body_policy,
)
from tests.task.test_serial_wholebody_withdrawal import (
    release_scene as _release_scene,
)
from tests.task.test_serial_wholebody_withdrawal import (
    scene as _scene,
)
from tests.task.test_serial_wholebody_withdrawal import (
    serial_scene as _serial_scene,
)
from tests.task.test_serial_wholebody_withdrawal import (
    shared_carrier_scene as _shared_carrier_scene,
)

from fastsim_plugin_mission.task.motions import cartesian_frame_plan as cartesian
from fastsim_plugin_mission.task.motions import door_exit_routes
from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner, FramePlanResult
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
RobotModel = pytest.importorskip("fastsim_wholebody_qp").RobotModel
scene = _scene
release_scene = _release_scene
serial_scene = _serial_scene
shared_carrier_scene = _shared_carrier_scene
body_policy = _body_policy


def plan(policy, observed, *, steady=None, parked=False):
    robot = policy.robot
    q = robot.configuration(observed.positions)
    robot.update(q)
    target = robot.pose(policy.pull.frame).copy()
    target.translation -= target.rotation @ np.array([.03, 0., 0.])
    steady = {policy.push.frame: robot.pose(policy.push.frame).copy()} if steady is None else steady
    goals = ({policy.pull.frame: target, **steady},)
    return policy._cartesian_plan(
        q, goals, observed.obstacles if parked else (), policy._body_holds(observed.positions), steady,
        state=observed if parked else None, hinge=observed.hinge_pose, axis=observed.hinge_axis,
    )


def assert_fk(policy, observed):
    expected = policy.robot.configuration(observed.positions)
    for actual, target in zip(policy.robot.data.oMi, fk_poses(policy.robot, expected), strict=True):
        np.testing.assert_array_equal(actual.homogeneous, target.homogeneous)


def fk_poses(robot, q):
    data = robot.model.createData()
    pin.forwardKinematics(robot.model, data, q)
    return data.oMi


@pytest.mark.parametrize("frame_kind", ["pull", "push"])
@pytest.mark.parametrize("kind", ["position", "rotation"])
@pytest.mark.parametrize("fraction", [.3, .5])
def test_seed_inside_original_hold_budget_but_outside_reserve_is_rejected(body_policy, frame_kind, kind, fraction):
    policy, observed, _ = body_policy
    robot = policy.robot
    frame = getattr(policy, frame_kind).frame
    q = robot.configuration(observed.positions)
    robot.update(q)
    target = robot.pose(frame).copy()
    if kind == "position":
        target.translation += np.array([fraction*policy.config.alignment_tolerance_m, 0., 0.])
    else:
        target.rotation = target.rotation @ pin.rpy.rpyToMatrix(0., 0., fraction*policy.config.alignment_tolerance_rad)
    steady = {policy.pull.frame: robot.pose(policy.pull.frame).copy(),
              policy.push.frame: robot.pose(policy.push.frame).copy(), frame: target}
    # Establish the old complete check's acceptance rather than weakening it.
    assert cartesian.validate_cartesian_path(
        policy.planner, (q,), (), policy._body_holds(observed.positions), steady_targets=steady,
        strict_tool_frames=policy._strict_tool_frames(),
    ) is None
    assert plan(policy, observed, steady=steady) is None
    assert policy.plan_status == f"cartesian_nominal_steady_frame_pose:{frame}"
    assert_fk(policy, observed)


@pytest.mark.parametrize("kind", ["position", "rotation"])
def test_reserve_boundary_is_inclusive_and_original_targets_are_not_changed(body_policy, monkeypatch, kind):
    policy, observed, _ = body_policy
    robot = policy.robot
    q = robot.configuration(observed.positions)
    robot.update(q)
    target = robot.pose(policy.push.frame).copy()
    if kind == "position":
        target.translation += np.array([.0005, 0., 0.])
        measured = float(np.linalg.norm(robot.pose(policy.push.frame).translation-target.translation))
        policy.config = replace(policy.config, alignment_tolerance_m=4*measured)
    else:
        target.rotation = target.rotation @ pin.rpy.rpyToMatrix(0., 0., .0025)
        measured = float(np.linalg.norm(pin.log3(target.rotation.T@robot.pose(policy.push.frame).rotation)))
        policy.config = replace(policy.config, alignment_tolerance_rad=4*measured)
    policy.planner.config = policy.config
    original = target.homogeneous.copy()
    # Isolate the seed boundary from subsequent IK interpolation; its endpoint
    # already meets the generic goal tolerance and needs no additional solve.
    monkeypatch.setattr(policy, "_time_plan", lambda result: SimpleNamespace(
        configurations=result.configurations, sample_count=result.steps))
    result = policy._cartesian_plan(q, ({policy.push.frame: target},), (), {}, {policy.push.frame: target})
    assert result is not None and result[0].success
    np.testing.assert_array_equal(target.homogeneous, original)
    assert_fk(policy, observed)


def test_same_guard_is_applied_to_original_chord_final_and_real_timed_path(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    calls = []
    original = cartesian._checked_path

    def record(*args):
        result = original(*args)
        calls.append((len(args[1]), args[-1], result[0]))
        return result

    monkeypatch.setattr(cartesian, "_checked_path", record)
    result = plan(policy, observed)
    assert result is not None
    assert len(calls) >= 4 and calls[0][0] > len(result[0].configurations)
    assert calls[-1][0] == len(result[1].configurations)
    assert all(guard is calls[0][1] and reason is None for _, guard, reason in calls[:-1])
    assert calls[-1][1] is not calls[0][1] and calls[-1][2] is None
    assert calls[0][1] is not None
    assert_fk(policy, observed)


def test_timed_interior_that_passes_old_hold_budget_is_still_rejected(body_policy):
    policy, observed, _ = body_policy
    factory = policy.transfer_factory

    def unsafe_timing(result):
        timed = factory(result)
        points = list(timed.configurations)
        index = len(points)//2
        values = policy.robot.positions(points[index])
        joint = policy.robot.model.frames[policy.robot.model.getFrameId(policy.push.frame)].parentJoint
        values[policy.robot.model.names[joint]] += .001
        points[index] = policy.robot.configuration(values)
        timed.configurations = tuple(points)
        policy.robot.update(result.configurations[0])
        assert cartesian.validate_cartesian_path(
            policy.planner, timed.configurations, (), policy._body_holds(observed.positions),
            steady_targets={policy.push.frame: policy.robot.pose(policy.push.frame).copy()},
            strict_tool_frames=policy._strict_tool_frames(),
        ) is None
        return timed

    policy.transfer_factory = unsafe_timing
    assert plan(policy, observed) is None
    assert policy.plan_status == f"timed_cartesian_nominal_steady_frame_pose:{policy.push.frame}"
    assert_fk(policy, observed)


@pytest.mark.parametrize("parked_clear", [False, True])
def test_reserve_and_original_parking_check_are_composed(body_policy, monkeypatch, parked_clear):
    policy, observed, _ = body_policy
    calls = []

    def parked(*args, **kwargs):
        calls.append((args, kwargs))
        return parked_clear

    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", parked)
    result = plan(policy, observed, parked=True)
    assert bool(result) == parked_clear and calls
    if not parked_clear:
        assert policy.plan_status == "cartesian_parked_tool_path_uncertified"
    assert_fk(policy, observed)


def test_no_steady_or_parking_target_keeps_the_original_unconstrained_semantics(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    guards = []
    original = cartesian._checked_path

    def record(*args):
        guards.append(args[-1])
        return original(*args)

    monkeypatch.setattr(cartesian, "_checked_path", record)
    assert plan(policy, observed, steady={}) is not None
    assert guards and all(guard is None for guard in guards)


def test_other_goal_endpoint_retains_the_original_alignment_tolerance(body_policy, monkeypatch):
    policy, observed, _ = body_policy
    robot = policy.robot
    q = robot.configuration(observed.positions)
    robot.update(q)
    other = robot.pose(policy.pull.frame).copy()
    other.translation += np.array([.001, 0., 0.])
    steady = {policy.push.frame: robot.pose(policy.push.frame).copy()}
    monkeypatch.setattr(policy, "_time_plan", lambda result: SimpleNamespace(
        configurations=result.configurations, sample_count=result.steps))
    result = policy._cartesian_plan(q, ({policy.pull.frame: other},), (), {}, steady)
    assert result is not None and result[0].steps == 0
    assert policy.planner.planning_runs == 1
    assert_fk(policy, observed)


def test_real_nonlinear_chord_keeps_more_knots_to_preserve_nominal_hold(tmp_path, monkeypatch):
    urdf = tmp_path / "nonlinear-hold.urdf"
    urdf.write_text('''<robot name="hold_curve"><link name="base"/><link name="x_link"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="x_link"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <link name="y_link"/><joint name="y" type="prismatic"><parent link="x_link"/><child link="y_link"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <link name="arm"/><joint name="yaw" type="revolute"><parent link="y_link"/><child link="arm"/>
        <origin xyz="0 .4 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <link name="waiting"><collision><geometry><sphere radius=".005"/></geometry></collision></link>
      <joint name="wrist" type="revolute"><parent link="arm"/><child link="waiting"/>
        <origin xyz=".3 0 0"/><axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      <link name="tool"><collision><geometry><sphere radius=".005"/></geometry></collision></link>
      <joint name="tool_x" type="prismatic"><parent link="base"/><child link="tool"/>
        <origin xyz="0 -.4 0"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint>
      </robot>''')
    robot = RobotModel(urdf, tool_frames=("tool", "waiting"))
    config = WholeBodyQPConfig(str(urdf), "tool", safe_distance=.002, alignment_tolerance_m=.002)
    numerical = SimpleNamespace(step=lambda *args: pytest.fail("must not solve"),
                                reset=lambda **kwargs: pytest.fail("must not reset"))
    planner = BoundedFramePlanner(robot, numerical, config)
    path = tuple(robot.configuration({"x": .3*(1-np.cos(angle)), "y": -.3*np.sin(angle),
                                      "yaw": angle, "wrist": -angle, "tool_x": angle/2})
                 for angle in np.linspace(0., .2, 21))
    robot.update(path[0])
    steady = {"waiting": robot.pose("waiting").copy()}
    guards = []

    def capture_guard(*args, **kwargs):
        guards.append(kwargs["state_guard"])
        return FramePlanResult(False, "captured_only", (), 0, 0., 0., 0, 0., 0)

    monkeypatch.setattr(cartesian, "checked_cartesian_plan", capture_guard)
    owner = SimpleNamespace(robot=robot, config=config, planner=planner,
                            _strict_tool_frames=lambda: ("tool", "waiting"))
    SerialDoorHandoff._cartesian_plan(owner, path[0], ({"tool": robot.pose("tool")},), (), {}, steady)
    guard, = guards
    try:
        assert cartesian._checked_path(planner, (path[0], path[-1]), (), {}, steady, (), None)[0] is None
        assert cartesian._checked_path(planner, (path[0], path[-1]), (), {}, steady, (), guard)[0] == (
            "nominal_steady_frame_pose:waiting")
        assert cartesian._checked_path(planner, path, (), {}, steady, (), guard)[0] is None
        simplified, attempts, charged = cartesian._simplify_path(
            planner, path, (0, len(path)-1), (), {}, steady, (), guard)
        assert len(simplified) == 3 and attempts == 3 and charged <= planner.max_collision_samples
        assert cartesian._checked_path(planner, simplified, (), {}, steady, (), guard)[0] is None
        np.testing.assert_array_equal(simplified[0], path[0])
        np.testing.assert_array_equal(simplified[-1], path[-1])
    finally:
        planner.obstacle_window.close()
