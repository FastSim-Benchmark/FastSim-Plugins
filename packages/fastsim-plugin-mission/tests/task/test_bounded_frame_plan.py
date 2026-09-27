"""Local feasibility must include kinematics, the path and all robot bodies."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle


@pytest.fixture
def factory(tmp_path):
    backends = []

    def create(names=("tool_a", "tool_b"), offset=(0., 0., 0.), yaw=0., separation=.4, exclusions=(),
               rotating_second=False, continuous_second=False):
        first, second = names
        second_type = "continuous" if continuous_second else "revolute" if rotating_second else "prismatic"
        path = tmp_path / f"hands-{len(backends)}.urdf"
        path.write_text(f'''<robot name="two_sliders"><link name="base"/><link name="carrier"/>
          <joint name="placement" type="fixed"><parent link="base"/><child link="carrier"/>
            <origin xyz="{offset[0]} {offset[1]} {offset[2]}" rpy="0 0 {yaw}"/></joint>
          <link name="{first}"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
          <link name="{second}"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
          <joint name="slide_a" type="prismatic"><parent link="carrier"/><child link="{first}"/>
            <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
          <joint name="slide_b" type="{second_type}">
            <parent link="carrier"/><child link="{second}"/>
            <origin xyz="0 {separation} 0"/><axis xyz="{'0 0 1' if rotating_second or continuous_second else '1 0 0'}"/>
            <limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
        config = WholeBodyQPConfig(str(path), first, dt=.05, safe_distance=.005,
                                   alignment_tolerance_m=.002, excluded_frame_pairs=exclusions)
        backend = WholeBodyQPBackend(config)
        backends.append(backend)
        execution = backend.start()
        return backend, execution

    yield create
    for backend in backends:
        backend.close()


def pose(x=0., y=0., z=0.):
    return pin.SE3(np.eye(3), np.array([x, y, z]))


@pytest.mark.parametrize("names,offset,yaw", [
    (("tool_a", "tool_b"), (0., 0., 0.), 0.),
    (("right", "left"), (2., -3., .8), 1.2),
    (("left", "right"), (-.5, 2., .1), -.7),
])
def test_native_multiframe_path_is_label_and_coordinate_independent(factory, names, offset, yaw):
    backend, execution = factory(names, offset, yaw)
    robot = backend._robot
    start = robot.q0.copy()
    placement = pin.SE3(pin.rpy.rpyToMatrix(0., 0., yaw), np.array(offset))
    goals = ({names[0]: placement * pose(.12), names[1]: placement * pose(.08, .4)},
             {names[0]: placement * pose(.2), names[1]: placement * pose(.15, .4)})
    result = BoundedFramePlanner(robot, execution, backend.config).plan(start, goals, (), {})
    assert result.success and result.status == "succeeded"
    assert result.completed_segments == 2
    assert result.max_position_residual_m <= backend.config.alignment_tolerance_m
    assert result.max_rotation_residual_rad <= backend.config.alignment_tolerance_rad
    assert result.duration_s == pytest.approx(result.steps * backend.config.dt)
    assert len(result.configurations) == result.steps + 1
    assert result.collision_samples >= len(result.configurations)
    assert not result.configurations[-1].flags.writeable
    np.testing.assert_allclose(robot.pose(names[0]).homogeneous, placement.homogeneous)
    np.testing.assert_allclose(start, robot.q0)


@pytest.mark.parametrize("goal,status", [
    (pose(2.), {"no_progress", "step_budget"}),
    (pin.SE3(pin.rpy.rpyToMatrix(0., 0., .5), np.zeros(3)), {"no_progress"}),
])
def test_unreachable_position_or_orientation_is_rejected(factory, goal, status):
    backend, execution = factory()
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": goal},), (), {},
    )
    assert not result.success and result.status in status
    assert result.completed_segments == 0
    np.testing.assert_allclose(backend._robot.pose("tool_a").translation, np.zeros(3))


def test_native_blocked_path_does_not_pass_just_because_endpoint_is_clear(factory):
    backend, execution = factory()
    obstacle = Obstacle("partition", coal.Box(.03, .15, .15), pose(.15))
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.3)},), (obstacle,), {},
    )
    assert not result.success
    assert result.status in {"no_progress", "step_budget", "scene_collision"}
    assert result.configurations[-1][0] < .15


def test_intermediate_validation_rejects_a_velocity_that_tunnels_through_obstacle(factory):
    backend, execution = factory()
    resets = []
    original_reset = execution.reset

    def reset(*, posture):
        resets.append(posture.copy())
        original_reset(posture=posture)

    execution.reset = reset
    execution.step = lambda problem: SimpleNamespace(velocity=np.array([.4 / backend.config.dt, 0.]), status="solved")
    blocker = Obstacle("thin_partition", coal.Box(.003, .1, .1), pose(.203))
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.4)},), (blocker,), {},
    )
    assert not result.success and result.status == "scene_collision"
    assert result.steps == 0 and len(result.configurations) == 1
    assert result.collision_samples > 2
    assert len(resets) == 2
    np.testing.assert_array_equal(resets[0], resets[1])
    np.testing.assert_allclose(backend._robot.pose("tool_a").translation, np.zeros(3))


def test_obstacle_with_center_far_away_still_blocks_its_intersecting_tip(factory):
    backend, execution = factory()
    obstacle = Obstacle("large_panel", coal.Box(10., .1, .1), pose(5.005))
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.1)},), (obstacle,), {},
    )
    assert not result.success and result.status == "scene_collision" and result.steps == 0


def test_full_robot_collision_is_checked_even_on_unconstrained_hand(factory):
    backend, execution = factory()
    obstacle = Obstacle("other_hand", coal.Sphere(.02), pose(0., .4))
    planner = BoundedFramePlanner(backend._robot, execution, backend.config)
    rejected = planner.plan(backend._robot.q0, ({"tool_a": pose(.1)},), (obstacle,), {})
    assert not rejected.success and rejected.status == "scene_collision"
    allowed = replace(obstacle, allowed_frames=frozenset({"tool_b"}))
    accepted = planner.plan(backend._robot.q0, ({"tool_a": pose(.1)},), (allowed,), {"slide_b": 0.})
    assert accepted.success
    assert all(q[1] == pytest.approx(0.) for q in accepted.configurations)


def test_self_collision_policy_does_not_infer_adjacency_exemptions(factory):
    backend, execution = factory(separation=.01)
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.1)},), (), {},
    )
    assert not result.success and result.status == "self_collision"
    allowed, allowed_execution = factory(separation=.01, exclusions=(("tool_a", "tool_b"),))
    result = BoundedFramePlanner(allowed._robot, allowed_execution, allowed.config).plan(
        allowed._robot.q0, ({"tool_a": pose(.1)},), (), {},
    )
    assert result.success


@pytest.mark.parametrize("limits,status", [
    ({"max_steps": 1}, "step_budget"),
    ({"max_collision_samples": 1}, "collision_sample_budget"),
])
def test_work_budgets_are_rejections(factory, limits, status):
    backend, execution = factory()
    result = BoundedFramePlanner(backend._robot, execution, backend.config, **limits).plan(
        backend._robot.q0, ({"tool_a": pose(.1)},), (), {},
    )
    assert not result.success and result.status == status


@pytest.mark.parametrize("velocity,status", [
    (None, "solver_rejected:infeasible"),
    (np.array([np.nan, 0.]), "nonfinite_or_invalid_velocity"),
    (np.array([0.]), "nonfinite_or_invalid_velocity"),
])
def test_numeric_failures_cannot_be_promoted_to_success(factory, velocity, status):
    backend, execution = factory()
    execution.step = lambda problem: SimpleNamespace(velocity=velocity,
                                                     status="infeasible" if velocity is None else "solved")
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.1)},), (), {},
    )
    assert not result.success and result.status == status


def test_solver_exception_restores_robot_and_reset_posture(factory):
    backend, execution = factory()
    original_step = execution.step
    calls = []

    def fail_after_first(problem):
        calls.append(problem)
        if len(calls) == 2:
            raise RuntimeError("test numerical failure")
        return original_step(problem)

    execution.step = fail_after_first
    with pytest.raises(RuntimeError, match="test numerical failure"):
        BoundedFramePlanner(backend._robot, execution, backend.config).plan(
            backend._robot.q0, ({"tool_a": pose(.1)},), (), {},
        )
    np.testing.assert_allclose(backend._robot.pose("tool_a").translation, np.zeros(3))


def test_held_position_mismatch_is_rejected_at_start(factory):
    backend, execution = factory()
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.1)},), (), {"slide_b": .2},
    )
    assert not result.success and result.status == "held_position_mismatch"


def test_rejected_status_with_an_available_velocity_remains_rejected(factory):
    backend, execution = factory()
    execution.step = lambda problem: SimpleNamespace(velocity=np.zeros(2), status="maximum iterations reached")
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.1)},), (), {},
    )
    assert not result.success and result.status == "solver_rejected:maximum iterations reached"


def test_later_unreachable_segment_cannot_hide_behind_a_completed_segment(factory):
    backend, execution = factory()
    result = BoundedFramePlanner(backend._robot, execution, backend.config).plan(
        backend._robot.q0, ({"tool_a": pose(.1)}, {"tool_a": pose(2.)}), (), {},
    )
    assert not result.success and result.completed_segments == 1


def test_intermediate_self_collision_cannot_tunnel_through_another_body(factory):
    backend, execution = factory(separation=0.)
    robot = backend._robot
    start = robot.configuration({"slide_a": 0., "slide_b": .2})
    execution.step = lambda problem: SimpleNamespace(velocity=np.array([.4 / backend.config.dt, 0.]), status="solved")
    result = BoundedFramePlanner(robot, execution, backend.config).plan(
        start, ({"tool_a": pose(.4)},), (), {"slide_b": .2},
    )
    assert not result.success and result.status == "self_collision"
    np.testing.assert_allclose(robot.pose("tool_b").translation, [.2, 0., 0.])


@pytest.mark.parametrize("case,expected", [
    ("clear", None),
    ("middle_collision", "scene_collision"),
    ("joint_limit", "joint_limit"),
    ("held_joint", "held_position_mismatch"),
    ("budget", "collision_sample_budget"),
    ("invalid_end", "nonfinite_or_invalid_state"),
])
def test_segment_validation_restores_start_without_touching_solver(factory, monkeypatch, case, expected):
    backend, execution = factory()
    robot = backend._robot
    start = robot.configuration({"slide_a": 0., "slide_b": .05})
    end = robot.configuration({"slide_a": 1.1 if case == "joint_limit" else .4, "slide_b": .05})
    obstacles = ((Obstacle("middle", coal.Box(.003, .1, .1), pose(.203)),)
                 if case == "middle_collision" else ())
    held = {"slide_b": .05, **({"slide_a": 0.} if case == "held_joint" else {})}
    planner = BoundedFramePlanner(robot, execution, backend.config,
                                  max_collision_samples=3 if case == "budget" else 1000)

    def forbidden(*args, **kwargs):
        pytest.fail("geometric segment checks must not mutate solver history")

    monkeypatch.setattr(execution, "reset", forbidden)
    monkeypatch.setattr(execution, "step", forbidden)
    robot.update(end)
    if case == "invalid_end":
        end[0] = np.nan
    status = planner.validate_segment(start, end, obstacles, held)
    if case == "joint_limit":
        assert status.startswith("joint_limit:slide_a:") and "outside [-1,1]" in status
        assert float(status.split(":")[-1].split()[0]) > 1.
    else:
        assert status == expected
    assert planner.planning_runs == 0
    np.testing.assert_allclose(robot.pose("tool_a").translation, [0., 0., 0.])
    np.testing.assert_allclose(robot.pose("tool_b").translation, [.05, .4, 0.])


def test_segment_validation_checks_other_hand_and_explicit_contact_exemptions(factory):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start, end = robot.q0.copy(), robot.configuration({"slide_a": 0., "slide_b": .4})
    blocker = Obstacle("middle_of_other_hand_path", coal.Box(.003, .1, .1), pose(.203, .4))
    assert planner.validate_segment(start, end, (blocker,), {}) == "scene_collision"
    allowed = replace(blocker, allowed_frames=frozenset({"tool_b"}))
    assert planner.validate_segment(start, end, (allowed,), {}) is None
    np.testing.assert_allclose(robot.pose("tool_b").translation, [0., .4, 0.])


def test_segment_validation_checks_intermediate_self_collision(factory):
    backend, execution = factory(separation=0.)
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start = robot.configuration({"slide_a": 0., "slide_b": .2})
    end = robot.configuration({"slide_a": .4, "slide_b": .2})
    assert planner.validate_segment(start, end, (), {"slide_b": .2}) == "self_collision"
    np.testing.assert_allclose(robot.pose("tool_b").translation, [.2, 0., 0.])


def test_geometry_deviation_includes_other_hand_and_restores_start(factory, monkeypatch):
    backend, execution = factory(offset=(2., -3., .8), yaw=1.2,
                                 exclusions=(("tool_a", "tool_b"),))
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start, end = robot.q0.copy(), robot.configuration({"slide_a": 0., "slide_b": .2})
    robot.update(start)
    first, second = robot.pose("tool_a"), robot.pose("tool_b")

    def forbidden(*args, **kwargs):
        pytest.fail("geometry deviation must not mutate solver history")

    monkeypatch.setattr(execution, "reset", forbidden)
    monkeypatch.setattr(execution, "step", forbidden)
    assert planner.geometry_deviation(start, end) == pytest.approx(.2)
    assert planner.geometry_deviation(start, start) == 0.
    assert planner.planning_runs == 0
    np.testing.assert_allclose(robot.pose("tool_a").homogeneous, first.homogeneous)
    np.testing.assert_allclose(robot.pose("tool_b").homogeneous, second.homogeneous)


def test_geometry_deviation_tracks_aabb_corners_even_with_stationary_body_origins(factory):
    backend, execution = factory(rotating_second=True)
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start, end = robot.q0.copy(), robot.configuration({"slide_a": 0., "slide_b": .5})
    expected = 2. * np.sqrt(2.) * .01 * np.sin(.25)
    assert planner.geometry_deviation(start, end) == pytest.approx(expected)
    np.testing.assert_allclose(robot.pose("tool_b").rotation, np.eye(3))


@pytest.mark.parametrize("method", ["segment", "deviation"])
def test_geometric_check_exceptions_restore_start(factory, method):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start, end = robot.q0.copy(), robot.configuration({"slide_a": 0., "slide_b": .2})
    robot.update(end)
    with pytest.raises(ValueError):
        if method == "segment":
            planner.validate_segment(start, end, (), {"unknown_joint": 0.})
        else:
            planner.geometry_deviation(start, np.full(robot.model.nq, np.nan))
    np.testing.assert_allclose(robot.pose("tool_b").translation, [0., .4, 0.])


def test_planning_projects_proposed_boundary_step_without_changing_start(factory):
    backend, execution = factory()
    robot = backend._robot
    start = robot.configuration({"slide_a": .99, "slide_b": 0.})
    execution.step = lambda problem: SimpleNamespace(
        velocity=np.array([(1.0000002-problem.q[0])/backend.config.dt, 0.]), status="solved")
    result = BoundedFramePlanner(robot, execution, backend.config).plan(
        start, ({"tool_a": pose(1.)},), (), {"slide_b": 0.})
    assert result.success and result.steps == 1
    assert result.configurations[-1][0] == 1.
    np.testing.assert_allclose(robot.pose("tool_a").translation, [.99, 0., 0.])


def test_projection_cannot_promote_unreachable_goal_to_success(factory):
    backend, execution = factory()
    robot = backend._robot
    start = robot.configuration({"slide_a": .99, "slide_b": 0.})
    execution.step = lambda problem: SimpleNamespace(velocity=np.array([1., 0.]), status="solved")
    result = BoundedFramePlanner(robot, execution, backend.config, no_progress_steps=2).plan(
        start, ({"tool_a": pose(1.1)},), (), {})
    assert not result.success and result.status == "no_progress"
    assert result.max_position_residual_m == pytest.approx(.1)
    assert all(q[0] <= 1. for q in result.configurations)


def test_projected_segment_still_checks_intermediate_collision(factory):
    backend, execution = factory()
    robot = backend._robot
    start = robot.configuration({"slide_a": .99, "slide_b": 0.})
    execution.step = lambda problem: SimpleNamespace(
        velocity=np.array([.0100002, .4])/backend.config.dt, status="solved")
    obstacle = Obstacle("other_hand_midpath", coal.Box(.003, .1, .1), pose(.203, .4))
    result = BoundedFramePlanner(robot, execution, backend.config).plan(
        start, ({"tool_a": pose(1.), "tool_b": pose(.4, .4)},), (obstacle,), {})
    assert not result.success and result.status == "scene_collision"
    assert result.steps == 0 and result.collision_samples > 2


def test_projection_checks_changed_segment_instead_of_original_clear_ray(tmp_path):
    path = tmp_path / "planar-slider.urdf"
    path.write_text('''<robot name="planar"><link name="base"/><link name="x"/>
      <link name="tip"><collision><geometry><sphere radius="0.002"/></geometry></collision></link>
      <joint name="x" type="prismatic"><parent link="base"/><child link="x"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="10"/></joint>
      <joint name="y" type="prismatic"><parent link="x"/><child link="tip"/><axis xyz="0 1 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="10"/></joint></robot>''')
    backend = WholeBodyQPBackend(WholeBodyQPConfig(str(path), "tip", dt=.05,
                                                  safe_distance=.005, alignment_tolerance_m=.002))
    try:
        robot, execution = backend._robot, backend.start()
        start = robot.configuration({"x": .9, "y": 0.})
        execution.step = lambda problem: SimpleNamespace(
            velocity=np.array([.2, .2])/backend.config.dt, status="solved")
        # The unprojected ray to (1.1, .2) misses this sphere by 35 mm;
        # the constrained segment to (1., .2) runs through its center.
        obstacle = Obstacle("projection_midpoint", coal.Sphere(.003), pose(.95, .1))
        result = BoundedFramePlanner(robot, execution, backend.config).plan(
            start, ({"tip": pose(1., .2)},), (obstacle,), {})
        assert not result.success and result.status == "scene_collision"
        assert result.steps == 0 and result.collision_samples > 2
    finally:
        backend.close()


def test_planning_projection_never_repairs_an_invalid_measured_start(factory, monkeypatch):
    backend, execution = factory()
    robot = backend._robot
    start = robot.configuration({"slide_a": 1.0000002, "slide_b": 0.})

    def forbidden(problem):
        pytest.fail("an invalid start must be rejected before numerical stepping")

    monkeypatch.setattr(execution, "step", forbidden)
    result = BoundedFramePlanner(robot, execution, backend.config).plan(start, ({"tool_a": pose(1.)},), (), {})
    assert not result.success and result.status.startswith("joint_limit:slide_a:")
    assert result.steps == 0
    assert robot.pose("tool_a").translation[0] == 1.0000002


def test_planning_projection_preserves_continuous_joint_manifold(factory):
    backend, execution = factory(continuous_second=True)
    robot = backend._robot
    start = robot.configuration({"slide_a": .99, "slide_b": np.pi-.05})
    execution.step = lambda problem: SimpleNamespace(
        velocity=np.array([.0100002, .1])/backend.config.dt, status="solved")
    target = pin.SE3(pin.rpy.rpyToMatrix(0., 0., np.pi+.05), np.array([0., .4, 0.]))
    result = BoundedFramePlanner(robot, execution, backend.config).plan(
        start, ({"tool_a": pose(1.), "tool_b": target},), (), {})
    assert result.success and result.steps == 1
    assert robot.positions(result.configurations[-1])["slide_b"] == pytest.approx(-np.pi+.05)
    assert pin.isNormalized(robot.model, result.configurations[-1])


@pytest.mark.parametrize("rotating,side", [(False, 1.), (False, -1.), (True, 1.), (True, -1.)])
def test_measured_limit_recovery_preserves_raw_state_and_unit_tolerance(factory, monkeypatch, rotating, side):
    backend, execution = factory(rotating_second=rotating)
    robot = backend._robot
    config = replace(backend.config, alignment_tolerance_rad=.02)
    planner = BoundedFramePlanner(robot, execution, config)
    name = "slide_b" if rotating else "slide_a"
    values = {"slide_a": 0., "slide_b": 0.}
    start = robot.configuration({**values, name: side*(1.01 if rotating else 1.001)})
    end = robot.configuration({**values, name: side*.98})
    original = start.copy()
    original_limits = robot.model.lowerPositionLimit.copy(), robot.model.upperPositionLimit.copy()
    robot.update(start)
    original_poses = {frame: robot.pose(frame) for frame in ("tool_a", "tool_b")}
    robot.update(end)

    def forbidden(*args, **kwargs):
        pytest.fail("measured recovery validation must not change solver state")

    monkeypatch.setattr(execution, "reset", forbidden)
    monkeypatch.setattr(execution, "step", forbidden)
    assert planner.validate_segment(start, end, (), {}).startswith(f"joint_limit:{name}:")
    assert planner.validate_segment(start, end, (), {}, measured_start=True) is None
    assert planner.joint_limit_status(start).startswith(f"joint_limit:{name}:")
    assert planner.joint_limit_status(end) is None
    assert planner.planning_runs == 0
    np.testing.assert_array_equal(start, original)
    np.testing.assert_array_equal(robot.model.lowerPositionLimit, original_limits[0])
    np.testing.assert_array_equal(robot.model.upperPositionLimit, original_limits[1])
    for frame, expected in original_poses.items():
        np.testing.assert_allclose(robot.pose(frame).homogeneous, expected.homogeneous)


@pytest.mark.parametrize("start_x,end_x,prefix", [
    (1.001, 1.0005, "joint_limit:slide_a:"),
    (1.003, .99, "measured_start_tolerance:joint_limit:slide_a:"),
])
def test_measured_recovery_rejects_invalid_goal_or_excessive_excursion(factory, start_x, end_x, prefix):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start = robot.configuration({"slide_a": start_x, "slide_b": 0.})
    end = robot.configuration({"slide_a": end_x, "slide_b": 0.})
    assert planner.validate_segment(start, end, (), {}, measured_start=True).startswith(prefix)
    assert robot.pose("tool_a").translation[0] == start_x


@pytest.mark.parametrize("obstacle_x", [1.0155, .95])
def test_measured_recovery_checks_raw_start_and_intermediate_geometry(factory, obstacle_x):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start = robot.configuration({"slide_a": 1.001, "slide_b": 0.})
    end = robot.configuration({"slide_a": .9, "slide_b": 0.})
    obstacle = Obstacle("recovery_blocker", coal.Sphere(.002), pose(obstacle_x))
    if obstacle_x > 1.:
        # Clipping the measured start would incorrectly hide this collision.
        clipped = robot.configuration({"slide_a": 1., "slide_b": 0.})
        assert planner.validate_segment(clipped, end, (obstacle,), {}) is None
    assert planner.validate_segment(start, end, (obstacle,), {}, measured_start=True) == "scene_collision"
    assert robot.pose("tool_a").translation[0] == 1.001


def test_measured_recovery_keeps_joint_holds(factory):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    start = robot.configuration({"slide_a": 1.001, "slide_b": 0.})
    end = robot.configuration({"slide_a": .99, "slide_b": .1})
    assert planner.validate_segment(start, end, (), {"slide_b": 0.}, measured_start=True) == "held_position_mismatch"
    np.testing.assert_allclose(robot.pose("tool_a").translation, [1.001, 0., 0.])


def test_strict_joint_limit_status_does_not_change_fk(factory):
    backend, execution = factory()
    robot = backend._robot
    planner = BoundedFramePlanner(robot, execution, backend.config)
    actual = robot.configuration({"slide_a": .4, "slide_b": .2})
    invalid = robot.configuration({"slide_a": 1.001, "slide_b": 0.})
    robot.update(actual)
    assert planner.joint_limit_status(invalid).startswith("joint_limit:slide_a:")
    assert planner.joint_limit_status([np.nan, 0.]) == "nonfinite_or_invalid_state"
    np.testing.assert_allclose(robot.pose("tool_a").translation, [.4, 0., 0.])
    np.testing.assert_allclose(robot.pose("tool_b").translation, [.2, .4, 0.])
