"""Single-branch Cartesian composition keeps full-path admission and holds."""

from dataclasses import replace

import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_bounded_frame_plan import pose

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.cartesian_frame_plan import checked_cartesian_plan, validate_cartesian_path

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
kinematics = pytest.importorskip("fastsim_kinematics")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
factory = _factory


def forbidden(*_args, **_kwargs):
    pytest.fail("Cartesian checks must not change solver history")


def setup(factory, monkeypatch, **options):
    backend, execution = factory(**options)
    monkeypatch.setattr(execution, "step", forbidden)
    monkeypatch.setattr(execution, "reset", forbidden)
    return backend, BoundedFramePlanner(backend._robot, execution, backend.config)


def checked(planner, targets, *, held=None, obstacles=(), steady=None, strict=("tool_a",), guard=None):
    return checked_cartesian_plan(planner, planner.robot.q0, targets, obstacles,
        {"slide_b": 0.} if held is None else held, steady_targets=steady or {},
        strict_tool_frames=strict, state_guard=guard)


def validate(planner, path, *, held=None, obstacles=(), steady=None, strict=("tool_a",), guard=None):
    return validate_cartesian_path(planner, path, obstacles, {} if held is None else held,
        steady_targets=steady or {}, strict_tool_frames=strict, state_guard=guard)


def test_real_public_path_success_is_checked_immutable_and_untimed(factory, monkeypatch):
    backend, planner = setup(factory, monkeypatch)
    result = checked(planner, ({"tool_a": pose(.03)}, {"tool_a": pose(.06)}),
                     steady={"tool_b": pose(0., .4)})
    assert result.success and result.status == "succeeded" and result.completed_segments == 2
    assert result.steps == len(result.configurations)-1
    assert result.duration_s == pytest.approx(result.steps*backend.config.dt)
    assert result.collision_samples >= len(result.configurations)
    assert planner.planning_runs == 1
    assert all(not q.flags.writeable and planner.robot.positions(q)["slide_b"] == 0.
               for q in result.configurations)
    np.testing.assert_allclose(planner.robot.pose("tool_a").translation, np.zeros(3))
    assert validate(planner, result.configurations, held={"slide_b": 0.}, steady={"tool_b": pose(0., .4)}) is None
    assert planner.planning_runs == 1


@pytest.mark.parametrize("rotating", [False, True])
def test_steady_full_pose_is_checked_between_equal_endpoints(factory, monkeypatch, rotating):
    _, planner = setup(factory, monkeypatch, rotating_second=rotating)
    robot = planner.robot
    start = robot.q0.copy()
    middle = robot.configuration({"slide_a": 0., "slide_b": .1 if rotating else .01})
    rejected = validate(planner, (start, middle, start), steady={"tool_b": pose(0., .4)}, strict=())
    assert rejected == "steady_frame_pose:tool_b"
    np.testing.assert_allclose(robot.pose("tool_b").rotation, np.eye(3))
    assert robot.positions(start)["slide_b"] == 0.


def test_strict_tool_scene_gap_exceeds_ordinary_effective_threshold(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    obstacle = Obstacle("near", coal.Sphere(.01), pose(.024))
    q = planner.robot.q0
    assert planner.validate_segment(q, q, (obstacle,), {}) is None
    assert validate(planner, (q,), obstacles=(obstacle,)) == "strict_tool_scene_clearance:tool_a:near"
    allowed = replace(obstacle, allowed_frames=frozenset({"tool_a"}))
    assert validate(planner, (q,), obstacles=(allowed,)) is None


def test_strict_tool_self_gap_obeys_explicit_exclusion(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch, separation=.024)
    q = planner.robot.q0
    assert planner.validate_segment(q, q, (), {}) is None
    assert validate(planner, (q,)).startswith("strict_tool_self_clearance:")
    _, excluded = setup(factory, monkeypatch, separation=.024, exclusions=(("tool_a", "tool_b"),))
    assert validate(excluded, (excluded.robot.q0,)) is None


def test_locked_coordinate_is_never_promoted_to_a_free_axis(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    active_layouts = []
    original = kinematics.CapturedKinematics

    class Captured(original):
        def __init__(self, urdf, active, locks, **kwargs):
            active_layouts.append((active, dict(locks), kwargs["fixed_coordinates"]))
            super().__init__(urdf, active, locks, **kwargs)

    monkeypatch.setattr(kinematics, "CapturedKinematics", Captured)
    result = checked(planner, ({"tool_b": pose(.1, .4)},))
    assert not result.success and not result.configurations
    assert active_layouts == [(("slide_a",), {"slide_b": 0.}, True)]
    np.testing.assert_allclose(planner.robot.pose("tool_b").translation, [0., .4, 0.])


def test_one_warm_branch_no_default_seeds_and_none_result_rejects(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    calls = []
    original = kinematics.CapturedKinematics

    class Reject(original):
        def set_default_cspace_seeds(self, seeds):
            calls.append(("seeds", seeds))
            super().set_default_cspace_seeds(seeds)

        def multi_frame_cartesian_path(self, **kwargs):
            calls.append(("start", kwargs["start"].copy()))
            return None

    monkeypatch.setattr(kinematics, "CapturedKinematics", Reject)
    result = checked(planner, ({"tool_a": pose(.03)},))
    assert not result.success and result.status == "cartesian_ik_rejected"
    assert result.configurations == () and planner.planning_runs == 1
    assert calls[0] == ("seeds", [])
    np.testing.assert_array_equal(calls[1][1], [0.])


def test_multiple_goals_share_one_waypoint_budget(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    planner.max_steps = 4
    result = checked(planner, ({"tool_a": pose(.01)}, {"tool_a": pose(.02)}))
    assert not result.success and result.status == "step_budget"
    assert result.completed_segments == 1 and result.configurations == ()
    np.testing.assert_allclose(planner.robot.pose("tool_a").translation, np.zeros(3))


def test_state_guard_visits_joint_samples_and_failure_has_no_executable_prefix(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    samples = []

    def guard(q):
        x = planner.robot.positions(q)["slide_a"]
        samples.append(x)
        return "future_park" if x >= .02 else None

    result = checked(planner, ({"tool_a": pose(.05)},), guard=guard)
    assert not result.success and result.status == "future_park" and result.configurations == ()
    assert samples[0] == 0. and any(0. < value < .02 for value in samples)
    np.testing.assert_allclose(planner.robot.pose("tool_a").translation, np.zeros(3))


@pytest.mark.parametrize("invalid", [
    "unknown_frame", "unknown_strict_frame", "unknown_hold", "nan_hold", "conflict", "empty",
])
def test_invalid_contracts_restore_fk_and_raise(factory, monkeypatch, invalid):
    _, planner = setup(factory, monkeypatch)
    targets = ({"tool_a": pose(.03)},)
    kwargs = {}
    if invalid == "unknown_frame":
        targets = ({"missing": pose(.03)},)
    elif invalid == "unknown_strict_frame":
        kwargs["strict"] = ("missing",)
    elif invalid == "unknown_hold":
        kwargs["held"] = {"missing": 0.}
    elif invalid == "nan_hold":
        kwargs["held"] = {"slide_b": float("nan")}
    elif invalid == "conflict":
        kwargs["steady"] = {"tool_a": pose()}
    else:
        targets = ()
    with pytest.raises(ValueError):
        checked(planner, targets, **kwargs)
    np.testing.assert_allclose(planner.robot.pose("tool_a").translation, np.zeros(3))


def test_total_sample_budget_and_guard_exception_restore_start(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    robot = planner.robot
    start = robot.q0.copy()
    end = robot.configuration({"slide_a": .05, "slide_b": 0.})
    planner.max_collision_samples = 3
    assert validate(planner, (start, end)) == "collision_sample_budget"
    assert planner.planning_runs == 0
    planner.max_collision_samples = 100

    def fail(q):
        robot.update(end)
        raise RuntimeError("guard failed")

    with pytest.raises(RuntimeError, match="guard failed"):
        validate(planner, (start, end), guard=fail)
    np.testing.assert_allclose(robot.pose("tool_a").translation, np.zeros(3))


def test_timed_numpy_path_can_exceed_planning_waypoint_budget(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    planner.max_steps = 3
    path = np.asarray([planner.robot.configuration({"slide_a": x, "slide_b": 0.})
                       for x in np.linspace(0., .006, 601)])
    assert validate(planner, path, held={"slide_b": 0.}) is None
    assert planner.planning_runs == 0
    np.testing.assert_allclose(planner.robot.pose("tool_a").translation, np.zeros(3))


def test_all_coordinates_held_can_only_certify_an_unchanged_goal(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    held = {"slide_a": 0., "slide_b": 0.}
    assert checked(planner, ({"tool_a": pose()},), held=held).success
    result = checked(planner, ({"tool_a": pose(.03)},), held=held)
    assert result.status == "no_free_joints" and not result.configurations


def test_malformed_path_and_guard_contract_restore_start(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    q = planner.robot.q0
    with pytest.raises(ValueError, match="nonempty"):
        validate(planner, ())
    with pytest.raises(ValueError, match="Non-finite"):
        validate(planner, (q, np.array([np.nan, 0.])))
    with pytest.raises(ValueError, match="state guard"):
        validate(planner, (q,), guard=lambda _: False)
    np.testing.assert_allclose(planner.robot.pose("tool_a").translation, np.zeros(3))
