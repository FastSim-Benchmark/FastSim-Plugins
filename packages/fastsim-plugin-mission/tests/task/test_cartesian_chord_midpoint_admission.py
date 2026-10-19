"""A shortcut may not discard a real mid-chord collision missed by its odd grid."""

from itertools import pairwise
from types import SimpleNamespace

import pytest
from tests.task.test_bounded_frame_plan import factory as winding_factory
from tests.task.test_cartesian_frame_plan import setup as winding_setup

from fastsim_plugin_mission.task.motions import cartesian_frame_plan as cartesian
from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
native = pytest.importorskip("fastsim_wholebody_qp")
RobotModel = pytest.importorskip("fastsim_wholebody_qp.model").RobotModel
factory = winding_factory


class NoSolve:
    def step(self, *_args, **_kwargs):
        pytest.fail("Chord admission must not solve")

    def reset(self, *_args, **_kwargs):
        pytest.fail("Chord admission must not reset numerical history")


@pytest.fixture
def planner(tmp_path):
    path = tmp_path / "midpoint.urdf"
    path.write_text('''<robot name="midpoint"><link name="base"/><link name="x_link"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="x_link"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <link name="tool"><collision><geometry><sphere radius=".0001"/></geometry></collision></link>
      <joint name="y" type="prismatic"><parent link="x_link"/><child link="tool"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <link name="waiting"><collision><geometry><sphere radius=".0001"/></geometry></collision></link>
      <joint name="wait" type="prismatic"><parent link="base"/><child link="waiting"/>
        <origin xyz="0 .4 0"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
    config = SimpleNamespace(dt=.05, safe_distance=.002, alignment_tolerance_m=.002,
                             alignment_tolerance_rad=.01, excluded_frame_pairs=())
    model = RobotModel(path, "tool")
    result = BoundedFramePlanner(model, NoSolve(), config)
    yield result
    result.obstacle_window.close()


def points(planner, values):
    return tuple(planner.robot.configuration({"x": x, "y": y, "wait": 0.}) for x, y in values)


def options(*, steady=None, guard=None, held=None):
    return ({"wait": 0.} if held is None else held, {} if steady is None else steady,
            ("tool", "waiting"), guard)


def simplify(planner, path, obstacles=(), *, steady=None, guard=None, held=None):
    args = options(steady=steady, guard=guard, held=held)
    assert cartesian._checked_path(planner, path, obstacles, *args)[0] is None
    result = cartesian._simplify_path(planner, path, (0, len(path)-1), obstacles, *args)
    assert cartesian._checked_path(planner, result[0], obstacles, *args)[0] is None
    return result


def record(monkeypatch):
    calls = []
    original = cartesian._checked_path

    def checked(*args):
        result = original(*args)
        calls.append((tuple(q.copy() for q in args[1]), result[0]))
        return result

    monkeypatch.setattr(cartesian, "_checked_path", checked)
    return calls


def obstacle(*, exempt=False):
    pose = pin.SE3.Identity()
    pose.translation = np.array([.055, -.0017, 0.])
    return native.Obstacle("near_midpoint", coal.Sphere(.0001), pose,
                           allowed_frames=frozenset({"tool"}) if exempt else frozenset())


def test_full_midpoint_clearance_rejects_old_grid_shortcut_and_keeps_real_detour(planner, monkeypatch):
    path = points(planner, [(0., 0.), (.055, .02), (.11, 0.)])
    scene = (obstacle(),)
    assert planner.validate_segment(path[0], path[-1], scene, {"wait": 0.}) is None
    assert cartesian._checked_path(planner, (path[0], path[-1]), scene, *options())[0] is None
    midpoint = pin.integrate(planner.robot.model, path[0],
                             .5*pin.difference(planner.robot.model, path[0], path[-1]))
    assert planner.validate_segment(midpoint, midpoint, scene, {"wait": 0.}) is None
    assert cartesian._checked_path(planner, (midpoint,), scene, *options())[0] == (
        "strict_tool_scene_clearance:tool:near_midpoint")
    calls = record(monkeypatch)
    result, attempts, charged = simplify(planner, path, scene)
    assert attempts == 1 and charged == 13 and len(result) == 3
    assert any(len(qs) == 1 and failure == "strict_tool_scene_clearance:tool:near_midpoint"
               for qs, failure in calls)
    for before, after in zip(path, result, strict=True):
        np.testing.assert_array_equal(before, after)
    np.testing.assert_array_equal(planner.robot.pose("tool").translation, np.zeros(3))
    assert planner.planning_runs == 0


@pytest.mark.parametrize("exempt", [False, True])
def test_safe_odd_chord_and_explicit_contact_exemption_keep_midpoint_check(planner, monkeypatch, exempt):
    path = points(planner, [(0., 0.), (.05, .01), (.11, 0.)])
    scene = (obstacle(exempt=True),) if exempt else ()
    calls = record(monkeypatch)
    result, attempts, charged = simplify(planner, path, scene)
    assert len(result) == 2 and attempts == 1 and charged == 13
    midpoint_checks = [(qs, reason) for qs, reason in calls if len(qs) == 1]
    assert len(midpoint_checks) == 1 and midpoint_checks[0][1] is None
    assert planner.robot.positions(midpoint_checks[0][0][0])["x"] == pytest.approx(.055)
    assert all(planner.robot.positions(q)["wait"] == 0. for q in result)


@pytest.mark.parametrize("budget,shortened", [(12, False), (13, True)])
def test_odd_midpoint_is_reserved_before_chord_check_or_original_points_survive(
    planner, monkeypatch, budget, shortened,
):
    planner.max_collision_samples = budget
    path = points(planner, [(0., 0.), (.05, 0.), (.11, 0.)])
    calls = record(monkeypatch)
    result, attempts, charged = simplify(planner, path)
    assert attempts == 1
    assert len(result) == (2 if shortened else 3)
    assert charged == (13 if shortened else 0)
    assert sum(len(qs) == 1 for qs, _ in calls) == int(shortened)
    if not shortened:
        assert not any(len(qs) == 2 and np.array_equal(qs[0], path[0])
                       and np.array_equal(qs[-1], path[-1]) for qs, _ in calls)
        for before, after in zip(path, result, strict=True):
            np.testing.assert_array_equal(before, after)


def test_even_grid_already_checks_midpoint_without_duplicate_charge(planner, monkeypatch):
    planner.max_collision_samples = 11
    path = points(planner, [(0., 0.), (.05, 0.), (.1, 0.)])
    calls = record(monkeypatch)
    result, attempts, charged = simplify(planner, path)
    assert len(result) == 2 and attempts == 1 and charged == 11
    assert not any(len(qs) == 1 for qs, _ in calls)


def test_midpoint_runs_original_custom_future_guard_and_restores_fk_on_exception(planner):
    path = points(planner, [(0., 0.), (.055, .02), (.11, 0.)])
    reached = []

    def guard(q):
        actual = planner.robot.pose("tool").translation.copy()
        if abs(actual[0]-.055) < 1e-12 and abs(actual[1]) < 1e-12:
            reached.append(q.copy())
            planner.robot.update(path[-1])
            raise RuntimeError("midpoint future-arc failure")
        return None

    with pytest.raises(RuntimeError, match="midpoint future-arc failure"):
        cartesian._simplify_path(planner, path, (0, 2), (), *options(guard=guard))
    assert len(reached) == 1
    np.testing.assert_array_equal(planner.robot.pose("tool").translation, np.zeros(3))
    assert planner.planning_runs == 0


def test_held_mismatch_cannot_be_bypassed_by_new_singleton_check(planner, monkeypatch):
    path = list(points(planner, [(0., 0.), (.055, .02), (.11, 0.)]))
    path[-1] = planner.robot.configuration({"x": .11, "y": 0., "wait": .001})
    calls = record(monkeypatch)
    result, attempts, _ = cartesian._simplify_path(planner, path, (0, 2), (), *options())
    assert attempts == 1 and len(result) == len(path)
    assert any(reason == "held_position_mismatch" for _, reason in calls)
    assert not any(len(qs) == 1 for qs, _ in calls)
    np.testing.assert_array_equal(planner.robot.pose("tool").translation, np.zeros(3))


@pytest.mark.parametrize("angles", [(0., np.pi, .1), (0., 1.5, 3., -1.5, 0.)])
def test_midpoint_does_not_authorize_a_changed_continuous_branch(factory, monkeypatch, angles):
    _, planner = winding_setup(factory, monkeypatch, continuous_second=True)
    path = tuple(planner.robot.configuration({"slide_a": 0., "slide_b": angle}) for angle in angles)
    calls = record(monkeypatch)
    result, attempts, _ = cartesian._simplify_path(planner, path, (0, len(path)-1), (), {}, {}, (), None)
    assert attempts <= 16
    before = sum((pin.difference(planner.robot.model, a, b) for a, b in pairwise(path)),
                 np.zeros(planner.robot.model.nv))
    after = sum((pin.difference(planner.robot.model, a, b) for a, b in pairwise(result)),
                np.zeros(planner.robot.model.nv))
    np.testing.assert_allclose(after, before, rtol=0., atol=1e-14)
    assert not any(len(qs) == 2 and np.array_equal(qs[0], path[0]) and np.array_equal(qs[-1], path[-1])
                   for qs, _ in calls)
    np.testing.assert_array_equal(planner.robot.pose("tool_b").rotation, np.eye(3))
