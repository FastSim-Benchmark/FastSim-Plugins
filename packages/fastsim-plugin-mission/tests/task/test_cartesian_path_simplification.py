"""Fewer timed knots require new full-path admission, never looser geometry."""

import math
from itertools import pairwise

import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_bounded_frame_plan import pose
from tests.task.test_cartesian_frame_plan import checked, setup

from fastsim_plugin_mission.task.motions import cartesian_frame_plan as cartesian
from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner, FramePlanResult
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
kinematics = pytest.importorskip("fastsim_kinematics")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
factory = _factory


@pytest.fixture
def planar(tmp_path):
    backends = []

    def create(waiting=(0., .4)):
        path = tmp_path / f"planar-{len(backends)}.urdf"
        path.write_text(f'''<robot name="planar"><link name="base"/><link name="x_link"/>
          <joint name="x" type="prismatic"><parent link="base"/><child link="x_link"/>
            <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
          <link name="tool"><collision><geometry><sphere radius=".005"/></geometry></collision></link>
          <joint name="y" type="prismatic"><parent link="x_link"/><child link="tool"/>
            <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
          <link name="waiting"><collision><geometry><sphere radius=".005"/></geometry></collision></link>
          <joint name="wait" type="prismatic"><parent link="base"/><child link="waiting"/>
            <origin xyz="{waiting[0]} {waiting[1]} 0"/><axis xyz="1 0 0"/>
            <limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
        config = WholeBodyQPConfig(str(path), "tool", dt=.05, safe_distance=.002,
                                   alignment_tolerance_m=.002)
        backend = WholeBodyQPBackend(config)
        backends.append(backend)
        return BoundedFramePlanner(backend._robot, backend.start(), config)

    yield create
    for backend in backends:
        backend.close()


def path_at(planner, points):
    return tuple(planner.robot.configuration({"x": x, "y": y, "wait": 0.}) for x, y in points)


def simplify(planner, path, *, mandatory=None, obstacles=(), steady=None, guard=None):
    anchors = (0, len(path)-1) if mandatory is None else mandatory
    options = ({"wait": 0.}, {} if steady is None else steady, ("tool", "waiting"), guard)
    assert cartesian._checked_path(planner, path, obstacles, *options)[0] is None
    result = cartesian._simplify_path(planner, path, anchors, obstacles, *options)
    assert cartesian._checked_path(planner, result[0], obstacles, *options)[0] is None
    return result


def record_checks(monkeypatch):
    calls = []
    original = cartesian._checked_path

    def recording(*args):
        result = original(*args)
        calls.append((tuple(args[1]), result))
        return result

    monkeypatch.setattr(cartesian, "_checked_path", recording)
    return calls


def test_real_public_ik_keeps_every_authored_endpoint_and_held_axis(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    result = checked(planner, ({"tool_a": pose(.02)}, {"tool_a": pose(.04)}, {"tool_a": pose(.06)}),
                     steady={"tool_b": pose(0., .4)})
    assert result.success and result.completed_segments == 3 and result.steps == 3
    assert [planner.robot.positions(q)["slide_a"] for q in result.configurations] == pytest.approx(
        [0., .02, .04, .06], abs=1e-6)
    assert all(planner.robot.positions(q)["slide_b"] == 0. and not q.flags.writeable
               for q in result.configurations)
    assert planner.planning_runs == 1
    np.testing.assert_array_equal(planner.robot.pose("tool_a").translation, np.zeros(3))


def test_already_aligned_goal_preserves_the_previous_real_endpoint(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    result = checked(planner, ({"tool_a": pose(.02)}, {"tool_a": pose(.0205)}, {"tool_a": pose(.04)}))
    assert result.success and result.completed_segments == 3 and result.steps == 2
    assert [planner.robot.positions(q)["slide_a"] for q in result.configurations] == pytest.approx(
        [0., .02, .04], abs=1e-6)


def test_checked_chord_reduces_stops_without_changing_timing_limits(planar):
    planner = planar()
    path = path_at(planner, [(x, .001*math.sin(math.pi*x/.1)) for x in np.linspace(0., .1, 21)])
    original = tuple(q.copy() for q in path)
    result, attempts, charged = simplify(planner, path, steady={"waiting": pose(0., .4)})
    assert len(result) == 2 and attempts == 1 and charged == 11
    limits = {"velocity": dict.fromkeys(planner.robot.independent, .2),
              "acceleration": dict.fromkeys(planner.robot.independent, 1.),
              "jerk": dict.fromkeys(planner.robot.independent, 10.)}

    def timed(configurations):
        plan = FramePlanResult(True, "succeeded", tuple(configurations), len(configurations)-1,
                               0., 0., 1, 0., 0)
        return TimedJointPath(planner.robot, plan, limits, planner.config)

    old, new = timed(path), timed(result)
    assert new.sample_count < old.sample_count
    for before, after in zip(original, path, strict=True):
        np.testing.assert_array_equal(before, after)
    np.testing.assert_array_equal(result[0], path[0])
    np.testing.assert_array_equal(result[-1], path[-1])
    np.testing.assert_array_equal(planner.robot.pose("tool").translation, np.zeros(3))
    assert planner.planning_runs == 0


@pytest.mark.parametrize("kind", ["ordinary_scene", "strict_scene", "strict_self", "future_arc"])
def test_unsafe_chord_keeps_the_original_clear_detour(planar, monkeypatch, kind):
    planner = planar((.05, -.0115) if kind == "strict_self" else (0., .4))
    path = path_at(planner, [(0., 0.), (.05, .04), (.1, 0.)])
    obstacles = ()
    guard = None
    if kind == "ordinary_scene":
        obstacles = (Obstacle("partition", coal.Sphere(.008), pose(.05)),)
    elif kind == "strict_scene":
        obstacles = (Obstacle("near", coal.Sphere(.005), pose(.05, -.0115)),)
        assert planner.validate_segment(path[0], path[-1], obstacles, {"wait": 0.}) is None
    elif kind == "future_arc":
        def guard(q):
            positions = planner.robot.positions(q)
            return "future_park" if .03 <= positions["x"] <= .07 and positions["y"] < .01 else None
    calls = record_checks(monkeypatch)
    result, attempts, charged = simplify(planner, path, obstacles=obstacles, guard=guard)
    assert attempts == 1 and charged == 11 and len(result) == len(path)
    expected = {"ordinary_scene": "scene_collision", "strict_scene": "strict_tool_scene_clearance:tool:near",
                "strict_self": "strict_tool_self_clearance:", "future_arc": "future_park"}[kind]
    assert any(reason is not None and reason.startswith(expected) for _, (reason, _) in calls)
    for before, after in zip(path, result, strict=True):
        np.testing.assert_array_equal(before, after)


def test_explicit_mandatory_knot_cannot_be_removed_even_when_full_chord_is_clear(planar):
    planner = planar()
    path = path_at(planner, [(0., 0.), (.025, .01), (.05, .02), (.075, .01), (.1, 0.)])
    result, attempts, _ = simplify(planner, path, mandatory=(0, 2, 4))
    assert attempts == 2 and len(result) == 3
    for expected, actual in zip((path[0], path[2], path[4]), result, strict=True):
        np.testing.assert_array_equal(expected, actual)


def test_attempt_cap_keeps_unsearched_original_knots(planar, monkeypatch):
    planner = planar()
    path = path_at(planner, [(x, 0.) for x in np.linspace(0., .28, 29)])
    calls = []

    def refusal(_planner, configurations, *_args):
        calls.append(tuple(configurations))
        return "candidate_refused", 0

    monkeypatch.setattr(cartesian, "_checked_path", refusal)
    result, attempts, charged = cartesian._simplify_path(
        planner, path, (0, len(path)-1), (), {"wait": 0.}, {}, ("tool", "waiting"), None)
    assert attempts == len(calls) == 16 and charged <= planner.max_collision_samples
    assert len(result) == len(path)
    for expected, actual in zip(path, result, strict=True):
        np.testing.assert_array_equal(expected, actual)
    np.testing.assert_array_equal(planner.robot.pose("tool").translation, np.zeros(3))


def test_shared_candidate_sample_budget_stops_checks_and_retains_original_path(planar, monkeypatch):
    planner = planar()
    planner.max_collision_samples = 8
    path = path_at(planner, [(x, 0.) for x in np.linspace(0., .04, 6)])
    assert cartesian._checked_path(planner, path, (), {"wait": 0.}, {}, ("tool",), None)[0] is None
    calls = []
    real_check = cartesian._checked_path

    def refusal(*args):
        assert real_check(*args)[0] is None
        calls.append(tuple(args[1]))
        return "candidate_refused", 0

    monkeypatch.setattr(cartesian, "_checked_path", refusal)
    result, attempts, charged = cartesian._simplify_path(
        planner, path, (0, len(path)-1), (), {"wait": 0.}, {}, ("tool",), None)
    assert len(calls) == 2 and attempts <= 16 and charged == 8
    assert len(result) == len(path)


@pytest.mark.parametrize("angles", [
    (0., 1.5, 3., -1.5, 0.), (0., math.pi, .1), (0., -math.pi, .1), (0., 1., math.pi),
])
def test_continuous_winding_and_pi_ambiguity_are_not_shortcut(factory, monkeypatch, angles):
    _, planner = setup(factory, monkeypatch, continuous_second=True)
    path = tuple(planner.robot.configuration({"slide_a": 0., "slide_b": angle}) for angle in angles)
    assert cartesian._checked_path(planner, path, (), {}, {}, (), None)[0] is None
    calls = record_checks(monkeypatch)
    result, attempts, _ = cartesian._simplify_path(planner, path, (0, len(path)-1), (), {}, {}, (), None)
    assert attempts <= 16
    before = np.sum([pin.difference(planner.robot.model, a, b) for a, b in pairwise(path)], axis=0)
    after = np.sum([pin.difference(planner.robot.model, a, b) for a, b in pairwise(result)], axis=0)
    np.testing.assert_allclose(after, before, rtol=0., atol=1e-14)
    assert not any(np.array_equal(candidate[0], path[0]) and np.array_equal(candidate[-1], path[-1])
                   for candidate, _ in calls)
    if len(angles) == 3:
        assert len(result) == len(path)
    np.testing.assert_array_equal(planner.robot.pose("tool_b").rotation, np.eye(3))


def test_shortest_continuous_arc_crossing_pi_is_kept_when_its_winding_is_unchanged(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch, continuous_second=True)
    path = tuple(planner.robot.configuration({"slide_a": 0., "slide_b": angle}) for angle in (3., 3.1, -3.))
    result, attempts, _ = cartesian._simplify_path(planner, path, (0, 2), (), {}, {}, (), None)
    assert len(result) == 2 and attempts == 1
    assert pin.difference(planner.robot.model, result[0], result[-1])[1] > 0.
    np.testing.assert_allclose(planner.robot.pose("tool_b").rotation, pin.rpy.rpyToMatrix(0., 0., 3.))


def test_final_complete_revalidation_failure_cannot_publish_a_simplified_prefix(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    original = cartesian._checked_path
    original_simplify = cartesian._simplify_path
    calls = []
    simplifier_finished = False

    def simplifying(*args):
        nonlocal simplifier_finished
        result = original_simplify(*args)
        simplifier_finished = True
        return result

    def checking(*args):
        result = original(*args)
        calls.append((len(args[1]), simplifier_finished, result[0]))
        return ("final_future_park", result[1]) if simplifier_finished else result

    monkeypatch.setattr(cartesian, "_simplify_path", simplifying)
    monkeypatch.setattr(cartesian, "_checked_path", checking)
    result = checked(planner, ({"tool_a": pose(.03)},))
    assert calls[0][0] > calls[-1][0] == 2
    assert all(not finished and reason is None for _, finished, reason in calls[:-1])
    assert calls[-1][1] and calls[-1][2] is None
    assert not result.success and result.status == "final_future_park" and not result.configurations
    np.testing.assert_array_equal(planner.robot.pose("tool_a").translation, np.zeros(3))


def test_ik_rejection_never_attempts_simplification(factory, monkeypatch):
    _, planner = setup(factory, monkeypatch)
    original = kinematics.CapturedKinematics

    class Reject(original):
        def multi_frame_cartesian_path(self, **kwargs):
            return None

    def forbidden(*_args, **_kwargs):
        pytest.fail("Simplification must not retry failed IK")

    monkeypatch.setattr(kinematics, "CapturedKinematics", Reject)
    monkeypatch.setattr(cartesian, "_simplify_path", forbidden)
    result = checked(planner, ({"tool_a": pose(.03)},))
    assert result.status == "cartesian_ik_rejected" and not result.configurations
    assert planner.planning_runs == 1


def test_simplification_guard_exception_restores_original_start(planar):
    planner = planar()
    path = path_at(planner, [(0., 0.), (.05, .03), (.1, 0.)])

    def failure(_q):
        planner.robot.update(path[-1])
        raise RuntimeError("guard failed")

    with pytest.raises(RuntimeError, match="guard failed"):
        cartesian._simplify_path(planner, path, (0, 2), (), {"wait": 0.}, {}, ("tool",), failure)
    np.testing.assert_array_equal(planner.robot.pose("tool").translation, np.zeros(3))


@pytest.mark.parametrize("anchors", [(), (1, 2), (0, 1), (0, 3), (0, 1.5, 2)])
def test_invalid_anchor_contract_cannot_choose_a_new_path(planar, anchors):
    planner = planar()
    path = path_at(planner, [(0., 0.), (.05, .03), (.1, 0.)])
    with pytest.raises(ValueError, match="authored anchors"):
        cartesian._simplify_path(planner, path, anchors, (), {"wait": 0.}, {}, (), None)


def test_duplicate_aligned_anchors_and_single_configuration_are_valid(planar):
    planner = planar()
    path = (planner.robot.q0.copy(),)
    result, attempts, charged = simplify(planner, path, mandatory=(0, 0, 0))
    assert len(result) == 1 and attempts == charged == 0
    np.testing.assert_array_equal(result[0], path[0])


def test_held_axis_mismatch_cannot_pass_a_new_chord(planar):
    planner = planar()
    path = path_at(planner, [(0., 0.), (.05, .03), (.1, 0.)])
    path = (path[0], path[1], planner.robot.configuration({"x": .1, "y": 0., "wait": .001}))
    # Even an invalid private input cannot turn a held mismatch into a checked chord.
    result, _, _ = cartesian._simplify_path(planner, path, (0, 2), (), {"wait": 0.}, {}, (), None)
    assert len(result) == len(path)
    assert cartesian.validate_cartesian_path(planner, result, (), {"wait": 0.},
                                             steady_targets={}, strict_tool_frames=()) == "held_position_mismatch"


def test_nonlinear_waiting_world_hold_rejects_long_chord_and_accepts_checked_shorter_chords(
    tmp_path, monkeypatch,
):
    path = tmp_path / "nonlinear-world-hold.urdf"
    path.write_text('''<robot name="nonlinear"><link name="base"/><link name="x_link"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="x_link"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <link name="y_link"/><joint name="y" type="prismatic"><parent link="x_link"/><child link="y_link"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <link name="carrier"/><joint name="yaw" type="revolute"><parent link="y_link"/><child link="carrier"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <link name="waiting"><collision><geometry><sphere radius=".005"/></geometry></collision></link>
      <joint name="counter" type="revolute"><parent link="carrier"/><child link="waiting"/>
        <origin xyz=".5 0 0"/><axis xyz="0 0 1"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
    config = WholeBodyQPConfig(str(path), "waiting", dt=.05, safe_distance=.002,
                               alignment_tolerance_m=.002)
    backend = WholeBodyQPBackend(config)
    try:
        planner = BoundedFramePlanner(backend._robot, backend.start(), config)
        robot = planner.robot
        configurations = tuple(robot.configuration({"x": .5*(1-math.cos(theta)),
            "y": -.5*math.sin(theta), "yaw": theta, "counter": -theta}) for theta in np.linspace(0., .4, 41))
        steady = {"waiting": pose(.5)}
        assert cartesian._checked_path(planner, configurations, (), {}, steady, ("waiting",), None)[0] is None
        calls = record_checks(monkeypatch)
        result, attempts, charged = cartesian._simplify_path(
            planner, configurations, (0, len(configurations)-1), (), {}, steady, ("waiting",), None)
        assert 2 < len(result) < len(configurations) and attempts <= 16 and charged <= planner.max_collision_samples
        assert any(reason == "steady_frame_pose:waiting" for _, (reason, _) in calls)
        assert cartesian._checked_path(planner, result, (), {}, steady, ("waiting",), None)[0] is None
        np.testing.assert_array_equal(robot.pose("waiting").translation, np.array([.5, 0., 0.]))
        np.testing.assert_array_equal(robot.pose("waiting").rotation, np.eye(3))
        assert planner.planning_runs == 0
    finally:
        backend.close()
