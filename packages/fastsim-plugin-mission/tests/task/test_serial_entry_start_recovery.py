"""Fresh whole-body entry retains raw admission and the original parked hold."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree

import pytest
from tests.task import test_serial_handoff as stages
from tests.task import test_serial_wholebody_withdrawal as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy


@pytest.fixture
def entry_policy(body_policy, tmp_path, monkeypatch, request):
    original, observed, _ = body_policy
    # Both Pinocchio and public captured kinematics load this same narrow bound.
    document = ElementTree.fromstring(Path(original.config.urdf_path).read_text())
    document.find("./joint[@name='carrier_yaw']/limit").set("upper", "0.0001")
    if getattr(request, "param", None) == "self_neighbor":
        document.append(ElementTree.fromstring('''<link name="wrist_neighbor">
            <collision><geometry><sphere radius="0.003"/></geometry></collision></link>'''))
        document.append(ElementTree.fromstring('''<joint name="neighbor_mount" type="fixed">
            <parent link="right"/><child link="wrist_neighbor"/>
            <origin xyz="0 0.0480005 0"/></joint>'''))
    path = tmp_path / "entry-start-boundary.urdf"
    path.write_text(ElementTree.tostring(document, encoding="unicode"))
    config = replace(original.config, urdf_path=str(path))
    backend = WholeBodyQPBackend(config)
    robot = backend._robot
    observed = replace(observed, positions={**observed.positions, "carrier_yaw": .0001})
    robot.update(robot.configuration(observed.positions))
    policy = SerialDoorHandoff(config, original.motion, robot)
    numerical = SimpleNamespace(step=lambda *args: pytest.fail("entry admission must not solve QP"),
                                reset=lambda **kwargs: pytest.fail("entry admission must not reset QP"))
    policy.planner = BoundedFramePlanner(robot, numerical, config)
    limits = {key: {name: value for name in robot.independent}
              for key, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
    policy.transfer_factory = lambda plan: TimedJointPath(robot, plan, limits, config)
    stages.start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = policy.retreat_complete = True
    policy.wholebody_withdrawal_certified = True
    policy.withdrawal_strategy = "whole_body"
    policy.carrier_positions.clear()
    policy.held_positions = {"grip": observed.positions["grip"]}
    policy._release_search_positions = observed.positions
    policy.hold = robot.pose(policy.pull.frame).copy()

    def routes(*args):
        target = robot.pose(policy.push.frame).copy()
        target.translation -= target.rotation @ np.array([.005, 0., 0.])
        return ((target,),)

    monkeypatch.setattr(policy, "_clear_entry_routes", routes)
    yield policy, observed
    backend.close()


def plan_entry(policy, observed):
    return policy._plan_entry(
        observed, observed.obstacles[0], np.array([0., 0., 1.]),
        observed.hinge_pose, observed.hinge_axis, 1., policy.hold,
        policy._without_grasp(observed.obstacles),
    )


@pytest.mark.parametrize("excess", [0., .0000009494517348, 31*np.finfo(np.float32).eps])
def test_existing_roundoff_projection_uses_legal_ik_start_after_raw_recovery(
    entry_policy, monkeypatch, excess,
):
    policy, observed = entry_policy
    robot = policy.robot
    raw = {**observed.positions, "carrier_yaw": .0001+excess}
    unchanged = raw.copy()
    policy._release_search_positions = raw
    hold = policy.hold.homogeneous.copy()
    waiting = policy.waiting_world.homogeneous.copy()
    measured_poses = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    starts = []
    validate = policy.planner.validate_segment

    def check(start, end, obstacles, held, **kwargs):
        starts.append((robot.positions(start), robot.positions(end), dict(held), kwargs))
        return validate(start, end, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    assert plan_entry(policy, observed)
    assert starts[0][0] == raw and starts[0][1] == observed.positions
    assert starts[0][2] == {"grip": observed.positions["grip"]}
    assert starts[0][3] == {"measured_start": True}
    assert policy.planner.planning_runs > 0
    assert robot.positions(policy.entry_transfer_path.configurations[0]) == observed.positions
    assert raw == unchanged and not policy.carrier_positions
    np.testing.assert_array_equal(policy.hold.homogeneous, hold)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    for expected, actual in zip(measured_poses, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected)


@pytest.mark.parametrize("kind, expected", [
    ("large", "start_model_roundoff_exceeded:carrier_yaw"),
    ("raw_model", "start_model_joint_limit:carrier_yaw"),
    ("other_seed", "start_model_projection_mismatch:carrier_x"),
])
def test_entry_never_expands_the_active_projection_or_changes_its_seed(entry_policy, kind, expected):
    policy, observed = entry_policy
    raw = {**observed.positions, "carrier_yaw": .0001+33*np.finfo(np.float32).eps}
    if kind == "raw_model":
        observed = replace(observed, positions=raw)
    elif kind == "other_seed":
        raw = {**observed.positions, "carrier_x": observed.positions["carrier_x"]+.000001}
    policy._release_search_positions = raw
    prior = policy.entry_transfer_path
    assert not plan_entry(policy, observed)
    assert policy.plan_status == "cartesian_entry_start_recovery_"+expected
    assert not policy.inside_path_clear and policy.entry_transfer_path is prior
    assert policy.planner.planning_runs == 0


@pytest.mark.parametrize("frame", ["pull", "waiting"])
def test_recovery_preserves_both_original_world_holds(entry_policy, frame):
    policy, observed = entry_policy
    raw = {**observed.positions, "carrier_yaw": .0001009494517348}
    policy._release_search_positions = raw
    target = policy.hold if frame == "pull" else policy.waiting_world
    target.translation[0] += .0021
    name = policy.pull.frame if frame == "pull" else policy.push.frame
    original = target.homogeneous.copy()
    assert not plan_entry(policy, observed)
    assert policy.plan_status == "cartesian_entry_start_recovery_steady_frame_pose:"+name
    assert policy.planner.planning_runs == 0
    np.testing.assert_array_equal(target.homogeneous, original)


def test_raw_aperture_margin_failure_is_not_hidden_by_safe_legal_start(entry_policy):
    policy, observed = entry_policy
    robot = policy.robot
    observed = replace(observed, positions={**observed.positions, "grip": .04})
    policy.held_positions = {"grip": .04}
    raw = {**observed.positions, "grip": .040003}
    policy._release_search_positions = raw
    robot.update(robot.configuration(raw))
    rim_pose = robot.pose("finger").copy()
    rim_pose.translation += rim_pose.rotation @ np.array([0., .005999, 0.])
    rim = Obstacle("raw-only-entry-margin", coal.Sphere(.001), rim_pose)
    observed = replace(observed, obstacles=(*observed.obstacles, rim))
    legal = robot.configuration(observed.positions)
    assert policy._entry_start_recovery(observed, legal, legal, policy.hold,
                                        observed.hinge_pose, observed.hinge_axis, observed.obstacles) is None
    assert not plan_entry(policy, observed)
    assert policy.plan_status == "cartesian_entry_start_recovery_strict_tool_scene_clearance:finger:"+rim.name
    assert policy.planner.planning_runs == 0
    assert raw["grip"] == .040003 and observed.positions["grip"] == .04


def test_raw_start_scene_penetration_rejects_before_legal_ik(entry_policy):
    policy, observed = entry_policy
    robot = policy.robot
    raw = {**observed.positions, "carrier_yaw": .0001009494517348}
    policy._release_search_positions = raw
    raw_q, legal = robot.configuration(raw), robot.configuration(observed.positions)
    robot.update(legal)
    legal_pose = robot.pose(policy.pull.frame).copy()
    robot.update(raw_q)
    raw_pose = robot.pose(policy.pull.frame).copy()
    direction = raw_pose.translation-legal_pose.translation
    direction /= np.linalg.norm(direction)
    raw_pose.translation += direction*(.004-1e-8)
    rim = Obstacle("raw-start-only-penetration", coal.Sphere(.001), raw_pose)
    obstacles = (*observed.obstacles, rim)
    assert policy.planner.validate_segment(legal, legal, obstacles, {}) is None
    assert policy.planner.validate_segment(raw_q, legal, obstacles, {}, measured_start=True) == "scene_collision"
    assert not plan_entry(policy, replace(observed, obstacles=obstacles))
    assert policy.plan_status == "cartesian_entry_start_recovery_scene_collision"
    assert policy.planner.planning_runs == 0


def test_recovery_keeps_complete_future_door_sweep(entry_policy):
    policy, observed = entry_policy
    robot = policy.robot
    raw = {**observed.positions, "carrier_yaw": .0001009494517348}
    policy._release_search_positions = raw
    robot.update(robot.configuration(observed.positions))
    future_contact = robot.pose(policy.pull.frame).copy()
    rotation = pin.exp3(-observed.hinge_axis*.4)
    inverse_swing = pin.SE3(rotation, observed.hinge_pose.translation-rotation@observed.hinge_pose.translation)
    part = Obstacle("future-entry-start-part", coal.Sphere(.003), inverse_swing*future_contact)
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, part.name)
    observed = replace(observed, obstacles=(*observed.obstacles, part))
    assert not plan_entry(policy, observed)
    assert policy.plan_status == "cartesian_entry_start_recovery_parked_tool_recovery_uncertified"
    assert policy.planner.planning_runs == 0 and not policy.inside_path_clear


def test_legal_inactive_endpoint_and_original_parked_anchor_are_retained(entry_policy, monkeypatch):
    policy, observed = entry_policy
    robot = policy.robot
    observed = replace(observed, positions={**observed.positions, "grip": .04})
    policy.held_positions = {"grip": .04}
    policy._release_search_positions = {**observed.positions, "grip": .040003,
                                         "carrier_yaw": .0001009494517348}
    policy.hold.translation -= policy.hold.rotation @ np.array([.00025, 0., 0.])
    anchor = policy.hold.homogeneous.copy()
    requests = []
    cartesian = policy._cartesian_plan

    def check(q, goals, obstacles, held, steady, **kwargs):
        requests.append((robot.positions(q), goals, held, steady))
        return cartesian(q, goals, obstacles, held, steady, **kwargs)

    monkeypatch.setattr(policy, "_cartesian_plan", check)
    assert plan_entry(policy, observed)
    assert requests[0][0] == observed.positions and requests[0][2] == {"grip": .04}
    for _, goals, _, steady in requests:
        np.testing.assert_array_equal(steady[policy.pull.frame].homogeneous, anchor)
        for goal in goals:
            np.testing.assert_array_equal(goal[policy.pull.frame].homogeneous, anchor)
    assert all(robot.positions(q)["grip"] == .04 for q in policy.entry_transfer_path.configurations)
    np.testing.assert_array_equal(policy.hold.homogeneous, anchor)
    assert policy._release_search_positions["grip"] == .040003


def test_existing_authored_lock_remains_held_during_recovery_and_legal_entry(entry_policy, monkeypatch):
    policy, observed = entry_policy
    policy.config = replace(policy.config, held_joints=("carrier_yaw",))
    policy.held_positions["carrier_yaw"] = observed.positions["carrier_yaw"]
    policy._release_search_positions = {**observed.positions, "carrier_yaw": .0001009494517348}
    holds = []
    validate = policy.planner.validate_segment

    def check(start, end, obstacles, held, **kwargs):
        holds.append(dict(held))
        return validate(start, end, obstacles, held, **kwargs)

    monkeypatch.setattr(policy.planner, "validate_segment", check)
    assert plan_entry(policy, observed)
    assert holds and all(held == {"grip": .012, "carrier_yaw": .0001} for held in holds)
    assert all(policy.robot.positions(q)["carrier_yaw"] == .0001
               for q in policy.entry_transfer_path.configurations)


def test_in_limit_held_coordinate_is_not_replaced_by_an_alternate_legal_seed(entry_policy):
    policy, observed = entry_policy
    policy._release_search_positions = {**observed.positions, "grip": observed.positions["grip"]+.000001}
    assert not plan_entry(policy, observed)
    assert policy.plan_status == "cartesian_entry_start_recovery_start_model_projection_mismatch:grip"
    assert policy.planner.planning_runs == 0


@pytest.mark.parametrize("entry_policy", ["self_neighbor"], indirect=True)
def test_strict_raw_self_margin_is_checked_before_safe_legal_entry(entry_policy):
    policy, observed = entry_policy
    robot = policy.robot
    observed = replace(observed, positions={**observed.positions, "grip": .04})
    policy.held_positions = {"grip": .04}
    policy._release_search_positions = {**observed.positions, "grip": .040003}
    legal = robot.configuration(observed.positions)
    assert policy._entry_start_recovery(observed, legal, legal, policy.hold,
                                        observed.hinge_pose, observed.hinge_axis, observed.obstacles) is None
    assert not plan_entry(policy, observed)
    assert policy.plan_status == "cartesian_entry_start_recovery_strict_tool_self_clearance:finger:wrist_neighbor"
    assert policy.planner.planning_runs == 0


def test_recovery_sample_budget_failure_never_reaches_ik(entry_policy):
    policy, observed = entry_policy
    policy._release_search_positions = {**observed.positions, "carrier_yaw": .0001009494517348}
    policy.planner.max_collision_samples = 1
    assert not plan_entry(policy, observed)
    assert policy.plan_status == "cartesian_entry_start_recovery_collision_sample_budget"
    assert policy.planner.planning_runs == 0 and not policy.inside_path_clear
