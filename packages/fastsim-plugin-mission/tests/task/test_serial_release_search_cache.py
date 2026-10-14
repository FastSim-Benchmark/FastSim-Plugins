"""A cached numerical refusal cannot replace fresh release geometry admission."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from tests.task import test_serial_exit_safety as fixtures

from fastsim_plugin_mission.task.motions import door_entry_routes, door_exit_routes
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
coal = pytest.importorskip("coal")
wholebody = pytest.importorskip("fastsim_wholebody_qp")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene


@pytest.fixture
def search_case(serial_scene, tmp_path):
    backend, motion, observed = serial_scene
    path = tmp_path / "release-cache-passive.urdf"
    path.write_text(Path(backend.config.urdf_path).read_text().replace("</robot>", """
      <link name="passive_finger"><collision><origin xyz="0 .01 0"/>
        <geometry><sphere radius=".001"/></geometry></collision></link>
      <joint name="passive_axis" type="revolute"><parent link="finger"/><child link="passive_finger"/>
        <origin xyz="0 0 .04"/><axis xyz="1 0 0"/>
        <limit lower="-.1" upper=".1" effort="0" velocity="1"/></joint>
      </robot>"""))
    config = replace(backend.config, urdf_path=str(path))
    robot = wholebody.RobotModel(path, tool_frames=(motion.ee, motion.secondary_frame))
    policy = SerialDoorHandoff(config, motion, robot)
    direction = 1 if motion.door.target_angle_rad > observed.measured_angle else -1
    observed = replace(observed, positions={**observed.positions, "right_x": direction*.05,
                                           "grip": .01, "passive_axis": 0.},
                       obstacles=policy._without_grasp(observed.obstacles))
    far = wholebody.Obstacle("far-static", coal.Sphere(.005), pin.SE3(np.eye(3), np.array([3., 3., 3.])))
    observed = replace(observed, obstacles=(*observed.obstacles, far))
    robot.update(robot.configuration(observed.positions))
    policy.phase = "release"
    policy.started = policy.stage_started = policy.last_progress = 0.
    policy.last_time = 0.
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    # This real current pose is inside the future handle arc. A zero retained
    # displacement must fail parking and reach the finite alternative search.
    policy.withdrawal = np.zeros(3)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    policy.stationary_since = -.3
    policy.release.start(observed)
    calls, resets, succeeds = [], [], [False]

    def plan(q, targets, obstacles, held):
        policy.planner.planning_runs += 1
        calls.append((q.copy(), targets, obstacles, dict(held)))
        return SimpleNamespace(success=succeeds[0], status="succeeded" if succeeds[0] else "no_progress")

    policy.planner = SimpleNamespace(plan=plan, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kw: resets.append(kw["posture"].copy())))
    return SimpleNamespace(policy=policy, observed=observed, calls=calls, resets=resets, succeeds=succeeds)


def search(case, observed=None):
    policy = case.policy
    observed = case.observed if observed is None else observed
    policy.robot.update(policy.robot.configuration(observed.positions))
    root = observed.world_from_model
    panel, = [item for item in observed.obstacles if item.name == policy.motion.handoff.push_geometry]
    return policy._release_exit(observed, panel, root.inverse()*observed.hinge_pose,
                                root.rotation.T@observed.hinge_axis, policy.robot.pose(policy.pull.frame),
                                root.inverse()*policy.waiting_world, observed.obstacles)


def populate(case):
    assert search(case) is None
    assert 0 < len(case.calls) <= 4 and case.policy._release_exit_failure is not None
    return len(case.calls)


def test_cache_baseline_does_not_follow_same_or_accumulated_subquarter_joint_changes(search_case):
    case = search_case
    original = dict(case.observed.positions)
    baseline = populate(case)
    cached = case.policy._release_exit_failure
    quarter = case.policy.config.alignment_tolerance_m*.25
    for index, fraction in enumerate((0., .4, .8), 1):
        changed = replace(case.observed, timestamp=index*.02,
                          positions={**original, "grip": original["grip"]+quarter*fraction})
        assert search(case, changed) is None
        assert len(case.calls) == case.policy.planner.planning_runs == baseline
        assert case.policy._release_exit_failure is cached and len(case.resets) == 1
    changed = replace(case.observed, positions={**original, "grip": original["grip"]+quarter*1.2})
    assert search(case, changed) is None
    assert baseline < len(case.calls) <= baseline+4
    assert case.observed.positions == original


@pytest.mark.parametrize("joint", ["passive_axis", "left_x", "right_x"])
def test_passive_or_other_arm_material_motion_invalidates_a_failed_search(search_case, joint):
    case = search_case
    baseline = populate(case)
    model_joint = case.policy.robot.model.joints[case.policy.robot.model.getJointId(joint)]
    tolerance = (case.policy.config.alignment_tolerance_m if model_joint.shortname().startswith("JointModelP")
                 else case.policy.config.alignment_tolerance_rad)
    changed = replace(case.observed, positions={**case.observed.positions,
                                               joint: case.observed.positions[joint]+tolerance*.3})
    assert search(case, changed) is None
    assert baseline < len(case.calls) <= baseline+4


def test_captured_position_mapping_is_snapshotted_without_mutation_or_aliasing(search_case):
    case = search_case
    original = dict(case.observed.positions)
    baseline = populate(case)
    assert case.observed.positions == original
    # Mutate only this test-owned input after admission to check that a saved
    # rejection did not alias its caller's mutable mapping.
    case.observed.positions["grip"] += case.policy.config.alignment_tolerance_m*.3
    assert search(case) is None and len(case.calls) > baseline


def test_raw_passive_coordinates_invalidate_even_with_unchanged_numeric_model(search_case):
    case = search_case
    baseline = populate(case)
    policy = case.policy
    raw = {**case.observed.positions, "passive_axis": policy.config.alignment_tolerance_rad*.3}
    fresh = replace(case.observed, timestamp=.02)
    policy.robot.update(policy.robot.configuration(fresh.positions))
    policy.update(fresh, fresh.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                  fresh.hinge_axis, fresh.hinge_pose, .01, measured_positions=raw)
    assert len(case.calls) > baseline and fresh.positions["passive_axis"] == 0.
    count = len(case.calls)
    newer = replace(fresh, timestamp=.04)
    policy.robot.update(policy.robot.configuration(newer.positions))
    policy.update(newer, newer.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                  newer.hinge_axis, newer.hinge_pose, .01, measured_positions=raw)
    assert len(case.calls) == policy.planner.planning_runs == count
    assert not policy._previous_capture_planned and not policy._release_planning_capture
    policy.note_planning_capture_held(newer.timestamp)
    assert policy._pending_held_release_plan is None


@pytest.mark.parametrize("change", ["translation", "rotation", "shape", "allowed", "linear", "angular",
                                    "inventory", "order"])
def test_changed_obstacle_admission_inputs_renew_the_numerical_search(search_case, change):
    case = search_case
    baseline = populate(case)
    item = case.observed.obstacles[-1]
    window = max(.2, 2*case.policy.config.dt)
    if change in {"translation", "rotation"}:
        pose = item.pose.copy()
        if change == "translation":
            pose.translation += np.array([case.policy.config.alignment_tolerance_m*.3, 0., 0.])
        else:
            pose.rotation = pose.rotation@pin.exp3(np.array([case.policy.config.alignment_tolerance_rad*.3, 0., 0.]))
        item = replace(item, pose=pose)
    elif change == "shape":
        item = replace(item, shape=coal.Sphere(.005))
    elif change == "allowed":
        item = replace(item, allowed_frames=frozenset({case.policy.pull.frame}))
    elif change == "linear":
        item = replace(item, linear_velocity=np.array([case.policy.config.alignment_tolerance_m*.3/window, 0., 0.]))
    elif change == "angular":
        item = replace(item, angular_velocity=np.array([case.policy.config.alignment_tolerance_rad*.3/window, 0., 0.]))
    obstacles = (*case.observed.obstacles[:-1], item)
    if change == "inventory":
        obstacles = obstacles[:-1]
    elif change == "order":
        obstacles = obstacles[::-1]
    assert search(case, replace(case.observed, obstacles=obstacles)) is None
    assert baseline < len(case.calls) <= baseline+4


def test_subquarter_obstacle_changes_accumulate_from_the_failed_snapshot(search_case):
    case = search_case
    baseline = populate(case)
    item = case.observed.obstacles[-1]
    for fraction in (.4, .8, 1.2):
        pose = item.pose.copy()
        pose.translation += np.array([case.policy.config.alignment_tolerance_m*.25*fraction, 0., 0.])
        obstacles = (*case.observed.obstacles[:-1], replace(item, pose=pose))
        assert search(case, replace(case.observed, obstacles=obstacles)) is None
        assert (len(case.calls) == baseline) is (fraction < 1.)


@pytest.mark.parametrize("change", ["world_translation", "world_rotation", "waiting", "withdrawal", "angle"])
def test_changed_frame_or_retained_goal_invalidates_numerical_failure(search_case, change):
    case = search_case
    baseline = populate(case)
    policy, observed = case.policy, case.observed
    if change.startswith("world"):
        root = observed.world_from_model.copy()
        if change == "world_translation":
            root.translation += np.array([policy.config.alignment_tolerance_m*.3, 0., 0.])
        else:
            root.rotation = root.rotation@pin.exp3(np.array([0., policy.config.alignment_tolerance_rad*.3, 0.]))
        observed = replace(observed, world_from_model=root)
    elif change == "waiting":
        policy.waiting_world.translation += np.array([policy.config.alignment_tolerance_m*.3, 0., 0.])
    elif change == "withdrawal":
        policy.withdrawal += np.array([policy.config.alignment_tolerance_m*.3, 0., 0.])
    else:
        observed = replace(observed, measured_angle=observed.measured_angle+policy.config.alignment_tolerance_rad*.3)
    assert search(case, observed) is None
    assert baseline < len(case.calls) <= baseline+4


def test_retained_corridor_is_rechecked_before_cache_and_a_fresh_clear_route_is_accepted(search_case, monkeypatch):
    case = search_case
    policy, observed = case.policy, case.observed
    policy.robot.update(policy.robot.configuration(observed.positions))
    panel, = [item for item in observed.obstacles if item.name == policy.motion.handoff.push_geometry]
    routes = policy._exit_routes(observed, panel, observed.hinge_pose, observed.hinge_axis, observed.obstacles)
    retained = next(route for route in routes if door_entry_routes.route_clear(
        policy.robot, policy.pull.frame, policy.pull_body_geometry, route, observed.obstacles,
        policy.config.safe_distance))
    endpoint = retained[-1].copy()
    direction = endpoint.translation-policy.robot.pose(policy.pull.frame).translation
    endpoint.translation += direction/np.linalg.norm(direction)*.1
    policy.withdrawal = endpoint.translation-policy.robot.pose(policy.pull.frame).translation
    blocker = wholebody.Obstacle("retained-corridor-blocker", coal.Sphere(.005), endpoint)
    case.observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    baseline = populate(case)
    geometric_calls = []
    park, clear = door_exit_routes.parked_tool_clear, door_entry_routes.route_clear

    def checked_park(*args, **kwargs):
        geometric_calls.append("park")
        return park(*args, **kwargs)

    def checked_corridor(*args, **kwargs):
        geometric_calls.append("corridor")
        return clear(*args, **kwargs)

    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", checked_park)
    monkeypatch.setattr(door_entry_routes, "route_clear", checked_corridor)
    assert search(case) is None
    assert geometric_calls == ["park", "corridor"] and len(case.calls) == baseline
    moved = blocker.pose.copy()
    moved.translation += np.array([3., 3., 3.])
    fresh = replace(case.observed, obstacles=(*case.observed.obstacles[:-1], replace(blocker, pose=moved)))
    monkeypatch.setattr(policy, "_same_failed_release_search",
                        lambda *args: pytest.fail("Fresh retained geometry must be checked before the cache"))
    result = search(case, fresh)
    assert result is not None and len(case.calls) == baseline
    assert geometric_calls == ["park", "corridor", "park", "corridor"]
    assert policy._release_exit_failure is None


def test_fresh_numerical_success_clears_a_previous_failure_cache(search_case):
    case = search_case
    baseline = populate(case)
    case.succeeds[0] = True
    grip = case.observed.positions["grip"]+case.policy.config.alignment_tolerance_m*.3
    changed = replace(case.observed, positions={**case.observed.positions,
                                               "grip": grip})
    assert search(case, changed) is not None
    assert len(case.calls) == baseline+1 and case.policy._release_exit_failure is None


def test_beginning_a_new_release_clears_the_previous_numerical_failure(search_case, monkeypatch):
    case = search_case
    baseline = populate(case)
    policy = case.policy
    policy.phase = "settle"
    seen = []

    def observe_new_release(*args, **kwargs):
        seen.append(policy._release_exit_failure)
        return None

    monkeypatch.setattr(policy, "_release_exit", observe_new_release)
    fresh = replace(case.observed, timestamp=.3)
    policy.robot.update(policy.robot.configuration(fresh.positions))
    policy.update(fresh, fresh.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                  fresh.hinge_axis, fresh.hinge_pose, .01)
    assert policy.phase == "release" and seen == [None]
    assert policy._release_exit_failure is None and len(case.calls) == baseline
