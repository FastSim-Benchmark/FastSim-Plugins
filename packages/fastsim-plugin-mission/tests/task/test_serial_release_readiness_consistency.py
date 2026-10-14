"""C0 transfer readiness and C2 extra-opening completion share one reserve."""

import xml.etree.ElementTree as ET
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_release_drive_reserve as reserve
from tests.task.test_serial_carrier_command_safety import controller as _controller
from tests.task.test_serial_prepared_command import history

from fastsim_plugin_mission.task.motions.cartesian_frame_plan import validate_cartesian_path
from fastsim_plugin_mission.task.motions.release_opening import ReleaseOpening

np = reserve.np
pin = reserve.pin
coal = reserve.coal
Obstacle = reserve.Obstacle
scene = reserve.scene
release_scene = reserve.release_scene
serial_scene = reserve.serial_scene
shared_carrier_scene = reserve.shared_carrier_scene
controller = _controller


@pytest.fixture
def physical_ready(controller):
    execution, policy, observed, _, _, _ = controller

    def configure(gap, *, extra_raw_retreat=0.):
        robot = execution.robot
        observed_partial = replace(observed, timestamp=execution.config.dt,
                                   positions={**observed.positions, "right_x": -.2, "grip": .012})
        robot.update(robot.configuration(observed_partial.positions))
        pose = robot.pose("finger").copy()
        pose.translation += pose.rotation@np.array([.0085, 0., 0.])
        observed_partial = replace(observed_partial, obstacles=(observed_partial.obstacles[0],
                                   replace(observed_partial.obstacles[1], pose=pose)))
        actual = reserve.configure_gap(policy, observed_partial, gap)
        if extra_raw_retreat:
            actual = replace(actual, positions={**actual.positions,
                             "right_x": actual.positions["right_x"]-extra_raw_retreat})
            policy._release_search_positions = dict(actual.positions)
        required = execution.config.safe_distance+execution.config.alignment_tolerance_m
        if gap == required:
            for _ in range(8):
                if reserve.issued_handle_gap(policy, actual) >= required:
                    break
                policy._issued_positions["right_x"] = float(np.nextafter(policy._issued_positions["right_x"], -np.inf))
            assert required <= reserve.issued_handle_gap(policy, actual) <= required+1e-14
        robot.update(robot.configuration(actual.positions))
        policy.phase = "release"
        policy.primary_cleared = False
        policy.release_unloading = policy.release_clearance_opening = True
        policy.door_stationary = policy.door_quiet = True
        policy.reference_world = actual.world_from_model.copy()
        policy.waiting_world = actual.world_from_model*robot.pose(policy.push.frame)
        policy.certified_angle = policy.stationary_angle = actual.measured_angle
        policy._release_unload_goal_world = actual.world_from_model*robot.pose(policy.pull.frame)
        policy._release_unload_progress_time = actual.timestamp
        policy.release.start(actual)
        execution.command_q = robot.configuration(policy._issued_positions)
        catalog = SimpleNamespace(
            links=tuple(SimpleNamespace(link_id=name, authored_name=name, entity_id="robot")
                        for name in policy.pull.contact_frames),
            articulations=(SimpleNamespace(entity_id="robot", joints=tuple(
                SimpleNamespace(joint_id=item.get("name"), authored_name=item.get("name"))
                for item in ET.parse(robot.urdf).getroot().findall("joint"))),),
            point_closures=(),
        )
        opening = ReleaseOpening(execution.config, robot, policy.pull, policy.motion.contact.geometry, catalog, ())
        execution._release_opening = opening
        return execution, policy, actual, catalog, opening

    return configure


@pytest.mark.parametrize("gap", [.0021, .003, .003999])
def test_strictly_clear_but_not_ready_drive_continues_real_c2_opening(physical_ready, gap):
    execution, policy, actual, catalog, opening = physical_ready(gap)
    robot = execution.robot
    raw, issued = robot.configuration(actual.positions), execution.command_q.copy()
    # This successful 2 mm path was the old C2 stopping condition. C0 already
    # requires 4 mm; passing the old condition must not prematurely stop C2.
    assert validate_cartesian_path(policy.planner, (raw, issued), policy._without_grasp(actual.obstacles), {},
                                   steady_targets={}, strict_tool_frames=policy._strict_tool_frames()) is None
    assert not policy._release_references_clear(actual, actual.obstacles)
    assert not policy._issued_release_handle_ready(issued, actual.obstacles)
    result = execution.admit_physical_release(actual, catalog, {"grip": actual.positions["grip"]+.0005}, .05)
    assert result == {"grip": pytest.approx(actual.positions["grip"]+.000125)}
    assert opening.status == "admitted_model_path" and opening.sample_count == 17
    assert execution.diagnostics["release_opening_status"] == "admitted_model_path"
    assert not policy.primary_cleared and not policy.release_path_clear and policy.release_unloading


def admit_without_history_changes(case):
    execution, policy, actual, catalog, _ = case
    before = history(policy)
    command = execution.command_q.copy()
    issued = dict(policy._issued_positions)
    measured = dict(actual.positions)
    held, carrier = dict(execution._held_positions), dict(policy.carrier_positions)
    waiting, goal = policy.waiting_world.homogeneous.copy(), policy._release_unload_goal_world.homogeneous.copy()
    execution.robot.update(execution.robot.configuration(actual.positions))
    poses = tuple(pose.homogeneous.copy() for pose in execution.robot.data.oMi)
    result = execution.admit_physical_release(actual, catalog, {"grip": actual.positions["grip"]+.0005}, .05)
    assert history(policy) == before and policy._issued_positions == issued and actual.positions == measured
    assert execution._held_positions == held and policy.carrier_positions == carrier
    np.testing.assert_array_equal(execution.command_q, command)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    np.testing.assert_array_equal(policy._release_unload_goal_world.homogeneous, goal)
    for expected, pose in zip(poses, execution.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)
    return result


@pytest.mark.parametrize("gap", [.004, .0041, .007])
def test_four_mm_ready_drive_stops_c2_before_another_projected_opening(physical_ready, monkeypatch, gap):
    case = physical_ready(gap)
    execution, policy, actual, _, opening = case
    assert policy._release_references_clear(actual, actual.obstacles)
    assert policy._issued_release_handle_ready(execution.command_q, actual.obstacles)
    monkeypatch.setattr(opening, "admit", lambda *args, **kwargs: pytest.fail("Ready drive must not request opening"))
    assert admit_without_history_changes(case) == {"grip": actual.positions["grip"]}
    assert execution.diagnostics["release_opening_status"] == "drive_already_clear"
    assert policy.release_unloading and not policy.primary_cleared


def test_c0_and_c2_query_the_same_complete_issued_geometry_without_changing_history(physical_ready, monkeypatch):
    case = physical_ready(.003)
    _, policy, actual, _, _ = case
    calls = []
    ready = policy._issued_release_handle_ready

    def observe(q, obstacles):
        calls.append((q.copy(), tuple(obstacles)))
        return ready(q, obstacles)

    monkeypatch.setattr(policy, "_issued_release_handle_ready", observe)
    assert not policy._release_references_clear(actual, actual.obstacles)
    assert admit_without_history_changes(case) == {"grip": pytest.approx(actual.positions["grip"]+.000125)}
    assert len(calls) == 2
    np.testing.assert_array_equal(calls[0][0], calls[1][0])
    assert calls[0][1] == calls[1][1] == actual.obstacles


@pytest.mark.parametrize("old_gap,fresh_gap", [(.003, .005), (.005, .003)])
def test_c2_uses_its_fresh_issued_command_instead_of_the_previous_policy_map(physical_ready, old_gap, fresh_gap):
    case = physical_ready(old_gap)
    execution, policy, actual, _, opening = case
    previous_map = dict(policy._issued_positions)
    fresh_issued = {**previous_map, "right_x": previous_map["right_x"]+old_gap-fresh_gap}
    execution.command_q = execution.robot.configuration(fresh_issued)
    assert policy._release_references_clear(actual, actual.obstacles) is (old_gap >= .004)
    result = admit_without_history_changes(case)
    expected = actual.positions["grip"] if fresh_gap >= .004 else actual.positions["grip"]+.000125
    assert result == {"grip": pytest.approx(expected)}
    assert policy._issued_positions == previous_map
    assert execution.diagnostics["release_opening_status"] == (
        "drive_already_clear" if fresh_gap >= .004 else "admitted_model_path")
    assert opening.sample_count == (0 if fresh_gap >= .004 else 17)


def test_raw_two_mm_clearance_failure_cannot_be_overruled_by_endpoint_readiness(physical_ready):
    execution, policy, actual, catalog, opening = physical_ready(.005)
    execution.robot.update(execution.robot.configuration(actual.positions))
    pose = execution.robot.pose("finger").copy()
    pose.translation -= pose.rotation@np.array([.005999, 0., 0.])
    rim = Obstacle("raw_margin_rim", coal.Sphere(.001), pose)
    actual = replace(actual, obstacles=(*actual.obstacles, rim))
    assert policy._issued_release_handle_ready(execution.command_q, actual.obstacles)
    with pytest.raises(RuntimeError, match="measured clearance invalidated"):
        policy._release_references_clear(actual, actual.obstacles)
    assert admit_without_history_changes((execution, policy, actual, catalog, opening)) == {
        "grip": actual.positions["grip"]}
    assert opening.sample_count == 0 and execution.diagnostics["release_opening_status"] == "raw_clearance_lost"


def test_clear_endpoints_do_not_bypass_a_failed_full_drive_path(physical_ready):
    execution, policy, actual, catalog, opening = physical_ready(.005, extra_raw_retreat=.012)
    robot = execution.robot
    raw, issued = robot.configuration(actual.positions), execution.command_q.copy()
    robot.update(pin.interpolate(robot.model, raw, issued, .5))
    rim = Obstacle("middle_drive_rim", coal.Sphere(.001), robot.pose("finger").copy())
    actual = replace(actual, obstacles=(*actual.obstacles, rim))
    clean = policy._without_grasp(actual.obstacles)
    for endpoint in (raw, issued):
        assert validate_cartesian_path(policy.planner, (endpoint,), clean, {}, steady_targets={},
                                       strict_tool_frames=policy._strict_tool_frames()) is None
    assert policy._issued_release_handle_ready(issued, actual.obstacles)
    with pytest.raises(RuntimeError, match="issued reference invalidated"):
        policy._release_references_clear(actual, actual.obstacles)
    assert admit_without_history_changes((execution, policy, actual, catalog, opening)) == {
        "grip": actual.positions["grip"]}
    assert opening.sample_count == 0 and execution.diagnostics["release_opening_status"] == "drive_reference_invalid"


@pytest.mark.parametrize("count", [0, 2])
def test_shared_readiness_requires_one_handle_without_mutating_fk_on_rejection(physical_ready, count):
    execution, policy, actual, _, _ = physical_ready(.005)
    handle = actual.obstacles[1]
    obstacles = (actual.obstacles[0], *([handle]*count))
    before = tuple(pose.homogeneous.copy() for pose in execution.robot.data.oMi)
    with pytest.raises(ValueError, match="exactly one captured handle"):
        policy._issued_release_handle_ready(execution.command_q, obstacles)
    for expected, pose in zip(before, execution.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)


@pytest.mark.parametrize("gap", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_readiness_distance_is_fatal_and_does_not_write_shared_fk(physical_ready, monkeypatch, gap):
    import fastsim_wholebody_qp.model as model

    execution, policy, actual, _, _ = physical_ready(.005)
    before = tuple(pose.homogeneous.copy() for pose in execution.robot.data.oMi)
    # Isolate a failed distance-provider result at the Mission helper boundary.
    monkeypatch.setattr(model, "distance", lambda *args: (gap, None, None))
    with pytest.raises(RuntimeError, match="readiness distance is not finite"):
        policy._issued_release_handle_ready(execution.command_q, actual.obstacles)
    for expected, pose in zip(before, execution.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)
