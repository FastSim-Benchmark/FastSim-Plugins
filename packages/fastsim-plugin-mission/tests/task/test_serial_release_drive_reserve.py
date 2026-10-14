"""A cleared issued handle reference needs the original alignment reserve."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_unloading as fixtures

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
Obstacle = fixtures.Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
body_policy = fixtures.body_policy
unloading_case = fixtures.unloading_case


def issued_handle_gap(policy, observed):
    from fastsim_wholebody_qp.model import distance

    handle, = [item for item in observed.obstacles if item.name == policy.motion.contact.geometry]
    original = policy.robot.configuration(observed.positions)
    try:
        policy.robot.update(policy.robot.configuration(policy._issued_positions))
        return min(float(distance(item.geometry, policy.robot.data.oMi[item.parentJoint]*item.placement,
                                  handle.shape, handle.pose)[0]) for item in policy.pull_body_geometry)
    finally:
        policy.robot.update(original)


def test_strictly_clear_issued_reference_without_alignment_reserve_is_not_drive_ready(unloading_case):
    policy, observed = unloading_case
    policy._release_search_positions = observed.positions
    policy._issued_positions = dict(observed.positions)
    gap = issued_handle_gap(policy, observed)
    assert policy.config.safe_distance < gap < policy.config.safe_distance+policy.config.alignment_tolerance_m
    assert not policy._release_references_clear(observed, observed.obstacles)


def configure_gap(policy, observed, gap):
    policy._issued_positions = dict(observed.positions)
    initial = issued_handle_gap(policy, observed)
    issued = {**observed.positions, "right_x": observed.positions["right_x"]+initial-gap}
    raw = {**observed.positions, "right_x": observed.positions["right_x"]-.008}
    observed = replace(observed, positions=raw)
    policy._release_search_positions = dict(raw)
    policy._issued_positions = issued
    policy.robot.update(policy.robot.configuration(raw))
    return observed


def call_without_history_changes(policy, observed, *, expected=None, error=None):
    raw, issued = dict(policy._release_search_positions), dict(policy._issued_positions)
    carrier, waiting = dict(policy.carrier_positions), policy.waiting_world.homogeneous.copy()
    release_clock, unload_clock = policy.release.progress_time, policy._release_unload_progress_time
    phase, ready = policy.phase, policy.release_drive_ready
    policy.robot.update(policy.robot.configuration(observed.positions))
    fk = tuple(pose.homogeneous.copy() for pose in policy.robot.data.oMi)
    if error is None:
        assert policy._release_references_clear(observed, observed.obstacles) is expected
    else:
        with pytest.raises(RuntimeError, match=error):
            policy._release_references_clear(observed, observed.obstacles)
    assert policy._release_search_positions == raw and policy._issued_positions == issued
    assert policy.carrier_positions == carrier and policy.phase == phase and policy.release_drive_ready == ready
    assert policy.release.progress_time == release_clock and policy._release_unload_progress_time == unload_clock
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    for before, after in zip(fk, policy.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(before, after.homogeneous)


@pytest.mark.parametrize("gap", [.0021, .003, .003999])
def test_two_to_four_mm_issued_gaps_keep_release_pending_with_clear_raw_geometry(unloading_case, gap):
    policy, observed = unloading_case
    observed = configure_gap(policy, observed, gap)
    assert issued_handle_gap(policy, observed) == pytest.approx(gap, abs=1e-14)
    issued = policy._issued_positions
    policy._issued_positions = observed.positions
    assert issued_handle_gap(policy, observed) > .01
    policy._issued_positions = issued
    call_without_history_changes(policy, observed, expected=False)


@pytest.mark.parametrize("gap", [.004, .0041, .007])
def test_original_alignment_reserve_boundary_and_larger_gap_are_ready(unloading_case, gap):
    policy, observed = unloading_case
    policy.withdrawal_strategy = "carrier_held"
    observed = configure_gap(policy, observed, gap)
    required = policy.config.safe_distance+policy.config.alignment_tolerance_m
    if gap == required:
        # Select the closest representable configuration on the clear side of
        # the exact reserve. The production comparison receives no tolerance.
        for _ in range(8):
            if issued_handle_gap(policy, observed) >= required:
                break
            policy._issued_positions["right_x"] = float(np.nextafter(policy._issued_positions["right_x"], -np.inf))
        assert required <= issued_handle_gap(policy, observed) <= required+1e-14
    else:
        assert issued_handle_gap(policy, observed) == pytest.approx(gap, abs=1e-14)
    call_without_history_changes(policy, observed, expected=True)


def test_noncontact_palm_requires_reserve_even_when_contact_finger_and_grasp_permission_are_clear(unloading_case):
    from fastsim_wholebody_qp.model import distance

    policy, observed = unloading_case
    policy.robot.update(policy.robot.configuration(observed.positions))
    handle = observed.obstacles[1]
    pose = policy.robot.pose(policy.pull.frame).copy()
    pose.translation += pose.rotation@np.array([.009, 0., 0.])
    handle = replace(handle, pose=pose)
    issued = dict(observed.positions)
    observed = replace(observed, positions={**observed.positions, "right_x": observed.positions["right_x"]-.008},
                       obstacles=(observed.obstacles[0], handle))
    policy._issued_positions, policy._release_search_positions = issued, observed.positions
    policy.robot.update(policy.robot.configuration(issued))
    gaps = {policy.robot.model.frames[item.parentFrame].name:
            float(distance(item.geometry, policy.robot.data.oMi[item.parentJoint]*item.placement,
                           handle.shape, handle.pose)[0]) for item in policy.pull_body_geometry}
    assert "right" not in policy.pull.contact_frames and gaps["right"] == pytest.approx(.003)
    assert min(gaps[frame] for frame in policy.pull.contact_frames) > .004
    assert {"right", "finger"} <= handle.allowed_frames
    call_without_history_changes(policy, observed, expected=False)


def test_alignment_reserve_does_not_raise_the_two_mm_floor_for_other_scene_geometry(unloading_case):
    policy, observed = unloading_case
    observed = configure_gap(policy, observed, .007)
    policy.robot.update(policy.robot.configuration(policy._issued_positions))
    pose = policy.robot.pose("finger").copy()
    pose.translation += pose.rotation@np.array([.009, 0., 0.])
    rim = Obstacle("other_rim", coal.Sphere(.003), pose)
    observed = replace(observed, obstacles=(*observed.obstacles, rim))
    call_without_history_changes(policy, observed, expected=True)


def test_raw_geometry_rejection_is_fatal_even_when_the_issued_endpoint_has_reserve(unloading_case):
    policy, observed = unloading_case
    observed = configure_gap(policy, observed, .005)
    policy._release_search_positions = {**observed.positions, "right_x": policy._issued_positions["right_x"]+.004}
    call_without_history_changes(policy, observed, error="measured clearance invalidated")


@pytest.mark.parametrize("condition", ["other_scene", "limit", "held", "waiting"])
def test_existing_scene_limits_holds_and_waiting_pose_failures_remain_fatal(unloading_case, condition):
    policy, observed = unloading_case
    observed = configure_gap(policy, observed, .005)
    if condition == "other_scene":
        policy.robot.update(policy.robot.configuration(policy._issued_positions))
        pose = policy.robot.pose("finger").copy()
        pose.translation += pose.rotation@np.array([.007, 0., 0.])
        observed = replace(observed, obstacles=(*observed.obstacles, Obstacle("blocked_rim", coal.Sphere(.003), pose)))
    elif condition == "limit":
        policy._issued_positions["right_x"] = 1.001
    elif condition == "held":
        policy._issued_positions["grip"] += .0021
    else:
        observed = replace(observed, positions={**observed.positions, "left_x": observed.positions["left_x"]+.0021})
        policy._release_search_positions = observed.positions
    call_without_history_changes(policy, observed, error="clearance invalidated|reference invalidated")


def test_self_collision_is_fatal_after_the_issued_handle_endpoint_has_reserve(unloading_case, tmp_path):
    from fastsim_wholebody_qp import RobotModel

    from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
    from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

    policy, observed = unloading_case
    observed = configure_gap(policy, observed, .005)
    policy.robot.update(policy.robot.configuration(policy._issued_positions))
    point = policy.robot.pose("finger").act(np.array([0., 0., .007]))
    xyz = " ".join(str(float(value)) for value in point)
    path = tmp_path / "reserve-self-blocker.urdf"
    path.write_text(policy.robot.urdf.read_text().replace("</robot>", f'''
      <link name="other_robot_part"><collision><geometry><sphere radius=".003"/></geometry></collision></link>
      <joint name="other_robot_mount" type="fixed"><parent link="world"/><child link="other_robot_part"/>
        <origin xyz="{xyz}"/></joint></robot>'''))
    config = replace(policy.config, urdf_path=str(path))
    robot = RobotModel(path, policy.pull.frame)
    actual = SerialDoorHandoff(config, policy.motion, robot)
    actual.planner = BoundedFramePlanner(robot, policy.planner.execution, config)
    actual.phase = policy.phase
    actual.carrier_positions = dict(policy.carrier_positions)
    actual.held_positions = dict(policy.held_positions)
    actual.waiting_world = policy.waiting_world.copy()
    actual._release_search_positions = dict(policy._release_search_positions)
    actual._issued_positions = dict(policy._issued_positions)
    actual.release.start(observed)
    assert issued_handle_gap(actual, observed) == pytest.approx(.005)
    call_without_history_changes(actual, observed, error="issued reference invalidated: strict_tool_self_clearance")


def test_state_only_policy_keeps_its_explicit_no_motor_reference_semantics(unloading_case):
    policy, observed = unloading_case
    policy._issued_positions = None
    assert policy._release_references_clear(observed, observed.obstacles)
