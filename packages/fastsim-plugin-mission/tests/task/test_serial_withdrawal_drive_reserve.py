"""New withdrawal drive increments retain reserve without repairing unsafe old drives."""

from dataclasses import replace

import pytest
from tests.task import test_serial_release_drive_reserve as readiness
from tests.task import test_serial_release_unloading as fixtures
from tests.task import test_serial_wholebody_withdrawal as execution_fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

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
controller = execution_fixtures.controller

RESERVE = "serial whole-body transfer command rejected: withdrawal_issued_handle_reserve"


def configured(case, gap, *, increment=.001):
    policy, observed = case
    observed = readiness.configure_gap(policy, observed, gap)
    required = policy.config.safe_distance+policy.config.alignment_tolerance_m
    if gap == required:
        # The production comparison has no tolerance. Use the closest clear
        # representable endpoint, as in the existing release reserve tests.
        for _ in range(8):
            if readiness.issued_handle_gap(policy, observed) >= required:
                break
            policy._issued_positions["right_x"] = float(np.nextafter(policy._issued_positions["right_x"], -np.inf))
        assert required <= readiness.issued_handle_gap(policy, observed) <= required+1e-14
    policy.phase = "withdraw"
    policy.wholebody_withdrawal_certified = policy.primary_cleared = True
    policy.retreat_complete = False
    policy.carrier_positions.clear()
    observed = replace(observed, obstacles=policy._without_grasp(observed.obstacles))
    raw = policy.robot.configuration(observed.positions)
    candidate = policy.robot.configuration(policy._issued_positions)
    previous = policy.robot.configuration({**policy._issued_positions,
                                           "right_x": policy._issued_positions["right_x"]-increment})
    return policy, observed, raw, candidate, previous


def checked(case, *, reference=True):
    policy, observed, raw, candidate, previous = case
    robot = policy.robot
    robot.update(raw)
    poses = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    waiting = policy.waiting_world.homogeneous.copy()
    before = (policy.phase, policy.last_time, policy.last_progress, policy.release.progress_time,
              policy.planner.planning_runs, dict(policy._issued_positions), dict(policy.held_positions))
    kwargs = {"reference_q": raw, "previous_command_q": previous} if reference else {}
    reason = policy._transfer_command_failure(
        observed, raw, candidate, observed.hinge_pose, observed.hinge_axis, observed.obstacles, **kwargs,
    )
    assert before == (policy.phase, policy.last_time, policy.last_progress, policy.release.progress_time,
                      policy.planner.planning_runs, dict(policy._issued_positions), dict(policy.held_positions))
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)
    for expected, actual in zip(poses, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(actual.homogeneous, expected)
    return reason


@pytest.mark.parametrize("gap", [.0025, .003, .003999])
@pytest.mark.parametrize("increment", [.00025, -.00025])
def test_positive_motion_requires_issued_handle_reserve_after_original_strict_guards(
    unloading_case, monkeypatch, gap, increment,
):
    case = configured(unloading_case, gap, increment=increment)
    policy, observed, *_ = case
    assert readiness.issued_handle_gap(policy, observed) == pytest.approx(gap)
    calls = []
    original = policy._issued_release_handle_ready

    def observe(q, obstacles):
        calls.append(policy.robot.positions(q))
        return original(q, obstacles)

    monkeypatch.setattr(policy, "_issued_release_handle_ready", observe)
    assert checked(case) == RESERVE
    assert len(calls) == 1 and calls[0] == policy._issued_positions


@pytest.mark.parametrize("gap", [.004, .0041, .007])
def test_exact_original_reserve_boundary_and_larger_endpoint_pass(unloading_case, gap):
    case = configured(unloading_case, gap)
    assert checked(case) is None


@pytest.mark.parametrize("increment", [0., 5e-13])
def test_zero_canonical_increment_keeps_original_two_mm_admission(unloading_case, monkeypatch, increment):
    case = configured(unloading_case, .002044747, increment=increment)
    policy, *_ = case
    monkeypatch.setattr(policy, "_issued_release_handle_ready", lambda *args: pytest.fail("Zero has no new reserve"))
    assert checked(case) is None


def test_old_zero_below_two_mm_is_still_fatal_before_any_reserve_check(unloading_case, monkeypatch):
    case = configured(unloading_case, .001911645, increment=0.)
    policy, *_ = case
    monkeypatch.setattr(policy, "_issued_release_handle_ready", lambda *args: pytest.fail("Old guard must reject"))
    assert "strict_tool_scene_clearance" in checked(case)
    assert "previous drive segment" in checked(case)


def test_small_but_real_increment_above_zero_budget_requires_reserve(unloading_case):
    assert checked(configured(unloading_case, .003, increment=2e-12)) == RESERVE


def test_safe_zero_does_not_commit_when_all_eight_positive_halves_lack_reserve(unloading_case):
    policy, observed, actual, full, previous = configured(unloading_case, .003, increment=.001)
    robot = policy.robot
    robot.update(actual)
    raw_pose = robot.pose(policy.pull.frame).homogeneous.copy()
    delta = pin.difference(robot.model, previous, full)
    nominal = pin.integrate(robot.model, actual, delta)
    tracker = FeedbackJointTracker(robot, policy.config, {name: 1. for name in robot.independent}, previous, actual)
    history = tracker.command_q.copy(), tracker.reference_q.copy()
    attempts = []

    def guard(candidate):
        reason = policy._transfer_command_failure(
            observed, actual, candidate, observed.hinge_pose, observed.hinge_axis, observed.obstacles,
            reference_q=nominal, previous_command_q=previous,
        )
        attempts.append((candidate.copy(), reason))
        return reason

    with pytest.raises(RuntimeError, match=r"admission budget exhausted.*withdrawal_issued_handle_reserve"):
        tracker.step(nominal, actual, policy._body_holds(observed.positions), policy.planner,
                     observed.obstacles, command_guard=guard)
    assert len(attempts) == 10 and attempts[1][1] is None
    assert all(reason == RESERVE for index, (_, reason) in enumerate(attempts) if index != 1)
    for exponent, (q, _) in enumerate(attempts[2:], 1):
        np.testing.assert_allclose(pin.difference(robot.model, previous, q), delta*2.**-exponent, atol=1e-15)
    np.testing.assert_array_equal(tracker.command_q, history[0])
    np.testing.assert_array_equal(tracker.reference_q, history[1])
    np.testing.assert_array_equal(robot.pose(policy.pull.frame).homogeneous, raw_pose)


def test_noncontact_palm_reserve_cannot_be_exempted_by_grasp_permissions(unloading_case):
    policy, observed = unloading_case
    robot = policy.robot
    robot.update(robot.configuration(observed.positions))
    pose = robot.pose(policy.pull.frame).copy()
    pose.translation += pose.rotation@np.array([.009, 0., 0.])
    handle = replace(observed.obstacles[1], pose=pose,
                     allowed_frames=frozenset((policy.pull.frame, *policy.pull.contact_frames)))
    observed = replace(observed, obstacles=(observed.obstacles[0], handle))
    case = configured((policy, observed), .003, increment=.00025)
    policy, observed, raw, end, previous = case
    # Intentionally preserve declared permissions only in this direct-helper
    # regression: the additional reserve itself never exempts a tool shape.
    observed = replace(observed, obstacles=(observed.obstacles[0], handle))
    assert checked((policy, observed, raw, end, previous)) == RESERVE


def test_current_inactive_geometry_is_used_instead_of_previous_captured_aperture(unloading_case):
    policy, observed = unloading_case
    robot = policy.robot
    robot.update(robot.configuration(observed.positions))
    handle_pose = robot.pose("finger").copy()
    handle_pose.translation += handle_pose.rotation@np.array([0., .0105, 0.])
    observed = replace(observed, obstacles=(observed.obstacles[0], replace(observed.obstacles[1], pose=handle_pose)))
    case = configured((policy, observed), .0045, increment=.00025)
    policy, observed, _raw, end, previous = case
    assert checked(case) is None
    fresh = replace(observed, positions={**observed.positions, "grip": observed.positions["grip"]+.001})
    positions = robot.positions(end)
    positions["grip"] = fresh.positions["grip"]
    fresh_end = robot.configuration(positions)
    policy._issued_positions = positions
    policy._release_search_positions = fresh.positions
    assert checked((policy, fresh, robot.configuration(fresh.positions), fresh_end, previous)) == RESERVE


@pytest.mark.parametrize("stage", ["enter", "parked", "not_certified", "no_references"])
def test_endpoint_reserve_does_not_expand_other_lifecycles(unloading_case, monkeypatch, stage):
    case = configured(unloading_case, .003, increment=.00025)
    policy, *_ = case
    if stage == "enter":
        policy.phase = "enter"
    if stage in {"enter", "parked"}:
        from fastsim_plugin_mission.task.motions import door_exit_routes

        policy.retreat_complete = True
        policy.hold = policy.robot.pose(policy.pull.frame).copy()
        monkeypatch.setattr(door_exit_routes, "parked_tool_clear", lambda *args, **kwargs: True)
    if stage == "not_certified":
        policy.wholebody_withdrawal_certified = False
    monkeypatch.setattr(policy, "_issued_release_handle_ready", lambda *args: pytest.fail("No extra withdrawal gate"))
    assert checked(case, reference=stage != "no_references") is None


def test_nonfinite_active_increment_is_explicitly_rejected_without_history_change(unloading_case, monkeypatch):
    from fastsim_plugin_mission.task.motions import cartesian_frame_plan

    case = configured(unloading_case, .0045)
    policy, *_ = case
    # Isolate arithmetic validation after already admitted complete guards;
    # the real geometry cases above retain all original validation calls.
    monkeypatch.setattr(cartesian_frame_plan, "validate_cartesian_path", lambda *args, **kwargs: None)
    monkeypatch.setattr(pin, "difference", lambda *args: np.full(policy.robot.model.nv, np.nan))
    monkeypatch.setattr(policy, "_issued_release_handle_ready", lambda *args: pytest.fail("Nonfinite is not zero"))
    assert checked(case).endswith("nonfinite_withdrawal_drive_increment")


@pytest.mark.parametrize("condition", ["held", "scene"])
def test_original_full_guard_reason_precedes_the_additional_reserve(unloading_case, monkeypatch, condition):
    case = configured(unloading_case, .0045)
    policy, observed, raw, end, previous = case
    if condition == "held":
        positions = policy.robot.positions(end)
        positions["grip"] += .002
        end = policy.robot.configuration(positions)
    else:
        blocker = Obstacle("original-helper-collision", coal.Sphere(.001),
                           policy.robot.pose(policy.push.frame).copy())
        observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    monkeypatch.setattr(policy, "_issued_release_handle_ready", lambda *args: pytest.fail("Original failure wins"))
    reason = checked((policy, observed, raw, end, previous))
    assert "reference rejected" in reason
    assert ("held_position_mismatch" if condition == "held" else "scene_collision") in reason


@pytest.mark.parametrize("increment", [0., .001])
def test_retained_c1_checks_new_motion_reserve_but_keeps_zero_two_mm_guard(controller, monkeypatch, increment):
    from tests.task.test_serial_prepared_command import history, revalidate

    execution, policy, observed, calls, baseline, _ = controller
    robot = policy.robot
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot.update(robot.configuration(observed.positions))
    handle_pose = robot.pose("finger").copy()
    handle_pose.translation += handle_pose.rotation@np.array([.0085, 0., 0.])
    observed = replace(observed, obstacles=(observed.obstacles[0], replace(observed.obstacles[1], pose=handle_pose)))
    policy, observed, raw, end, previous = configured((policy, observed), .0042, increment=increment)
    execution_fixtures.timed_wholebody(policy, observed, robot)
    policy.release_positions = {"grip": observed.positions["grip"]}
    policy.transfer_command_q = raw.copy()
    execution.command_q = previous.copy()
    execution_fixtures.fake_feedback(execution, policy, end)
    execution.step(observed)
    assert execution._prepared_revalidation_positions() is not None
    before = history(policy)
    issued = execution.command_q.copy()
    waiting = policy.waiting_world.homogeneous.copy()
    handle = observed.obstacles[1]
    pose = handle.pose.copy()
    fresh_gap = .002044747 if increment == 0. else .0038
    pose.translation -= pose.rotation@np.array([.0042-fresh_gap, 0., 0.])
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                    obstacles=(observed.obstacles[0], replace(handle, pose=pose)))
    monkeypatch.setattr(execution.solver, "step", lambda *args: pytest.fail("C1 never solves"))
    if increment == 0.:
        retained = revalidate(execution, fresh)
        np.testing.assert_allclose(robot.configuration(retained.positions), issued, atol=1e-15)
        assert execution._prepared_revalidation_positions() is not None
    else:
        with pytest.raises(RuntimeError, match="withdrawal_issued_handle_reserve"):
            revalidate(execution, fresh)
        assert execution._prepared_revalidation_positions() is None
    assert history(policy) == before and len(calls) == baseline
    np.testing.assert_array_equal(execution.command_q, issued)
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)


@pytest.fixture
def continuous_case(unloading_case, tmp_path):
    from fastsim_wholebody_qp import RobotModel

    from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
    from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

    original, observed = unloading_case
    source = original.robot.urdf.read_text()
    old = '<joint name="carrier_yaw" type="revolute">'
    assert old in source
    path = tmp_path / "continuous-reserve.urdf"
    path.write_text(source.replace(old, '<joint name="carrier_yaw" type="continuous">'))
    config = replace(original.config, urdf_path=str(path))
    robot = RobotModel(path, tool_frames=(original.pull.frame, original.push.frame))
    policy = SerialDoorHandoff(config, original.motion, robot)
    policy.planner = BoundedFramePlanner(robot, original.planner.execution, config)
    policy.held_positions = dict(original.held_positions)
    robot.update(robot.configuration(observed.positions))
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy.release.start(observed)
    yield policy, observed
    policy.planner.obstacle_window.close()


@pytest.mark.parametrize("turns", [-1, 1])
def test_continuous_equivalent_winding_has_no_false_positive_increment(continuous_case, monkeypatch, turns):
    policy, observed, raw, end, previous = configured(continuous_case, .0025, increment=0.)
    positions = policy.robot.positions(end)
    positions["carrier_yaw"] += turns*2*np.pi
    end = policy.robot.configuration(positions)
    monkeypatch.setattr(policy, "_issued_release_handle_ready", lambda *args: pytest.fail("Canonical zero stays zero"))
    assert checked((policy, observed, raw, end, previous)) is None


@pytest.mark.parametrize("sign", [-1, 1])
def test_continuous_short_arc_across_pi_is_real_motion(continuous_case, sign):
    policy, observed = continuous_case
    old_yaw = observed.positions["carrier_yaw"]
    new_yaw = sign*(np.pi-.0005)
    rotation = pin.rpy.rpyToMatrix(0., 0., new_yaw-old_yaw)
    pivot = np.array([observed.positions["carrier_x"], 0., 0.])
    change = pin.SE3(rotation, pivot-rotation@pivot)
    observed = replace(observed, positions={**observed.positions, "carrier_yaw": new_yaw},
                       obstacles=tuple(replace(item, pose=change*item.pose) for item in observed.obstacles))
    robot = policy.robot
    robot.update(robot.configuration(observed.positions))
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy, observed, raw, end, previous = configured((policy, observed), .003, increment=0.)
    positions = robot.positions(end)
    positions["carrier_yaw"] = -sign*(np.pi-.0005)
    end = robot.configuration(positions)
    joint = robot.model.joints[robot.model.getJointId("carrier_yaw")]
    assert pin.difference(robot.model, previous, end)[joint.idx_v] == pytest.approx(sign*.001)
    assert checked((policy, observed, raw, end, previous)) == RESERVE
