"""Released transfer waits on measured quietness without a new joint sample."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from tests.task import test_serial_wholebody_withdrawal as fixtures

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner, FramePlanResult
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff, _SerialDoorQuietPause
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
controller = fixtures.controller


@pytest.fixture
def quiet_policy(body_policy):
    policy, observed, _ = body_policy
    return install_quiet_path(policy, observed)


def install_quiet_path(policy, observed):
    robot = policy.robot
    q = robot.configuration(observed.positions)
    following = robot.configuration({**observed.positions, "right_x": observed.positions["right_x"]-.005})
    policy.transfer_path = policy.transfer_factory(
        FramePlanResult(True, "succeeded", (q, following), 1, 0., 0., 1, .1, 0),
    )
    robot.update(following)
    policy.waypoints = [{policy.pull.frame: robot.pose(policy.pull.frame).copy(),
                         policy.push.frame: robot.pose(policy.push.frame).copy()}]
    robot.update(q)
    policy.wholebody_withdrawal_certified = True
    policy.carrier_positions.clear()
    policy.withdrawal_started = True
    policy.capture_interval_s = 1.
    policy.predicted_duration_s = 20.
    observed = replace(observed, timestamp=.1, obstacles=(
        replace(observed.obstacles[0], angular_velocity=np.array([0., 0., .001])), observed.obstacles[1],
    ))
    return policy, observed


@pytest.fixture
def inactive_drift_case(shared_carrier_scene, tmp_path):
    original, motion, observed = shared_carrier_scene
    # The values are the exact seq765 four inactive differences. This toy only
    # reproduces the held-coordinate contract, not the native asset geometry.
    fresh = {"idx11_head_joint1": 7.776767597533762e-05,
             "idx12_head_joint2": -.00020233704708516598,
             "idx13_head_joint3": .4175395965576172,
             "op3_e_r_joint1": -.011041597463190556}
    old = {"idx11_head_joint1": -2.4511020455975085e-05,
           "idx12_head_joint2": 1.609285391168669e-05,
           "idx13_head_joint3": .41726040840148926,
           "op3_e_r_joint1": -.010999040678143501}
    extra = []
    for index, name in enumerate(tuple(fresh)[:3]):
        extra.append(f'<link name="head{index}"/><joint name="{name}" type="revolute">'
                     f'<parent link="base"/><child link="head{index}"/><axis xyz="0 0 1"/>'
                     '<limit lower="-1" upper="1" effort="10" velocity="1"/></joint>')
    extra.append('<link name="waiting_finger"><collision><geometry><sphere radius=".001"/>'
                 '</geometry></collision></link><joint name="op3_e_r_joint1" type="prismatic">'
                 '<parent link="left"/><child link="waiting_finger"/><origin xyz="0 .03 0"/>'
                 '<axis xyz="0 1 0"/><limit lower="-.1" upper=".1" effort="10" velocity="1"/></joint>')
    source = Path(original.config.urdf_path).read_text().replace('</robot>', ''.join(extra)+'</robot>')
    path = tmp_path/"quiet-inactive.urdf"
    path.write_text(source)
    config = replace(original.config, urdf_path=str(path))
    backend = WholeBodyQPBackend(config)
    try:
        robot = backend._robot
        observed = replace(observed, positions={**observed.positions, **fresh, "right_x": -.2, "grip": .012},
                           obstacles=(replace(observed.obstacles[0],
                                              pose=pin.SE3(np.eye(3), np.array([0., 1., -.07]))),
                                      observed.obstacles[1]))
        robot.update(robot.configuration(observed.positions))
        policy = SerialDoorHandoff(config, motion, robot)
        numerical = SimpleNamespace(step=lambda *args: pytest.fail("pause must not solve"),
                                    reset=lambda **kwargs: pytest.fail("pause must not reset"))
        policy.planner = BoundedFramePlanner(robot, numerical, config)
        limits = {key: dict.fromkeys(robot.independent, value)
                  for key, value in (("velocity", 1.), ("acceleration", 10.), ("jerk", 100.))}
        policy.transfer_factory = lambda plan: TimedJointPath(robot, plan, limits, config)
        fixtures.stages.start_certified_stage(policy, observed, "withdraw")
        policy.primary_cleared = True
        policy.held_positions = {"grip": .012}
        policy, observed = install_quiet_path(policy, observed)
        yield policy, observed, {**observed.positions, **old}
    finally:
        backend.close()


def observe(policy, state, *, issued=None, measured=None):
    policy.robot.update(policy.robot.configuration(state.positions))
    return policy.update(
        state, state.secondary_goals[0], policy.robot.pose(policy.pull.frame),
        state.hinge_axis, state.hinge_pose, .01,
        measured_positions=state.positions if measured is None else measured,
        issued_positions=state.positions if issued is None else issued,
    )


def path_history(path):
    return (path.index, path.complete, path._last_timestamp, path._last_advance, path._waiting_since,
            path.current_q.tolist())


def test_pause_then_original_quiet_window_advances_exactly_one_sample(quiet_policy):
    policy, observed = quiet_policy
    before = path_history(policy.transfer_path)
    waiting = policy.waiting_world.homogeneous.copy()
    certified = policy.certified_angle
    with pytest.raises(_SerialDoorQuietPause) as captured:
        observe(policy, observed)
    assert captured.value.timestamp == observed.timestamp
    assert captured.value.phase_deadline_s == max(5., 100*policy.config.dt)
    assert path_history(policy.transfer_path) == before
    assert policy.transfer_command_q is None and policy.last_progress == 0.
    quiet = replace(observed, timestamp=.2, obstacles=(replace(observed.obstacles[0],
                    angular_velocity=np.zeros(3)), observed.obstacles[1]))
    with pytest.raises(_SerialDoorQuietPause):
        observe(policy, quiet)
    assert path_history(policy.transfer_path) == before
    observe(policy, replace(quiet, timestamp=.5))
    assert policy.transfer_path.index == 1
    assert policy.certified_angle == certified
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, waiting)


def test_repeated_pause_consumes_original_phase_deadline_without_planning_credit(quiet_policy):
    policy, observed = quiet_policy
    policy._previous_capture_planned = policy._previous_capture_holding_plan = True
    policy._release_planning_capture = True
    before = path_history(policy.transfer_path)
    deadline = max(5., 100*policy.config.dt)
    for timestamp in (.1, 1., deadline-.01):
        with pytest.raises(_SerialDoorQuietPause):
            observe(policy, replace(observed, timestamp=timestamp))
        assert policy.last_progress == 0.
        assert not policy._previous_capture_planned and not policy._previous_capture_holding_plan
        assert not policy._release_planning_capture
        assert policy.planner.planning_runs == 0 and path_history(policy.transfer_path) == before
    with pytest.raises(RuntimeError, match="withdraw stalled"):
        observe(policy, replace(observed, timestamp=deadline+.01))


def test_pause_preserves_and_enforces_existing_path_tracking_deadline(quiet_policy):
    policy, observed = quiet_policy
    policy.transfer_path._waiting_since = -9.9
    before = path_history(policy.transfer_path)
    with pytest.raises(RuntimeError, match="joint path tracking timeout"):
        observe(policy, observed)
    assert path_history(policy.transfer_path) == before


@pytest.mark.parametrize("failure", ["angle", "scene", "previous", "waiting", "bound"])
def test_pause_requires_current_raw_and_previous_drive_safety(quiet_policy, failure):
    policy, observed = quiet_policy
    issued = dict(observed.positions)
    if failure == "angle":
        observed = replace(observed, measured_angle=observed.measured_angle+.1)
    elif failure == "waiting":
        observed = replace(observed, positions={**observed.positions,
                           "carrier_x": observed.positions["carrier_x"]+.003})
    elif failure == "scene":
        blocker = Obstacle("pause-raw-blocker", coal.Sphere(.002), policy.robot.pose(policy.pull.frame).copy())
        observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    elif failure == "previous":
        issued["right_x"] += .01
        policy.robot.update(policy.robot.configuration(issued))
        blocker = Obstacle("pause-drive-blocker", coal.Sphere(.002), policy.robot.pose(policy.pull.frame).copy())
        observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    else:
        issued["right_x"] += policy.config.max_tracking_error_si+.001
    before = path_history(policy.transfer_path)
    with pytest.raises(RuntimeError):
        observe(policy, observed, issued=issued)
    assert path_history(policy.transfer_path) == before


def test_uncertified_withdrawal_keeps_original_quiet_refusal(quiet_policy):
    policy, observed = quiet_policy
    policy.wholebody_withdrawal_certified = False
    with pytest.raises(RuntimeError, match="moved during checked withdrawal"):
        observe(policy, observed)


def test_exact_four_inactive_drift_values_use_fresh_geometry_without_changing_body_targets(
    inactive_drift_case, monkeypatch,
):
    policy, observed, issued = inactive_drift_case
    old = dict(issued)
    before = path_history(policy.transfer_path)
    checked = []
    original = policy.check_transfer_command

    def inspect(state, start, end, *args, **kwargs):
        checked.append((policy.robot.positions(start), policy.robot.positions(end)))
        return original(state, start, end, *args, **kwargs)

    monkeypatch.setattr(policy, "check_transfer_command", inspect)
    with pytest.raises(_SerialDoorQuietPause):
        observe(policy, observed, issued=issued)
    start, end = checked[0]
    assert start == observed.positions
    assert all(end[name] == issued[name] for name in policy.motion.free_joints)
    assert all(end[name] == observed.positions[name] for name in old if name not in policy.motion.free_joints)
    assert issued == old and policy._issued_positions is issued
    assert path_history(policy.transfer_path) == before and policy.planner.planning_runs == 0
    assert policy.last_progress == 0. and policy.transfer_command_q is None


def test_controlled_configured_hold_cannot_be_replaced_by_a_fresh_target(quiet_policy, monkeypatch):
    policy, observed = quiet_policy
    name = "carrier_x"
    assert name in policy.motion.free_joints
    policy.config = replace(policy.config, held_joints=(name,))
    issued = {**observed.positions, name: observed.positions[name]+.0002}
    checked = []
    original = policy.check_transfer_command

    def inspect(state, start, end, *args, **kwargs):
        checked.append(policy.robot.positions(end)[name])
        return original(state, start, end, *args, **kwargs)

    monkeypatch.setattr(policy, "check_transfer_command", inspect)
    before = path_history(policy.transfer_path)
    with pytest.raises(RuntimeError, match="reference rejected: held_position_mismatch"):
        observe(policy, observed, issued=issued)
    assert checked == [issued[name]]
    assert path_history(policy.transfer_path) == before and policy._issued_positions is issued


@pytest.mark.parametrize("raw_delta,accepted", [(5e-7, True), (2e-6, False), (.003, False)])
def test_inactive_legal_endpoint_does_not_expand_raw_held_or_limit_budget(quiet_policy, raw_delta, accepted):
    policy, observed = quiet_policy
    legal = replace(observed, positions={**observed.positions, "grip": .04})
    raw = {**legal.positions, "grip": .04+raw_delta}
    issued = dict(observed.positions)
    before = path_history(policy.transfer_path)
    with pytest.raises(_SerialDoorQuietPause if accepted else RuntimeError):
        observe(policy, legal, issued=issued, measured=raw)
    assert policy._release_search_positions is raw and raw["grip"] == .04+raw_delta
    assert path_history(policy.transfer_path) == before and issued == observed.positions


def test_fresh_inactive_endpoint_still_checks_the_raw_only_tool_rim(quiet_policy):
    from fastsim_wholebody_qp.model import distance

    policy, observed = quiet_policy
    robot = policy.robot
    legal = replace(observed, positions={**observed.positions, "grip": .04})
    raw = {**legal.positions, "grip": .0400005}
    robot.update(robot.configuration(raw))
    direction = pin.rpy.rpyToMatrix(0., 0., raw["carrier_yaw"])@np.array([0., 1., 0.])
    rim_pose = robot.pose("finger").copy()
    rim_pose.translation += direction*.0059998
    rim = Obstacle("fresh-inactive-raw-rim", coal.Sphere(.001), rim_pose)
    finger, = [item for item in robot.geometry.geometryObjects
               if robot.model.frames[item.parentFrame].name == "finger"]
    raw_gap = distance(finger.geometry, robot.data.oMi[finger.parentJoint]*finger.placement,
                       rim.shape, rim.pose)[0]
    robot.update(robot.configuration(legal.positions))
    model_gap = distance(finger.geometry, robot.data.oMi[finger.parentJoint]*finger.placement,
                         rim.shape, rim.pose)[0]
    assert raw_gap < policy.config.safe_distance < model_gap
    legal = replace(legal, obstacles=(*legal.obstacles, rim))
    before = path_history(policy.transfer_path)
    with pytest.raises(RuntimeError, match="strict_tool_scene_clearance"):
        observe(policy, legal, issued=legal.positions, measured=raw)
    assert policy._release_search_positions is raw and path_history(policy.transfer_path) == before


@pytest.mark.parametrize("blocked", [False, True])
def test_enter_pause_preserves_parking_and_checks_actual_future_arc(quiet_policy, blocked):
    policy, observed = quiet_policy
    policy.phase = "enter"
    policy.retreat_complete = True
    policy.hold = policy.robot.pose(policy.pull.frame).copy()
    if blocked:
        observed = replace(observed, obstacles=(observed.obstacles[0],
                           replace(observed.obstacles[1], pose=policy.hold.copy())))
    before = path_history(policy.transfer_path)
    expected = RuntimeError if blocked else _SerialDoorQuietPause
    with pytest.raises(expected):
        observe(policy, observed)
    assert policy.phase == "enter" and path_history(policy.transfer_path) == before
    assert policy.transfer_command_q is None and policy.last_progress == 0.


@pytest.mark.parametrize("speed,angle_fraction", [(10., 0.), (.001, .999)])
def test_pause_refuses_motion_that_exhausts_the_existing_short_window_room(quiet_policy, speed, angle_fraction):
    policy, observed = quiet_policy
    robot = policy.robot
    qw, qx, qy, qz = observed.secondary_goals[0].quaternion
    normal = (observed.world_from_model.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
    _, surface = policy._contact(observed.obstacles[0], normal, observed.hinge_pose, observed.hinge_axis, 1.)
    radius = max(policy.config.alignment_tolerance_m,
                 float(np.linalg.norm(np.cross(observed.hinge_axis, surface-observed.hinge_pose.translation))))
    room = min(policy.config.alignment_tolerance_rad, policy.config.alignment_tolerance_m/radius)
    observed = replace(observed, measured_angle=policy.certified_angle+room*angle_fraction,
                       obstacles=(replace(observed.obstacles[0], angular_velocity=np.array([0., 0., speed])),
                                  observed.obstacles[1]))
    before = path_history(policy.transfer_path)
    with pytest.raises(RuntimeError, match="moved during checked withdrawal"):
        observe(policy, observed)
    assert path_history(policy.transfer_path) == before
    robot.update(robot.configuration(observed.positions))


def test_execution_pause_keeps_live_solver_command_and_feedback_history(controller, monkeypatch):
    execution, policy, observed, calls, count, _ = controller
    observed = replace(observed, timestamp=.1, positions={**observed.positions, "right_x": -.2, "grip": .012})
    robot = execution.robot
    fixtures.timed_wholebody(policy, observed, robot)
    q = robot.configuration(observed.positions)
    following = robot.configuration({**observed.positions, "right_x": observed.positions["right_x"]-.005})
    plan = FramePlanResult(True, "succeeded", (q, following), 1, 0., 0., 1, .1, 0)
    policy.transfer_path = TimedJointPath(robot, plan, execution._transfer_limits, execution.config)
    robot.update(robot.configuration(observed.positions))
    policy.waypoints = [{policy.pull.frame: robot.pose(policy.pull.frame).copy(),
                         policy.push.frame: robot.pose(policy.push.frame).copy()}]
    policy.started = policy.stage_started = policy.last_progress = 0.
    policy.last_time = 0.
    policy.certified_angle = observed.measured_angle
    policy.predicted_duration_s = 20.
    policy.capture_interval_s = 1.
    policy.withdrawal_started = True
    policy.hold = robot.pose(policy.pull.frame).copy()
    policy.withdrawal = np.array([-.05, 0., 0.])
    policy.release_positions = {"grip": .012}
    execution.command_q = robot.configuration(observed.positions)
    command = execution.command_q.copy()
    before = path_history(policy.transfer_path)
    monkeypatch.setattr(policy, "update", SerialDoorHandoff.update.__get__(policy))
    observed = replace(observed, obstacles=(replace(observed.obstacles[0],
                       angular_velocity=np.array([0., 0., .001])), observed.obstacles[1]))
    with pytest.raises(_SerialDoorQuietPause):
        execution.step(observed)
    assert not execution.closed and len(calls) == count
    assert path_history(policy.transfer_path) == before and execution._transfer_tracker is None
    assert execution._prepared_command is None and execution._failed_preflight_diagnostics is None
    assert execution.diagnostics["handoff_state_pause"] is True
    np.testing.assert_array_equal(execution.command_q, command)
