"""Serial transfer admits measured, reachable stages and retains contact safety."""

from dataclasses import replace
from math import ceil
from pathlib import Path
from types import SimpleNamespace

import pytest
from tests.task.test_geometric_door_handoff import release_scene as _release_scene_fixture
from tests.task.test_geometric_door_handoff import scene as _scene_fixture
from tests.task.test_revolute_door_motion import start_door

from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")

scene = _scene_fixture
release_scene = _release_scene_fixture


class StageTransferStub:
    """Isolate stage gates; native timed-path execution has its own tests."""

    def __init__(self, policy, plan=None):
        self.policy = policy
        self.sample_count = 1 if plan is None else plan.steps
        self.current_q = (policy.robot.q0.copy() if plan is None or not hasattr(plan, "configurations")
                          else plan.configurations[0].copy())
        self.configurations = (self.current_q.copy(),)
        self.complete = False
        self.advances = 0

    def advance(self, actual_q, obstacles, held_positions, planner, timestamp):
        self.advances += 1
        self.policy.robot.update(actual_q)
        goals = self.policy.waypoints[-1]
        self.complete = all(
            np.linalg.norm(self.policy.robot.pose(frame).translation-pose.translation)
            <= self.policy.config.alignment_tolerance_m
            and np.linalg.norm(pin.log3(self.policy.robot.pose(frame).rotation.T@pose.rotation))
            <= self.policy.config.alignment_tolerance_rad for frame, pose in goals.items()
        )
        return self.current_q.copy()


def make_policy(config, motion, robot):
    policy = SerialDoorHandoff(config, motion, robot)
    policy.transfer_factory = lambda plan: StageTransferStub(policy, plan)
    # The stub isolates lifecycle gates rather than returning a numerical
    # trajectory. Actual sampled parking admission has dedicated geometry tests.
    policy._entry_parked_path_clear = lambda *args: True
    return policy


@pytest.fixture
def serial_scene(release_scene):
    backend, motion, observed = release_scene
    motion = replace(motion, handoff=replace(motion.handoff, order="release_then_enter"))
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.055])))
    observed = replace(observed, positions={**observed.positions, "left_x": .2},
                       obstacles=(panel, *observed.obstacles[1:]))
    backend._robot.update(backend._robot.configuration(observed.positions))
    yield backend, motion, observed
    backend.close()


def update(policy, observed, delta=.01):
    policy.robot.update(policy.robot.configuration(observed.positions))
    return policy.update(observed, observed.secondary_goals[0], policy.robot.pose(policy.pull.frame),
                         observed.hinge_axis, observed.hinge_pose, delta)


def finish_held_preflight(policy, observed):
    """Observe dt-spaced holds until the pending full-robot search has run."""
    attempts = policy.plan_attempts
    window = max(.2, 2*policy.config.dt)
    for step in range(1, ceil(window/policy.config.dt)+3):
        fresh = replace(observed, timestamp=observed.timestamp+step*policy.config.dt)
        update(policy, fresh)
        if policy.plan_attempts > attempts or policy.phase != "settle":
            return fresh
    raise AssertionError("a quiet held door never reached its bounded preflight")


def rejected_plan(self, start_q, frame_targets, obstacles, held_positions):
    return SimpleNamespace(success=False, status="no_progress", configurations=(start_q.copy(),),
                           steps=0, duration_s=0., completed_segments=0)


def start_contact_stage(policy, observed, phase="contact"):
    """Isolate a contact-stage boundary; planning is tested separately below."""
    policy.robot.update(policy.robot.configuration(observed.positions))
    policy.phase = phase
    policy.hold = policy.robot.pose(policy.pull.frame)
    policy.retreat_complete = True
    policy.inside_complete = True
    policy.push_start_angle = 0.
    policy.goal_tolerance = .005
    policy.stage_started = policy.last_progress = observed.timestamp


def parked_observation(observed):
    """Give post-withdrawal stage tests an actual safe toy pulling-hand pose."""
    return replace(observed, positions={**observed.positions, "right_x": -.2})


@pytest.mark.parametrize("angle_offset,angular_speed", [(-.02, 0.), (0., .1)])
def test_previous_complete_cannot_override_new_angle_or_motion(serial_scene, monkeypatch,
                                                              angle_offset, angular_speed):
    backend, motion, observed = serial_scene
    observed = parked_observation(observed)
    monkeypatch.setattr(BoundedFramePlanner, "plan", rejected_plan)
    execution = start_door(backend, motion)
    try:
        execution.step(observed)
        policy = execution.handoff
        start_contact_stage(policy, observed, "finish")
        policy.complete = True
        execution.goal.done = True  # The previous observation reached the goal.
        changed = replace(observed, timestamp=.3,
                          measured_angle=motion.door.target_angle_rad + angle_offset,
                          obstacles=tuple(replace(item, angular_velocity=np.array([0., angular_speed, 0.]))
                                          if item.name == motion.handoff.push_geometry else item
                                          for item in observed.obstacles))
        command = execution.step(changed)
        assert not command.done
        assert not policy.complete
    finally:
        execution.close()


def test_error_between_native_and_alignment_tolerance_keeps_pushing(serial_scene):
    backend, motion, observed = serial_scene
    observed = parked_observation(observed)
    policy = make_policy(backend.config, motion, backend._robot)
    start_contact_stage(policy, observed, "push")
    observed = replace(observed, measured_angle=motion.door.target_angle_rad-.007)
    _, tasks, _ = update(policy, observed, delta=.007)
    assert policy.phase == "push" and not policy.complete
    assert tasks, "The unfinished physical angle requires a pushing task."


def test_longer_new_certificate_rechecks_stillness_before_release(serial_scene):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    policy.phase = "settle"
    policy.started = policy.stage_started = policy.last_progress = 0.
    policy.waiting_world = observed.world_from_model * backend._robot.pose(policy.push.frame)
    policy.hold = backend._robot.pose(policy.pull.frame)
    policy.stationary_since = 0.
    policy.stationary_angle = observed.measured_angle
    policy.certified_angle = observed.measured_angle-.01
    policy.certificate = SimpleNamespace(steps=1, duration_s=backend.config.dt)
    calls = []

    def longer_plan(start_q, targets, obstacles, held_positions):
        calls.append(targets)
        return SimpleNamespace(success=True, status="succeeded", configurations=(start_q.copy(),),
                               steps=500, duration_s=500*backend.config.dt,
                               completed_segments=len(targets))

    policy.planner = SimpleNamespace(plan=longer_plan, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kwargs: None))
    moving = replace(observed, timestamp=.3,
                     obstacles=tuple(replace(item, angular_velocity=np.array([0., .004, 0.]),
                                              pose=pin.SE3(np.eye(3), np.array([0., 1., -.060])))
                                     if item.name == motion.handoff.push_geometry else item
                                     for item in observed.obstacles))
    update(policy, moving)
    assert calls, "The longer certificate must be encountered by this regression."
    assert policy.phase != "release"
    assert not policy.release_targets and not policy.door_stationary


@pytest.mark.parametrize("second_z", [-.12, -.007])
def test_one_valid_finger_never_exempts_wrong_side_or_penetrating_finger(serial_scene, tmp_path, second_z):
    original, motion, observed = serial_scene
    observed = parked_observation(observed)
    path = tmp_path / "serial-two-fingers.urdf"
    path.write_text(Path(original.config.urdf_path).read_text().replace("</robot>", f'''
      <link name="other_finger"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
      <joint name="other_mount" type="fixed"><parent link="left"/><child link="other_finger"/>
        <origin xyz="0 0.1 {second_z}"/></joint></robot>'''))
    preset = replace(original.config.effectors["left_tip"], contact_frames=("left", "other_finger"))
    config = replace(original.config, urdf_path=str(path),
                     effectors={**original.config.effectors, "left_tip": preset})
    backend = WholeBodyQPBackend(config)
    try:
        backend._robot.update(backend._robot.configuration(observed.positions))
        policy = make_policy(config, motion, backend._robot)
        start_contact_stage(policy, observed)
        try:
            _, _, obstacles = update(policy, observed)
        except RuntimeError as error:
            assert any(word in str(error).lower() for word in ("contact", "outside", "penetrat", "inside"))
        else:
            panel, = [item for item in obstacles if item.name == motion.handoff.push_geometry]
            assert "other_finger" not in panel.allowed_frames
    finally:
        backend.close()


def mixed_contact_backend(original, tmp_path, with_admitted_frame=False):
    source = Path(original.config.urdf_path).read_text().replace(
        '<link name="left"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>',
        '''<link name="left"><collision><geometry><sphere radius="0.003"/></geometry></collision>
        <collision><origin xyz="0 0 -.106"/><geometry><sphere radius="0.003"/></geometry></collision></link>''',
    )
    frames = ("left",)
    if with_admitted_frame:
        source = source.replace("</robot>", '''<link name="admitted_finger"><collision><geometry>
        <sphere radius=".003"/></geometry></collision></link>
        <joint name="admitted_mount" type="fixed"><parent link="left"/><child link="admitted_finger"/>
        <origin xyz="0 .02 .02"/></joint></robot>''')
        frames = ("left", "admitted_finger")
    path = tmp_path / "mixed-contact.urdf"
    path.write_text(source)
    preset = replace(original.config.effectors["left_tip"], contact_frames=frames)
    config = replace(original.config, urdf_path=str(path),
                     effectors={**original.config.effectors, "left_tip": preset})
    return WholeBodyQPBackend(config)


@pytest.mark.parametrize("phase", ["contact", "push", "finish"])
def test_contact_requires_an_admitted_frame_even_if_one_of_its_colliders_is_near(serial_scene, tmp_path, phase):
    original, motion, observed = serial_scene
    observed = parked_observation(observed)
    # Two disconnected collision shapes on the same frame touch opposite sides
    # without penetrating. The frame must be rejected as a whole.
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.053])))
    observed = replace(observed, obstacles=(panel, *observed.obstacles[1:]))
    backend = mixed_contact_backend(original, tmp_path)
    try:
        robot = backend._robot
        robot.update(robot.configuration(observed.positions))
        policy = make_policy(backend.config, motion, robot)
        start_contact_stage(policy, observed, phase)
        with pytest.raises(RuntimeError, match="no admitted inside contact frame"):
            update(policy, observed)
        assert not policy.admitted_frames
    finally:
        backend.close()


@pytest.mark.parametrize("has_admitted", [False, True])
def test_enter_to_contact_reselects_from_admitted_frames(serial_scene, tmp_path, has_admitted):
    original, motion, observed = serial_scene
    observed = parked_observation(observed)
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.053])))
    observed = replace(observed, obstacles=(panel, *observed.obstacles[1:]))
    backend = mixed_contact_backend(original, tmp_path, with_admitted_frame=has_admitted)
    try:
        robot = backend._robot
        robot.update(robot.configuration(observed.positions))
        policy = make_policy(backend.config, motion, robot)
        start_contact_stage(policy, observed, "enter")
        policy.started, policy.direction, policy.progress_angle = 0., 1, 0.
        policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
        policy.certified_angle = policy.stationary_angle = observed.measured_angle
        policy.stationary_since = 0.
        policy.waypoints = [{policy.pull.frame: robot.pose(policy.pull.frame),
                             policy.push.frame: robot.pose(policy.push.frame)}]
        policy.transfer_path = StageTransferStub(policy)
        if not has_admitted:
            with pytest.raises(RuntimeError, match="no admitted inside contact frame"):
                update(policy, replace(observed, timestamp=.3))
            assert policy.phase == "contact" and not policy.admitted_frames
            return
        update(policy, replace(observed, timestamp=.3))
        assert policy.admitted_frames == frozenset({"admitted_finger"})
        assert policy.contact_frame == "admitted_finger"
        assert policy.region_distance > policy.config.alignment_tolerance_m
        assert policy.phase == "contact", "An inadmissible nearest collider cannot establish a push."
    finally:
        backend.close()


@pytest.mark.parametrize("direction", [-1, 1])
def test_push_rejects_direct_overshoot_before_finish(serial_scene, direction):
    backend, motion, observed = serial_scene
    observed = parked_observation(observed)
    # Flipping the hinge axis and requested direction together preserves the
    # physical opening moment and exercises both signed-angle conventions.
    if direction < 0:
        motion = replace(motion, door=replace(motion.door, target_angle_rad=-motion.door.target_angle_rad))
        observed = replace(observed, hinge_axis=-observed.hinge_axis)
    policy = make_policy(backend.config, motion, backend._robot)
    start_contact_stage(policy, observed, "push")
    policy.started, policy.direction, policy.progress_angle = 0., direction, 0.
    policy.waiting_world = observed.world_from_model*backend._robot.pose(policy.push.frame)
    overshot = replace(observed, timestamp=.1,
                       measured_angle=motion.door.target_angle_rad+direction*.02)
    with pytest.raises(RuntimeError, match="overshot"):
        update(policy, overshot, delta=-direction*.01)
    assert not policy.complete


def test_clear_cartesian_gap_but_unreachable_arm_does_not_release(serial_scene):
    original, motion, observed = serial_scene
    config = replace(original.config, safe_distance=.01)
    backend = WholeBodyQPBackend(config)
    execution = backend.start()
    try:
        panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.075])))
        observed = replace(observed, obstacles=(panel, *observed.obstacles[1:]))
        backend._robot.update(backend._robot.configuration(observed.positions))
        policy = make_policy(config, motion, backend._robot)
        policy.planner = BoundedFramePlanner(backend._robot, execution, config,
                                             max_steps=80, no_progress_steps=12)
        policy.held_positions = {"grip": observed.positions["grip"]}
        # The helper has only an X prismatic coordinate. The direct target
        # lies in unobstructed space but requires a Z displacement of 10 mm.
        from fastsim_plugin_mission.task.motions.door_entry_routes import entry_routes

        routes = entry_routes(backend._robot, policy.push.frame, policy.push_body_geometry, panel,
                              policy.region, np.array([0., 0., 1.]), observed.hinge_pose,
                              observed.hinge_axis, 1., config.safe_distance+config.alignment_tolerance_m)
        assert abs(routes[0][-1].translation[2]) > config.alignment_tolerance_m
        assert routes[0][-1].translation[2] > -.025 + .003 + config.safe_distance
        update(policy, observed)
        assert policy.phase == "settle" and not policy.release_targets
        finish_held_preflight(policy, observed)
        assert policy.phase == "pull"
        assert not policy.release_targets and not policy.inside_path_clear
        assert policy.plan_status in {"no_progress", "step_budget", "withdrawal_no_progress", "withdrawal_step_budget"}
    finally:
        execution.close()
        backend.close()


def test_waiting_hand_has_world_pose_target_and_its_arm_is_not_locked(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    monkeypatch.setattr(BoundedFramePlanner, "plan", rejected_plan)
    execution = start_door(backend, motion)
    session = execution._prepared_solver
    original_step = session.step
    problems = []

    def capture(problem):
        problems.append(problem)
        return original_step(problem)

    session.step = capture
    try:
        execution.step(observed)
        problem = problems[-1]
        policy_frame = execution.handoff.push.frame
        assert policy_frame in problem.frame_targets
        waiting_world = observed.world_from_model * problem.frame_targets[policy_frame]
        expected = observed.world_from_model * backend._robot.pose(policy_frame)
        np.testing.assert_allclose(waiting_world.homogeneous, expected.homogeneous)
        assert "left_x" not in problem.held_positions
        # A changed model reference must preserve this physical world pose.
        moved_root = pin.SE3(pin.rpy.rpyToMatrix(0., 0., .02), np.array([.01, 0., 0.]))
        policy = execution.handoff
        shifted = replace(observed, timestamp=.1, world_from_model=moved_root)
        update(policy, shifted)
        np.testing.assert_allclose((moved_root*policy.frame_targets[policy_frame]).homogeneous,
                                   expected.homogeneous)
    finally:
        execution.close()


def test_nonzero_pull_point_does_not_displace_initial_frame_target(serial_scene, monkeypatch):
    original, motion, observed = serial_scene
    pull = replace(original.config.effectors["right_tip"], point=(.02, -.01, .015))
    config = replace(original.config, effectors={**original.config.effectors, "right_tip": pull})
    backend = WholeBodyQPBackend(config)
    monkeypatch.setattr(BoundedFramePlanner, "plan", rejected_plan)
    execution = start_door(backend, motion)
    session = execution._prepared_solver
    original_step = session.step
    problems = []

    def capture(problem):
        problems.append(problem)
        return original_step(problem)

    session.step = capture
    try:
        backend._robot.update(backend._robot.configuration(observed.positions))
        measured = backend._robot.pose(pull.frame)
        execution.step(observed)
        target = problems[-1].frame_targets[pull.frame]
        assert isinstance(target, pin.SE3)
        # At startup angular lookahead is zero: an offset contact point must
        # not be mistaken for the origin of the full-frame SE3 target.
        np.testing.assert_allclose(target.homogeneous, measured.homogeneous, atol=1e-12)
    finally:
        execution.close()
        backend.close()


@pytest.mark.parametrize("translation_drift,yaw_drift", [(.01, 0.), (0., .03), (.01, .03)])
def test_retained_contact_does_not_reanchor_serial_grasp_target(serial_scene, tmp_path, monkeypatch,
                                                               translation_drift, yaw_drift):
    original, motion, observed = serial_scene
    path = tmp_path / "serial-yaw-grasp.urdf"
    source = Path(original.config.urdf_path).read_text().replace(
        '<joint name="right_x" type="prismatic"><parent link="base"/><child link="right"/>',
        '<link name="right_carrier"/>'
        '<joint name="right_x" type="prismatic"><parent link="base"/><child link="right_carrier"/>',
    )
    path.write_text(source.replace("</robot>", '''
      <joint name="right_yaw" type="revolute"><parent link="right_carrier"/><child link="right"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>'''))
    config = replace(original.config, urdf_path=str(path))
    backend = WholeBodyQPBackend(config)
    motion = replace(motion, free_joints=(*motion.free_joints, "right_yaw"))
    observed = replace(observed, positions={**observed.positions, "right_yaw": 0.})
    monkeypatch.setattr(BoundedFramePlanner, "plan", rejected_plan)
    execution = start_door(backend, motion)
    # This test isolates target construction. Contact retention is explicitly
    # mocked and is not evidence that a physical grasp survives these offsets.
    monkeypatch.setattr(execution._contact_witness, "observe", lambda obstacles: {
        "established": True, "retained": True, "gaps_m": {},
    })
    monkeypatch.setattr(execution, "_opening_lookahead", lambda *args: 0.)
    session = execution._prepared_solver
    original_step = session.step
    problems = []

    def capture(problem):
        problems.append(problem)
        return original_step(problem)

    session.step = capture
    try:
        backend._robot.update(backend._robot.configuration(observed.positions))
        initial_grasp = observed.door_pose.inverse() * backend._robot.pose(motion.ee)
        execution.step(observed)
        rotation = pin.rpy.rpyToMatrix(0., .04, 0.)
        pivot = observed.hinge_pose.translation
        door_motion = pin.SE3(rotation, pivot-rotation @ pivot)
        drifted = replace(observed, timestamp=.1, measured_angle=.04,
                          door_pose=door_motion*observed.door_pose,
                          positions={**observed.positions, "right_x": translation_drift, "right_yaw": yaw_drift})
        execution.step(drifted)
        target = problems[-1].frame_targets[motion.ee]
        expected = drifted.door_pose * initial_grasp
        np.testing.assert_allclose(target.homogeneous, expected.homogeneous, atol=1e-12)
        current = backend._robot.pose(motion.ee)
        assert not np.allclose(target.homogeneous, current.homogeneous, atol=1e-4)
    finally:
        execution.close()
        backend.close()


@pytest.mark.parametrize("plan_succeeds", [False, True])
def test_measured_release_restores_handle_avoidance_before_retreat_plan(serial_scene, monkeypatch, plan_succeeds):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    policy.phase = "release"
    policy.hold = backend._robot.pose(policy.pull.frame)
    policy.withdrawal = np.array([.02, 0., 0.])
    policy.certified_angle = observed.measured_angle
    policy.certificate = SimpleNamespace(steps=11)
    policy.entry_transfer_path = StageTransferStub(policy, policy.certificate)
    policy.stationary_since = observed.timestamp-.3
    policy.stationary_angle = observed.measured_angle
    # Isolate the stage boundary after a separate geometric release module
    # has certified clearance. This is not a physical release simulation.
    policy.release = SimpleNamespace(observe_progress=lambda *args, **kwargs: False,
                                     _update=lambda *args, **kwargs: True, targets={}, pose_offset=np.zeros(3),
                                     _measure_withdrawal=lambda *args: (.01, .01, [], True),
                                     handle_clearance=.01, other_clearance=.01, path_clear=True,
                                     progress_time=observed.timestamp)
    from fastsim_plugin_mission.task.motions import door_entry_routes, door_exit_routes

    # The separate exit module also certifies the measured corridor in this
    # stage-boundary fixture; geometry rejection is tested independently.
    retreat = policy.hold.copy()
    retreat.translation += policy.withdrawal
    # The fresh complete proof is separately admitted in this stage-boundary
    # fixture; the next capture still exercises the real withdrawal replan.
    monkeypatch.setattr(policy, "_fresh_release_compound", lambda *args: (retreat,))
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: ((retreat,),))
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", lambda *args: True)
    planned_obstacles = []

    def plan(start_q, targets, obstacles, held_positions):
        policy.planner.planning_runs += 1
        planned_obstacles.append(obstacles)
        return SimpleNamespace(success=plan_succeeds, status="succeeded" if plan_succeeds else "no_progress",
                               configurations=(start_q.copy(),), steps=1, duration_s=backend.config.dt)

    policy.planner = SimpleNamespace(plan=plan, planning_runs=0)
    hold, _, returned = update(policy, observed)
    assert policy.phase == "withdraw" and not policy.retreat_complete
    assert not planned_obstacles, "The clear capture must hold aperture before a potentially slow preflight."
    assert policy.withdrawal_plan_pending
    assert not policy.withdrawal_started and not policy.door_stationary
    assert policy.stationary_since is policy.stationary_angle is None
    np.testing.assert_allclose(hold.homogeneous, backend._robot.pose(policy.pull.frame).homogeneous)
    assert not np.allclose(hold.translation, policy.waypoints[0][policy.pull.frame].translation)
    handle, = [item for item in returned if item.name == motion.contact.geometry]
    assert not set(policy.pull.contact_frames) & handle.allowed_frames
    if plan_succeeds:
        _, _, returned = update(policy, replace(observed, timestamp=backend.config.dt))
        assert not policy.withdrawal_plan_pending and not policy.withdrawal_started
        handle, = [item for item in returned if item.name == motion.contact.geometry]
        assert not set(policy.pull.contact_frames) & handle.allowed_frames
        _, _, returned = update(policy, replace(observed, timestamp=.1))
        assert policy.capture_interval_s == pytest.approx(backend.config.dt)
        handle, = [item for item in returned if item.name == motion.contact.geometry]
        assert not set(policy.pull.contact_frames) & handle.allowed_frames
    else:
        with pytest.raises(RuntimeError, match="withdrawal rejected"):
            update(policy, replace(observed, timestamp=backend.config.dt))
    assert policy.primary_cleared
    assert len(planned_obstacles) == 1
    handle, = [item for item in planned_obstacles[0] if item.name == motion.contact.geometry]
    assert not set(policy.pull.contact_frames) & handle.allowed_frames
    assert set(policy.pull.contact_frames) <= observed.obstacles[1].allowed_frames


@pytest.mark.parametrize("door_drift", [0., .01])
def test_longer_postwithdrawal_plan_waits_without_replanning_or_false_movement_error(serial_scene, door_drift):
    backend, motion, observed = serial_scene
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.060])))
    handle = replace(observed.obstacles[1], pose=pin.SE3(np.eye(3), np.array([-.2, -.006, 0.])))
    observed = replace(observed, timestamp=.3, obstacles=(panel, handle))
    policy = make_policy(backend.config, motion, backend._robot)
    policy.phase = "withdraw"
    policy.started = policy.stage_started = policy.last_progress = 0.
    policy.last_time = 0.
    policy.primary_cleared = True
    policy.withdrawal_started = True
    policy.certified_angle = observed.measured_angle
    policy.hold = backend._robot.pose(policy.pull.frame)
    waiting = backend._robot.pose(policy.push.frame)
    policy.waiting_world = observed.world_from_model*waiting
    policy.waypoints = [{policy.pull.frame: policy.hold, policy.push.frame: waiting}]
    policy.transfer_path = StageTransferStub(policy)
    policy.stationary_since = 0.
    policy.stationary_angle = observed.measured_angle
    policy.predicted_duration_s = .1
    calls = []

    def longer_plan(start_q, targets, obstacles, held_positions):
        calls.append(targets)
        return SimpleNamespace(success=True, status="succeeded", configurations=(start_q.copy(),),
                               steps=500, duration_s=500*backend.config.dt,
                               completed_segments=len(targets))

    policy.planner = SimpleNamespace(plan=longer_plan, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kwargs: None))
    hold, tasks, _ = update(policy, observed)
    assert len(calls) == 1 and policy.predicted_duration_s > .1
    assert policy.phase == "withdraw" and policy.retreat_complete
    assert not policy.door_stationary and not tasks
    assert policy.entry_transfer_path.advances == 0 and policy.transfer_command_q is None
    np.testing.assert_allclose(hold.homogeneous, policy.hold.homogeneous)
    np.testing.assert_allclose(policy.frame_targets[policy.push.frame].homogeneous, waiting.homogeneous)
    if door_drift:
        with pytest.raises(RuntimeError, match="moved beyond"):
            update(policy, replace(observed, timestamp=.4, measured_angle=door_drift))
        return
    update(policy, replace(observed, timestamp=.4))
    assert policy.phase == "withdraw" and len(calls) == 1
    update(policy, replace(observed, timestamp=.61))
    assert policy.phase == "enter" and policy.door_stationary and len(calls) == 1


def test_serial_route_receives_fingers_for_destination_and_whole_tool_for_clearance(
    serial_scene, tmp_path, monkeypatch,
):
    from fastsim_plugin_mission.task.motions import door_entry_routes

    original, motion, observed = serial_scene
    path = tmp_path / "serial-finger-and-palm.urdf"
    path.write_text(Path(original.config.urdf_path).read_text().replace("</robot>", '''
      <link name="palm"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
      <joint name="palm_mount" type="fixed"><parent link="left"/><child link="palm"/>
        <origin xyz="0 .1 .1"/></joint></robot>'''))
    backend = WholeBodyQPBackend(replace(original.config, urdf_path=str(path)))
    seen = []

    def routes(robot, hand_frame, hand_geometry, *args, contact_geometry):
        seen.append(({robot.model.frames[item.parentFrame].name for item in hand_geometry},
                     {robot.model.frames[item.parentFrame].name for item in contact_geometry}))
        return ()

    monkeypatch.setattr(door_entry_routes, "entry_routes", routes)
    try:
        backend._robot.update(backend._robot.configuration(observed.positions))
        policy = make_policy(backend.config, motion, backend._robot)
        policy.planner = SimpleNamespace(planning_runs=0, execution=SimpleNamespace(reset=lambda **kwargs: None))
        update(policy, observed)
        assert seen == [({"left", "palm"}, {"left"})]*2
    finally:
        backend.close()


def install_timed_route(policy, monkeypatch, *, withdrawal_steps=7, entry_steps=11):
    """Isolate elapsed-time admission; native collision/reachability have separate tests."""
    from fastsim_plugin_mission.task.motions import door_entry_routes

    target = policy.robot.pose(policy.push.frame).copy()
    target.translation[0] += .1
    monkeypatch.setattr(door_entry_routes, "entry_routes", lambda *args, **kwargs: ((target,),))
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args, **kwargs: True)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", lambda *args: None)
    calls = []

    def plan(start_q, targets, obstacles, held_positions):
        policy.planner.planning_runs += 1
        steps = withdrawal_steps if not policy.retreat_complete and not calls else entry_steps
        calls.append(steps)
        return SimpleNamespace(success=True, status="succeeded", configurations=(start_q.copy(),),
                               steps=steps, duration_s=steps*policy.config.dt, completed_segments=len(targets))

    policy.planner = SimpleNamespace(plan=plan, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kwargs: None))
    return calls


@pytest.mark.parametrize("retreat_complete", [False, True])
@pytest.mark.parametrize("capture_ratio", [.5, 2.])
def test_unsupported_horizon_uses_observed_command_cadence(
    serial_scene, monkeypatch, retreat_complete, capture_ratio,
):
    backend, motion, observed = serial_scene
    if retreat_complete:
        observed = parked_observation(observed)
        backend._robot.update(backend._robot.configuration(observed.positions))
    policy = make_policy(backend.config, motion, backend._robot)
    policy.retreat_complete = retreat_complete
    if retreat_complete:
        policy.phase = "withdraw"
        policy.hold = backend._robot.pose(policy.pull.frame)
        policy.primary_cleared = True
        policy.certified_angle = observed.measured_angle
    calls = install_timed_route(policy, monkeypatch)
    policy.last_time = 0.
    observed = replace(observed, timestamp=capture_ratio*backend.config.dt)
    update(policy, observed)
    if not retreat_complete:
        finish_held_preflight(policy, observed)
    command_period = max(backend.config.dt, observed.timestamp)
    movement_steps = 11 if retreat_complete else 7+11
    release_steps = (0 if retreat_complete else
                     (policy.pull.open_joints["grip"]-observed.positions["grip"])
                     / (backend.config.alignment_tolerance_m*.0625))
    # Numerical duration counts dt-sized QP updates. Physics receives one such
    # command per captured state, which may take longer than the solver's dt.
    assert calls == ([11] if retreat_complete else [7, 11])
    assert policy.predicted_duration_s == pytest.approx((movement_steps+release_steps)*command_period)


def test_longer_capture_interval_rechecks_window_at_safe_withdrawn_pose(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    observed = parked_observation(observed)
    backend._robot.update(backend._robot.configuration(observed.positions))
    policy = make_policy(backend.config, motion, backend._robot)
    policy.phase = "withdraw"
    policy.hold = backend._robot.pose(policy.pull.frame)
    policy.retreat_complete = policy.primary_cleared = True
    policy.certified_angle = observed.measured_angle
    policy.last_time = 0.
    calls = install_timed_route(policy, monkeypatch, entry_steps=20)
    dt = backend.config.dt
    update(policy, replace(observed, timestamp=dt))
    update(policy, replace(observed, timestamp=2*dt))
    previous_horizon = policy.predicted_duration_s
    # The old quiet window would finish here, but this delayed observation also
    # reveals that the previously admitted unsupported travel takes longer.
    longer_interval = max(.2, 2*dt)+dt
    hold, tasks, _ = update(policy, replace(observed, timestamp=2*dt+longer_interval))
    assert policy.predicted_duration_s >= 20*longer_interval
    assert policy.predicted_duration_s > previous_horizon
    assert policy.phase == "withdraw" and not policy.door_stationary
    assert not tasks and calls == [20]
    np.testing.assert_allclose(hold.homogeneous, policy.hold.homogeneous)
    expected_waiting = observed.world_from_model.inverse()*policy.waiting_world
    np.testing.assert_allclose(policy.frame_targets[policy.push.frame].homogeneous, expected_waiting.homogeneous)


def start_certified_stage(policy, observed, phase):
    """Install a prior sampled certificate to isolate later cadence changes."""
    policy.robot.update(policy.robot.configuration(observed.positions))
    policy.phase = phase
    policy.started = policy.stage_started = policy.last_progress = 0.
    policy.last_time = 0.
    policy.progress_angle = observed.measured_angle
    policy.hold = policy.robot.pose(policy.pull.frame)
    policy.withdrawal = np.array([.02, 0., 0.])
    policy.waiting_world = observed.world_from_model*policy.robot.pose(policy.push.frame)
    policy.stationary_since = -.3
    policy.stationary_angle = policy.certified_angle = observed.measured_angle
    policy.certificate = SimpleNamespace(steps=20)
    policy.transfer_path = StageTransferStub(policy, SimpleNamespace(
        steps=20, configurations=(policy.robot.configuration(observed.positions),),
    )) if phase in {"withdraw", "enter"} else None
    policy.entry_transfer_path = StageTransferStub(policy, policy.certificate)
    policy.certified_motion_steps = 20
    policy.predicted_duration_s = 20*policy.config.dt
    policy.door_stationary = True


def test_release_cadence_growth_holds_measured_aperture_until_new_quiet_window(serial_scene):
    backend, motion, observed = serial_scene
    observed = replace(observed, positions={**observed.positions, "grip": .004})
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "release")
    calls = []
    policy.release = SimpleNamespace(
        observe_progress=lambda *args, **kwargs: False,
        _update=lambda *args, **kwargs: calls.append(args) or False,
        targets={"grip": .0045}, pose_offset=np.zeros(3), handle_clearance=0.,
        other_clearance=.01, path_clear=False, progress_time=0.,
    )
    period = 2*backend.config.dt
    hold, tasks, _ = update(policy, replace(observed, timestamp=period))
    assert policy.phase == "release" and not policy.door_stationary
    assert not calls and not tasks
    assert policy.release_targets == {"grip": .004}
    np.testing.assert_allclose(hold.homogeneous, policy.hold.homogeneous)
    # Equal subsequent intervals complete the new quiet window without another
    # artificial reset from floating-point subtraction of timestamps.
    for step in range(2, 8):
        update(policy, replace(observed, timestamp=step*period))
    assert policy.door_stationary and calls
    assert policy.release_targets == {"grip": .0045}
    assert policy.capture_interval_s == pytest.approx(period)


def test_release_drift_rejects_before_another_jaw_increment(serial_scene):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "release")
    calls = []
    policy.release = SimpleNamespace(observe_progress=lambda *args, **kwargs: False,
                                     _update=lambda *args, **kwargs: calls.append(args), progress_time=0.)
    with pytest.raises(RuntimeError, match="release clearance"):
        update(policy, replace(observed, timestamp=2*backend.config.dt, measured_angle=.02))
    assert not calls


def test_entry_cadence_growth_holds_current_world_pose_without_reporting_door_motion(serial_scene):
    backend, motion, observed = serial_scene
    observed = parked_observation(observed)
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "enter")
    policy.retreat_complete = policy.primary_cleared = True
    target = backend._robot.pose(policy.push.frame).copy()
    target.translation[0] += .1
    policy.waypoints = [{policy.pull.frame: policy.hold, policy.push.frame: target}]
    period = 3*backend.config.dt
    root = pin.SE3(np.eye(3), np.array([.3, .1, 0.]))*observed.world_from_model
    first = replace(observed, timestamp=period, world_from_model=root)
    hold, tasks, obstacles = update(policy, first)
    assert policy.phase == "enter" and not policy.door_stationary and not tasks
    assert len(policy.waypoints) == 1
    waiting_world = root*backend._robot.pose(policy.push.frame)
    np.testing.assert_allclose((root*policy.frame_targets[policy.push.frame]).homogeneous, waiting_world.homogeneous)
    handle, = [item for item in obstacles if item.name == motion.contact.geometry]
    assert not handle.allowed_frames & set(policy.pull.contact_frames)
    shifted_root = pin.SE3(np.eye(3), np.array([.03, 0., 0.]))*root
    later = replace(first, timestamp=period+backend.config.dt, world_from_model=shifted_root)
    update(policy, later)
    np.testing.assert_allclose((shifted_root*policy.frame_targets[policy.push.frame]).homogeneous,
                               waiting_world.homogeneous)
    assert policy.capture_interval_s == pytest.approx(period)
    # A completed renewed window resumes the timed reference, preserving the
    # distant endpoint without submitting it as a fresh large QP target.
    for step in range(1, 6):
        update(policy, replace(first, timestamp=later.timestamp+step*period))
    assert policy.phase == "enter" and policy.door_stationary
    np.testing.assert_allclose(policy.transfer_command_q, policy.transfer_path.current_q)
    np.testing.assert_allclose(policy.waypoints[-1][policy.push.frame].homogeneous, target.homogeneous)
    assert not np.allclose(policy.frame_targets[policy.push.frame].homogeneous, target.homogeneous)
    np.testing.assert_allclose(hold.homogeneous, policy.hold.homogeneous)


@pytest.mark.parametrize("angle,angular_speed", [(.02, 0.), (0., .1)])
def test_entry_rejects_actual_drift_or_excess_speed_despite_cadence_change(serial_scene, angle, angular_speed):
    backend, motion, observed = serial_scene
    observed = parked_observation(observed)
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "enter")
    policy.retreat_complete = policy.primary_cleared = True
    moving = replace(observed, timestamp=2*backend.config.dt, measured_angle=angle,
                     obstacles=tuple(replace(item, angular_velocity=np.array([0., angular_speed, 0.]))
                                     if item.name == motion.handoff.push_geometry else item
                                     for item in observed.obstacles))
    with pytest.raises(RuntimeError, match="released door moved"):
        update(policy, moving)


@pytest.mark.parametrize("role", ["pull", "push"])
def test_preset_cannot_silently_omit_contact_geometry_outside_its_tool(serial_scene, tmp_path, role):
    original, motion, _ = serial_scene
    path = tmp_path / "serial-external-contact.urdf"
    path.write_text(Path(original.config.urdf_path).read_text().replace("</robot>", '''
      <link name="outside_contact"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
      <joint name="outside_mount" type="fixed"><parent link="base"/><child link="outside_contact"/>
        <origin xyz="0 2 0"/></joint></robot>'''))
    name = motion.handoff.pull_effector if role == "pull" else motion.handoff.push_effector
    preset = original.config.effectors[name]
    preset = replace(preset, contact_frames=(*preset.contact_frames, "outside_contact"))
    config = replace(original.config, urdf_path=str(path),
                     effectors={**original.config.effectors, name: preset})
    if role == "pull":
        motion = replace(motion, contact=replace(motion.contact, robot_frames=preset.contact_frames))
    backend = WholeBodyQPBackend(config)
    try:
        # A real, collision-bearing frame passes name validation, but neither
        # tool's geometric sweep can include this unrelated robot branch.
        with pytest.raises(ValueError, match=r"contact.*(geometry|tool|subtree)"):
            SerialDoorHandoff(config, motion, backend._robot)
    finally:
        backend.close()


@pytest.mark.parametrize("planning_result", ["success", "no_route", "numerical_rejection"])
def test_planning_only_gap_does_not_set_command_cadence_but_later_control_delay_does(
    serial_scene, monkeypatch, planning_result,
):
    from fastsim_plugin_mission.task.motions import door_entry_routes

    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    calls = install_timed_route(policy, monkeypatch)
    if planning_result == "no_route":
        monkeypatch.setattr(door_entry_routes, "entry_routes", lambda *args, **kwargs: ())
    elif planning_result == "numerical_rejection":
        def reject(start_q, targets, obstacles, held_positions):
            policy.planner.planning_runs += 1
            calls.append("rejected")
            return rejected_plan(None, start_q, targets, obstacles, held_positions)
        policy.planner.plan = reject
    dt = backend.config.dt
    policy.last_time = 0.
    first = replace(observed, timestamp=dt)
    update(policy, first)
    assert policy.plan_attempts == 1
    assert not calls, "Geometric admission must first publish a physical hold."
    if planning_result != "no_route":
        first = finish_held_preflight(policy, first)
    assert bool(calls) == (planning_result != "no_route")
    horizon = policy.predicted_duration_s
    # This is fresh evidence after a potentially expensive preflight, with no
    # intervening physical command; it is not a slow execution sample.
    postplan = replace(observed, timestamp=first.timestamp+1.5)
    update(policy, postplan)
    assert policy.capture_interval_s == pytest.approx(dt)
    assert policy.predicted_duration_s == pytest.approx(horizon)
    assert policy.phase == ("settle" if planning_result == "success" else "pull")
    # Only the planning interval is excluded. The next actual command cycle is
    # slower, so all certified future command durations must grow accordingly.
    slower = replace(observed, timestamp=postplan.timestamp+2*dt)
    update(policy, slower)
    assert policy.capture_interval_s == pytest.approx(2*dt)
    assert policy.predicted_duration_s == pytest.approx(2*horizon)
    assert policy.last_time == slower.timestamp


def test_capture_after_planning_must_still_be_fresh(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    install_timed_route(policy, monkeypatch)
    update(policy, observed)
    with pytest.raises(ValueError, match="fresh measured states"):
        update(policy, observed)


def test_full_preflight_waits_for_fresh_held_stillness_and_cannot_open_in_its_capture(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    calls = install_timed_route(policy, monkeypatch)
    hold, _, _ = update(policy, observed)
    assert hold is not None and policy.phase == "settle"
    assert not calls and policy.certified_angle is None and not policy.release_targets
    np.testing.assert_allclose(hold.homogeneous, backend._robot.pose(policy.pull.frame).homogeneous)
    moving = replace(observed, timestamp=backend.config.dt,
                     obstacles=tuple(replace(item, angular_velocity=np.array([0., .1, 0.]))
                                     if item.name == motion.handoff.push_geometry else item
                                     for item in observed.obstacles))
    update(policy, moving)
    assert not calls and not policy.door_stationary and not policy.release_targets
    quiet = replace(observed, timestamp=2*backend.config.dt)
    update(policy, quiet)
    assert not calls, "A single quiet sample cannot admit the numerical search."
    fresh = finish_held_preflight(policy, quiet)
    assert calls == [7, 11] and policy.certified_angle == observed.measured_angle
    assert policy.phase == "settle" and not policy.release_targets
    assert policy.last_time == fresh.timestamp and policy._previous_capture_planned


def test_rejected_held_planning_interval_cannot_spend_resumed_pull_budget(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    install_timed_route(policy, monkeypatch)

    def reject(start_q, targets, obstacles, held_positions):
        policy.planner.planning_runs += 1
        return rejected_plan(None, start_q, targets, obstacles, held_positions)

    policy.planner.plan = reject
    update(policy, observed)
    planned = finish_held_preflight(policy, observed)
    assert policy.phase == "pull" and policy._previous_capture_holding_plan
    delayed = replace(observed, timestamp=planned.timestamp+25.)
    update(policy, delayed)
    assert policy.phase == "pull" and not policy.release_targets
    assert not policy._previous_capture_holding_plan
    expired = replace(observed, timestamp=delayed.timestamp+max(5., 100*backend.config.dt)+.01)
    with pytest.raises(RuntimeError, match="pull stalled"):
        update(policy, expired)


def test_settle_rejects_when_stillness_never_arrives_within_progress_budget(serial_scene):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "settle")
    period = backend.config.dt
    budget = max(5., 100*period)
    panel = replace(observed.obstacles[0], angular_velocity=np.array([0., .1, 0.]))
    moving = replace(observed, obstacles=(panel, *observed.obstacles[1:]))
    # Constant cadence isolates failure to settle from the separate cadence
    # estimator. Physical angle staying within clearance cannot bypass it.
    for step in range(1, round(budget/period)+1):
        update(policy, replace(moving, timestamp=step*period))
        assert policy.phase == "settle"
        assert not policy.release_targets
    with pytest.raises(RuntimeError, match="did not settle before release"):
        update(policy, replace(moving, timestamp=budget+period))
    assert not policy.primary_cleared


@pytest.mark.parametrize("phase", ["settle", "release"])
def test_held_stages_use_feedback_window_not_future_unsupported_duration(serial_scene, phase):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, phase)
    policy.certified_motion_steps = 5000
    policy.predicted_duration_s = 5000*backend.config.dt
    calls = []
    policy.release = SimpleNamespace(
        observe_progress=lambda *args, **kwargs: False,
        start=lambda state: None, _update=lambda *args, **kwargs: calls.append(args) or False,
        targets={"grip": .0005}, pose_offset=np.zeros(3), handle_clearance=0.,
        other_clearance=.01, path_clear=True, progress_time=0.,
    )
    panel = replace(observed.obstacles[0], angular_velocity=np.array([0., .0005, 0.]))
    update(policy, replace(observed, timestamp=backend.config.dt, obstacles=(panel, *observed.obstacles[1:])))
    # This measured rate is quiet over feedback, but would exceed clearance if
    # extrapolated over the unsupported path. A held jaw step is permitted.
    assert .0005*policy.predicted_duration_s > backend.config.alignment_tolerance_rad
    assert policy.door_stationary and policy.phase == "release"
    assert len(calls) == 1 and policy.release_targets == {"grip": .0005}


def test_cleared_hand_waits_for_new_unsupported_stillness_before_retreat(serial_scene):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = True
    policy.certified_motion_steps = 5000
    policy.predicted_duration_s = 5000*backend.config.dt
    policy.stationary_since = policy.stationary_angle = None
    retreat = policy.hold.copy()
    retreat.translation[0] += .02
    policy.waypoints = [{policy.pull.frame: retreat, policy.push.frame: backend._robot.pose(policy.push.frame)}]
    panel = replace(observed.obstacles[0], angular_velocity=np.array([0., .0005, 0.]))
    for step in range(1, 4):
        hold, tasks, _ = update(policy, replace(observed, timestamp=step*backend.config.dt,
                                               obstacles=(panel, *observed.obstacles[1:])))
        assert not policy.withdrawal_started and not policy.door_stationary and not tasks
        np.testing.assert_allclose(hold.homogeneous, policy.hold.homogeneous)
        assert len(policy.waypoints) == 1
    for step in range(4, 30):
        hold, _, _ = update(policy, replace(observed, timestamp=step*backend.config.dt))
        if policy.withdrawal_started:
            break
        np.testing.assert_allclose(hold.homogeneous, policy.hold.homogeneous)
    assert policy.withdrawal_started and policy.door_stationary
    assert policy.last_time-3*backend.config.dt >= max(.2, 2*backend.config.dt)
    np.testing.assert_allclose(policy.transfer_command_q, policy.transfer_path.current_q)
    np.testing.assert_allclose(policy.waypoints[-1][policy.pull.frame].homogeneous, retreat.homogeneous)


@pytest.mark.parametrize("retreat_complete", [False, True])
def test_withdrawal_cumulative_drift_is_rejected_before_follow_or_recertification(serial_scene, retreat_complete):
    backend, motion, observed = serial_scene
    if retreat_complete:
        observed = parked_observation(observed)
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = True
    policy.retreat_complete = retreat_complete
    policy.waypoints = [{policy.pull.frame: policy.hold, policy.push.frame: backend._robot.pose(policy.push.frame)}]
    # Instantaneous velocity is zero. A fresh path must not overwrite the old
    # reference and hide the accumulated physical displacement.
    with pytest.raises(RuntimeError, match="moved beyond the checked entry clearance"):
        update(policy, replace(observed, timestamp=backend.config.dt, measured_angle=.02))
    assert policy.certified_angle == observed.measured_angle
    assert len(policy.waypoints) == 1 and not policy.entry_revalidated


def test_started_withdrawal_rejects_new_unsupported_speed_risk(serial_scene):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = policy.withdrawal_started = True
    panel = replace(observed.obstacles[0], angular_velocity=np.array([0., .1, 0.]))
    with pytest.raises(RuntimeError, match="moved during checked withdrawal"):
        update(policy, replace(observed, timestamp=backend.config.dt, obstacles=(panel, *observed.obstacles[1:])))


def test_postrelease_stillness_wait_has_progress_deadline(serial_scene):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = True
    panel = replace(observed.obstacles[0], angular_velocity=np.array([0., .1, 0.]))
    budget = max(5., 100*backend.config.dt)
    for step in range(1, round(budget/backend.config.dt)+1):
        update(policy, replace(observed, timestamp=step*backend.config.dt,
                               obstacles=(panel, *observed.obstacles[1:])))
        assert not policy.withdrawal_started
    with pytest.raises(RuntimeError, match="did not settle before checked withdrawal"):
        update(policy, replace(observed, timestamp=budget+backend.config.dt,
                               obstacles=(panel, *observed.obstacles[1:])))


def test_finish_requires_fresh_feedback_window_independent_of_old_entry_horizon(serial_scene):
    backend, motion, observed = serial_scene
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.054])),
                    angular_velocity=np.array([0., .0005, 0.]))
    observed = replace(observed, measured_angle=motion.door.target_angle_rad,
                       obstacles=(panel, *observed.obstacles[1:]))
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "push")
    policy.certified_motion_steps = 5000
    policy.predicted_duration_s = 5000*backend.config.dt
    update(policy, replace(observed, timestamp=backend.config.dt))
    assert policy.phase == "finish" and not policy.complete
    assert policy.stationary_since is policy.stationary_angle is None
    for step in range(2, 30):
        update(policy, replace(observed, timestamp=step*backend.config.dt))
        if policy.complete:
            break
    assert policy.complete and policy.door_stationary
    assert policy.last_time-2*backend.config.dt >= max(.2, 2*backend.config.dt)


def test_successful_preflight_requires_explicit_timed_transfer_factory(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = SerialDoorHandoff(backend.config, motion, backend._robot)
    calls = install_timed_route(policy, monkeypatch)
    update(policy, observed)
    with pytest.raises(RuntimeError, match="requires a timed transfer factory"):
        finish_held_preflight(policy, observed)
    assert calls == [7, 11]
    assert policy.phase == "settle" and not policy.release_targets
    assert policy.transfer_path is policy.transfer_command_q is None


def test_preflight_budget_counts_timed_samples_for_both_paths(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    install_timed_route(policy, monkeypatch)
    timed = []

    def factory(plan):
        path = StageTransferStub(policy, plan)
        path.sample_count = plan.steps*3+1
        timed.append(path)
        return path

    policy.transfer_factory = factory
    update(policy, observed)
    finish_held_preflight(policy, observed)
    assert sorted(path.sample_count for path in timed) == [22, 34]
    assert policy.certified_motion_steps == 56
    assert policy.predicted_duration_s == pytest.approx((56+policy.certified_release_steps)*backend.config.dt)
    assert policy.entry_transfer_path in timed and policy.transfer_path is None


def test_timed_entry_emits_one_checked_sample_and_discards_it_when_paused(serial_scene):
    backend, motion, observed = serial_scene
    observed = parked_observation(observed)
    policy = make_policy(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "enter")
    policy.primary_cleared = policy.retreat_complete = True
    distant = backend._robot.pose(policy.push.frame).copy()
    distant.translation[0] += .2
    policy.waypoints = [{policy.pull.frame: policy.hold, policy.push.frame: distant}]
    sample = backend._robot.configuration({**observed.positions, "left_x": observed.positions["left_x"]+.001})
    calls = []

    def advance(actual_q, obstacles, held_positions, planner, timestamp):
        calls.append((actual_q.copy(), obstacles, timestamp))
        policy.transfer_path.current_q = sample
        return sample

    policy.transfer_path = SimpleNamespace(current_q=backend._robot.configuration(observed.positions),
                                           complete=False, advance=advance)
    update(policy, replace(observed, timestamp=backend.config.dt))
    assert len(calls) == 1
    np.testing.assert_allclose(policy.transfer_command_q, sample)
    assert policy.frame_targets[policy.push.frame].translation[0] == pytest.approx(.201)
    handle, = [item for item in calls[0][1] if item.name == motion.contact.geometry]
    assert not handle.allowed_frames & set(policy.pull.contact_frames)
    # A genuinely longer command cycle renews stillness. The old sample must
    # not remain a new command or advance the timed path during the pause.
    update(policy, replace(observed, timestamp=4*backend.config.dt))
    assert not policy.door_stationary and policy.transfer_command_q is None
    assert len(calls) == 1 and len(policy.waypoints) == 1


def test_native_timed_entry_follows_certified_configurations_before_contact(serial_scene):
    from fastsim_plugin_mission.task.motions.timed_joint_path import TimedJointPath

    backend, motion, observed = serial_scene
    handle = replace(observed.obstacles[1], pose=pin.SE3(np.eye(3), np.array([-.2, -.006, 0.])))
    observed = replace(observed, obstacles=(observed.obstacles[0], handle))
    policy = SerialDoorHandoff(backend.config, motion, backend._robot)
    start_certified_stage(policy, observed, "enter")
    policy.retreat_complete = policy.primary_cleared = True
    waiting = backend._robot.pose(policy.push.frame).copy()
    endpoint = waiting.copy()
    endpoint.translation[0] += .04
    goals = {policy.pull.frame: policy.hold, policy.push.frame: endpoint}
    numerical = backend.start()
    planner = BoundedFramePlanner(backend._robot, numerical, backend.config)
    try:
        q = backend._robot.configuration(observed.positions)
        plan = planner.plan(q, (goals,), observed.obstacles, {"grip": 0.})
        assert plan.success
        limits = {quantity: dict.fromkeys(backend._robot.independent, value)
                  for quantity, value in (("velocity", .5), ("acceleration", 2.), ("jerk", 10.))}
        path = TimedJointPath(backend._robot, plan, limits, backend.config)
        policy.transfer_path, policy.planner, policy.waypoints = path, planner, [goals]
        policy.held_positions = {"grip": 0.}
        policy.certified_motion_steps = path.sample_count
        policy.predicted_duration_s = path.sample_count*backend.config.dt
        first = replace(observed, timestamp=backend.config.dt)
        update(policy, first)
        assert path.index == 1 and policy.phase == "enter"
        assert backend._robot.positions(policy.transfer_command_q)["left_x"] < endpoint.translation[0]-.01
        measured = first
        final_sent_without_completion = False
        for tick in range(2, path.sample_count+5):
            # Ideal native kinematic following isolates path/stage integration;
            # this is not evidence about physical servo tracking.
            measured = replace(measured, timestamp=tick*backend.config.dt,
                               positions=backend._robot.positions(policy.transfer_command_q))
            update(policy, measured)
            if path.index == path.sample_count and not path.complete:
                final_sent_without_completion = True
                assert policy.phase == "enter" and policy.transfer_command_q is not None
            if policy.phase != "enter":
                break
        assert final_sent_without_completion and path.complete and policy.inside_complete
        assert policy.phase in {"contact", "push"}
        assert policy.transfer_path is policy.transfer_command_q is None
        assert not policy.waypoints
    finally:
        numerical.close()
        planner.obstacle_window.close()
