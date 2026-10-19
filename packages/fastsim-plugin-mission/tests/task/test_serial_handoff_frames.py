"""Serial transfer targets remain physical world poses across model references."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from tests.task.test_serial_handoff import make_policy
from tests.task.test_serial_handoff import release_scene as _release_scene
from tests.task.test_serial_handoff import scene as _scene
from tests.task.test_serial_handoff import serial_scene as _serial_scene

from fastsim_plugin_mission.task.motions import door_entry_routes
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")

scene = _scene
release_scene = _release_scene
serial_scene = _serial_scene


@pytest.fixture
def mobile_serial_scene(serial_scene, tmp_path):
    original, motion, observed = serial_scene
    path = tmp_path / "mobile-serial-hands.urdf"
    source = Path(original.config.urdf_path).read_text().replace(
        '<child link="right"/>', '<child link="pull_slide"/>'
    )
    source = source.replace("</robot>", '''
      <link name="world"/><link name="mobile_x"/><link name="mobile_y"/><link name="pull_slide"/>
      <joint name="carrier_x" type="prismatic"><parent link="world"/><child link="mobile_x"/>
        <axis xyz="1 0 0"/><limit lower="-2" upper="2" effort="10" velocity="1"/></joint>
      <joint name="carrier_y" type="prismatic"><parent link="mobile_x"/><child link="mobile_y"/>
        <axis xyz="0 1 0"/><limit lower="-2" upper="2" effort="10" velocity="1"/></joint>
      <joint name="carrier_yaw" type="revolute"><parent link="mobile_y"/><child link="base"/>
        <axis xyz="0 0 1"/><limit lower="-3" upper="3" effort="10" velocity="1"/></joint>
      <joint name="pull_z" type="prismatic"><parent link="pull_slide"/><child link="right"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
    path.write_text(source)
    backend = WholeBodyQPBackend(replace(original.config, urdf_path=str(path)))
    observed = replace(observed, positions={**observed.positions, "carrier_x": 0., "carrier_y": 0.,
                                           "carrier_yaw": 0., "pull_z": 0.})
    try:
        yield backend, motion, observed
    finally:
        backend.close()


def advance(policy, observed):
    policy.robot.update(policy.robot.configuration(observed.positions))
    model_from_world = observed.world_from_model.inverse()
    hold, _, _ = policy.update(
        observed, observed.secondary_goals[0], policy.robot.pose(policy.pull.frame),
        model_from_world.rotation @ observed.hinge_axis,
        model_from_world * observed.hinge_pose, .01,
    )
    return {policy.pull.frame: hold, **policy.frame_targets}


def enter_stage(backend, motion, observed, phase, monkeypatch):
    """Exercise real stage transitions; numerical/clearance admission is separate."""
    def routes(robot, hand_frame, *args, **kwargs):
        target = robot.pose(hand_frame).copy()
        target.translation += np.array([.06, 0., .02])
        return ((target,),)

    monkeypatch.setattr(door_entry_routes, "entry_routes", routes)
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", lambda *args: None)
    policy = make_policy(backend.config, motion, backend._robot)
    def plan(q, targets, obstacles, held):
        policy.planner.planning_runs += 1
        # This toy pull arm has only X/Z motion. Its shared Y carrier is held
        # during transfer; the stub must not report a Y-only exit as reachable.
        # Other numerical/path checks are covered by native planner tests.
        policy.robot.update(q)
        reachable = abs(targets[0][policy.pull.frame].translation[1]
                        - policy.robot.pose(policy.pull.frame).translation[1]) <= backend.config.alignment_tolerance_m
        return SimpleNamespace(
            success=reachable, status="succeeded" if reachable else "no_progress",
            configurations=(q.copy(),), steps=1,
            duration_s=backend.config.dt, completed_segments=len(targets),
        )

    policy.planner = SimpleNamespace(plan=plan, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kwargs: None))
    release = SimpleNamespace(observe_progress=lambda *args, **kwargs: False,
                              _physical_opening_step=policy.release._physical_opening_step,
                              _measure_withdrawal=lambda *args: (.01, .01, [], True),
                              targets={}, pose_offset=np.zeros(3), handle_clearance=.01,
                              other_clearance=.01, path_clear=True, progress_time=observed.timestamp)
    release.start = lambda state: setattr(release, "progress_time", state.timestamp)
    release._update = lambda *args, **kwargs: phase != "release"
    policy.release = release
    targets = advance(policy, observed)
    assert policy.phase == "settle"
    if phase == "settle":
        from tests.task.test_serial_handoff import finish_held_preflight

        observed = finish_held_preflight(policy, observed)
        return policy, observed, policy.frame_targets
    for _ in range(30):
        observed = replace(observed, timestamp=observed.timestamp+backend.config.dt)
        targets = advance(policy, observed)
        if policy.phase == ("release" if phase == "release" else "withdraw"):
            break
    if phase == "release":
        assert policy.phase == "release"
        return policy, observed, targets
    assert policy.phase == "withdraw" and not policy.retreat_complete
    if phase == "withdraw":
        return policy, observed, targets
    for _ in range(30):
        observed = replace(observed, timestamp=observed.timestamp+backend.config.dt)
        targets = advance(policy, observed)
        if policy.withdrawal_started:
            break
    assert policy.withdrawal_started
    retreat = policy.waypoints[-1][policy.pull.frame]
    measured = policy.robot.pose(policy.pull.frame)
    movement = retreat.translation - measured.translation
    assert abs(movement[1]) < 1e-9
    observed = replace(observed, timestamp=observed.timestamp+backend.config.dt,
                       positions={**observed.positions, "right_x": observed.positions["right_x"]+float(movement[0]),
                                  "pull_z": observed.positions["pull_z"]+float(movement[2])})
    targets = advance(policy, observed)
    assert policy.phase == "withdraw" and policy.retreat_complete
    observed = replace(observed, timestamp=observed.timestamp+backend.config.dt)
    targets = advance(policy, observed)
    assert policy.phase == "enter" and policy.retreat_complete
    return policy, observed, targets


def reexpress(observed, world_from_model):
    """Change coordinates while retaining every measured physical world pose."""
    model_change = world_from_model.inverse()*observed.world_from_model
    positions = observed.positions
    base = pin.SE3(pin.rpy.rpyToMatrix(0., 0., positions["carrier_yaw"]),
                   np.array([positions["carrier_x"], positions["carrier_y"], 0.]))
    base = model_change*base
    return replace(
        observed, world_from_model=world_from_model,
        positions={**positions, "carrier_x": float(base.translation[0]), "carrier_y": float(base.translation[1]),
                   "carrier_yaw": float(np.arctan2(base.rotation[1, 0], base.rotation[0, 0]))},
        obstacles=tuple(replace(obstacle, pose=model_change*obstacle.pose,
                                linear_velocity=model_change.rotation @ obstacle.linear_velocity,
                                angular_velocity=model_change.rotation @ obstacle.angular_velocity)
                        for obstacle in observed.obstacles),
        world_filter_center=model_change.act(observed.world_filter_center),
    )


@pytest.mark.parametrize("phase", ["settle", "withdraw", "enter"])
@pytest.mark.parametrize("translation,yaw", [((.03, -.02, 0.), 0.), ((0., 0., 0.), .15),
                                            ((.03, -.02, 0.), .15)])
def test_timed_certificate_rejects_changed_model_reference(mobile_serial_scene, monkeypatch,
                                                          phase, translation, yaw):
    backend, motion, observed = mobile_serial_scene
    policy, observed, _ = enter_stage(backend, motion, observed, phase, monkeypatch)
    root = pin.SE3(pin.rpy.rpyToMatrix(0., 0., yaw), np.array(translation))*observed.world_from_model
    changed = reexpress(replace(observed, timestamp=observed.timestamp+backend.config.dt), root)
    with pytest.raises(RuntimeError, match="model reference changed; replanning is required"):
        advance(policy, changed)
    assert policy.phase == phase
    assert policy.transfer_command_q is None


def test_timed_reference_change_is_cumulative_not_per_capture(mobile_serial_scene, monkeypatch):
    backend, motion, observed = mobile_serial_scene
    policy, observed, _ = enter_stage(backend, motion, observed, "enter", monkeypatch)
    initial = observed.world_from_model
    for step in range(1, 3):
        root = pin.SE3(np.eye(3), np.array([step*.4*backend.config.alignment_tolerance_m, 0., 0.]))*initial
        changed = reexpress(replace(observed, timestamp=observed.timestamp+step*backend.config.dt), root)
        advance(policy, changed)
    root = pin.SE3(np.eye(3), np.array([1.2*backend.config.alignment_tolerance_m, 0., 0.]))*initial
    changed = reexpress(replace(observed, timestamp=observed.timestamp+3*backend.config.dt), root)
    with pytest.raises(RuntimeError, match="model reference changed; replanning is required"):
        advance(policy, changed)


@pytest.mark.parametrize("phase", ["settle", "withdraw", "enter"])
def test_fixed_model_reference_and_bounded_base_drift_keep_world_targets(mobile_serial_scene, monkeypatch, phase):
    backend, motion, observed = mobile_serial_scene
    policy, observed, targets = enter_stage(backend, motion, observed, phase, monkeypatch)
    expected = {frame: observed.world_from_model*pose for frame, pose in targets.items()}
    previous = policy.robot.pose(policy.pull.frame).copy()
    moved = replace(observed, timestamp=observed.timestamp+backend.config.dt,
                     positions={**observed.positions, "carrier_x": .0003, "carrier_y": -.0002,
                                "carrier_yaw": .0015})
    actual = advance(policy, moved)
    assert policy.phase == phase
    assert np.linalg.norm(policy.robot.pose(policy.pull.frame).translation-previous.translation) > .0001
    for frame in expected:
        np.testing.assert_allclose((moved.world_from_model*actual[frame]).homogeneous,
                                   expected[frame].homogeneous, atol=1e-12)


@pytest.mark.parametrize("phase", ["settle", "release", "withdraw"])
def test_fixed_model_reference_rejects_large_physical_carrier_motion(mobile_serial_scene, monkeypatch, phase):
    backend, motion, observed = mobile_serial_scene
    policy, observed, _ = enter_stage(backend, motion, observed, phase, monkeypatch)
    reference = dict(policy.carrier_positions)
    moved = replace(observed, timestamp=observed.timestamp+backend.config.dt,
                    positions={**observed.positions, "carrier_x": .03, "carrier_y": -.02, "carrier_yaw": .015})
    with pytest.raises(RuntimeError, match="shared carrier drift exceeded tolerance"):
        advance(policy, moved)
    assert policy.phase == phase and policy.carrier_positions == reference
    assert policy.transfer_command_q is None


def test_measured_withdrawal_releases_carrier_only_for_entry(mobile_serial_scene, monkeypatch):
    backend, motion, observed = mobile_serial_scene
    policy, observed, targets = enter_stage(backend, motion, observed, "enter", monkeypatch)
    assert policy.retreat_complete and not policy.carrier_positions
    assert not set(policy.carrier_joints) & set(policy._transfer_holds(observed))
    expected = {frame: observed.world_from_model*pose for frame, pose in targets.items()}
    # Carrier motion is permitted after withdrawal, with arm compensation
    # preserving both tools' physical world references.
    moved = replace(observed, timestamp=observed.timestamp+backend.config.dt,
                    positions={**observed.positions, "carrier_x": .03,
                               "right_x": observed.positions["right_x"]-.03,
                               "left_x": observed.positions["left_x"]-.03})
    actual = advance(policy, moved)
    assert policy.phase == "enter" and not policy.carrier_positions
    for frame in expected:
        np.testing.assert_allclose((moved.world_from_model*actual[frame]).homogeneous,
                                   expected[frame].homogeneous, atol=1e-12)


def test_entry_keeps_explicit_carrier_holds(mobile_serial_scene):
    backend, motion, observed = mobile_serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    policy.held_positions = {"carrier_x": 0., "grip": 0.}
    policy.carrier_positions = {name: 0. for name in policy.carrier_joints}
    policy._transition("enter", observed.timestamp)
    assert not policy.carrier_positions
    assert policy._transfer_holds(observed) == {name: observed.positions[name]
                                              for name in policy.held_positions}


def test_preflight_freezes_exit_carrier_and_frees_entry_carrier(mobile_serial_scene, monkeypatch):
    backend, motion, observed = mobile_serial_scene
    policy = make_policy(backend.config, motion, backend._robot)
    policy.held_positions = {"grip": observed.positions["grip"]}
    calls = []

    def plan(q, targets, obstacles, held):
        calls.append(dict(held))
        return SimpleNamespace(success=True, status="succeeded", configurations=(q.copy(),), steps=1)

    target = backend._robot.pose(policy.push.frame).copy()
    monkeypatch.setattr(policy, "_clear_entry_routes", lambda *args: ((target,),))
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    monkeypatch.setattr(policy, "_exit_routes",
                        lambda *args, **kwargs: ((backend._robot.pose(policy.pull.frame).copy(),),))
    policy.planner = SimpleNamespace(plan=plan, execution=SimpleNamespace(reset=lambda **kwargs: None))
    policy.waiting_world = observed.world_from_model*backend._robot.pose(policy.push.frame)
    panel = observed.obstacles[0]
    assert policy._plan_entry(observed, panel, np.array([0., 0., 1.]), observed.hinge_pose,
                              observed.hinge_axis, 1., backend._robot.pose(policy.pull.frame), observed.obstacles)
    assert len(calls) == 2
    assert set(calls[0]) == {"grip", *policy.carrier_joints}
    assert calls[1] == {"grip": observed.positions["grip"]}


def test_release_without_safety_correction_does_not_reanchor_to_measured_drift(mobile_serial_scene, monkeypatch):
    backend, motion, observed = mobile_serial_scene
    policy, observed, targets = enter_stage(backend, motion, observed, "release", monkeypatch)
    expected = observed.world_from_model*targets[policy.pull.frame]
    for step in range(1, 4):
        observed = replace(observed, timestamp=observed.timestamp+backend.config.dt,
                           positions={**observed.positions, "right_x": step*.0003})
        actual = advance(policy, observed)
        assert policy.phase == "release"
        assert np.linalg.norm(policy.robot.pose(policy.pull.frame).translation-expected.translation) > 0.
        np.testing.assert_allclose((observed.world_from_model*actual[policy.pull.frame]).homogeneous,
                                   expected.homogeneous, atol=1e-12)


def test_release_preserves_explicit_safe_pose_correction(mobile_serial_scene, monkeypatch):
    backend, motion, observed = mobile_serial_scene
    policy, observed, _ = enter_stage(backend, motion, observed, "release", monkeypatch)
    policy.release.pose_offset = np.array([.001, 0., 0.])
    observed = replace(observed, timestamp=observed.timestamp+backend.config.dt,
                       positions={**observed.positions, "right_x": .0003})
    policy.robot.update(policy.robot.configuration(observed.positions))
    corrected = policy.robot.pose(policy.pull.frame).copy()
    corrected.translation += policy.release.pose_offset
    actual = advance(policy, observed)
    assert policy.phase == "release"
    np.testing.assert_allclose((observed.world_from_model*actual[policy.pull.frame]).homogeneous,
                               (observed.world_from_model*corrected).homogeneous, atol=1e-12)
    # Once the local clearance request ends, retain the accepted corrected pose.
    policy.release.pose_offset = np.zeros(3)
    observed = replace(observed, timestamp=observed.timestamp+backend.config.dt,
                       positions={**observed.positions, "right_x": .0006})
    actual = advance(policy, observed)
    np.testing.assert_allclose((observed.world_from_model*actual[policy.pull.frame]).homogeneous,
                               (observed.world_from_model*corrected).homogeneous, atol=1e-12)
