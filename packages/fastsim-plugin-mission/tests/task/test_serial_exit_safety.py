"""Serial transfer rejects stale exit/carrier certificates and bounds search."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from tests.task import test_serial_handoff as fixtures

from fastsim_plugin_mission.task.motions import door_entry_routes, door_exit_routes
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene


def proposals(policy, count, frame=None):
    frame = policy.pull.frame if frame is None else frame
    measured = policy.robot.pose(frame)
    result = []
    for index in range(count):
        target = measured.copy()
        target.translation[index % 3] += .02 * (index+1)
        result.append((target,))
    return tuple(result)


def fake_plan(q, targets, success=True):
    return SimpleNamespace(success=success, status="succeeded" if success else "no_progress",
                           configurations=(q.copy(),), steps=1, duration_s=.02,
                           completed_segments=len(targets))


def test_failed_direction_does_not_prevent_another_exit_preflight(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    exits = proposals(policy, 2)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args, **kwargs: exits)
    monkeypatch.setattr(door_entry_routes, "entry_routes",
                        lambda *args, **kwargs: proposals(policy, 1, policy.push.frame))
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", lambda *args: None)
    calls = []

    def plan(q, targets, obstacles, held):
        policy.planner.planning_runs += 1
        calls.append(targets)
        return fake_plan(q, targets, success=len(calls) > 1)

    policy.planner = SimpleNamespace(plan=plan, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kwargs: None))
    fixtures.update(policy, observed)
    assert not calls and policy.plan_status == "holding_before_preflight"
    fixtures.finish_held_preflight(policy, observed)
    assert policy.phase == "settle" and len(calls) == 3
    expected = exits[1][0].translation - backend._robot.pose(policy.pull.frame).translation
    np.testing.assert_allclose(policy.withdrawal, expected)
    assert policy.inside_path_clear and not policy.release_targets


def test_combined_exit_entry_search_has_twenty_full_robot_run_budget(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    exits, entries = proposals(policy, 12), proposals(policy, 20, policy.push.frame)
    waiting = backend._robot.pose(policy.push.frame)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args, **kwargs: exits)
    monkeypatch.setattr(door_entry_routes, "entry_routes", lambda *args, **kwargs: entries)
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", lambda *args: None)
    calls = []

    def plan(q, targets, obstacles, held):
        policy.planner.planning_runs += 1
        is_withdrawal = np.allclose(targets[0][policy.push.frame].translation, waiting.translation)
        calls.append(is_withdrawal)
        return fake_plan(q, targets, success=is_withdrawal)

    policy.planner = SimpleNamespace(plan=plan, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kwargs: None))
    fixtures.update(policy, observed)
    fixtures.finish_held_preflight(policy, observed)
    assert len(calls) == 20 and sum(calls) == 4
    assert policy.phase == "pull" and not policy.primary_cleared
    assert not policy.carrier_positions and not policy.release_targets


@pytest.mark.parametrize("has_alternative", [False, True])
def test_partial_release_uses_a_measured_alternative_or_refuses_to_declare_exit(
    serial_scene, monkeypatch, has_alternative,
):
    backend, motion, observed = serial_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, "release")
    exits = proposals(policy, 2)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: exits if has_alternative else ())
    checked = []

    def clear(robot, frame, geometry, route, obstacles, safe):
        handle, = [item for item in obstacles if item.name == motion.contact.geometry]
        assert not handle.allowed_frames & set(policy.pull.contact_frames)
        checked.append(route)
        return route is exits[1]

    monkeypatch.setattr(door_entry_routes, "route_clear", clear)
    measured_vectors = []
    policy.release = SimpleNamespace(
        observe_progress=lambda *args, **kwargs: False,
        _update=lambda state, obstacles, vector, **kwargs: measured_vectors.append(vector.copy()) or True,
        _measure_withdrawal=lambda *args: (.01, .01, [], True),
        targets={}, pose_offset=np.zeros(3), handle_clearance=.01, other_clearance=.01,
        path_clear=True, progress_time=observed.timestamp,
    )
    # Isolate the complete numerical proof from this measured direction test;
    # a fresh pure-ray recheck uses the same admitted clearance fixture.
    monkeypatch.setattr(policy, "_fresh_release_compound", lambda *args: exits[1])
    policy.planner = SimpleNamespace(plan=lambda q, targets, obstacles, held: fake_plan(q, targets),
                                     planning_runs=0, execution=SimpleNamespace(reset=lambda **kwargs: None))
    partial = replace(observed, timestamp=backend.config.dt, positions={**observed.positions, "grip": .012})
    fixtures.update(policy, partial)
    assert len(measured_vectors) == 1
    assert policy.primary_cleared is has_alternative
    assert policy.release_path_clear is has_alternative
    assert policy.phase == ("withdraw" if has_alternative else "release")
    if has_alternative:
        expected = exits[1][0].translation-policy.robot.pose(policy.pull.frame).translation
        np.testing.assert_allclose(measured_vectors[0], expected)
        assert len(checked) == 2 and policy.release_positions == {"grip": .012}


def test_missing_authoritative_door_descendant_is_rejected(serial_scene):
    backend, motion, observed = serial_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, "unreported-door-shelf/part-0")
    with pytest.raises(ValueError, match="moving-door collision geometry is incomplete"):
        policy._moving_door(observed.obstacles)
    assert not policy.release_targets and not policy.primary_cleared
    policy.swept_obstacle_names = ()
    with pytest.raises(ValueError, match="unique captured"):
        policy._moving_door(observed.obstacles)


def test_clear_preflight_direction_is_preserved_before_shorter_unreachable_exits(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, "release")
    policy.withdrawal = np.array([-.02, 0., 0.])
    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", lambda *args: True)
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    alternatives = []
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: alternatives.append(args) or proposals(policy, 2))
    vectors = []
    policy.release = SimpleNamespace(
        observe_progress=lambda *args, **kwargs: False,
        _update=lambda state, obstacles, vector, **kwargs: vectors.append(vector.copy()) or True,
        _measure_withdrawal=lambda *args: (.01, .01, [], True),
        targets={}, pose_offset=np.zeros(3), handle_clearance=.01, other_clearance=.01,
        path_clear=True, progress_time=observed.timestamp,
    )
    retreat = policy.hold.copy()
    retreat.translation += policy.withdrawal
    # This boundary fixture separately admits the complete fresh proof, while
    # retaining the already checked direction and the original pending replan.
    monkeypatch.setattr(policy, "_fresh_release_compound", lambda *args: (retreat,))
    fixtures.update(policy, replace(observed, timestamp=backend.config.dt))
    assert policy.phase == "withdraw" and not alternatives
    np.testing.assert_allclose(vectors[0], [-.02, 0., 0.])
    assert policy.withdrawal_plan_pending and not policy.withdrawal_started


def test_unreachable_release_alternatives_are_rejected_with_four_plan_budget(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, "release")
    exits = proposals(policy, 12)
    monkeypatch.setattr(door_exit_routes, "parked_tool_clear", lambda *args: False)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: exits)
    monkeypatch.setattr(door_entry_routes, "route_clear", lambda *args: True)
    calls = []

    def reject(q, targets, obstacles, held):
        policy.planner.planning_runs += 1
        calls.append(held)
        assert held["grip"] == observed.positions["grip"]
        return fake_plan(q, targets, False)

    policy.planner = SimpleNamespace(plan=reject, planning_runs=0,
                                     execution=SimpleNamespace(reset=lambda **kwargs: None))
    policy.release = SimpleNamespace(observe_progress=lambda *args, **kwargs: False,
                                     _update=lambda *args, **kwargs: True, targets={}, pose_offset=np.zeros(3),
                                     handle_clearance=.01, other_clearance=.01, path_clear=True,
                                     progress_time=observed.timestamp)
    fixtures.update(policy, replace(observed, timestamp=backend.config.dt))
    assert len(calls) == 4 and policy.phase == "release"
    assert not policy.primary_cleared and not policy.release_path_clear


@pytest.fixture
def shared_carrier_scene(serial_scene, tmp_path):
    original, motion, observed = serial_scene
    source = Path(original.config.urdf_path).read_text().replace('</robot>', '''
      <link name="world"/><link name="carrier"/>
      <joint name="carrier_x" type="prismatic"><parent link="world"/><child link="carrier"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="carrier_yaw" type="revolute"><parent link="carrier"/><child link="base"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      </robot>''')
    path = tmp_path / "shared-carrier.urdf"
    path.write_text(source)
    config = replace(original.config, urdf_path=str(path))
    backend = WholeBodyQPBackend(config)
    motion = replace(motion, free_joints=(*motion.free_joints, "carrier_x", "carrier_yaw"))
    observed = replace(observed, positions={**observed.positions, "carrier_x": .04, "carrier_yaw": .07})
    backend._robot.update(backend._robot.configuration(observed.positions))
    yield backend, motion, observed
    backend.close()


def test_only_shared_ancestors_freeze_on_settle_and_release_on_contact(shared_carrier_scene, monkeypatch):
    backend, motion, observed = shared_carrier_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    assert set(policy.carrier_joints) == {"carrier_x", "carrier_yaw"}
    assert not policy.carrier_positions
    fixtures.install_timed_route(policy, monkeypatch)
    exits = proposals(policy, 1)
    monkeypatch.setattr(policy, "_exit_routes", lambda *args: exits)
    original_plan = policy.planner.plan
    held_inputs = []

    def plan(q, targets, obstacles, held):
        held_inputs.append(dict(held))
        return original_plan(q, targets, obstacles, held)

    policy.planner.plan = plan
    fixtures.update(policy, observed)
    assert policy.phase == "settle"
    assert policy.carrier_positions == {"carrier_x": .04, "carrier_yaw": .07}
    assert all(held == policy.carrier_positions for held in held_inputs)
    # Slight measured tracking error is zero-speed planned from actual q;
    # it does not silently change the captured native reference.
    slight = replace(observed, timestamp=backend.config.dt,
                     positions={**observed.positions, "carrier_x": .0405})
    holds = policy._transfer_holds(slight)
    policy._check_carrier(slight)
    assert holds["carrier_x"] == .0405 and policy.carrier_positions["carrier_x"] == .04
    assert "right_x" not in holds and "left_x" not in holds
    policy._transition("contact", slight.timestamp)
    assert not policy.carrier_positions


@pytest.mark.parametrize("phase", ["settle", "release", "withdraw"])
@pytest.mark.parametrize("joint,drift", [("carrier_x", .0021), ("carrier_yaw", .0201)])
def test_transfer_rejects_carrier_drift_before_release_or_timed_follow(
    shared_carrier_scene, phase, joint, drift,
):
    backend, motion, observed = shared_carrier_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, phase)
    policy.carrier_positions = {name: observed.positions[name] for name in policy.carrier_joints}
    changed = replace(observed, timestamp=backend.config.dt,
                      positions={**observed.positions, joint: observed.positions[joint]+drift})
    with pytest.raises(RuntimeError, match="shared carrier drift exceeded tolerance"):
        fixtures.update(policy, changed)
    assert not policy.release_targets and policy.transfer_command_q is None


def test_return_to_pull_discards_previous_carrier_reference(shared_carrier_scene):
    backend, motion, observed = shared_carrier_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    policy.carrier_positions = {name: observed.positions[name] for name in policy.carrier_joints}
    policy._transition("pull", observed.timestamp)
    assert not policy.carrier_positions


@pytest.mark.parametrize("safe_parking", [False, True])
def test_measured_withdrawal_endpoint_is_checked_before_declaring_retreat_complete(
    serial_scene, monkeypatch, safe_parking,
):
    backend, motion, observed = serial_scene
    if safe_parking:
        observed = fixtures.parked_observation(observed)
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = policy.withdrawal_started = True
    policy.waypoints = [{policy.pull.frame: policy.robot.pose(policy.pull.frame),
                         policy.push.frame: policy.robot.pose(policy.push.frame)}]
    calls = fixtures.install_timed_route(policy, monkeypatch)
    measured = replace(observed, timestamp=backend.config.dt)
    if not safe_parking:
        with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
            fixtures.update(policy, measured)
        assert not policy.retreat_complete and not calls
        assert not policy.entry_revalidated and policy.phase == "withdraw"
    else:
        fixtures.update(policy, measured)
        assert policy.retreat_complete and policy.entry_revalidated and len(calls) == 1
        np.testing.assert_array_equal(policy.hold.homogeneous, policy.robot.pose(policy.pull.frame).homogeneous)


@pytest.fixture
def measured_passive_scene(serial_scene, tmp_path):
    original, motion, observed = serial_scene
    # An independently observed passive coordinate isolates stale geometry.
    # Active jaw and wrist stay fixed; this toy is not a physical closure model.
    path = tmp_path / "measured-passive-finger.urdf"
    path.write_text(Path(original.config.urdf_path).read_text().replace("</robot>", '''
      <link name="passive_tip"><collision><geometry><sphere radius=".003"/></geometry></collision></link>
      <joint name="passive_finger_slide" type="prismatic"><parent link="right"/><child link="passive_tip"/>
        <origin xyz="0 -.006 0"/><axis xyz="1 0 0"/>
        <limit lower="0" upper=".3" effort="1" velocity="1"/></joint></robot>'''))
    backend = WholeBodyQPBackend(replace(original.config, urdf_path=str(path)))
    observed = fixtures.parked_observation(observed)
    observed = replace(observed, positions={**observed.positions, "passive_finger_slide": 0., "grip": .012},
                       obstacles=tuple(replace(item, allowed_frames=item.allowed_frames | {"passive_tip"})
                                       if item.name == motion.contact.geometry else item
                                       for item in observed.obstacles))
    yield backend, motion, observed
    backend.close()


@pytest.mark.parametrize("phase", ["withdraw", "enter", "contact", "push", "finish"])
def test_every_parked_capture_rejects_passive_finger_drift_before_stage_progress(measured_passive_scene, phase):
    backend, motion, observed = measured_passive_scene
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, phase)
    policy.retreat_complete = policy.primary_cleared = True
    policy.complete = phase == "finish"
    policy._check_parked_tool(observed, observed.hinge_pose, observed.hinge_axis, observed.obstacles)
    wrist = policy.robot.pose(policy.pull.frame).copy()
    changed = replace(observed, timestamp=backend.config.dt,
                      positions={**observed.positions, "passive_finger_slide": .2})
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        fixtures.update(policy, changed)
    assert policy.phase == phase and not policy.entry_revalidated and not policy.release_targets
    assert not policy.complete
    assert policy.transfer_command_q is None and changed.positions["grip"] == observed.positions["grip"]
    np.testing.assert_array_equal(policy.robot.pose(policy.pull.frame).homogeneous, wrist.homogeneous)
    # The check retains actual measured FK; it must never clip the passive q.
    assert policy.robot.positions(policy.robot.configuration(changed.positions))["passive_finger_slide"] == .2


@pytest.mark.parametrize("phase", ["contact", "push", "finish"])
def test_full_body_carrier_motion_during_push_cannot_invalidate_actual_parking(shared_carrier_scene, phase):
    backend, motion, observed = shared_carrier_scene
    observed = fixtures.parked_observation(observed)
    observed = replace(observed, positions={**observed.positions, "carrier_yaw": 0.})
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, phase)
    policy.retreat_complete = policy.primary_cleared = True
    assert not policy.carrier_positions, "The push retains its normal carrier degrees of freedom."
    policy._check_parked_tool(observed, observed.hinge_pose, observed.hinge_axis, observed.obstacles)
    changed = replace(observed, timestamp=backend.config.dt, positions={**observed.positions, "carrier_x": .2})
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        fixtures.update(policy, changed)
    assert policy.phase == phase and policy.transfer_command_q is None


def test_parked_capture_requires_all_authoritative_moving_parts(serial_scene):
    backend, motion, observed = serial_scene
    observed = fixtures.parked_observation(observed)
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, "enter")
    policy.retreat_complete = True
    policy.swept_obstacle_names = (*policy.swept_obstacle_names, "uncaptured-fixed-shelf")
    with pytest.raises(ValueError, match="moving-door collision geometry is incomplete"):
        fixtures.update(policy, replace(observed, timestamp=backend.config.dt))
    assert policy.phase == "enter" and policy.transfer_command_q is None


def test_arrival_within_frame_tolerance_cannot_reuse_the_target_parking_certificate(serial_scene):
    backend, motion, observed = serial_scene
    observed = replace(observed, positions={**observed.positions, "right_x": -.0045})
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, "withdraw")
    policy.primary_cleared = policy.withdrawal_started = True
    target = policy.robot.pose(policy.pull.frame).copy()
    target.translation[0] = -.0055
    assert door_exit_routes.parked_tool_clear(
        policy.robot, policy.pull.frame, policy.pull_body_geometry, target,
        policy._moving_door(observed.obstacles), observed.hinge_pose, observed.hinge_axis,
        motion.door.target_angle_rad-observed.measured_angle, backend.config.safe_distance,
    )
    policy.waypoints = [{policy.pull.frame: target, policy.push.frame: policy.robot.pose(policy.push.frame)}]
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        fixtures.update(policy, replace(observed, timestamp=backend.config.dt))
    assert policy.transfer_path.complete, "The measured frame arrival passed its 1 mm tolerance."
    assert not policy.retreat_complete and not policy.entry_revalidated


def test_remaining_arc_recheck_rejects_an_intermediate_collision_with_safe_endpoints(serial_scene, tmp_path):
    original, motion, observed = serial_scene
    path = tmp_path / "parked-below-hinge.urdf"
    path.write_text(Path(original.config.urdf_path).read_text().replace(
        '<joint name="right_x" type="prismatic"><parent link="base"/><child link="right"/>',
        '<joint name="right_x" type="prismatic"><parent link="base"/><child link="right"/>'
        '<origin xyz="0 0 -1"/>',
    ))
    backend = WholeBodyQPBackend(replace(original.config, urdf_path=str(path)))
    try:
        motion = replace(motion, door=replace(motion.door, target_angle_rad=np.pi))
        panel, handle = observed.obstacles
        panel = replace(panel, pose=pin.SE3(np.eye(3), np.array([0., 10., 0.])))
        handle = replace(handle, pose=pin.SE3(np.eye(3), np.array([1., 0., 0.])))
        observed = replace(observed, hinge_pose=pin.SE3.Identity(), obstacles=(panel, handle))
        policy = fixtures.make_policy(backend.config, motion, backend._robot)
        fixtures.start_certified_stage(policy, observed, "enter")
        policy.retreat_complete = True
        from fastsim_wholebody_qp.model import distance

        geometry = policy.pull_body_geometry[0]
        placement = policy.robot.data.oMi[geometry.parentJoint]*geometry.placement
        for theta in (0., np.pi):
            moved = pin.SE3(pin.exp3(observed.hinge_axis*theta), np.zeros(3))*handle.pose
            assert distance(geometry.geometry, placement, handle.shape, moved)[0] > 1.
        with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
            fixtures.update(policy, replace(observed, timestamp=backend.config.dt))
        assert policy.phase == "enter" and not policy.entry_revalidated
    finally:
        backend.close()


@pytest.mark.parametrize("gap,expected_calls", [(float("nan"), 1), (.002001, 256)])
def test_parked_refresh_rejects_nonfinite_or_exhausted_certificate(serial_scene, monkeypatch, gap, expected_calls):
    import fastsim_wholebody_qp.model

    backend, motion, observed = serial_scene
    observed = fixtures.parked_observation(observed)
    policy = fixtures.make_policy(backend.config, motion, backend._robot)
    fixtures.start_certified_stage(policy, observed, "enter")
    policy.retreat_complete = True
    calls = []

    def measured(*args):
        calls.append(args)
        return gap, np.zeros(3), np.zeros(3)

    monkeypatch.setattr(fastsim_wholebody_qp.model, "distance", measured)
    with pytest.raises(RuntimeError, match="measured parked tool is uncertified"):
        fixtures.update(policy, replace(observed, timestamp=backend.config.dt))
    assert len(calls) == expected_calls and policy.phase == "enter"
