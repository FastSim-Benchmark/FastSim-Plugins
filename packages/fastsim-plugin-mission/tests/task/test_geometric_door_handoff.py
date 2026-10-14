"""Geometry-only Mission handoff, using native kinematics and distances."""

from dataclasses import replace

import pytest
from tests.task.test_revolute_door_motion import document, secondary_document, start_door, state

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.geometric_handoff import GeometricHandoff
from fastsim_plugin_mission.task.unisolver import Transform
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import EffectorPreset, WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyProblem


def handoff_document():
    data = document()
    data["unspecified_joints"] = "hold_current"
    data["free_joints"] = ["right_x", "left_x"]
    data["contact"]["robot_frames"] = ["right", "finger"]
    data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel"}
    data["secondary_ee"] = secondary_document((0, 1, -0.005))
    data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
    return data


@pytest.fixture
def scene(tmp_path):
    pytest.importorskip("fastsim_wholebody_qp")
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    path = tmp_path / "hands.urdf"
    path.write_text("""<robot name="hands"><link name="base"/>
    <link name="right"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
    <link name="left"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
    <link name="finger"/>
    <joint name="right_x" type="prismatic"><parent link="base"/><child link="right"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    <joint name="left_x" type="prismatic"><parent link="base"/><child link="left"/>
      <origin xyz="0 1 0"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    <joint name="grip" type="prismatic"><parent link="right"/><child link="finger"/>
      <axis xyz="0 1 0"/><limit lower="0" upper="0.04" effort="10" velocity="0.1"/></joint>
    </robot>""")
    config = WholeBodyQPConfig(
        str(path),
        "right",
        # Grip is an implicit motion hold, released only by the handoff target.
        held_joints=(),
        held_joint_targets={},
        effectors={
            "right_tip": EffectorPreset("right", ("right", "finger"), open_joints={"grip": 0.04}),
            "left_tip": EffectorPreset("left", ("left",)),
        },
    )
    backend = WholeBodyQPBackend(config)
    motion = decode_motion(handoff_document(), "$")
    panel = Obstacle("panel", coal.Box(1, 0.5, 0.1), pin.SE3(np.eye(3), np.array([0.0, 1.0, -0.054])))
    goal = Transform((0.0, 1.0, -0.005))
    observed = replace(
        state(), positions={"right_x": 0.0, "left_x": 0.0, "grip": 0.0}, obstacles=(panel,), secondary_goals=(goal,),
        hinge_axis=np.array([0., 1., 0.]), hinge_pose=pin.SE3(np.eye(3), np.array([0., 0., -1.]))
    )
    backend._robot.update(backend._robot.configuration(observed.positions))
    return backend, motion, observed


def update(policy, observed):
    policy.robot.update(policy.robot.configuration(observed.positions))
    return policy.update(
        observed,
        observed.secondary_goals[0],
        policy.robot.pose("right"),
        observed.hinge_axis,
        observed.hinge_pose,
        0.01,
    )


def test_handoff_roundtrip_and_attached_annotation():
    motion = decode_motion(handoff_document(), "$")
    assert decode_motion(encode_motion(motion), "$") == motion
    assert motion.handoff.push_effector == "left_tip"


@pytest.mark.parametrize("case", ["world", "wrong_object", "missing_secondary", "same_effector", "unknown", "null"])
def test_invalid_handoff_authoring(case):
    data = handoff_document()
    if case == "world":
        data["secondary_ee"] = secondary_document()
    elif case == "wrong_object":
        data["secondary_ee"]["target"]["pose"]["object"] = "another_door"
    elif case == "missing_secondary":
        del data["secondary_ee"]
    elif case == "same_effector":
        data["handoff"]["push_effector"] = "right_tip"
    elif case == "unknown":
        data["handoff"]["force_threshold"] = 1
    else:
        data["handoff"] = None
    with pytest.raises(ConfigurationError):
        decode_motion(data, "$")


def test_near_tip_releases_without_force_then_waits_for_measured_gripper(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    hold, tasks, obstacles = update(policy, observed)
    assert policy.phase == "release" and hold is not None
    assert obstacles[0].allowed_frames == frozenset({"left"})
    assert not observed.obstacles[0].allowed_frames  # No mutation of captured evidence.
    assert tasks[0].frame == "left"
    update(policy, replace(observed, timestamp=0.02, positions={**observed.positions, "grip": 0.01}))
    assert policy.phase == "release"
    update(policy, replace(observed, timestamp=0.04, positions={**observed.positions, "grip": 0.04}))
    assert policy.phase == "push"
    assert policy.push_start_angle == 0


def test_release_completion_starts_its_own_progress_interval(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    update(policy, replace(observed, timestamp=4.9,
                           positions={**observed.positions, "grip": .039}))
    assert policy.phase == "push"
    assert policy.progress_time == 4.9
    update(policy, replace(observed, timestamp=5.1,
                           positions={**observed.positions, "grip": .039}))
    with pytest.raises(RuntimeError, match="no measured door-angle progress"):
        update(policy, replace(observed, timestamp=25.,
                               positions={**observed.positions, "grip": .039}))


def test_near_open_measurement_still_has_a_fresh_release_observation(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    observed = replace(observed, positions={**observed.positions, "grip": .039})
    update(policy, observed)
    assert policy.phase == "release"
    update(policy, replace(observed, timestamp=.02))
    assert policy.phase == "push"


def test_push_reacquisition_progress_after_door_motion_is_not_a_stall(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    opened = replace(observed, timestamp=.02, positions={**observed.positions, "grip": .04})
    update(policy, opened)
    # The door advances, leaving the finger near the region but out of contact.
    separated = replace(opened, timestamp=.1, measured_angle=.01,
                        positions={**opened.positions, "left_x": .54})
    update(policy, separated)
    assert .03 < policy.region_distance < .05
    recovering = replace(separated, timestamp=20.2,
                         positions={**separated.positions, "left_x": .525})
    update(policy, recovering)
    assert policy.phase == "push" and policy.progress_time == 20.2
    # Repeatedly moving away cannot manufacture more approach progress.
    update(policy, replace(separated, timestamp=20.3))
    with pytest.raises(RuntimeError, match="no measured door-angle progress"):
        update(policy, replace(recovering, timestamp=40.3))


@pytest.mark.parametrize("time_scale", [1., 4.])
def test_transfer_scales_retreat_push_speed_and_acceleration_together(scene, monkeypatch, time_scale):
    import numpy as np

    from fastsim_plugin_mission.task.motions import geometric_handoff

    monkeypatch.setattr(geometric_handoff, "_TRANSFER_TIME_SCALE", time_scale)
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    opened = replace(observed, timestamp=.02, positions={**observed.positions, "grip": .04})
    origin, tasks, _ = update(policy, opened)
    previous = tasks[0].velocity.copy()
    for step in range(1, 31):
        hold, tasks, _ = update(policy, replace(opened, timestamp=.02 + .1 * step))
        assert np.linalg.norm(tasks[0].velocity) <= .02 / time_scale + 1e-9
        assert np.linalg.norm(tasks[0].velocity - previous) <= .08 / time_scale**2 * .1 + 1e-9
        previous = tasks[0].velocity.copy()
    if time_scale == 4.:
        assert 0.01 < np.linalg.norm(hold.translation - origin.translation) < .02
    hold, _, _ = update(policy, replace(opened, timestamp=.02 + 3.0 * time_scale + .1))
    assert np.linalg.norm(hold.translation - origin.translation) == pytest.approx(.15)


@pytest.mark.parametrize("arrival_error, ready", [(.0005, True), (.002, True), (.0021, False)])
def test_push_advance_waits_for_measured_retreat_not_just_elapsed_time(scene, arrival_error, ready):
    import numpy as np

    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    opened = replace(observed, timestamp=.02, positions={**observed.positions, "grip": .04})
    update(policy, opened)
    # The retreat reference has finished, but the measured pulling hand has not moved.
    waiting = replace(opened, timestamp=12.1)
    hold, tasks, _ = update(policy, waiting)
    assert not policy.retreat_complete
    assert policy.retreat_error == pytest.approx(.15)
    no_advance = GeometricHandoff(backend.config, motion, backend._robot)
    update(no_advance, observed)
    update(no_advance, opened)
    _, zero_tasks, _ = no_advance.update(waiting, waiting.secondary_goals[0], policy.robot.pose("right"),
                                       waiting.hinge_axis, waiting.hinge_pose, 0.)
    assert np.allclose(tasks[0].velocity, zero_tasks[0].velocity)
    # A measured pose inside the existing model tolerance admits panel advance.
    arrived = hold.copy()
    arrived.translation += np.array([0., 0., arrival_error])
    _, tasks, _ = policy.update(replace(waiting, timestamp=12.2), waiting.secondary_goals[0], arrived,
                               waiting.hinge_axis, waiting.hinge_pose, .01)
    _, zero_tasks, _ = no_advance.update(replace(waiting, timestamp=12.2), waiting.secondary_goals[0], arrived,
                                       waiting.hinge_axis, waiting.hinge_pose, 0.)
    assert policy.retreat_complete is ready
    if ready:
        assert tasks[0].velocity[0] > zero_tasks[0].velocity[0]
        # Normal pushing is permitted only after physical clearance. Preserve
        # a continuous velocity ramp at the transition instead of resetting it.
        previous = tasks[0].velocity.copy()
        _, faster, _ = policy.update(replace(waiting, timestamp=12.3), waiting.secondary_goals[0], arrived,
                                    waiting.hinge_axis, waiting.hinge_pose, .1)
        assert np.linalg.norm(faster[0].velocity) <= .02 + 1e-9
        assert np.linalg.norm(faster[0].velocity - previous) <= .08 * .1 + 1e-9
        assert np.linalg.norm(faster[0].velocity) > .005
    else:
        assert np.allclose(tasks[0].velocity, zero_tasks[0].velocity)


def test_release_uses_model_precision_and_rejects_larger_error(scene):
    backend, motion, observed = scene
    config = replace(backend.config, alignment_tolerance_m=.0005)
    policy = GeometricHandoff(config, motion, backend._robot)
    policy.phase = "release"
    policy.inside_complete = policy.approach_complete = True
    policy.release_tolerances = {"grip": config.alignment_tolerance_m}
    update(policy, replace(observed, positions={**observed.positions, "grip": .039}))
    assert policy.phase == "release"
    update(policy, replace(observed, timestamp=.02,
                           positions={**observed.positions, "grip": .0396}))
    assert policy.phase == "push"


@pytest.fixture
def release_scene(scene, tmp_path):
    from pathlib import Path

    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    backend, motion, observed = scene
    path = tmp_path / "opening-finger.urdf"
    path.write_text(Path(backend.config.urdf_path).read_text().replace(
        '<link name="finger"/>',
        '<link name="finger"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>',
    ))
    pull = replace(backend.config.effectors["right_tip"], contact_frames=("finger",))
    config = replace(backend.config, urdf_path=str(path), safe_distance=.002,
                     excluded_frame_pairs=(("right", "finger"),),
                     effectors={**backend.config.effectors, "right_tip": pull})
    backend = WholeBodyQPBackend(config)
    motion = replace(motion, contact=replace(motion.contact, robot_frames=("finger",)))
    handle = Obstacle(motion.contact.geometry, coal.Sphere(.003),
                      pin.SE3(np.eye(3), np.array([0., -.006, 0.])),
                      allowed_frames=frozenset(("right", "finger")))
    observed = replace(observed, obstacles=(*observed.obstacles, handle))
    return backend, motion, observed


def test_release_small_steps_stop_at_partial_aperture_when_handle_clears(release_scene):
    backend, motion, observed = release_scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    assert policy.release_targets["grip"] == pytest.approx(.0005)
    update(policy, replace(observed, timestamp=.2, positions={**observed.positions, "grip": .0005}))
    assert policy.phase == "release" and policy.release_targets["grip"] == pytest.approx(.001)
    update(policy, replace(observed, timestamp=.4, positions={**observed.positions, "grip": .0025}))
    assert policy.phase == "push"
    assert policy.release_positions == {"grip": .0025}
    assert not policy.release_targets


def test_static_handle_gap_cannot_certify_a_blocked_withdrawal(release_scene):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = release_scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    # Both endpoints clear the bar, but the finger would cross it during exit.
    handle = replace(observed.obstacles[-1], pose=pin.SE3(np.eye(3), np.array([0., .0025, -.04])))
    opened = replace(observed, timestamp=.2, positions={**observed.positions, "grip": .0025},
                     obstacles=(*observed.obstacles[:-1], handle))
    update(policy, opened)
    assert policy.handle_clearance > backend.config.safe_distance
    assert policy.phase == "release" and not policy.release_path_clear
    assert policy.release_targets["grip"] == pytest.approx(.003)
    # Continue measured incremental opening until the entire exit clears.
    update(policy, replace(opened, timestamp=.4, positions={**opened.positions, "grip": .012}))
    assert policy.phase == "push" and policy.release_path_clear


@pytest.mark.parametrize("external", [False, True])
def test_execution_holds_measured_partial_aperture_after_release(release_scene, external):
    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

    backend, motion, observed = release_scene
    execution = RevoluteDoorExecution(
        backend.config, motion, backend._robot, backend.start(), backend._solver_config,
        external_release=external,
    )
    try:
        assert execution.step(observed).phase == "release"
        opened = replace(observed, timestamp=.02, positions={**observed.positions, "grip": .0025})
        command = execution.step(opened)
        assert command.phase == "push"
        assert command.positions["grip"] == pytest.approx(.0025)
        assert execution.step(replace(opened, timestamp=.04)).positions["grip"] == pytest.approx(.0025)
    finally:
        execution.close()


def test_release_pauses_opening_for_clearance_and_keeps_adjusted_pose(release_scene):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    backend, motion, observed = release_scene
    blocker = Obstacle("rim", coal.Box(.01, .005, .01),
                       pin.SE3(np.eye(3), np.array([0., .0065, 0.])))
    observed = replace(observed, obstacles=(*observed.obstacles, blocker))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    assert policy.phase == "release" and not policy.release_targets
    adjusted = replace(observed, timestamp=.2, positions={**observed.positions, "right_x": -.01})
    hold, _, _ = update(policy, adjusted)
    offset = hold.translation - backend._robot.pose("right").translation
    assert np.linalg.norm(offset) <= backend.config.alignment_tolerance_m + 1e-9
    assert hold.translation[0] <= -.01  # Keep the adjustment, then move away from the rim.
    assert policy.release_clearance >= backend.config.safe_distance


def test_release_pose_recovers_room_for_the_next_jaw_increment(release_scene):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    backend, motion, observed = release_scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    blocker = Obstacle("rim", coal.Sphere(.003), pin.SE3(np.eye(3), np.array([0., .0135, 0.])))
    crowded = replace(observed, timestamp=.2, positions={**observed.positions, "grip": .006},
                      obstacles=(*observed.obstacles, blocker))
    hold, _, _ = update(policy, crowded)
    assert not policy.release_targets
    assert policy.release_clearance < backend.config.safe_distance
    assert hold.translation[1] == pytest.approx(-.002)
    assert np.linalg.norm(policy.release_pose_offset) <= policy.handle_clearance - backend.config.safe_distance


@pytest.mark.parametrize("position", [.04, .041])
def test_reaching_open_limit_with_handle_contact_does_not_certify_release(release_scene, position):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = release_scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    handle = replace(observed.obstacles[-1], pose=pin.SE3(np.eye(3), np.array([0., position - .006, 0.])))
    update(policy, replace(observed, timestamp=.2, positions={**observed.positions, "grip": position},
                           obstacles=(*observed.obstacles[:-1], handle)))
    assert policy.phase == "release"
    assert not policy.release_targets  # Never reverse into a closing command.


@pytest.mark.parametrize("case", ["far", "wrong_side", "floating_annotation", "doorframe"])
def test_proximity_does_not_override_geometry(scene, case):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    backend, motion, observed = scene
    if case == "far":
        observed = replace(observed, positions={**observed.positions, "left_x": 0.8})
    elif case == "wrong_side":
        observed = replace(observed, secondary_goals=(Transform((0.0, 1.0, 0.01), (0., 1., 0., 0.)),))
    elif case == "floating_annotation":
        observed = replace(
            observed, obstacles=(replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0.0, 1.0, -0.2]))),)
        )
    else:
        frame = Obstacle("frame", coal.Box(0.1, 0.1, 0.1), pin.SE3(np.eye(3), np.array([0.0, 1.0, 0.0])))
        observed = replace(observed, obstacles=(*observed.obstacles, frame))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    _, _, obstacles = update(policy, observed)
    assert policy.phase == "pull"
    if case in ("far", "wrong_side"):
        assert not obstacles[0].allowed_frames
    if case == "doorframe":
        assert not obstacles[1].allowed_frames


def test_secondary_velocity_starts_at_zero_and_slews(scene):
    import numpy as np

    backend, motion, observed = scene
    observed = replace(observed, positions={**observed.positions, "left_x": 0.2})
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    _, tasks, _ = update(policy, observed)
    np.testing.assert_array_equal(tasks[0].velocity, 0)
    previous = tasks[0].velocity
    for i in range(1, 51):
        _, tasks, _ = update(policy, replace(observed, timestamp=i * 0.02))
        assert np.linalg.norm(tasks[0].velocity - previous) <= 0.08 * 0.02 + 1e-12
        assert np.linalg.norm(tasks[0].velocity) <= 0.06 + 1e-12
        previous = tasks[0].velocity


def test_helper_tracks_moving_panel_velocity_without_requiring_a_position_lag(scene):
    import numpy as np

    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    panel = replace(observed.obstacles[0], linear_velocity=np.array([.001, 0., 0.]))
    observed = replace(observed, obstacles=(panel,), positions={**observed.positions, "left_x": .2})
    update(policy, observed)
    _, tasks, _ = update(policy, replace(observed, timestamp=.5))
    assert tasks[0].velocity[0] == pytest.approx(.001, abs=1e-8)


@pytest.mark.parametrize("angular_speed", [-.1, 0., .1])
def test_completed_transfer_does_not_feed_backward_panel_motion_into_push(scene, angular_speed):
    import numpy as np

    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    opened = replace(observed, timestamp=.02, positions={**observed.positions, "grip": .04})
    update(policy, opened)
    assert policy.phase == "push"
    policy.retreat_complete = True
    panel = observed.obstacles[0]
    omega = observed.hinge_axis * angular_speed
    panel = replace(panel, angular_velocity=omega,
                    linear_velocity=np.cross(omega, panel.pose.translation - observed.hinge_pose.translation))
    _, tasks, _ = update(policy, replace(opened, timestamp=.22, obstacles=(panel,)))
    assert tasks[0].velocity[0] > 0  # The requested opening direction for this fixture.
    assert np.linalg.norm(tasks[0].velocity) <= .02 + 1e-9


def test_stale_state_and_no_angle_progress_stop(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    with pytest.raises(ValueError, match="fresh"):
        update(policy, observed)
    with pytest.raises(RuntimeError, match="no measured door-angle progress"):
        update(policy, replace(observed, timestamp=20.01))


def test_far_assistant_holds_primary_and_measured_approach_counts_as_progress(scene):
    backend, motion, observed = scene
    observed = replace(observed, positions={**observed.positions, "left_x": 0.9})
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    hold, _, _ = update(policy, observed)
    assert hold is not None and not policy.approach_complete
    # The door can remain stationary while the second hand makes measured progress.
    hold, _, _ = update(policy, replace(observed, timestamp=5.01,
                                       positions={**observed.positions, "left_x": 0.8}))
    assert hold is not None and policy.phase == "pull"
    with pytest.raises(RuntimeError, match="assisting approach progress"):
        update(policy, replace(observed, timestamp=10.02,
                               positions={**observed.positions, "left_x": 0.8}))


def test_staging_clears_panel_thickness_and_keeps_selected_reference(scene):
    import numpy as np

    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    _, tasks, _ = update(policy, replace(observed, positions={**observed.positions, "left_x": .9}))
    panel = observed.obstacles[0]
    staging = panel.pose.act(policy.approach_point_panel)
    # The whole sphere is beyond the far panel face, not inside its thickness.
    outer_z = panel.pose.translation[2] - panel.shape.halfSide[2]
    assert staging[2] + .003 <= outer_z - backend.config.safe_distance
    saved = policy.approach_point_panel.copy()
    np.testing.assert_array_equal(tasks[0].local_point, np.zeros(3))
    update(policy, replace(observed, timestamp=.1, positions={**observed.positions, "left_x": .8}))
    np.testing.assert_array_equal(policy.approach_point_panel, saved)


def test_near_assistant_skips_preparation_without_delaying_release(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    assert policy.approach_complete and policy.phase == "release"


def test_inside_approach_progress_counts_after_outside_preparation(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    policy.approach_complete = True
    update(policy, replace(observed, positions={**observed.positions, "left_x": .7}))
    update(policy, replace(observed, timestamp=5.01, positions={**observed.positions, "left_x": .65}))
    assert policy.phase == "pull"
    with pytest.raises(RuntimeError, match="no measured door-angle progress"):
        update(policy, replace(observed, timestamp=10.02, positions={**observed.positions, "left_x": .65}))


def test_tip_offset_seeds_region_but_task_uses_actual_contact_surface(scene):
    import numpy as np

    backend, motion, observed = scene
    preset = replace(backend.config.effectors["left_tip"], point=(0.2, 0.0, 0.0))
    config = replace(backend.config, effectors={**backend.config.effectors, "left_tip": preset})
    policy = GeometricHandoff(config, motion, backend._robot)
    _, tasks, _ = update(policy, observed)
    assert policy.phase == "release"
    assert np.linalg.norm(tasks[0].local_point) == pytest.approx(.003)
    np.testing.assert_allclose(tasks[0].point, backend._robot.pose("left").act(tasks[0].local_point))


def test_finger_surface_can_be_ready_while_tcp_is_far_from_panel(scene):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = scene
    for geometry in backend._robot.geometry.geometryObjects:
        if backend._robot.model.frames[geometry.parentFrame].name == "left":
            geometry.placement.translation = np.array([0., 0., -.05])
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.105])))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    _, tasks, _ = update(policy, replace(observed, obstacles=(panel,),
                                        positions={**observed.positions, "left_x": .2}))
    assert policy.phase == "release"
    assert policy.region_distance == pytest.approx(.002)
    np.testing.assert_allclose(tasks[0].local_point, [0., 0., -.053], atol=1e-8)


def test_near_finger_without_contact_does_not_release(scene):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = scene
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.060])))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    hold, _, _ = update(policy, replace(observed, obstacles=(panel,)))
    assert .006 < policy.region_distance < .01
    assert policy.phase == "pull"
    assert policy.inside_complete and hold is not None


@pytest.mark.parametrize("touching", ["left", "left_second"])
def test_either_finger_surface_can_support_the_handoff(scene, tmp_path, touching):
    from pathlib import Path

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    backend, motion, observed = scene
    path = tmp_path / "two-push-fingers.urdf"
    offset = .01 if touching == "left" else 0.
    path.write_text(Path(backend.config.urdf_path).read_text().replace("</robot>", f'''
    <link name="left_second"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
    <joint name="second_mount" type="fixed"><parent link="left"/><child link="left_second"/>
      <origin xyz="0 0.1 {offset}"/></joint></robot>'''))
    preset = replace(backend.config.effectors["left_tip"], contact_frames=("left", "left_second"))
    config = replace(backend.config, urdf_path=str(path),
                     effectors={**backend.config.effectors, "left_tip": preset})
    backend = WholeBodyQPBackend(config)
    if touching == "left_second":
        for geometry in backend._robot.geometry.geometryObjects:
            if backend._robot.model.frames[geometry.parentFrame].name == "left":
                geometry.placement.translation[2] = .01
    policy = GeometricHandoff(config, motion, backend._robot)
    _, _, obstacles = update(policy, replace(observed, positions={**observed.positions, "left_x": .2}))
    assert policy.phase == "release"
    assert policy.contact_frame == touching
    assert obstacles[0].allowed_frames == frozenset(("left", "left_second"))


def test_one_inside_finger_does_not_exempt_another_on_the_wrong_side(scene, tmp_path):
    from pathlib import Path

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    backend, motion, observed = scene
    path = tmp_path / "two-fingers.urdf"
    path.write_text(Path(backend.config.urdf_path).read_text().replace("</robot>", '''
    <link name="left_back"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
    <joint name="back_mount" type="fixed"><parent link="left"/><child link="left_back"/>
      <origin xyz="0 0 -0.12"/></joint></robot>'''))
    preset = replace(backend.config.effectors["left_tip"], contact_frames=("left", "left_back"))
    config = replace(backend.config, urdf_path=str(path),
                     effectors={**backend.config.effectors, "left_tip": preset})
    backend = WholeBodyQPBackend(config)
    policy = GeometricHandoff(config, motion, backend._robot)
    _, _, obstacles = update(policy, observed)
    assert policy.phase == "pull" and not policy.inside_complete
    assert not obstacles[0].allowed_frames


def test_inside_entry_waits_for_a_clear_swept_path(scene):
    import numpy as np

    backend, motion, observed = scene
    for geometry in backend._robot.geometry.geometryObjects:
        if backend._robot.model.frames[geometry.parentFrame].name == "left":
            geometry.placement.translation[2] = -.12
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    policy.approach_complete = True
    hold, tasks, _ = update(policy, observed)
    assert policy.phase == "pull" and not policy.inside_complete
    assert policy.inside_path_clear is False
    assert hold is None  # The primary hand continues opening the aperture.
    _, tasks, _ = update(policy, replace(observed, timestamp=.2))
    np.testing.assert_allclose(tasks[0].velocity, np.zeros(3))


def test_clear_entry_holds_primary_pose_before_helper_is_inside(scene):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = scene
    # The helper starts beyond the panel's side edge, with a clear lateral
    # entry onto the inside surface. No fixed door-angle threshold is involved.
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., .6, -.060])))
    observed = replace(observed, obstacles=(panel,))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    policy.approach_complete = True
    hold, _, _ = update(policy, observed)
    assert not policy.inside_complete and policy.inside_path_clear
    assert hold is not None
    assert policy.entry_frame_target is not None
    np.testing.assert_allclose(policy.entry_frame_target.rotation, backend._robot.pose("left").rotation)
    original = hold.translation.copy()
    hold, _, _ = update(policy, replace(observed, timestamp=.2,
                                       positions={**observed.positions, "right_x": .01}))
    np.testing.assert_allclose(hold.translation, original)
    assert policy.phase == "pull" and not policy.release_targets
    # A changed measured posture invalidates entry. The helper stops and the
    # primary resumes opening; an earlier admission is not a permanent latch.
    for geometry in backend._robot.geometry.geometryObjects:
        if backend._robot.model.frames[geometry.parentFrame].name == "left":
            geometry.placement.translation[2] = -.12
    blocked = replace(observed, timestamp=1., obstacles=scene[2].obstacles)
    hold, tasks, _ = update(policy, blocked)
    assert not policy.inside_path_clear and hold is None
    np.testing.assert_allclose(tasks[0].velocity, np.zeros(3), atol=1e-12)


def test_release_first_waits_for_still_door_and_keeps_helper_outside(scene):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = scene
    motion = replace(motion, handoff=replace(motion.handoff, order="release_then_enter"))
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., .6, -.060])))
    observed = replace(observed, obstacles=(panel,))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    policy.approach_complete = True
    hold, tasks, _ = update(policy, observed)
    assert hold is not None and policy.inside_path_clear and not policy.inside_complete
    assert policy.phase == "pull" and policy.hold_helper
    assert policy.entry_frame_target is None
    np.testing.assert_array_equal(tasks[0].velocity, np.zeros(3))
    update(policy, replace(observed, timestamp=.21))
    assert policy.phase == "release" and policy.hold_helper
    update(policy, replace(observed, timestamp=.3, positions={**observed.positions, "grip": .04}))
    assert policy.phase == "push" and not policy.retreat_complete
    assert policy.hold_helper and not policy.inside_complete
    # The complete physical retreat, not release or its elapsed time alone,
    # gates entry. A zero-length fixture retreat isolates the scheduling test.
    policy.retreat_delta[:] = 0.
    update(policy, replace(observed, timestamp=12.4, positions={**observed.positions, "grip": .04}))
    assert policy.phase == "enter" and policy.retreat_complete
    update(policy, replace(observed, timestamp=12.5, positions={**observed.positions, "grip": .04}))
    assert policy.entry_frame_target is not None and not policy.hold_helper
    moving = replace(panel, angular_velocity=np.array([0., .1, 0.]))
    with pytest.raises(RuntimeError, match="released door moved"):
        update(policy, replace(observed, timestamp=12.6, obstacles=(moving,),
                               positions={**observed.positions, "grip": .04}))


def test_release_first_does_not_release_a_moving_door(scene):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = scene
    motion = replace(motion, handoff=replace(motion.handoff, order="release_then_enter"))
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., .6, -.060])),
                    angular_velocity=np.array([0., .1, 0.]))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    policy.approach_complete = True
    update(policy, replace(observed, obstacles=(panel,)))
    update(policy, replace(observed, timestamp=.3, obstacles=(panel,)))
    assert policy.inside_path_clear and policy.phase == "pull"
    assert not policy.release_targets and not policy.door_stationary


def test_release_first_authoring_roundtrip():
    data = handoff_document()
    data["handoff"]["order"] = "release_then_enter"
    motion = decode_motion(data, "$")
    assert decode_motion(encode_motion(motion), "$") == motion
    data["handoff"]["order"] = "unknown"
    with pytest.raises(ConfigurationError):
        decode_motion(data, "$")


def test_release_first_keeps_spatial_waiting_task_and_rejects_unreachable_entry(release_scene):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    backend, motion, observed = release_scene
    motion = replace(motion, handoff=replace(motion.handoff, order="release_then_enter"))
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., .6, -.060])))
    handle = Obstacle(motion.contact.geometry, coal.Sphere(.001),
                      pin.SE3(np.eye(3), np.array([.03, 0., -.006])),
                      allowed_frames=frozenset(motion.contact.robot_frames))
    execution = start_door(backend, motion)
    execution.handoff.approach_complete = True
    session = execution._prepared_solver
    original = session.step
    problems = []

    def capture(problem):
        problems.append(problem)
        return original(problem)

    session.step = capture
    try:
        observed = replace(observed, obstacles=(panel, handle))
        command = execution.step(observed)
        # Geometry first requests a physical hold. Full numerical rejection is
        # deferred until fresh captures establish the held stillness window.
        assert command.phase == "settle"
        from tests.task.test_serial_handoff import finish_held_preflight

        observed = finish_held_preflight(execution.handoff, observed)
        command = execution.step(replace(observed, timestamp=observed.timestamp+backend.config.dt))
        # The geometric gap is open, but this helper has no vertical DOF.
        # Resume grasping; the final live problem retains a spatial waiting task
        # instead of freezing its arm coordinates to a moving carrier.
        assert command.phase == "pull"
        assert set(problems[-1].frame_targets) == {"right", "left"}
        assert not problems[-1].point_tasks
        assert "left_x" not in problems[-1].held_positions
    finally:
        execution.close()


def test_entry_submits_a_secondary_pose_instead_of_an_orientation_free_point(scene):
    import numpy as np
    import pinocchio as pin

    backend, motion, observed = scene
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., .6, -.060])))
    execution = start_door(backend, motion)
    execution.handoff.approach_complete = True
    session = execution._prepared_solver
    original = session.step
    problems = []

    def capture(problem):
        problems.append(problem)
        return original(problem)

    session.step = capture
    try:
        execution.step(replace(observed, obstacles=(panel,)))
        assert set(problems[0].frame_targets) == {"right", "left"}
        assert not problems[0].point_tasks
        assert "right_x" in problems[0].held_positions
        assert "left_x" not in problems[0].held_positions
    finally:
        execution.close()


def test_entry_sweep_includes_noncontact_palm_geometry(scene, tmp_path):
    from pathlib import Path

    import numpy as np
    import pinocchio as pin

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    backend, motion, observed = scene
    path = tmp_path / "hand-with-palm.urdf"
    path.write_text(Path(backend.config.urdf_path).read_text().replace("</robot>", '''
    <link name="palm"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
    <joint name="palm_mount" type="fixed"><parent link="left"/><child link="palm"/>
      <origin xyz="0 -0.1 -0.06"/></joint></robot>'''))
    backend = WholeBodyQPBackend(replace(backend.config, urdf_path=str(path)))
    panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., .6, -.060])))
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    policy.approach_complete = True
    hold, _, _ = update(policy, replace(observed, obstacles=(panel,)))
    assert "palm" not in policy.push.contact_frames
    assert not policy.inside_path_clear
    assert hold is None  # Keep creating clearance; do not send the palm through the panel.


def test_native_release_obeys_joint_speed_and_numeric_boundary(scene):
    backend, motion, observed = scene
    execution = start_door(backend, motion)
    command = execution.step(observed)
    assert command.phase == "release"
    assert 0 < command.positions["grip"] <= backend.config.dt * 0.1 + 1e-9
    execution.close()
    numerical = backend.start()
    with pytest.raises(TypeError, match="WholeBodyProblem"):
        numerical.step(motion)
    assert "motion" not in WholeBodyProblem.__dataclass_fields__
    numerical.close()


def test_dynamic_candidates_keep_selected_index_and_require_refresh(scene):
    backend, motion, observed = scene
    execution = start_door(backend, motion)
    execution.step(observed)
    goal = Transform((0.003, 1.0, -0.005))
    execution.step(replace(observed, timestamp=0.02, secondary_goals=(goal,)))
    assert execution.secondary_goal == goal and execution.secondary_goal_index == 0
    with pytest.raises(ValueError, match="refreshed"):
        execution.step(replace(observed, timestamp=0.04, secondary_goals=()))
    assert execution.closed


@pytest.mark.parametrize("case", ["unknown", "mismatch", "unknown_joint"])
def test_invalid_effector_preset(scene, case):
    backend, motion, _ = scene
    effectors = dict(backend.config.effectors)
    if case == "unknown":
        effectors.pop("left_tip")
    elif case == "mismatch":
        effectors["right_tip"] = replace(effectors["right_tip"], contact_frames=("finger",))
    else:
        effectors["right_tip"] = replace(effectors["right_tip"], open_joints={"unknown_joint": 0.1})
    with pytest.raises(ValueError):
        GeometricHandoff(replace(backend.config, effectors=effectors), motion, backend._robot)


@pytest.mark.parametrize("retreated", [False, True])
def test_native_handoff_completes_only_after_measured_push_progress(scene, retreated):
    import math

    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import RevolutePath

    backend, motion, observed = scene
    motion = replace(motion, door=replace(motion.door, target_angle_rad=0.02))
    execution = start_door(backend, motion)
    assert execution.step(observed).phase == "release"
    opened = replace(observed, timestamp=0.02, positions={**observed.positions, "grip": 0.04})
    command = execution.step(opened)
    assert command.phase == "push" and not command.done
    assert command.positions["grip"] == pytest.approx(0.04)
    # Isolate completion admission; the measured retreat gate is tested above.
    execution.handoff.retreat_complete = retreated
    displacement = RevolutePath(observed.hinge_pose.translation, observed.hinge_axis, pin.SE3.Identity()).pose(0.02)
    point = displacement.act(np.array(observed.secondary_goals[0].position))
    final = replace(
        opened,
        timestamp=0.04,
        measured_angle=0.02,
        door_pose=displacement * observed.door_pose,
        secondary_goals=(Transform(tuple(point), (math.cos(0.01), 0.0, 0.0, math.sin(0.01))),),
        obstacles=(replace(observed.obstacles[0], pose=displacement * observed.obstacles[0].pose),),
        positions={**opened.positions, "left_x": float(point[0])},
    )
    if retreated:
        assert execution.step(final).done and execution.closed
    else:
        with pytest.raises(RuntimeError, match="without geometric handoff"):
            execution.step(final)


def test_completion_cannot_hide_a_lost_push_region(scene):
    backend, motion, observed = scene
    execution = start_door(backend, replace(motion, door=replace(motion.door, target_angle_rad=0.02)))
    execution.step(observed)
    opened = replace(observed, timestamp=0.02, positions={**observed.positions, "grip": 0.04})
    execution.step(opened)
    with pytest.raises(RuntimeError, match="lost the admitted"):
        execution.step(
            replace(opened, timestamp=0.04, measured_angle=0.02, positions={**opened.positions, "left_x": 0.8})
        )


def test_candidate_selection_measures_the_declared_tip(scene):
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    backend, motion, observed = scene
    preset = replace(backend.config.effectors["left_tip"], point=(0.2, 0.0, 0.0))
    backend = WholeBodyQPBackend(replace(backend.config, effectors={**backend.config.effectors, "left_tip": preset}))
    execution = start_door(backend, motion)
    goals = (Transform((0.2, 1.0, -0.005)), observed.secondary_goals[0])
    assert execution.step(replace(observed, secondary_goals=goals)).secondary_goal_index == 0
    with pytest.raises(ValueError, match="identity/count"):
        execution.step(replace(observed, timestamp=0.02))


def test_handoff_survives_blueprint_action_admission():
    from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph
    from tests.plugin.test_revolute_door_pose import graph

    from fastsim_plugin_mission.blueprint.admission import admit_blueprint

    data = handoff_document()
    blueprint = graph(data["secondary_ee"])
    del data["name"]
    blueprint["pull"]["action"]["motions"]["move"] = data
    admitted = admit_blueprint(compile_recipe_graph(blueprint))
    move = admitted.entries[0].unit.motion_list[0]
    assert move.handoff.push_geometry == "panel"
    assert admitted.entries[0].pose_sets[0].entries[0].position == (0.0, 1.0, -0.005)


def test_handoff_cannot_override_a_configured_gripper_lock(scene):
    backend, motion, _ = scene
    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution
    with pytest.raises(ValueError, match="conflict with configured locks"):
        RevoluteDoorExecution(replace(backend.config, held_joints=("grip",)), motion,
                              backend._robot, None, None)


def test_external_release_recaptures_gripper_without_qp_actuation(scene):
    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

    backend, motion, observed = scene
    execution = RevoluteDoorExecution(
        replace(backend.config, held_joints=("grip",)), motion, backend._robot,
        backend.start(), backend._solver_config, external_release=True,
    )
    try:
        first = execution.step(observed)
        assert first.phase == "release"
        assert first.positions["grip"] == observed.positions["grip"]
        partial = execution.step(replace(observed, timestamp=.02, positions={**observed.positions, "grip": .02}))
        assert partial.phase == "release"
        assert partial.positions["grip"] == .02
        opened = execution.step(replace(observed, timestamp=.04, positions={**observed.positions, "grip": .04}))
        assert opened.phase == "push"
        assert opened.positions["grip"] == .04
    finally:
        execution.close()
