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
    panel = Obstacle("panel", coal.Box(1, 0.5, 0.1), pin.SE3(np.eye(3), np.array([0.0, 1.0, -0.055])))
    goal = Transform((0.0, 1.0, -0.005))
    observed = replace(
        state(), positions={"right_x": 0.0, "left_x": 0.0, "grip": 0.0}, obstacles=(panel,), secondary_goals=(goal,)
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


@pytest.mark.parametrize("case", ["far", "wrong_side", "floating_annotation", "doorframe"])
def test_proximity_does_not_override_geometry(scene, case):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    backend, motion, observed = scene
    if case == "far":
        observed = replace(observed, positions={**observed.positions, "left_x": 0.2})
    elif case == "wrong_side":
        observed = replace(observed, secondary_goals=(Transform((0.0, 1.0, 0.01)),))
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


def test_stale_state_and_no_angle_progress_stop(scene):
    backend, motion, observed = scene
    policy = GeometricHandoff(backend.config, motion, backend._robot)
    update(policy, observed)
    with pytest.raises(ValueError, match="fresh"):
        update(policy, observed)
    with pytest.raises(RuntimeError, match="no measured door-angle progress"):
        update(policy, replace(observed, timestamp=5.01))


def test_tip_offset_is_used_in_readiness_and_point_task(scene):
    backend, motion, observed = scene
    preset = replace(backend.config.effectors["left_tip"], point=(0.2, 0.0, 0.0))
    config = replace(backend.config, effectors={**backend.config.effectors, "left_tip": preset})
    policy = GeometricHandoff(config, motion, backend._robot)
    _, tasks, _ = update(policy, observed)
    assert policy.phase == "pull"
    assert tuple(tasks[0].local_point) == (0.2, 0, 0)
    assert tuple(tasks[0].point) == (0.2, 1, 0)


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


def test_native_handoff_completes_only_after_measured_push_progress(scene):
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
    assert execution.step(final).done and execution.closed


def test_completion_cannot_hide_a_lost_push_region(scene):
    backend, motion, observed = scene
    execution = start_door(backend, replace(motion, door=replace(motion.door, target_angle_rad=0.02)))
    execution.step(observed)
    opened = replace(observed, timestamp=0.02, positions={**observed.positions, "grip": 0.04})
    execution.step(opened)
    with pytest.raises(RuntimeError, match="lost the admitted"):
        execution.step(
            replace(opened, timestamp=0.04, measured_angle=0.02, positions={**opened.positions, "left_x": 0.2})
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
