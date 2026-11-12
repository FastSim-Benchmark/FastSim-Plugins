"""Grouped contact authoring and measured door-angle completion."""

import math
from dataclasses import replace

import pytest
from fastsim_plugin_mission_test_support.solvers import numeric_configuration as decode_solver_configuration

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import (
    RevoluteDoorMotion,
    decode_motion,
    encode_motion,
)
from fastsim_plugin_mission.task.unisolver import Ok, SolverRole, Transform, UniSolverSession
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyState


def document():
    return {"robot": "robot",
        "name": "open",
        "kind": "revolute_door",
        "unspecified_joints": "free",
        "ee": "right",
        "solver_profile": "door_qp",
        "door": {"object": "door", "joint": "hinge", "target_angle_rad": 0.8},
        "contact": {
            "geometry": "door_handle", "robot_frames": ["right"],
        },
    }


def secondary_document(position=(0.3, 1, 0), tool_frame="left"):
    return {"ee": tool_frame, "target": {
        "name": f"world_to_{tool_frame}",
        "pose": {"source": "inline", "frame": "world", "data": [
            {"name": "goal", "position": list(position), "quaternion": [1, 0, 0, 0]},
        ]},
        "trans": [],
    }}


def test_robot_collision_exempt_objects_roundtrip_and_default():
    default = decode_motion(document(), "$")
    assert default.robot_collision_exempt_objects == ()
    assert "robot_collision_exempt_objects" not in encode_motion(default)
    motion = decode_motion({**document(), "robot_collision_exempt_objects": ["milk", "phone"]}, "$")
    assert motion.robot_collision_exempt_objects == ("milk", "phone")
    assert encode_motion(motion)["robot_collision_exempt_objects"] == ["milk", "phone"]
    assert decode_motion(encode_motion(motion), "$") == motion


@pytest.mark.parametrize("value", [None, "milk", {}, [""], [" milk"], [True], [3], [["milk"]],
                                   ["milk", "milk"], ["door"], ["robot"]])
def test_invalid_robot_collision_exempt_objects(value):
    with pytest.raises(ConfigurationError, match="robot_collision_exempt_objects"):
        decode_motion({**document(), "robot_collision_exempt_objects": value}, "$")


@pytest.mark.parametrize("secondary", [False, True])
def test_roundtrip_preserves_simple_and_optional_second_ee(secondary):
    value = document()
    if secondary:
        value["secondary_ee"] = secondary_document((1, 0.2, 1.1))
    motion = decode_motion(value, "$.motion")
    assert isinstance(motion, RevoluteDoorMotion)
    assert (motion.secondary_ee is not None) == secondary
    assert decode_motion(encode_motion(motion), "$.motion") == motion


@pytest.mark.parametrize(
    "group,key,value",
    [
        ("tracking", "max_steps", True),
        ("tracking", "max_steps", 0),
        ("tracking", "max_steps", 100001),
        ("tracking", "max_tilt_rad", math.pi / 2),
        ("tracking", "max_grasp_error_m", 0),
        ("tracking", "lookahead_rad", -1),
        ("door", "angle_tolerance_rad", 0),
        ("door", "target_angle_rad", float("nan")),
        ("contact", "robot_frames", "right"),
        ("contact", "robot_frames", []),
        ("contact", "robot_frames", ["right", "right"]),
        ("contact", "robot_frames", [""]),
        ("grasp", "axis", [0, 0, 2]),
        ("contact", "geometry", ""),
        ("grasp", "point", [0, 0]),
        ("grasp", "link", ""),
        ("tool", "axis", [0, 0, 0]),
        ("tool", "point", [0, 0, True]),
        ("door", "unknown", 1),
        ("contact", "link", "handle"),
        ("tool", "unknown", 1),
        ("tracking", "unknown", 1),
    ],
)
def test_invalid_motion_is_rejected(group, key, value):
    data = document()
    data.setdefault(group, {})[key] = value
    with pytest.raises(ConfigurationError):
        decode_motion(data, "$.motion")


@pytest.mark.parametrize("group", ["door", "grasp", "contact", "tool", "tracking", "secondary_ee"])
def test_groups_reject_null(group):
    data = document()
    data[group] = None
    with pytest.raises(ConfigurationError):
        decode_motion(data, "$.motion")


@pytest.mark.parametrize("group", ["door", "contact"])
def test_required_groups_cannot_be_omitted(group):
    data = document()
    del data[group]
    with pytest.raises(ConfigurationError, match="missing required"):
        decode_motion(data, "$.motion")


@pytest.mark.parametrize("group,key", [
    ("door", "object"), ("door", "joint"), ("door", "target_angle_rad"),
    ("contact", "geometry"), ("contact", "robot_frames"),
])
def test_required_nested_fields_cannot_be_omitted(group, key):
    data = document()
    del data[group][key]
    with pytest.raises(ConfigurationError) as error:
        decode_motion(data, "$.motion")
    assert error.value.path == f"$.motion.{group}"


@pytest.mark.parametrize("field", [
    "object", "joint", "target_angle_rad", "angle_tolerance_rad", "handle_link", "handle_geometry",
    "handle_point", "handle_axis", "contact_frames", "tool_point", "tool_axis",
    "lookahead_rad", "max_tilt_rad", "max_grasp_error_m", "max_steps", "handle",
])
def test_flat_and_handle_fields_are_rejected(field):
    data = document()
    data[field] = "legacy"
    with pytest.raises(ConfigurationError, match="unknown field"):
        decode_motion(data, "$.motion")


def test_automatic_tracking_is_absent_from_authoring_roundtrip():
    motion = decode_motion(document(), "$.motion")
    assert not hasattr(motion, "tracking")
    assert not hasattr(motion.door, "angle_tolerance_rad")
    assert not hasattr(motion.contact, "link")
    data = document()
    data["contact"]["geometry"] = "door_recess_lip"
    motion = decode_motion(data, "$.motion")
    assert decode_motion(encode_motion(motion), "$.motion") == motion
    assert set(encode_motion(motion)) == {
        "name", "kind", "robot", "ee", "solver_profile", "door", "contact", "unspecified_joints",
    }


@pytest.mark.parametrize("value", [{}, {"lookahead_rad": 0.015}, {"max_steps": 5000}])
def test_tracking_group_is_rejected_even_with_previous_defaults(value):
    data = document()
    data["tracking"] = value
    with pytest.raises(ConfigurationError, match="unknown"):
        decode_motion(data, "$")


@pytest.mark.parametrize("group", ["grasp", "tool"])
def test_authored_axis_is_replaced_by_the_captured_door_axis(group):
    data = document()
    data[group] = {"axis": [0, 0, 1]}
    with pytest.raises(ConfigurationError, match="unknown"):
        decode_motion(data, "$")


@pytest.mark.parametrize("group,value", [
    ("grasp", {}), ("grasp", {"link": "handle", "point": [0, 0, 0]}),
    ("tool", {}), ("tool", {"point": [0, 0, 0.005]}),
])
def test_manual_grasp_and_tool_groups_are_rejected(group, value):
    data = document()
    data[group] = value
    with pytest.raises(ConfigurationError, match="unknown"):
        decode_motion(data, "$")


@pytest.mark.parametrize("value", [0.005, 0.01])
def test_angle_tolerance_is_not_an_authoring_parameter(value):
    data = document()
    data["door"]["angle_tolerance_rad"] = value
    with pytest.raises(ConfigurationError, match="unknown"):
        decode_motion(data, "$.motion")


@pytest.mark.parametrize("key,value", [("point", [0, 0, 0]), ("axis", [0, 0, 1])])
def test_contact_permission_does_not_contain_grasp_targets(key, value):
    data = document()
    data["contact"][key] = value
    with pytest.raises(ConfigurationError, match="unknown"):
        decode_motion(data, "$.motion")


@pytest.mark.parametrize("key,value", [("tool_frame", "left"), ("position", [0, 0, 0]), ("weight", 2.0)])
def test_secondary_ee_rejects_the_previous_custom_form(key, value):
    data = document()
    data["secondary_ee"] = {**secondary_document(), key: value}
    with pytest.raises(ConfigurationError, match="unknown"):
        decode_motion(data, "$.motion")


def test_secondary_target_rejects_scripted_wait_and_angle_gates():
    for field in ("start_angle_rad", "wait_s", "staging_point", "full_angle_rad"):
        data = document()
        data["secondary_ee"] = {**secondary_document(), field: 1}
        with pytest.raises(ConfigurationError, match="unknown"):
            decode_motion(data, "$.motion")


def test_removed_path_motion_is_rejected():
    with pytest.raises(ConfigurationError):
        decode_motion({"name": "old", "kind": "pose_path"}, "$.motion")


def test_wholebody_solver_role_is_distinct():
    spec = {
        "qp": {
            "backend": "wholebody_qp",
            "role": "wholebody",
            "config": {
                "urdf_path": "robot.urdf",
                "tool_frame": "right",
            },
        }
    }
    config = decode_solver_configuration(spec)
    assert config.unisolver_specs[0].role is SolverRole.WHOLEBODY
    spec["qp"]["role"] = "arm"
    with pytest.raises(ConfigurationError, match="wholebody"):
        decode_solver_configuration(spec)


@pytest.mark.parametrize("value", [True, 0, 100001, 1.5])
def test_solver_iteration_budget_rejects_invalid_values(value):
    with pytest.raises(ValueError, match="max_iterations"):
        WholeBodyQPConfig("robot.urdf", "right", max_iterations=value)


@pytest.fixture
def native_backend(tmp_path):
    pytest.importorskip("fastsim_wholebody_qp")
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    path = tmp_path / "two_tools.urdf"
    path.write_text("""<robot name="test"><link name="base"/><link name="right"/><link name="left"/>
      <joint name="right_x" type="prismatic"><parent link="base"/><child link="right"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="left_x" type="prismatic"><parent link="base"/><child link="left"/>
        <origin xyz="0 1 0"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    </robot>""")
    return WholeBodyQPBackend(WholeBodyQPConfig(str(path), "right"))


def start_door(backend, motion):
    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

    numerical = backend.start()
    try:
        limits = {"velocity": dict.fromkeys(backend._robot.independent, 1.),
                  "acceleration": dict.fromkeys(backend._robot.independent, 4.),
                  "jerk": dict.fromkeys(backend._robot.independent, 60.)}
        return RevoluteDoorExecution(backend.config, motion, backend._robot, numerical, backend._solver_config,
                                     transfer_limits=limits)
    except BaseException:
        numerical.close()
        raise


def state(angle=0.0, timestamp=0.0, secondary_goals=()):
    import numpy as np
    import pinocchio as pin

    return WholeBodyState(
        {"right_x": 0, "left_x": 0},
        timestamp,
        angle,
        pin.SE3.Identity(),
        pin.SE3(np.eye(3), np.array([0., -1., 0.])),
        np.array([0.0, 0, 1]),
        pin.SE3.Identity(),
        (),
        secondary_goals=secondary_goals,
        world_filter_center=np.zeros(3),
    )


def test_measured_completion_stops_without_further_commands(native_backend):
    motion = decode_motion(document(), "$.motion")
    execution = start_door(native_backend, motion)
    command = execution.step(state())
    assert not command.done  # Even though the primary tool has zero error.
    assert not execution.step(state(0.8, 0.1)).done
    assert not execution.step(state(0.8, 0.2)).done
    assert not execution.step(state(0.8, 0.3)).done
    assert execution.step(state(0.8, 0.6)).done
    execution.close()
    with pytest.raises(RuntimeError, match="closed"):
        execution.step(state(0.8, 0.7))


def test_zero_applied_single_command_restores_drive_and_velocity_history(native_backend):
    import numpy as np

    execution = start_door(native_backend, decode_motion(document(), "$.motion"))
    assert execution._checkpoint_single_command() is None
    execution.step(state())
    checkpoint = execution._checkpoint_single_command()
    original_anchor = execution.ee_in_door.copy()
    solver = execution.solver
    execution.step(state(0., .3))
    assert not np.array_equal(execution.command_q, checkpoint.values["command_q"])
    assert not np.array_equal(solver.solver.previous, checkpoint.velocity)
    execution._restore_single_command(checkpoint)
    assert execution.solver is solver and not execution.closed
    np.testing.assert_array_equal(execution.command_q, checkpoint.values["command_q"])
    np.testing.assert_array_equal(solver.solver.previous, checkpoint.velocity)
    np.testing.assert_array_equal(execution.ee_in_door, original_anchor)
    assert execution.goal.last_timestamp == checkpoint.values["goal"].last_timestamp
    with pytest.raises(RuntimeError, match="owner"):
        execution._restore_single_command(replace(checkpoint, owner=object()))
    assert not execution.step(state(0., .5)).done
    execution.close()


def test_sequential_executions_reuse_prepared_model_and_osqp(native_backend):
    motion = decode_motion(document(), "$.motion")
    robot, solver = native_backend._robot, native_backend._solver
    osqp = solver.solver
    first = start_door(native_backend, motion)
    with pytest.raises(RuntimeError, match="already active"):
        start_door(native_backend, motion)
    assert not first.step(state()).done
    assert not first.step(state(0.8, 0.1)).done
    assert not first.step(state(0.8, 0.2)).done
    assert not first.step(state(0.8, 0.3)).done
    assert first.step(state(0.8, 0.6)).done
    second = start_door(native_backend, motion)
    assert not second.step(state(timestamp=1.0)).done
    assert second.robot is robot and second.solver.solver is solver
    assert solver.solver is osqp
    native_backend.close()
    assert second._prepared_solver.closed
    with pytest.raises(RuntimeError, match="closed"):
        start_door(native_backend, motion)


@pytest.mark.parametrize("radius,dt,speed,expected_angle", [
    (0.2, 0.01, 0.7, 0.03),
    (0.1, 0.01, 0.7, 0.03),
    (1.0, 0.01, 0.7, 0.007),
    (1.0, 0.002, 0.7, 0.0014),
    (1.0, 0.01, 0.1, 0.001),
    (2.0, 0.01, 5.0, 0.005),
])
def test_reference_advance_uses_radius_period_and_joint_speed(native_backend, radius, dt, speed, expected_angle):
    import numpy as np
    import pinocchio as pin

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    config = replace(native_backend.config, dt=dt, joint_motion={"right_x": {"speed_limit": speed}})
    execution = start_door(WholeBodyQPBackend(config), decode_motion(document(), "$"))
    observed = replace(state(), hinge_pose=pin.SE3(np.eye(3), np.array([0., -radius, 0.])))
    assert not execution.step(observed).done
    angle = execution._opening_lookahead(observed.hinge_pose, observed.hinge_axis, np.zeros(3), np.zeros(3))
    assert angle == pytest.approx(expected_angle)
    assert radius * angle <= config.dt * min(speed, 1.0) + 1e-12
    assert angle <= execution.goal.lookahead


def test_single_grasp_slip_reduces_arc_without_recapturing_anchor(native_backend):
    import numpy as np

    execution = start_door(native_backend, decode_motion(document(), "$"))
    observed = state()
    execution.step(observed)
    anchor = execution.ee_in_door.copy()
    args = (observed.hinge_pose, observed.hinge_axis, np.zeros(3), np.zeros(3))
    nominal = execution._opening_lookahead(*args)
    execution.diagnostics["single_transverse_error_m"] = 2 * execution.config.alignment_tolerance_m
    reduced = execution._opening_lookahead(*args)
    assert 0 < reduced < nominal
    assert execution.diagnostics["single_progress_scale"] == pytest.approx(.0625)
    np.testing.assert_array_equal(execution.ee_in_door, anchor)
    execution.diagnostics["single_transverse_error_m"] = 0.
    assert execution._opening_lookahead(*args) == pytest.approx(nominal)


def test_single_grasp_slowdown_preserves_supported_pull_preload(native_backend):
    import numpy as np
    import pinocchio as pin

    execution = start_door(native_backend, decode_motion(document(), "$"))
    observed = replace(state(), hinge_pose=pin.SE3(np.eye(3), np.array([0., -.38, 0.])))
    execution.step(observed)
    # Observed stable grasp: slowing progress must not put its reference behind
    # the supported tool deflection while substantial door travel remains.
    execution._single_compliance_lead = .0124
    execution.diagnostics.update(single_transverse_error_m=0., inclination_error_rad=0.,
                                 single_tangential_error_m=.00475, measured_angle_rate_rad_s=0.)
    advance = execution._opening_lookahead(observed.hinge_pose, observed.hinge_axis, np.zeros(3), np.zeros(3))
    assert execution._single_compliance_lead < advance < execution._single_compliance_lead + execution.goal.lookahead
    assert 0 < execution.diagnostics["single_progress_scale"] < 1


def test_supported_deflection_can_exceed_slow_nominal_lead_within_geometric_cap(native_backend):
    import numpy as np
    import pinocchio as pin

    execution = start_door(native_backend, decode_motion(document(), "$"))
    radius, deflection = .38, .014
    observed = replace(state(), hinge_pose=pin.SE3(np.eye(3), np.array([0., -radius, 0.])))
    execution.step(observed)
    # Exercise compensation when the caller deliberately slows nominal progress.
    execution.goal.lookahead = .0125
    reference = np.zeros(3)
    tool = np.array([-radius*math.sin(deflection), radius*(math.cos(deflection)-1), 0.])
    execution.diagnostics.update(single_transverse_error_m=0., inclination_error_rad=0.,
        single_tangential_error_m=radius*math.sin(deflection), measured_angle_rate_rad_s=0.)
    cap = execution._opening_reference_cap(observed.hinge_pose, observed.hinge_axis, reference, tool)
    assert execution.goal.lookahead < deflection < cap
    for _ in range(200):
        execution._update_grasp_progress_lead(observed.hinge_pose, observed.hinge_axis, reference, tool, True)
    advance = execution._opening_lookahead(observed.hinge_pose, observed.hinge_axis, reference, tool)
    # Reducing intentional arc speed must not also remove the compensation
    # needed to sustain an already retained grasp under load.
    assert execution._single_compliance_lead > execution.goal.lookahead
    assert deflection < advance <= cap
    for _ in range(200):
        execution._update_grasp_progress_lead(observed.hinge_pose, observed.hinge_axis, reference, tool, False)
    assert execution._single_compliance_lead < 1e-5


def test_single_grasp_compensation_and_total_reference_remain_rate_bounded(native_backend):
    import numpy as np
    import pinocchio as pin

    execution = start_door(native_backend, decode_motion(document(), "$"))
    radius, deflection = .38, .2
    observed = replace(state(), hinge_pose=pin.SE3(np.eye(3), np.array([0., -radius, 0.])))
    execution.step(observed)
    reference = np.zeros(3)
    tool = np.array([-radius*math.sin(deflection), radius*(math.cos(deflection)-1), 0.])
    cap = execution._opening_reference_cap(observed.hinge_pose, observed.hinge_axis, reference, tool)
    assert cap < deflection
    execution.diagnostics.update(single_transverse_error_m=0., inclination_error_rad=0.,
        single_tangential_error_m=radius*math.sin(deflection), measured_angle_rate_rad_s=0.)
    for _ in range(200):
        execution._update_grasp_progress_lead(observed.hinge_pose, observed.hinge_axis, reference, tool, True)
    assert 0 < execution._single_compliance_lead <= cap
    assert execution._opening_lookahead(observed.hinge_pose, observed.hinge_axis, reference, tool) <= cap


def test_small_door_has_smaller_reference_arc(native_backend):
    import numpy as np
    import pinocchio as pin

    execution = start_door(native_backend, decode_motion(document(), "$"))
    execution.step(state())
    arcs = []
    for radius in (0.05, 0.1):
        hinge = pin.SE3(np.eye(3), np.array([0., -radius, 0.]))
        angle = execution._opening_lookahead(hinge, np.array([0., 0., 1.]), np.zeros(3), np.zeros(3))
        arcs.append(radius * angle)
    assert arcs[1] == pytest.approx(2 * arcs[0])


def test_unresolved_radius_is_rejected_unless_already_complete(native_backend):
    import pinocchio as pin

    motion = decode_motion(document(), "$")
    observed = replace(state(), hinge_pose=pin.SE3.Identity())
    with pytest.raises(RuntimeError, match="radius is unresolved"):
        start_door(native_backend, motion).step(observed)
    execution = start_door(native_backend, motion)
    assert not execution.step(replace(observed, measured_angle=0.8)).done
    assert not execution.step(replace(observed, measured_angle=0.8, timestamp=.1)).done
    assert not execution.step(replace(observed, measured_angle=0.8, timestamp=.2)).done
    assert execution.step(replace(observed, measured_angle=0.8, timestamp=.5)).done


def test_held_joint_cannot_supply_reference_speed(native_backend):
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    config = replace(native_backend.config, held_joints=("right_x",))
    with pytest.raises(RuntimeError, match="no modeled tangential"):
        start_door(WholeBodyQPBackend(config), decode_motion(document(), "$")).step(state())


def test_grasp_drift_uses_model_alignment_precision(native_backend):
    execution = start_door(native_backend, decode_motion(document(), "$"))
    execution.step(state())
    observed = replace(state(), positions={"right_x": 0.003, "left_x": 0})
    with pytest.raises(RuntimeError, match="EE/door position drifted"):
        execution.step(replace(observed, timestamp=0.02))


def test_retained_opposing_contacts_allow_drift_without_resetting_reference(native_backend, monkeypatch):
    import numpy as np

    execution = start_door(native_backend, decode_motion(document(), "$"))
    monkeypatch.setattr(execution._contact_witness, "observe",
                        lambda _: {"established": True, "retained": True})
    execution.step(state())
    initial = execution.ee_in_door.copy()
    command = execution.step(replace(state(timestamp=0.02), positions={"right_x": -0.02, "left_x": 0}))
    assert command.grasp_error_m == pytest.approx(.02)
    np.testing.assert_array_equal(execution.ee_in_door, initial)
    # A retained single-hand grasp ahead of its frozen material reference must
    # correct that drift instead of reanchoring the next target to the slip.
    joint = native_backend._robot.model.joints[native_backend._robot.model.getJointId("right_x")]
    assert execution.solver.solver.previous[joint.idx_v] > 0


def test_lost_opposing_contacts_reject_even_without_tcp_drift(native_backend, monkeypatch):
    execution = start_door(native_backend, decode_motion(document(), "$"))
    monkeypatch.setattr(execution._contact_witness, "observe",
                        lambda _: {"established": True, "retained": True})
    execution.step(state())
    monkeypatch.setattr(execution._contact_witness, "observe",
                        lambda _: {"established": True, "retained": False})
    with pytest.raises(RuntimeError, match="lost established opposing"):
        execution.step(state(timestamp=0.02))


def test_initial_ee_position_is_captured_without_a_manual_contact_offset(native_backend):
    import numpy as np
    import pinocchio as pin

    observed = replace(
        state(), positions={"right_x": 0.25, "left_x": 0},
        door_pose=pin.SE3(pin.rpy.rpyToMatrix(0.1, 0.2, 0.3), np.array([0.7, -0.2, 0.1])),
    )
    motion = decode_motion(document(), "$")
    execution = start_door(native_backend, motion)
    assert execution.step(observed).grasp_error_m == pytest.approx(0, abs=1e-12)
    np.testing.assert_allclose(execution.ee_in_door, observed.door_pose.actInv(np.array([0.25, 0., 0.])))
    frozen = execution.ee_in_door.copy()
    shifted = replace(observed, timestamp=0.02, positions={"right_x": 0.26, "left_x": 0})
    with pytest.raises(RuntimeError, match="position drifted"):
        execution.step(shifted)
    np.testing.assert_allclose(execution.ee_in_door, frozen)
    # A new Motion captures its own established grasp rather than reusing the old one.
    assert start_door(native_backend, motion).step(shifted).grasp_error_m == pytest.approx(0, abs=1e-12)


@pytest.mark.parametrize("direction", [-1, 1])
def test_captured_ee_follows_measured_door_arc_in_both_directions(tmp_path, direction):
    pytest.importorskip("fastsim_wholebody_qp")
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import RevolutePath

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    path = tmp_path / "xy.urdf"
    path.write_text('''<robot name="xy"><link name="base"/><link name="slide"/><link name="right"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="slide"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="y" type="prismatic"><parent link="slide"/><child link="right"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    </robot>''')
    backend = WholeBodyQPBackend(WholeBodyQPConfig(str(path), "right"))
    data = document()
    data["door"]["target_angle_rad"] = 0.2 + direction * 0.04
    execution = start_door(backend, decode_motion(data, "$"))
    initial = replace(
        state(angle=0.2), positions={"x": 0.2, "y": 0.1},
        door_pose=pin.SE3(pin.rpy.rpyToMatrix(0.1, 0.2, 0.3), np.array([0.7, -0.2, 0.1])),
    )
    command = execution.step(initial)
    assert not command.done and command.grasp_error_m < 1e-12
    assert command.positions["x"] == pytest.approx(.2), "The startup ramp begins without an arc jump."
    frozen = execution.ee_in_door.copy()
    initial_ee = pin.SE3(np.eye(3), np.array([0.2, 0.1, 0.]))
    for index, delta in enumerate((0.02, 0.04), start=1):
        angle = direction * delta
        # Independent rigid-body rotation of the observed door and robot EE.
        axis_pose = initial.hinge_pose
        rotation = pin.SE3(pin.rpy.rpyToMatrix(0., 0., angle), np.zeros(3))
        displacement = axis_pose * rotation * axis_pose.inverse()
        ee = displacement * initial_ee
        observed = replace(
            initial, timestamp=index * 0.02, measured_angle=0.2 + angle,
            door_pose=displacement * initial.door_pose,
            positions={"x": float(ee.translation[0]), "y": float(ee.translation[1])},
        )
        command = execution.step(observed)
        assert command.grasp_error_m < 1e-12
        assert not command.done
        np.testing.assert_allclose(execution.ee_in_door, frozen)
        np.testing.assert_allclose(
            observed.door_pose.act(frozen),
            RevolutePath(axis_pose.translation, initial.hinge_axis, initial_ee).pose(angle).translation,
            atol=1e-12,
        )
    assert not execution.step(replace(observed, timestamp=.14)).done
    assert not execution.step(replace(observed, timestamp=.24)).done
    assert execution.step(replace(observed, timestamp=.54)).done


@pytest.mark.parametrize("change", ["spin", "pitch", "roll"])
def test_captured_hinge_in_tool_preserves_inclination_and_allows_spin(tmp_path, change):
    pytest.importorskip("fastsim_wholebody_qp")
    import numpy as np
    import pinocchio as pin

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    path = tmp_path / "wrist.urdf"
    links = ["base", "slide_x", "slide_y", "yaw_link", "pitch_link", "right"]
    joints = [("x", "prismatic", "1 0 0"), ("y", "prismatic", "0 1 0"),
              ("yaw", "revolute", "0 0 1"), ("pitch", "revolute", "0 1 0"),
              ("roll", "revolute", "1 0 0")]
    path.write_text('<robot name="wrist">' + ''.join(f'<link name="{link}"/>' for link in links) + ''.join(
        f'<joint name="{name}" type="{kind}"><parent link="{links[i]}"/><child link="{links[i + 1]}"/>'
        f'<axis xyz="{axis}"/><limit lower="-3" upper="3" effort="10" velocity="1"/></joint>'
        for i, (name, kind, axis) in enumerate(joints)
    ) + '</robot>')
    backend = WholeBodyQPBackend(WholeBodyQPConfig(str(path), "right"))
    execution = start_door(backend, decode_motion(document(), "$"))
    initial = {"x": 0., "y": 0., "yaw": 0., "pitch": 0.4, "roll": 0.2}
    execution.step(replace(state(), positions=initial))
    captured = execution.hinge_in_tool.copy()
    assert not np.allclose(captured, [0, 0, 1])
    moved = {**initial, **({"yaw": 0.7} if change == "spin" else {change: initial[change] + 0.03})}
    # Represent an observed commanded configuration, isolating the orientation contract.
    execution.command_q = execution.robot.configuration(moved)
    observed = replace(state(timestamp=0.02), positions=moved)
    if change == "spin":
        assert not execution.step(observed).done
        np.testing.assert_allclose(execution.hinge_in_tool, captured)
        np.testing.assert_allclose(execution.robot.pose("right").rotation @ captured, observed.hinge_axis, atol=1e-12)
        # The same inclination also survives a change of the model's world frame.
        root = pin.SE3(pin.rpy.rpyToMatrix(0.3, -0.2, 0.5), np.array([2., -1., 0.4]))
        moved_world = replace(
            observed, timestamp=0.04, world_from_model=root,
            hinge_pose=root * observed.hinge_pose, door_pose=root * observed.door_pose,
            hinge_axis=root.rotation @ observed.hinge_axis,
        )
        assert not execution.step(moved_world).done
    else:
        with pytest.raises(RuntimeError, match="inclination drift"):
            execution.step(observed)


def test_axis_tracking_rejects_unusable_model_precision(native_backend):
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    with pytest.raises(ValueError, match="below pi/2"):
        WholeBodyQPBackend(replace(native_backend.config, alignment_tolerance_rad=math.pi / 2))


def test_single_completion_uses_one_degree_band_and_native_stationary_window(native_backend):
    execution = start_door(native_backend, decode_motion(document(), "$.motion"))
    assert not execution.step(state(angle=0.794)).done
    assert not execution.step(state(angle=0.796, timestamp=0.1)).done
    assert not execution.step(state(angle=0.796, timestamp=0.2)).done
    assert not execution.step(state(angle=0.796, timestamp=0.3)).done
    assert execution.step(state(angle=0.796, timestamp=0.6)).done
    assert execution.goal.tolerance == pytest.approx(math.radians(1.))


def test_secondary_selects_nearest_generated_position_and_freezes_it(native_backend):
    data = document()
    data["secondary_ee"] = secondary_document()
    execution = start_door(native_backend, decode_motion(data, "$.motion"))
    goals = (Transform((0.7, 1, 0)), Transform((0.2, 1, 0)))
    first = execution.step(state(secondary_goals=goals))
    assert first.secondary_goal_index == 1
    assert first.secondary_error_m == pytest.approx(0.2)
    assert execution.step(state(timestamp=0.02)).secondary_goal_index == 1
    with pytest.raises(ValueError, match="frozen"):
        execution.step(state(timestamp=0.04, secondary_goals=(Transform((0, 1, 0)),)))


def test_secondary_requires_resolved_candidates_and_valid_distinct_frame(native_backend):
    data = document()
    data["secondary_ee"] = secondary_document()
    with pytest.raises(ValueError, match="resolved pose candidates"):
        start_door(native_backend, decode_motion(data, "$")).step(state())
    for frame in ("right", "absent"):
        data["secondary_ee"] = secondary_document(tool_frame=frame)
        with pytest.raises(ValueError, match="frame"):
            start_door(native_backend, decode_motion(data, "$"))


def test_stale_measurements_cannot_complete(native_backend):
    motion = decode_motion(document(), "$.motion")
    execution = start_door(native_backend, motion)
    execution.step(state())
    with pytest.raises(ValueError, match="fresh"):
        execution.step(state(0.8))
    with pytest.raises(RuntimeError, match="closed"):
        execution.step(state(0, 0.1))
    assert not start_door(native_backend, motion).step(state(0, 0.1)).done


def test_native_backend_registration_session_and_secondary_goal(native_backend):
    config = native_backend.config
    declarations = decode_solver_configuration(
        {
            "qp": {
                "backend": "wholebody_qp",
                "role": "wholebody",
                "config": {
                    "urdf_path": config.urdf_path,
                    "tool_frame": config.tool_frame,
                },
            }
        }
    )
    result = UniSolverSession.create(declarations.unisolver_specs)
    assert isinstance(result, Ok)
    session = result.value
    assert isinstance(session.prepare(), Ok)
    backend = session.wholebody_backend("qp")
    assert isinstance(backend, Ok)
    data = document()
    data["secondary_ee"] = secondary_document()
    execution = start_door(backend.value, decode_motion(data, "$.motion"))
    command = execution.step(state(secondary_goals=(Transform((0.3, 1, 0)),)))
    assert command.positions["left_x"] > 0
    assert command.secondary_error_m == pytest.approx(0.3)
    assert not command.done
    execution.close()
    assert isinstance(session.close(), Ok)


def test_secondary_commands_accumulate_under_load_and_reject_tracking_drift(native_backend):
    data = document()
    data["secondary_ee"] = secondary_document()
    execution = start_door(native_backend, decode_motion(data, "$.motion"))
    first = execution.step(state(secondary_goals=(Transform((0.3, 1, 0)),)))
    second = execution.step(state(timestamp=0.02))
    assert second.positions["left_x"] > first.positions["left_x"] > 0
    with pytest.raises(RuntimeError, match="tracking error"):
        execution.step(replace(state(timestamp=0.04), positions={"right_x": 0, "left_x": -0.1}))


def test_explicit_held_contact_reference_is_retained(native_backend):
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    config = replace(native_backend.config, held_joints=("left_x",), held_joint_targets={"left_x": 0.2})
    execution = start_door(WholeBodyQPBackend(config), decode_motion(document(), "$.motion"))
    # Configured locks capture the measured value, not the authored placeholder.
    assert execution.step(state()).positions["left_x"] == pytest.approx(state().positions["left_x"])
    assert execution.step(state(timestamp=0.02)).positions["left_x"] == pytest.approx(state().positions["left_x"])
    with pytest.raises(ValueError, match="held_joints"):
        replace(native_backend.config, held_joint_targets={"left_x": 0.2})
    with pytest.raises(ValueError, match="limit"):
        WholeBodyQPBackend(replace(config, held_joint_targets={"left_x": 2}))


@pytest.mark.parametrize("separate_collider", [False, True])
def test_capture_uses_measured_hinge_child_and_geometry_origin_velocity(native_backend, separate_collider):
    from types import SimpleNamespace as NS

    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim.api.frames import FrameKind
    from fastsim.api.geometry import GeometryMotionClass, GeometryPurpose
    from fastsim.plugins import PluginContractError

    from fastsim_plugin_mission._wholebody_fastsim import WholeBodyCapture

    def pose(x=0.0):
        return NS(frame_id="world", xyz_m=(x, 0, 0), quat_xyzw=(0, 0, 0, 1))

    motion = decode_motion(document(), "$.motion")
    capture = WholeBodyCapture(native_backend.config, motion, "robot", "door", "base")
    entry = NS(
        geometry_id="door_handle",
        entity_id="door",
        link_id="handle",
        purpose=GeometryPurpose.COLLISION,
        motion_class=GeometryMotionClass.DYNAMIC,
        inline=None,
    )
    # A separate panel collider on the same link must retain avoidance.
    panel = NS(**{**vars(entry), "geometry_id": "door_panel"})
    capture.entries = (entry, panel)
    capture.identity = ("run", 1, "plan")
    capture.shapes = {"door_handle": (("", coal.Box(0.1, 0.1, 0.1), pin.SE3.Identity()),)}
    capture.shapes["door_panel"] = (("", coal.Box(1, 1, 0.1), pin.SE3.Identity()),)
    base_state = NS(link_id="base", pose=pose())
    handle_state = NS(
        link_id="handle", pose=pose(), twist=NS(frame_id="world", linear_m_s=(0, 0, 0), angular_rad_s=(0, 0, 1))
    )
    joint = NS(
        joint_id="hinge",
        authored_name="hinge",
        joint_type="revolute",
        position_unit="rad",
        lower=-1,
        upper=1,
        axis_frame_id="hinge_frame",
        axis_xyz=(0, 0, 1),
        parent_link_id="door_root",
        child_link_id="handle",
    )
    view = NS(
        run_id="run",
        generation=1,
        plan_digest="plan",
        observation_ref=NS(sim_time_s=1.5),
        geometry_catalog=NS(entries=(entry, panel)),
        frame_catalog=NS(frames=(NS(frame_id="world", kind=FrameKind.WORLD),)),
        frame_transforms=(NS(target_frame="world", source_frame="hinge_frame", target_T_source=pose()),),
        scene_catalog=NS(
            links=(
                NS(link_id="base", authored_name="base", entity_id="robot", frame_id="base_frame"),
                NS(link_id="handle", authored_name="handle", entity_id="door", frame_id="handle_frame"),
            ),
            articulations=(
                NS(
                    entity_id="robot",
                    joints=tuple(
                        NS(joint_id=name, authored_name=name, position_unit="m") for name in ("right_x", "left_x")
                    ),
                ),
                NS(entity_id="door", joints=(joint,)),
            ),
        ),
        scene_state=NS(
            link_states=(base_state, handle_state),
            entity_states=(),
            articulation_states=(
                NS(entity_id="robot", joint_ids=("right_x", "left_x"), positions=(0, 0), position_units=("m", "m")),
                NS(entity_id="door", joint_ids=("hinge",), positions=(0.2,), position_units=("rad",)),
            ),
        ),
        geometry_transforms=NS(transforms=(
            NS(geometry_id="door_handle", world_pose=pose(1)), NS(geometry_id="door_panel", world_pose=pose(1)),
        )),
    )
    if separate_collider:
        entry.link_id = "recess-id"
        view.scene_catalog.links += (
            NS(link_id="recess-id", authored_name="recess", entity_id="door", frame_id="recess-frame"),
        )
        view.scene_catalog.articulations[1].joints += (
            NS(authored_name="recess_fixed", child_link_id="recess-id", parent_link_id="handle", joint_type="fixed"),
        )
        view.scene_state.link_states += (NS(link_id="recess-id", pose=pose(0.25), twist=handle_state.twist),)
    result = capture.state(view)
    assert result.door_pose.translation[0] == 0  # The hinge child, regardless of collider ownership.
    assert result.measured_angle == 0.2 and result.timestamp == 1.5
    obstacle = result.obstacles[0]
    np.testing.assert_allclose(obstacle.linear_velocity, [0, 0.75 if separate_collider else 1, 0])
    np.testing.assert_allclose(obstacle.angular_velocity, [0, 0, 1])
    assert obstacle.allowed_frames == frozenset({"right"})
    assert result.obstacles[1].allowed_frames == frozenset()
    # The same measured reference supplies alignment and the filter center.
    np.testing.assert_allclose(result.world_filter_center, [0, 0, 0])
    capture.reference_link = "right"
    physical_link = NS(link_id="chassis", authored_name="right", entity_id="robot", frame_id="chassis_frame")
    physical_state = NS(link_id="chassis", pose=pose(0.3))
    view.scene_catalog.links += (physical_link,)
    original_states = view.scene_state.link_states
    view.scene_state.link_states += (physical_state,)
    robot_state = view.scene_state.articulation_states[0]
    robot_state.positions = (0.3, 0)
    np.testing.assert_allclose(capture.state(view).world_filter_center, [0.3, 0, 0])
    physical_state.pose = pose(0.4)
    robot_state.positions = (0.4, 0)
    np.testing.assert_allclose(capture.state(view).world_filter_center, [0.4, 0, 0])
    view.scene_state.link_states = original_states
    with pytest.raises(PluginContractError, match="physical base"):
        capture.state(view)
    capture.reference_link = "base"
    robot_state.positions = (0, 0)
    joint.child_link_id = "unrelated-link"
    with pytest.raises(PluginContractError, match="fixed descendant"):
        capture.state(view)
    joint.child_link_id = "handle"
    base_state.pose = pose(0.003)
    with pytest.raises(PluginContractError, match="alignment"):
        capture.state(view)
    view.generation = 2
    with pytest.raises(PluginContractError, match="generation"):
        capture.state(view)


@pytest.mark.parametrize("value", [{}, {"target": None}, {"target": {}}])
def test_secondary_requires_a_valid_target_wrapper(value):
    data = document()
    data["secondary_ee"] = value
    with pytest.raises(ConfigurationError):
        decode_motion(data, "$")


def test_secondary_rejects_flat_pose_target_and_encodes_canonical_wrapper():
    data = document()
    secondary = secondary_document()
    data["secondary_ee"] = secondary["target"]
    with pytest.raises(ConfigurationError):
        decode_motion(data, "$")
    data["secondary_ee"] = secondary
    encoded = encode_motion(decode_motion(data, "$"))
    assert set(encoded["secondary_ee"]) == {"ee", "target"}
    assert set(encoded["secondary_ee"]["target"]) == {"name", "pose", "trans"}


def test_door_omitted_joint_axes_are_held_instead_of_implicitly_freed(native_backend):
    data = document()
    data.pop("unspecified_joints")
    execution = start_door(native_backend, decode_motion(data, "$"))
    with pytest.raises(RuntimeError, match="no modeled tangential motion capability"):
        execution.step(state())


def test_door_free_cannot_override_configuration_lock(native_backend):
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
    config = replace(native_backend.config, held_joints=("right_x",))
    data = document()
    data["free_joints"] = ["right_x"]
    execution = start_door(WholeBodyQPBackend(config), decode_motion(data, "$"))
    with pytest.raises(ValueError, match="conflict"):
        execution.step(state())


def test_door_handoff_preserves_applied_servo_reference_and_measured_grasp(native_backend):
    from types import SimpleNamespace

    import numpy as np

    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

    solver = SimpleNamespace(
        reset=lambda **kwargs: None,
        step=lambda problem: SimpleNamespace(velocity=np.zeros(native_backend._robot.model.nv),
                                             minimum_distance=1.0, closest_pair=None),
        close=lambda: None,
    )
    execution = RevoluteDoorExecution(
        native_backend.config, decode_motion(document(), "$.motion"), native_backend._robot,
        solver, native_backend._solver_config, {"right_x": 0.001, "left_x": -0.001},
    )
    first = execution.step(state())
    assert first.positions == pytest.approx({"right_x": 0.001, "left_x": -0.001})
    assert first.grasp_error_m == pytest.approx(0.0)
    second = execution.step(state(timestamp=0.02))
    assert second.positions == pytest.approx(first.positions)
    assert second.grasp_error_m == pytest.approx(0.0)
    execution.close()


def test_passive_linkage_uses_each_measurement_without_commanding_a_return(native_backend):
    robot = native_backend._robot
    joint = robot.model.joints[robot.model.getJointId("left_x")]
    limits = robot.model.effortLimit.copy()
    limits[joint.idx_v] = 0.0
    robot.model.effortLimit = limits
    data = document()
    data["free_joints"] = ["right_x"]
    data["unspecified_joints"] = "hold_current"
    execution = start_door(native_backend, decode_motion(data, "$.motion"))
    execution.step(state())
    moved = replace(state(timestamp=0.02), positions={"right_x": 0, "left_x": 0.1})
    command = execution.step(moved)
    assert command.positions["left_x"] == pytest.approx(0.1)
    assert execution.solver.solver.held_positions["left_x"] == pytest.approx(0.1)
    execution.close()


def test_passive_linkage_cannot_be_freed_for_actuation(native_backend):
    robot = native_backend._robot
    joint = robot.model.joints[robot.model.getJointId("left_x")]
    limits = robot.model.effortLimit.copy()
    limits[joint.idx_v] = 0.0
    robot.model.effortLimit = limits
    execution = start_door(native_backend, decode_motion(document(), "$.motion"))
    with pytest.raises(ValueError, match="unactuated wholebody joints must remain held"):
        execution.step(state())
    assert execution.closed


@pytest.mark.parametrize("joint_type", ["prismatic", "revolute"])
@pytest.mark.parametrize("overshoot", [0.00005, 0.003, 0.02])
def test_passive_limit_precision_is_explicit_and_bounded(native_backend, overshoot, joint_type):
    if joint_type == "revolute":
        from pathlib import Path

        from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

        path = Path(native_backend.config.urdf_path)
        path.write_text(path.read_text().replace('name="left_x" type="prismatic"',
                                                'name="left_x" type="revolute"'))
        native_backend = WholeBodyQPBackend(native_backend.config)
    robot = native_backend._robot
    joint = robot.model.joints[robot.model.getJointId("left_x")]
    limits = robot.model.effortLimit.copy()
    limits[joint.idx_v] = 0.
    robot.model.effortLimit = limits
    data = document()
    data.update(free_joints=["right_x"], unspecified_joints="hold_current")
    execution = start_door(native_backend, decode_motion(data, "$"))
    observed = replace(state(), positions={"right_x": 0., "left_x": 1. + overshoot})
    tolerance = (native_backend.config.alignment_tolerance_m if joint_type == "prismatic"
                 else native_backend.config.alignment_tolerance_rad)
    if overshoot > tolerance:
        with pytest.raises(ValueError, match="passive joint exceeds model alignment tolerance"):
            execution.step(observed)
    else:
        execution.step(observed)
        assert observed.positions["left_x"] == 1. + overshoot
        assert execution.solver.solver.held_positions["left_x"] == 1.
        assert execution.solver.solver.previous[joint.idx_v] == pytest.approx(0., abs=1e-8)
        assert execution.diagnostics["passive_limit_adjustments"] == {
            "left_x": {"measured": 1. + overshoot, "model": 1.},
        }
    execution.close()


@pytest.mark.parametrize("bound,direction", [(0., 1.), (1., 1.), (-1., -1.)])
@pytest.mark.parametrize("overshoot", [0., 5e-8, 3.3e-7, 5e-6])
def test_active_hold_limit_roundoff_is_bounded(native_backend, bound, direction, overshoot):
    robot = native_backend._robot
    joint = robot.model.joints[robot.model.getJointId("left_x")]
    if bound == 0.:
        limits = robot.model.upperPositionLimit.copy()
        limits[joint.idx_q] = bound
        robot.model.upperPositionLimit = limits
    data = document()
    data.update(free_joints=["right_x"], unspecified_joints="hold_current")
    execution = start_door(native_backend, decode_motion(data, "$"))
    measured = bound + direction * overshoot
    execution.step(replace(state(), positions={"right_x": 0., "left_x": bound}))
    observed = replace(state(timestamp=0.02), positions={"right_x": 0., "left_x": measured})
    if overshoot > 32 * 2**-23:
        with pytest.raises(ValueError, match="Invalid held position"):
            execution.step(observed)
    else:
        execution.step(observed)
        assert observed.positions["left_x"] == measured
        assert execution.solver.solver.held_positions["left_x"] == bound
        assert execution.diagnostics["joint_limit_roundoff_adjustments"] == (
            {} if overshoot == 0. else {"left_x": {"measured": measured, "model": bound}}
        )
    execution.close()


def test_locked_actuator_cannot_supply_unexecuted_collision_motion(native_backend):
    from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

    data = document()
    data["free_joints"] = ["right_x"]
    data["unspecified_joints"] = "hold_current"
    execution = RevoluteDoorExecution(
        native_backend.config, decode_motion(data, "$.motion"), native_backend._robot,
        native_backend.start(), native_backend._solver_config,
        {"right_x": 0.0, "left_x": -0.001},
    )
    execution.step(state())
    moved = replace(state(timestamp=0.02), positions={"right_x": 0, "left_x": 0.01})
    command = execution.step(moved)
    joint = native_backend._robot.model.joints[native_backend._robot.model.getJointId("left_x")]
    assert execution.solver.solver.held_positions["left_x"] == pytest.approx(0.01)
    assert execution.solver.solver.previous[joint.idx_v] == pytest.approx(0.0, abs=1e-8)
    assert command.positions["left_x"] == pytest.approx(-0.001)
    execution.close()
