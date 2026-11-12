"""A single retained grasp shares rigid tracking without transfer machinery."""

from dataclasses import replace

import pytest
from tests.task.test_revolute_door_motion import document, start_door, state

from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle


@pytest.fixture
def single_grasp(tmp_path, monkeypatch):
    path = tmp_path / "extended-single-tool.urdf"
    path.write_text('''<robot name="single"><link name="base"/><link name="carrier"/>
      <link name="right"><collision><geometry><sphere radius=".02"/></geometry></collision></link>
      <joint name="right_x" type="prismatic"><parent link="base"/><child link="carrier"/>
        <origin xyz="2 0 0"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="right_yaw" type="revolute"><parent link="carrier"/><child link="right"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    </robot>''')
    backend = WholeBodyQPBackend(WholeBodyQPConfig(str(path), "right", dt=.1))
    execution = start_door(backend, decode_motion(document(), "$"))
    # Isolate reference construction from contact retention. These kinematic
    # tests do not claim that a physical grasp survives the imposed drift.
    monkeypatch.setattr(execution._contact_witness, "observe", lambda _: {
        "established": True, "retained": True,
    })
    observed = replace(state(), positions={"right_x": 0., "right_yaw": 0.},
                       hinge_pose=pin.SE3(np.eye(3), np.array([2., -.3, 0.])))
    problems = []
    session = execution._prepared_solver
    solve = session.step

    def capture(problem):
        problems.append(problem)
        return solve(problem)

    session.step = capture
    yield backend, execution, observed, problems
    execution.close()
    backend.close()


@pytest.mark.parametrize("translation_drift,yaw_drift", [(0.015, 0.), (0., -.03), (.01, .02)])
def test_single_grasp_keeps_full_door_relative_pose_despite_retained_contact_drift(
    single_grasp, monkeypatch, translation_drift, yaw_drift,
):
    backend, execution, observed, problems = single_grasp
    monkeypatch.setattr(execution, "_opening_lookahead", lambda *args: 0.)
    backend._robot.update(backend._robot.configuration(observed.positions))
    initial = observed.door_pose.inverse()*backend._robot.pose(execution.motion.ee)
    execution.step(observed)
    rotation = pin.rpy.rpyToMatrix(0., 0., .04)
    pivot = observed.hinge_pose.translation
    movement = pin.SE3(rotation, pivot-rotation@pivot)
    drifted = replace(observed, timestamp=.1, measured_angle=.04,
                      door_pose=movement*observed.door_pose,
                      positions={"right_x": translation_drift, "right_yaw": yaw_drift})
    execution.step(drifted)
    target = problems[-1].frame_targets[execution.motion.ee]
    expected = drifted.door_pose*initial
    assert isinstance(target, pin.SE3)
    np.testing.assert_allclose(target.homogeneous, expected.homogeneous, atol=1e-12)
    assert execution.handoff is None and execution._planning_backend is None


def test_single_grasp_uses_nominal_lookahead_subject_to_geometry_and_rates(single_grasp):
    backend, execution, observed, _ = single_grasp
    execution.step(observed)
    assert execution.goal.tolerance == pytest.approx(np.deg2rad(1.))
    tool = backend._robot.pose(execution.motion.ee).translation
    angle = execution._opening_lookahead(observed.hinge_pose, observed.hinge_axis, tool, tool)
    assert angle == pytest.approx(execution.goal.lookahead)
    assert angle > execution.config.alignment_tolerance_rad
    assert .3*angle <= execution.config.dt*backend._robot.model.velocityLimit[0]


@pytest.mark.parametrize("rate,expected", [(0., .03), (.04, .02), (.4, 0.), (-.04, .03)])
@pytest.mark.parametrize("direction", [-1., 1.])
def test_measured_forward_rate_brakes_advance_without_amplifying_reverse(single_grasp, rate, expected, direction):
    _, execution, observed, _ = single_grasp
    execution.step(observed)
    # Isolate measured-rate braking from the separately tested nominal-lead calibration.
    execution.goal.lookahead = .03
    execution.goal.direction = direction
    execution.diagnostics["measured_angle_rate_rad_s"] = direction*rate
    angle = execution._opening_lookahead(observed.hinge_pose, observed.hinge_axis,
                                         np.array([2., 0., 0.]), np.array([2., 0., 0.]))
    assert angle == pytest.approx(expected)


def test_single_grasp_admits_partial_mesh_near_extended_hand_outside_base_window(single_grasp):
    _, execution, observed, problems = single_grasp
    vertices, triangles = coal.StdVec_Vec3s(), coal.StdVec_Triangle()
    vertices.extend(np.array(point) for point in [(0., .07, -.02), (0., .3, 0.), (0., .07, .02)])
    triangles.append(coal.Triangle(0, 1, 2))
    mesh = coal.BVHModelOBBRSS()
    mesh.beginModel(1, 3)
    mesh.addSubModel(vertices, triangles)
    mesh.endModel()
    obstacle = Obstacle("scene_panel", mesh, pin.SE3(np.eye(3), np.array([2., 0., 0.])))
    assert not execution._obstacle_window.select((obstacle,), observed.world_filter_center)
    execution.step(replace(observed, obstacles=(obstacle,)))
    assert any(item is obstacle for item in problems[-1].obstacles)
    assert obstacle.shape is mesh, "Admission must retain the entire collision mesh."


def test_single_push_keeps_unilateral_point_control_and_alignment_lookahead(single_grasp, monkeypatch):
    backend, grasp, observed, _ = single_grasp
    grasp.close()
    motion = replace(grasp.motion, contact=replace(grasp.motion.contact, mode="push"))
    execution = start_door(backend, motion)
    monkeypatch.setattr(execution.push_contact, "observe", lambda *_: (np.array([2., 0., 0.]),
                                                                     np.array([2., 0., 0.])))
    problems = []
    solve = execution._prepared_solver.step

    def capture(problem):
        problems.append(problem)
        return solve(problem)

    execution._prepared_solver.step = capture
    try:
        execution.step(observed)
        assert execution.goal.tolerance == pytest.approx(.005)
        assert not problems[-1].frame_targets and len(problems[-1].point_tasks) == 1
        angle = execution._opening_lookahead(observed.hinge_pose, observed.hinge_axis,
                                            np.array([2., 0., 0.]), np.array([2., 0., 0.]))
        assert angle == pytest.approx(execution.config.alignment_tolerance_rad)
    finally:
        execution.close()


@pytest.mark.parametrize("load", [0., .006, .0141])
@pytest.mark.parametrize("direction", [-1., 1.])
def test_bounded_terminal_bias_reaches_measured_goal_with_compliant_grasp(tmp_path, monkeypatch, load, direction):
    path = tmp_path / "angular-load.urdf"
    path.write_text('''<robot name="angular"><link name="base"/><link name="carrier"/><link name="right"/>
      <joint name="hand" type="revolute"><parent link="base"/><child link="carrier"/>
        <axis xyz="0 0 1"/><limit lower="-4" upper="4" effort="10" velocity="1"/></joint>
      <joint name="tool" type="fixed"><parent link="carrier"/><child link="right"/>
        <origin xyz=".3 0 0"/></joint></robot>''')
    backend = WholeBodyQPBackend(WholeBodyQPConfig(str(path), "right", dt=.1))
    data = document()
    data["door"]["target_angle_rad"] = direction*.1
    execution = start_door(backend, decode_motion(data, "$"))
    monkeypatch.setattr(execution._contact_witness, "observe", lambda _: {"established": True, "retained": True})
    hand = angle = 0.
    target = execution.motion.door.target_angle_rad
    leads, quiet_samples = [], []
    try:
        for step in range(1500):
            observed = replace(state(angle, step*.1), positions={"hand": hand}, hinge_pose=pin.SE3.Identity(),
                               door_pose=pin.SE3(pin.rpy.rpyToMatrix(0., 0., angle), np.zeros(3)))
            command = execution.step(observed)
            leads.append(execution.diagnostics.get("single_angle_lead_rad", 0.))
            if execution.diagnostics["single_terminal_hold"]:
                quiet_samples.append((step, angle))
            if command.done:
                break
            # Quasistatic compliant grasp: the hand follows its drive reference,
            # while opening load leaves the door behind by a bounded deflection.
            # This deterministic proxy is not a simulator/contact validation.
            hand = command.positions["hand"]
            angle = direction*max(0., direction*hand-load)
        else:
            pytest.fail("bounded angular-load proxy did not finish")
        assert abs(target-angle) <= execution.goal.tolerance
        assert max(abs(value) for value in leads) <= 2*execution.goal.lookahead
        assert abs(execution.diagnostics["single_angle_bias_rad"]) <= 2*execution.goal.lookahead
        # A deliberately smaller nominal lead allows proportionally slower travel;
        # a saturated compensation allowance must still not consume that travel.
        assert len(leads) < 120 * (.03/execution.goal.lookahead), (
            "Supported deflection must not consume nearly all nominal progress."
        )
        assert len(quiet_samples) >= 3 and quiet_samples[-1][0]-quiet_samples[-3][0] >= 2
        # Keeping the last applied command retains the same loaded equilibrium.
        held_angle = direction*max(0., direction*command.positions["hand"]-load)
        assert abs(target-held_angle) <= execution.goal.tolerance
        if load > execution.goal.tolerance:
            # The old clamped absolute endpoint has this unavoidable offset.
            assert abs(target-(target-direction*load)) > execution.goal.tolerance
            assert abs(execution.diagnostics["single_angle_bias_rad"]) > 0.
    finally:
        execution.close()
        backend.close()


def test_terminal_hold_requires_fresh_stationary_window_and_recovers_after_leaving_band(single_grasp):
    _, execution, observed, problems = single_grasp
    target = execution.motion.door.target_angle_rad
    execution.step(observed)
    for time, angle in [(.1, target-.004), (.2, target+.004), (.3, target-.004)]:
        assert not execution.step(replace(observed, timestamp=time, measured_angle=angle)).done
    assert execution.goal.done, "The native detector is latched but must not bypass the window."
    bias = execution.diagnostics["single_angle_bias_rad"]
    departure = 1.2*execution.goal.tolerance
    assert execution.goal.tolerance < departure < execution.goal.lookahead
    assert not execution.step(replace(observed, timestamp=1.4, measured_angle=target-departure)).done
    assert not execution.diagnostics["single_terminal_hold"]
    assert execution.diagnostics["single_angle_bias_rad"] != bias
    assert not execution.step(replace(observed, timestamp=1.5, measured_angle=target)).done
    hold = problems[-1].frame_targets[execution.motion.ee].copy()
    bias = execution.diagnostics["single_angle_bias_rad"]
    assert not execution.step(replace(observed, timestamp=1.6, measured_angle=target)).done
    np.testing.assert_allclose(problems[-1].frame_targets[execution.motion.ee].homogeneous, hold.homogeneous)
    assert execution.diagnostics["single_angle_bias_rad"] == bias
    assert not execution.step(replace(observed, timestamp=1.7, measured_angle=target)).done
    assert execution.step(replace(observed, timestamp=2., measured_angle=target)).done


def test_terminal_hold_rejects_small_persistent_in_band_oscillation(single_grasp):
    _, execution, observed, _ = single_grasp
    target = execution.motion.door.target_angle_rad
    for index in range(11):
        angle = target + (.0005 if index % 2 else -.0005)
        assert not execution.step(replace(observed, timestamp=index*.1, measured_angle=angle)).done
    assert not execution.step(replace(observed, timestamp=1.1, measured_angle=target)).done
    assert execution.step(replace(observed, timestamp=1.6, measured_angle=target)).done


def test_delayed_capture_integrates_one_config_interval_and_duplicate_cannot_reintegrate(single_grasp):
    _, execution, observed, _ = single_grasp
    execution.step(observed)
    remaining = 1.2*execution.goal.tolerance
    assert execution.goal.tolerance < remaining < execution.goal.lookahead
    near = replace(observed, timestamp=50., measured_angle=execution.motion.door.target_angle_rad-remaining)
    assert not execution.step(near).done
    expected = min(1., 4*execution.config.dt)*remaining
    assert execution.diagnostics["single_angle_bias_rad"] == pytest.approx(expected)
    bias = execution._single_angle_bias
    with pytest.raises(ValueError, match="fresh"):
        execution.step(near)
    assert execution._single_angle_bias == bias


def test_startup_ramps_single_grasp_without_reducing_steady_nominal_lead(single_grasp):
    _, execution, observed, _ = single_grasp
    first = execution.step(observed)
    assert execution.diagnostics["single_angle_lead_rad"] == 0.
    assert first.positions == observed.positions
    leads = []
    for time in (.5, 1., 2.):
        execution.step(replace(observed, timestamp=time))
        leads.append(execution.diagnostics["single_angle_lead_rad"])
    assert 0. < leads[0] < leads[1] < leads[2]
    assert leads[-1] == execution.goal.lookahead


def test_terminal_hold_is_world_fixed_and_retains_existing_drive_preload(single_grasp):
    _, execution, observed, problems = single_grasp
    execution._initial_command_positions = {"right_x": .003, "right_yaw": 0.}
    observed = replace(observed, measured_angle=execution.motion.door.target_angle_rad)
    first = execution.step(observed)
    assert not first.done and first.positions["right_x"] == pytest.approx(.003)
    world_hold = observed.world_from_model*problems[-1].frame_targets[execution.motion.ee]
    moved_root = pin.SE3(np.eye(3), np.array([.001, 0., 0.]))
    second = execution.step(replace(observed, timestamp=.1, world_from_model=moved_root))
    assert not second.done
    np.testing.assert_allclose((moved_root*problems[-1].frame_targets[execution.motion.ee]).homogeneous,
                               world_hold.homogeneous)
    previous_command = execution.command_q.copy()
    last = execution.step(replace(observed, timestamp=.5, world_from_model=moved_root))
    assert last.done
    np.testing.assert_array_equal(execution.command_q, previous_command)
    assert last.positions["right_x"] != observed.positions["right_x"]


@pytest.mark.parametrize("direction", [-1., 1.])
@pytest.mark.parametrize("radius", [.15, .3, .8])
def test_progress_compensation_is_bounded_and_frame_invariant(single_grasp, direction, radius):
    _, execution, observed, _ = single_grasp
    execution.step(observed)
    execution.goal.direction = direction
    rotation = pin.rpy.rpyToMatrix(.7, -.4, .9)
    hinge = pin.SE3(rotation, np.array([1.3, -.6, .4]))
    axis = rotation[:, 2]
    reference = hinge.act(np.array([radius, 0., .2]))
    tip = hinge.act(np.array([radius*np.cos(.012), direction*radius*np.sin(.012), .2]))
    for _ in range(30):
        execution._update_grasp_progress_lead(hinge, axis, reference, tip, True)
    assert execution._single_compliance_lead == pytest.approx(.012, abs=1e-6)
    for _ in range(30):
        far = hinge.act(np.array([radius*np.cos(.2), direction*radius*np.sin(.2), .2]))
        execution._update_grasp_progress_lead(hinge, axis, reference, far, True)
        cap = execution._opening_reference_cap(hinge, axis, reference, far)
        assert 0. <= execution._single_compliance_lead <= cap
    before = execution._single_compliance_lead
    execution._update_grasp_progress_lead(hinge, axis, reference, tip, False)
    assert 0. <= execution._single_compliance_lead < before
    reverse = hinge.act(np.array([radius*np.cos(.2), -direction*radius*np.sin(.2), .2]))
    for _ in range(30):
        execution._update_grasp_progress_lead(hinge, axis, reference, reverse, True)
    assert execution._single_compliance_lead < 1e-6
