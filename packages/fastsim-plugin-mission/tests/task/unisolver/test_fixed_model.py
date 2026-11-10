"""Fixed solver models expose numeric goals and motion constraints without task DSL."""

import os
from dataclasses import replace

import numpy as np
import pytest

from fastsim_plugin_mission.task.unisolver.arm import (
    BatchIkRequest,
    EndEffectorGoal,
    FkRequest,
    IkRequest,
    MotionPlanOptions,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.arm.types import resolve_pose_goals
from fastsim_plugin_mission.task.unisolver.core import Capability, FrameId, JointState, MotionConfiguration, Pose


@pytest.fixture
def dual(tmp_path):
    path = tmp_path / "dual.urdf"
    path.write_text('''<robot name="dual"><link name="world"/><link name="base_link"/>
      <link name="left_ee"><collision><geometry><sphere radius="0.04"/></geometry></collision></link>
      <link name="right_ee"><collision><geometry><sphere radius="0.04"/></geometry></collision></link>
      <joint name="base" type="prismatic"><parent link="world"/><child link="base_link"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="0.5" effort="10"/></joint>
      <joint name="left" type="prismatic"><parent link="base_link"/><child link="left_ee"/>
        <origin xyz="0 1 0"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="0.5" effort="10"/></joint>
      <joint name="right" type="prismatic"><parent link="base_link"/><child link="right_ee"/>
        <origin xyz="0 -1 0"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="0.5" effort="10"/></joint>
      </robot>''')
    return path


def pose(x, y):
    return Pose(FrameId.world(), (x, y, 0), (1, 0, 0, 0))


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native cuRobo and CUDA")
def test_deferred_warmup_keeps_native_bounds_and_first_captured_plan(dual):
    from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig

    names = ("base", "left", "right")
    model = {"urdf_path": str(dual), "base_link": "world", "tool_frames": ["left_ee", "right_ee"],
             "collision_link_names": ["left_ee", "right_ee"],
             "collision_spheres": {frame: [{"center": [0, 0, 0], "radius": .04}]
                                   for frame in ("left_ee", "right_ee")},
             "self_collision_ignore": {}, "self_collision_buffer": {},
             "cspace": {"joint_names": list(names), "retract_config": [0, 0, 0],
                        "null_space_weight": [1, 1, 1], "cspace_distance_weight": [1, 1, 1],
                        "max_acceleration": [1, 1, 1], "max_jerk": [4, 4, 4]}}
    backend = CuroboBackend.from_model(CuroboConfig(
        {"robot_cfg": {"kinematics": model}}, publish_model_descriptor=True,
        joint_velocity_limits=dict.fromkeys(names, .3), max_goalset=1,
        warmup_on_first_capture=True, attached_object_active_capacity_only=True,
        use_cuda_graph=False, collision_cache={"obb": 8, "mesh": 8},
    ))
    try:
        backend.prepare()
        assert backend._motion is None and backend._fixed_limit_names == names
        with pytest.raises(ValueError, match="exceeds construction"):
            backend.configure_motion(MotionConfiguration(velocity_limits=dict.fromkeys(names, 1.)))
        state = JointState("dual", FrameId.world(), names, (.1, 0., 0.))
        backend.configure_motion(MotionConfiguration(
            held_positions={"base": .1, "left": 0.}, velocity_limits=dict.fromkeys(names, .1),
        ))
        assert backend._motion is None
        goal = EndEffectorGoal({"right_ee": pose(.13, -1)})
        result = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
        assert result.status is PlanStatus.SUCCESS, result
        assert backend._motion_warmup_completed
        assert set(backend._motion.joint_names) == {"right"}
        np.testing.assert_allclose(np.asarray(result.trajectory.position)[:, 0], .1, atol=1e-6)
        np.testing.assert_allclose(np.asarray(result.trajectory.position)[:, 1], 0., atol=1e-6)
        assert backend.joint_names == names
    finally:
        backend.close()


def test_goal_bundle_is_simultaneous_and_outer_sequence_is_alternatives():
    goal = EndEffectorGoal({"left": pose(0, 1), "right": pose(0, -1)})
    state = JointState("robot", FrameId.world(), ("joint",), (0.0,))
    request = IkRequest((goal, goal), state)
    resolved = resolve_pose_goals(request.goals, None, ("left", "right"))
    assert len(resolved) == 2 and all(set(item) == {"left", "right"} for item in resolved)
    with pytest.raises(TypeError):
        goal.poses["extra"] = pose(0, 0)
    with pytest.raises(ValueError, match="same end effectors"):
        resolve_pose_goals((goal, EndEffectorGoal({"right": pose(0, -1)})), None, ("left", "right"))
    with pytest.raises(ValueError, match="outside"):
        resolve_pose_goals((goal,), None, ("left",))
    with pytest.raises(ValueError, match="same frame"):
        IkRequest((EndEffectorGoal({"left": replace(pose(0, 1), frame_id=FrameId("other"))}),), state)


@pytest.mark.parametrize("kwargs", [
    {"velocity_limits": {"base": 0}}, {"acceleration_limits": {"base": float("nan")}},
    {"jerk_limits": {"base": True}}, {"held_positions": {" base": 0}},
])
def test_motion_configuration_rejects_invalid_si_values(kwargs):
    with pytest.raises(ValueError):
        MotionConfiguration(**kwargs)


def test_motion_configuration_validates_full_coordinate_limits():
    with pytest.raises(ValueError, match="every fixed model coordinate"):
        MotionConfiguration(velocity_limits={"left": 0.1}).validate_joints(("left", "right"))
    with pytest.raises(ValueError, match="outside"):
        MotionConfiguration(held_positions={"missing": 0}).validate_joints(("left", "right"))


def test_native_lula_declines_joint_ee_requests_without_claiming_support():
    from tests.task.unisolver.test_lula_backend import fake_bindings

    from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend, LulaConfig

    backend = LulaBackend(LulaConfig("description.yaml", "robot.urdf", "tool", tool_frames=("tool", "wrist")),
                          bindings_loader=fake_bindings)
    state = JointState("robot", FrameId.world(), ("joint_a", "joint_b"), (0, 0))
    goals = (EndEffectorGoal({"tool": pose(0, 1), "wrist": pose(0, -1)}),)
    try:
        assert not backend.supports(Capability.ARM_MULTI_EE_IK)
        assert backend.solve_ik(IkRequest(goals, state)).status is PlanStatus.ERROR
        assert backend.plan_to_pose(PosePlanRequest(state, goals)).status is PlanStatus.ERROR
    finally:
        backend.close()


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native Lula")
def test_lula_fixed_model_joint_ee_planning_and_speed_updates(dual):
    from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend, LulaConfig

    names = ("base", "left", "right")
    config = LulaConfig(None, dual, "right_ee", robot_root_frame="world", tool_frames=("left_ee", "right_ee"),
                        robot_description={"api_version": 1.0, "cspace": list(names), "default_q": [0, 0, 0],
                                           "acceleration_limits": [1, 1, 1], "jerk_limits": [4, 4, 4],
                                           "cspace_to_urdf_rules": [], "collision_spheres": []},
                        joint_weights=dict.fromkeys(names, 1.0), cspace_velocity_limits=(0.3,) * 3,
                        cspace_acceleration_limits=(1.0,) * 3, cspace_jerk_limits=(4.0,) * 3)
    backend = LulaBackend.from_model(config)
    identities = backend._solver, backend._solver.paths, backend._trajectory_generator
    try:
        assert backend.supports(Capability.ARM_MULTI_EE_IK)
        state = JointState("dual", FrameId.world(), names, (0.1, 0, 0))
        for targets, held in (({"right_ee": pose(0.13, -1)}, {"base": 0.1, "left": 0.0}),
                              ({"left_ee": pose(0.07, 1)}, {"base": 0.1, "right": 0.0}),
                              ({"left_ee": pose(0.07, 1), "right_ee": pose(0.13, -1)}, {"base": 0.1})):
            backend.configure_motion(MotionConfiguration(
                velocity_limits=dict.fromkeys(names, 0.01), held_positions=held,
            ))
            goal = EndEffectorGoal(targets)
            ik = backend.solve_ik(IkRequest((goal,), state))
            assert ik.status is PlanStatus.SUCCESS
            assert ik.solution.joint_names == names
            result = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
            assert result.status is PlanStatus.SUCCESS, result
            assert result.trajectory.joint_names == names
            assert np.max(np.abs(result.trajectory.velocity)) <= 0.01001
            for name, value in held.items():
                np.testing.assert_allclose(
                    np.asarray(result.trajectory.position)[:, names.index(name)], value, atol=1e-8,
                )
            assert all(a is b for a, b in zip(identities, (backend._solver, backend._solver.paths,
                                                         backend._trajectory_generator), strict=True))
        with pytest.raises(ValueError, match="construction limits"):
            backend.configure_motion(MotionConfiguration(velocity_limits=dict.fromkeys(names, 1.0)))
        assert backend._solver.held_positions == {"base": 0.1}
        backend.configure_motion(MotionConfiguration())
        assert not backend._solver.held_positions
        bounds = {"right": (-.02, .02)}
        holds = {"base": .1, "left": 0.}
        backend.configure_motion(MotionConfiguration(position_bounds=bounds, held_positions=holds))
        unreachable = PosePlanRequest(state, (EndEffectorGoal({"right_ee": pose(.15, -1)}),))
        assert backend.plan_to_pose(unreachable).status is not PlanStatus.SUCCESS
        reachable = PosePlanRequest(state, (EndEffectorGoal({"right_ee": pose(.115, -1)}),))
        bounded = backend.plan_to_pose(reachable)
        assert bounded.status is PlanStatus.SUCCESS
        assert all(-.02 <= row[2] <= .02 for row in bounded.trajectory.position)
        with pytest.raises(ValueError, match="held"):
            backend.configure_motion(MotionConfiguration(position_bounds={"base": (-.01, .01)},
                                                         held_positions=holds))
        assert backend._solver.effective_bounds["right"] == (-.02, .02)
        assert backend._solver.held_positions == holds
        backend.configure_motion(MotionConfiguration(held_positions=holds))
        assert backend.plan_to_pose(unreachable).status is PlanStatus.SUCCESS
        assert all(a is b for a, b in zip(identities, (backend._solver, backend._solver.paths,
                                                     backend._trajectory_generator), strict=True))
        with pytest.raises(RuntimeError, match="structural"):
            backend.activate_profile(config)
        with pytest.raises(ValueError, match="root must precede"):
            LulaBackend.from_model(replace(config, robot_root_frame="base_link"))
    finally:
        backend.close()


def test_qp_fixed_model_adapts_named_targets_and_rejects_hard_jerk(dual):
    pytest.importorskip("fastsim_wholebody_qp")
    import pinocchio as pin

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
    from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyProblem

    config = WholeBodyQPConfig(str(dual), "right_ee", tool_frames=("left_ee", "right_ee"), obstacle_capacity=1)
    backend = WholeBodyQPBackend.from_model(config)
    try:
        native = backend._solver.solver
        backend.configure_motion(MotionConfiguration(held_positions={"base": 0.0, "left": 0.0}))
        execution = backend.start()
        with pytest.raises(ValueError, match="idle"):
            backend.configure_motion(MotionConfiguration())
        result = execution.step(WholeBodyProblem(backend._robot.q0, frame_targets={
            "right_ee": pin.SE3(np.eye(3), np.array([0.1, -1, 0])),
        }))
        assert result.velocity is not None
        execution.close()
        for key in ("acceleration_limits", "jerk_limits"):
            with pytest.raises(ValueError, match="hard acceleration or jerk"):
                backend.configure_motion(MotionConfiguration(**{key: dict.fromkeys(backend.joint_names, 1.0)}))
        assert backend._solver.held_positions == {"base": 0.0, "left": 0.0}
        backend.configure_motion(MotionConfiguration())
        assert backend._solver.solver is native
    finally:
        backend.close()


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native cuRobo and CUDA")
def test_curobo_fixed_dual_ee_model_preserves_public_model_across_hold_updates(dual):
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("requires CUDA")
    from fastsim_plugin_mission.task.unisolver import (
        ArmPlanningContext,
        CollisionElement,
        CollisionLink,
        CollisionObject,
        CollisionWorld,
        Cuboid,
        Ok,
        RobotAttachmentState,
        RobotRootState,
    )
    from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig

    names = ("base", "left", "right")
    model = {"urdf_path": str(dual), "base_link": "world", "tool_frames": ["left_ee", "right_ee"],
             "collision_link_names": ["left_ee", "right_ee"],
             "collision_spheres": {frame: [{"center": [0, 0, 0], "radius": 0.04}]
                                   for frame in ("left_ee", "right_ee")},
             "self_collision_ignore": {}, "self_collision_buffer": {},
             "cspace": {"joint_names": list(names), "retract_config": [0, 0, 0],
                        "null_space_weight": [1, 1, 1], "cspace_distance_weight": [1, 1, 1],
                        "max_acceleration": [1, 1, 1], "max_jerk": [4, 4, 4]}}
    backend = CuroboBackend.from_model(CuroboConfig(
        {"robot_cfg": {"kinematics": model}}, joint_velocity_limits=dict.fromkeys(names, 0.3),
        use_cuda_graph=True, publish_model_descriptor=True, collision_cache={"obb": 8, "mesh": 8},
    ))
    try:
        backend.prepare()
        planner = backend._motion
        assert planner.config.ik_solver_config.max_goalset == 256
        public_model = backend._ensure_native_model()[1]
        public_robot = backend.robot_config
        previous_planner = planner
        state = JointState("dual", FrameId.world(), names, (0.1, 0, 0))
        for frames, holds in ((("right_ee",), {"base": 0.1, "left": 0.0}),
                               (("left_ee",), {"base": 0.1, "right": 0.0}),
                               (("left_ee", "right_ee"), {"base": 0.1}),
                               (("right_ee",), {})):
            motion = MotionConfiguration(
                velocity_limits=dict.fromkeys(names, 0.01), held_positions=holds,
            )
            backend.configure_motion(motion)
            assert backend._motion is None
            assert backend.arm_planning_context is None
            assert backend._motion_world_key is None
            assert not backend._payload_attestations
            goal = EndEffectorGoal({frame: pose(0.13 if frame == "right_ee" else 0.07, -1 if frame == "right_ee" else 1)
                                   for frame in frames})
            ik = backend.solve_ik(IkRequest((goal,), state))
            assert ik.status is PlanStatus.SUCCESS, (frames, holds, ik)
            assert ik.solution.joint_names == names
            planner = backend._motion
            assert planner is not previous_planner
            assert len(planner.joint_names) == len(set(planner.joint_names))
            assert set(planner.joint_names) == set(names) - set(holds)
            assert backend.joint_names == names
            assert backend.tool_frames == ("left_ee", "right_ee")
            assert backend.robot_config is public_robot
            assert backend._ensure_native_model()[1] is public_model
            assert backend.arm_model_descriptor.joint_names == names
            identities = planner, planner.ik_solver, planner.trajopt_solver, planner.graph_planner
            backend.configure_motion(motion)
            assert backend._motion is planner
            fk = backend.solve_fk(FkRequest(replace(state, position=ik.solution.position), frames))
            for frame in frames:
                np.testing.assert_allclose(fk.link_poses[frame].position, goal.poses[frame].position, atol=1e-3)
            result = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
            assert result.status is PlanStatus.SUCCESS, result
            assert result.trajectory.joint_names == names
            assert np.max(np.abs(result.trajectory.velocity)) <= 0.01001
            for name, value in holds.items():
                np.testing.assert_allclose(
                    np.asarray(result.trajectory.position)[:, names.index(name)], value, atol=1e-6,
                )
            assert identities == (backend._motion, planner.ik_solver, planner.trajopt_solver, planner.graph_planner)
            previous_planner = planner
            assert backend._ik is None
            assert planner.kinematics.total_spheres == 2
            assert {sphere.link_id for sphere in backend.compute_collision_spheres(FkRequest(state))} == {
                "left_ee", "right_ee",
            }
        batch = backend.solve_batch_ik(BatchIkRequest((goal, goal), state))
        assert [item.solution.goal_index for item in batch.results] == [0, 1]
        backend.configure_motion(MotionConfiguration(held_positions={"base": 0.1, "left": 0.0}))
        right_goals = (EndEffectorGoal({"right_ee": pose(3.0, -1)}),
                       EndEffectorGoal({"right_ee": pose(0.2, -1)}))
        right_ik = backend.solve_ik(IkRequest(right_goals, state))
        assert right_ik.status is PlanStatus.SUCCESS and right_ik.solution.goal_index == 1
        right_plan = backend.plan_to_pose(PosePlanRequest(state, right_goals))
        assert right_plan.status is PlanStatus.SUCCESS and right_plan.selected_goal_index == 1
        reached = backend.solve_fk(
            FkRequest(replace(state, position=right_plan.trajectory.position[-1]), ("right_ee",))
        )
        np.testing.assert_allclose(reached.link_poses["right_ee"].position, (0.2, -1, 0), atol=1e-3)
        # Alternatives are whole bundles, never independent choices per EE.
        backend.configure_motion(MotionConfiguration(held_positions={"base": 0.1}))
        bad = EndEffectorGoal({"left_ee": pose(3.0, 1), "right_ee": pose(0.13, -1)})
        good = EndEffectorGoal({"left_ee": pose(0.07, 1), "right_ee": pose(0.2, -1)})
        alternative = backend.solve_ik(IkRequest((bad, good), state))
        assert alternative.status is PlanStatus.SUCCESS and alternative.solution.goal_index == 1
        terminal = backend.solve_fk(FkRequest(
            replace(state, position=alternative.solution.position), backend.tool_frames,
        ))
        for frame, target in good.poses.items():
            np.testing.assert_allclose(terminal.link_poses[frame].position, target.position, atol=1e-3)
        planned = backend.plan_to_pose(PosePlanRequest(state, (bad, good), MotionPlanOptions(max_attempts=1)))
        assert planned.status is PlanStatus.SUCCESS and planned.selected_goal_index == 1
        terminal = backend.solve_fk(FkRequest(
            replace(state, position=planned.trajectory.position[-1]), backend.tool_frames,
        ))
        for frame, target in good.poses.items():
            np.testing.assert_allclose(terminal.link_poses[frame].position, target.position, atol=1e-3)
        # An untargeted, held hand still participates in collision feasibility.
        backend.configure_motion(MotionConfiguration(held_positions={"base": 0.1, "right": 0.0}))
        obstacle = CollisionObject("panel", pose(0.1, -1), (
            CollisionLink("root", (CollisionElement("panel/box", Cuboid((0.1, 0.1, 1.0))),)),
        ))
        context = ArmPlanningContext(
            1, CollisionWorld(state.frame_id, 1, (obstacle,)),
            RobotRootState.identity("dual", state.frame_id), RobotAttachmentState.empty("dual"),
        )
        assert backend.apply_arm_planning_context(context) == Ok(None)
        left_only = IkRequest((EndEffectorGoal({"left_ee": pose(0.07, 1)}),), state)
        assert backend.solve_ik(left_only).status is PlanStatus.INFEASIBLE
        assert backend.apply_arm_planning_context(replace(
            context, revision=2, collision_world=CollisionWorld.empty(state.frame_id, revision=2),
        )) == Ok(None)
        assert backend.solve_ik(left_only).status is PlanStatus.SUCCESS
        assert backend.joint_names == names
        assert backend._ensure_native_model()[1] is public_model
        assert backend._motion.kinematics.total_spheres == 2
        backend.configure_motion(MotionConfiguration(held_positions=dict(zip(names, state.position, strict=True))))
        assert backend.solve_ik(IkRequest((good,), state)).status is PlanStatus.INFEASIBLE
        with pytest.raises(ValueError, match="construction limits"):
            backend.configure_motion(MotionConfiguration(velocity_limits=dict.fromkeys(names, 1.0)))
        with pytest.raises(ValueError, match="outside"):
            backend.solve_ik(IkRequest((EndEffectorGoal({"missing": pose(0, 0)}),), state))
        backend.configure_motion(MotionConfiguration())
        backend.prepare()
        planner = backend._motion
        assert backend.joint_names == names
        assert len(planner.joint_names) == len(names) and set(planner.joint_names) == set(names)
        limits = planner.kinematics.get_joint_limits()
        defaults = limits.position.clone()
        base_index = planner.joint_names.index("base")
        backend.configure_motion(MotionConfiguration(position_bounds={"base": (-0.05, 0.05)}))
        assert planner.kinematics.get_joint_limits().position[:, base_index].tolist() == pytest.approx([-0.05, 0.05])
        with pytest.raises(ValueError, match="effective position bounds"):
            backend.configure_motion(MotionConfiguration(
                position_bounds={"base": (-0.05, 0.05)}, held_positions={"base": 0.1},
            ))
        assert planner.kinematics.get_joint_limits().position[:, base_index].tolist() == pytest.approx([-0.05, 0.05])
        backend.configure_motion(MotionConfiguration())
        assert planner.kinematics.get_joint_limits().position.tolist() == defaults.tolist()
        measured = float(np.float32(1.0000093))
        captured = replace(state, position=(0.0, measured, 0.0))
        backend.configure_motion(MotionConfiguration(
            held_positions={"left": measured}, held_position_tolerances={"left": 0.00005},
        ))
        assert backend._motion is None
        backend.prepare()
        captured_planner = backend._motion
        assert captured_planner is not planner
        assert len(captured_planner.joint_names) == 2 and set(captured_planner.joint_names) == {"base", "right"}
        assert backend.locked_joint_positions == (("left", measured),)
        fk = backend.solve_fk(FkRequest(captured, ("left_ee",)))
        assert fk.link_poses["left_ee"].position[0] == pytest.approx(measured, abs=1e-8)
        held_plan = backend.plan_to_pose(PosePlanRequest(
            captured, (EndEffectorGoal({"right_ee": pose(0.1, -1)}),), MotionPlanOptions(max_attempts=1),
        ))
        assert held_plan.status is PlanStatus.SUCCESS
        np.testing.assert_allclose(np.asarray(held_plan.trajectory.position)[:, names.index("left")],
                                   measured, atol=1e-8, rtol=0)
        with pytest.raises(ValueError, match="held position exceeds"):
            backend.configure_motion(MotionConfiguration(
                held_positions={"left": 1.01}, held_position_tolerances={"left": 0.00005},
            ))
        backend.configure_motion(MotionConfiguration())
        backend.prepare()
        assert backend._motion is not captured_planner
        assert len(backend._motion.joint_names) == len(names) and set(backend._motion.joint_names) == set(names)
        assert backend._motion.kinematics.get_joint_limits().position.tolist() == defaults.tolist()
        assert backend._ensure_native_model()[1] is public_model
    finally:
        backend.close()


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native cuRobo and CUDA")
def test_curobo_dual_ee_shared_base_moves_once_and_rejects_conflicting_goals(dual):
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("requires CUDA")
    from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig

    names = ("base", "left", "right")
    tools = ("left_ee", "right_ee")
    model = {
        "urdf_path": str(dual), "base_link": "world", "tool_frames": list(tools),
        "collision_link_names": list(tools),
        "collision_spheres": {
            frame: [{"center": [0, 0, 0], "radius": 0.04}] for frame in tools
        },
        "self_collision_ignore": {}, "self_collision_buffer": {},
        "cspace": {
            "joint_names": list(names), "retract_config": [0, 0, 0],
            "null_space_weight": [1, 1, 1], "cspace_distance_weight": [1, 1, 1],
            "max_acceleration": [1, 1, 1], "max_jerk": [4, 4, 4],
        },
    }
    backend = CuroboBackend.from_model(CuroboConfig(
        {"robot_cfg": {"kinematics": model}}, joint_velocity_limits=dict.fromkeys(names, 0.3),
        use_cuda_graph=True, max_goalset=1, motion_plan_max_attempts=1,
        collision_cache={"obb": 8, "mesh": 8},
    ))
    options = MotionPlanOptions(max_attempts=1, timeout_s=20.0)
    state = JointState("dual", FrameId.world(), names, (0.1, 0.0, 0.0))
    goal = EndEffectorGoal({"left_ee": pose(0.13, 1), "right_ee": pose(0.13, -1)})
    try:
        backend.prepare()
        backend.configure_motion(MotionConfiguration(
            held_positions={"left": 0.0, "right": 0.0}, velocity_limits=dict.fromkeys(names, 0.1),
        ))
        ik = backend.solve_ik(IkRequest((goal,), state))
        assert ik.status is PlanStatus.SUCCESS, ik
        assert ik.solution.joint_names == names
        assert ik.solution.position[0] == pytest.approx(0.13, abs=1e-3)
        np.testing.assert_allclose(ik.solution.position[1:], (0.0, 0.0), atol=1e-6, rtol=0)
        ik_fk = backend.solve_fk(FkRequest(replace(state, position=ik.solution.position), tools))
        for ee, target in goal.poses.items():
            np.testing.assert_allclose(ik_fk.link_poses[ee].position, target.position, atol=1e-3, rtol=0)

        planned = backend.plan_to_pose(PosePlanRequest(state, (goal,), options))
        assert planned.status is PlanStatus.SUCCESS, planned
        assert planned.trajectory is not None and planned.trajectory.joint_names == names
        positions = np.asarray(planned.trajectory.position)
        assert positions[0, 0] == pytest.approx(0.1, abs=1e-6)
        assert positions[-1, 0] == pytest.approx(0.13, abs=1e-3)
        assert positions[-1, 0] - positions[0, 0] > 0.02
        np.testing.assert_allclose(positions[:, 1:], 0.0, atol=1e-6, rtol=0)
        planned_fk = backend.solve_fk(FkRequest(
            replace(state, position=planned.trajectory.position[-1]), tools,
        ))
        for ee, target in goal.poses.items():
            np.testing.assert_allclose(planned_fk.link_poses[ee].position, target.position, atol=1e-3, rtol=0)

        conflicting = EndEffectorGoal({"left_ee": pose(0.13, 1), "right_ee": pose(0.2, -1)})
        rejected_ik = backend.solve_ik(IkRequest((conflicting,), state))
        assert rejected_ik.status is PlanStatus.INFEASIBLE, rejected_ik
        assert rejected_ik.solution is None
        rejected_plan = backend.plan_to_pose(PosePlanRequest(state, (conflicting,), options))
        assert rejected_plan.status is PlanStatus.INFEASIBLE, rejected_plan
        assert rejected_plan.trajectory is None
    finally:
        backend.close()
