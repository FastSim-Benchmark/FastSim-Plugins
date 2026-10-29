"""Opt-in CUDA collision regression with synthetic geometry and no physical attach."""

import os
from dataclasses import replace
from hashlib import sha256

import pytest
from tests.task.unisolver.test_fixed_model import dual  # noqa: F401

from fastsim_plugin_mission.task.solver.robot_models import compile_fixed_model, decode_robot_models
from fastsim_plugin_mission.task.unisolver import (
    ArmPlanningContext,
    AttachedObject,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    FrameId,
    JointPlanRequest,
    JointState,
    MotionConfiguration,
    Ok,
    PlanStatus,
    Pose,
    RobotAttachmentState,
    RobotRootState,
    Transform,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native cuRobo and CUDA")
@pytest.mark.parametrize("collision", [
    None, "phone_world", "charger_world", "cable_world", "payload_pair", "payload_robot",
])
def test_native_single_arm_planning_checks_both_payloads(dual, collision):  # noqa: F811
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("requires CUDA")
    names = ("base", "left", "right")
    robot = decode_robot_models({"dual": {
        "model": {"schema": "fastsim-robot/2", "id": "dual", "urdf": str(dual),
                  "urdf_sha256": sha256(dual.read_bytes()).hexdigest(),
                  "joints": {name: {"default": 0., "weight": 1.} for name in names},
                  "fixed_joints": [], "mimic_joints": {}},
        "tool_frames": ["left_ee", "right_ee"], "limits": {"acceleration": 1., "jerk": 4.},
    }})["dual"]
    compiled = compile_fixed_model(robot, {
        "schema": "fastsim-solver/1", "backend": "curobo", "config": {},
        "attachments": {"left_ee": [], "right_ee": []},
        "kinematics": {
            "collision_link_names": ["left_ee", "right_ee"],
            "collision_spheres": {frame: [{"center": [0, 0, 0], "radius": .04}]
                                  for frame in ("left_ee", "right_ee")},
            "self_collision_ignore": {}, "self_collision_buffer": {},
        },
    })
    frame = FrameId.world()
    root = RobotRootState("dual", Pose(frame, (0, 0, .5), (1, 0, 0, 0)), revision=1)

    def box(name, xyz):
        return CollisionObject(name, Pose(frame, xyz, (1, 0, 0, 0)), (
            CollisionLink(name + "/root", (CollisionElement(
                name + "/collision", Cuboid((.4, .4, .4) if name == "obstacle" else (.1, .1, .1)),
            ),)),
        ))

    phone_offset = (.3, -1., 0) if collision == "payload_pair" else (.3, 0, 0)
    charger_offset = (.3, 1., 0) if collision == "payload_pair" else (.3, 0, 0)
    if collision == "payload_robot":
        charger_offset = (0, 2., 0)
    payloads = (box("phone", (phone_offset[0], 1 + phone_offset[1], .5)),
                box("charger", (charger_offset[0], -1 + charger_offset[1], .5)))
    charger = replace(payloads[1], links=(*payloads[1].links, CollisionLink(
        "charger/cable", (CollisionElement("charger/cable/collision", Cuboid((.02, .5, .02))),),
        object_from_link=Transform((0, .3, 0)),
    )))
    payloads = (payloads[0], charger)
    if collision == "cable_world":
        obstacles = (box("obstacle", (.3, -.5, .5)),)
    elif collision in {"phone_world", "charger_world"}:
        obstacles = (box("obstacle", payloads[0 if collision == "phone_world" else 1].pose.position),)
    else:
        obstacles = ()
    context = ArmPlanningContext(
        1, CollisionWorld(frame, 1, (*payloads, *obstacles)), root,
        RobotAttachmentState("dual", 1, (
            AttachedObject("phone", "dual", "left_ee", Transform(phone_offset)),
            AttachedObject("charger", "dual", "right_ee", Transform(charger_offset)),
        )),
    )
    backend = CuroboBackend.from_model(CuroboConfig(
        **compiled.config, device="cuda", warmup=False, use_cuda_graph=False,
        collision_cache={"obb": 4, "mesh": 4},
        motion_plan_max_attempts=1,
    ))
    try:
        backend.configure_motion(MotionConfiguration(held_positions={"base": 0., "right": 0.}))
        assert backend.apply_arm_planning_context(context) == Ok(None)
        state = JointState("dual", frame, names, (0., 0., 0.))
        result = backend.plan_to_joints(JointPlanRequest(state, replace(state, position=(0., .1, 0.))))
        assert len(backend._payload_attestations) == 2
        if collision is None:
            assert result.status is PlanStatus.SUCCESS, result
            first = backend._motion
            public_model = backend._ensure_native_model()[1]
            previous_attestations = backend._payload_attestations
            first_world_key = backend._motion_world_key
            assert first_world_key is not None
            assert backend._payload_sync_keys
            backend.configure_motion(MotionConfiguration(held_positions={"base": 0., "right": 0.}))
            assert backend._motion is first
            assert backend._payload_attestations == previous_attestations
            assert backend._motion_world_key == first_world_key
            assert backend.apply_arm_planning_context(context) == Ok(None)
            repeated = backend.plan_to_joints(JointPlanRequest(state, replace(state, position=(0., .1, 0.))))
            assert repeated.status is PlanStatus.SUCCESS, repeated
            assert backend._motion is first
            backend.configure_motion(MotionConfiguration(held_positions={"base": .01, "right": 0.}))
            assert backend._motion is None
            assert backend.arm_planning_context is None
            assert backend._motion_world_key is None
            assert backend._motion_attachment_key is None
            assert backend._motion_native_mesh_scene_sha256 is None
            assert not backend._payload_sync_keys
            assert not backend._payload_attestations
            assert not backend._payload_fits
            moved_payloads = tuple(replace(obj, pose=replace(
                obj.pose, position=(obj.pose.position[0] + .01, *obj.pose.position[1:]),
            )) for obj in payloads)
            moved = replace(context, revision=2, collision_world=replace(
                context.collision_world, revision=2, objects=moved_payloads,
            ), attachments=replace(context.attachments, revision=2))
            assert backend.apply_arm_planning_context(moved) == Ok(None)
            shifted = replace(state, position=(.01, 0., 0.))
            reloaded = backend.plan_to_joints(JointPlanRequest(
                shifted, replace(shifted, position=(.01, .1, 0.)),
            ))
            assert reloaded.status is PlanStatus.SUCCESS, reloaded
            assert backend._motion is not first
            assert tuple(backend._motion.joint_names) == ("left",)
            assert backend._motion_world_key is not None
            assert backend._payload_sync_keys
            assert len(backend._payload_attestations) == 2
            assert backend._payload_attestations is not previous_attestations
            assert backend._ensure_native_model()[1] is public_model
            assert backend.joint_names == names
            assert reloaded.trajectory.joint_names == names
            for row in reloaded.trajectory.position:
                assert row[0] == pytest.approx(.01, abs=1e-6)
                assert row[2] == pytest.approx(0., abs=1e-6)
        else:
            assert result.status is not PlanStatus.SUCCESS, result
    finally:
        backend.close()
