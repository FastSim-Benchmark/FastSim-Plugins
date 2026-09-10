from __future__ import annotations

import math
import os
import struct
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree

import pytest
import torch
import yaml

from fastsim_plugin_mission.robot_configuration import compile_solver_assets
from fastsim_plugin_mission.task.unisolver.arm.context import ArmPlanningContext
from fastsim_plugin_mission.task.unisolver.arm.types import (
    FkRequest,
    JointPlanRequest,
    MotionPlanOptions,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentBatch,
    AlignmentDisposition,
    AlignmentIdentity,
    AlignmentIssueCode,
    AlignmentSample,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldMeshProjection,
    WorldPose,
    evaluate_alignment,
    oriented_triangle_surfaces_within_tolerance,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import (
    load_ik_bindings,
    load_model_bindings,
    load_motion_bindings,
    load_mpc_bindings,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    solver_joint_state_sha256,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    CuroboWorldMaterializer,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    _primitive_mesh as _native_primitive_mesh,
)
from fastsim_plugin_mission.task.unisolver.core.attachments import RobotAttachmentState
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
)
from fastsim_plugin_mission.task.unisolver.core.errors import (
    BackendNotAvailableError,
    ConfigurationError,
)
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.geometry import Cuboid, Sphere, TriangleMesh
from fastsim_plugin_mission.task.unisolver.core.models import (
    JointState,
    Pose,
    RobotRootState,
    Transform,
)

_BOX_TRIANGLES = (
    (0, 2, 1),
    (0, 3, 2),
    (4, 5, 6),
    (4, 6, 7),
    (0, 1, 5),
    (0, 5, 4),
    (1, 2, 6),
    (1, 6, 5),
    (2, 3, 7),
    (2, 7, 6),
    (3, 0, 4),
    (3, 4, 7),
)
_G2_ROOT = Path(
    os.environ.get(
        "G2_TASK_READY_ROOT",
        "/home/ubuntu/benchmark/trunk/data/robots/G2",
    )
)
_REAL_SCENE_MESH_CACHE = os.environ.get("FASTSIM_CUROBO_REAL_MESH_CACHE")
_G2_CASES = (
    (
        "base_navigation",
        {},
        "base_link",
        "mobile_base_link",
        (
            "joint_mobile_forward",
            "joint_mobile_side",
            "joint_mobile_yaw",
        ),
    ),
    (
        "mobile_manipulation_left",
        {},
        "base_link",
        "left_gripper_center",
        (
            "joint_mobile_forward",
            "joint_mobile_side",
            "joint_mobile_yaw",
            "idx21_arm_l_joint1",
            "idx22_arm_l_joint2",
            "idx23_arm_l_joint3",
            "idx24_arm_l_joint4",
            "idx25_arm_l_joint5",
            "idx26_arm_l_joint6",
            "idx27_arm_l_joint7",
        ),
    ),
    (
        "mobile_manipulation_right",
        {},
        "base_link",
        "right_gripper_center",
        (
            "joint_mobile_forward",
            "joint_mobile_side",
            "joint_mobile_yaw",
            "idx61_arm_r_joint1",
            "idx62_arm_r_joint2",
            "idx63_arm_r_joint3",
            "idx64_arm_r_joint4",
            "idx65_arm_r_joint5",
            "idx66_arm_r_joint6",
            "idx67_arm_r_joint7",
        ),
    ),
    (
        "split_left",
        {},
        "mobile_base_link",
        "left_gripper_center",
        (
            "idx21_arm_l_joint1",
            "idx22_arm_l_joint2",
            "idx23_arm_l_joint3",
            "idx24_arm_l_joint4",
            "idx25_arm_l_joint5",
            "idx26_arm_l_joint6",
            "idx27_arm_l_joint7",
            "idx31_gripper_l_inner_joint1",
        ),
    ),
    (
        "split_right",
        {},
        "mobile_base_link",
        "right_gripper_center",
        (
            "idx61_arm_r_joint1",
            "idx62_arm_r_joint2",
            "idx63_arm_r_joint3",
            "idx64_arm_r_joint4",
            "idx65_arm_r_joint5",
            "idx66_arm_r_joint6",
            "idx67_arm_r_joint7",
            "idx71_gripper_r_inner_joint1",
        ),
    ),
    (
        "whole_body_left",
        {},
        "base_link",
        "left_gripper_center",
        (
            "joint_mobile_forward",
            "joint_mobile_side",
            "joint_mobile_yaw",
            "idx01_body_joint1",
            "idx02_body_joint2",
            "idx03_body_joint3",
            "idx04_body_joint4",
            "idx05_body_joint5",
            "idx21_arm_l_joint1",
            "idx22_arm_l_joint2",
            "idx23_arm_l_joint3",
            "idx24_arm_l_joint4",
            "idx25_arm_l_joint5",
            "idx26_arm_l_joint6",
            "idx27_arm_l_joint7",
        ),
    ),
    (
        "whole_body_right",
        {},
        "base_link",
        "right_gripper_center",
        (
            "joint_mobile_forward",
            "joint_mobile_side",
            "joint_mobile_yaw",
            "idx01_body_joint1",
            "idx02_body_joint2",
            "idx03_body_joint3",
            "idx04_body_joint4",
            "idx05_body_joint5",
            "idx61_arm_r_joint1",
            "idx62_arm_r_joint2",
            "idx63_arm_r_joint3",
            "idx64_arm_r_joint4",
            "idx65_arm_r_joint5",
            "idx66_arm_r_joint6",
            "idx67_arm_r_joint7",
        ),
    ),
)
_G2_FROZEN_CARRIER = (
    "joint_mobile_forward",
    "joint_mobile_side",
    "joint_mobile_yaw",
)
_G2_RUNTIME_LOCK_OVERLAYS = {
    "base_navigation": {},
    "mobile_manipulation_left": {},
    "mobile_manipulation_right": {},
    "split_left": {},
    "split_right": {},
    "whole_body_left": {
        **{name: 0.0 for name in _G2_FROZEN_CARRIER},
        "idx31_gripper_l_inner_joint1": -0.7,
    },
    "whole_body_right": {
        **{name: 0.0 for name in _G2_FROZEN_CARRIER},
        "idx71_gripper_r_inner_joint1": -0.7,
    },
}
_G2_EFFECTIVE_LOCK_COUNTS = {
    "base_navigation": 24,
    "mobile_manipulation_left": 17,
    "mobile_manipulation_right": 17,
    "split_left": 16,
    "split_right": 16,
    "whole_body_left": 15,
    "whole_body_right": 15,
}


def _urdf_joint_limits(path: str | Path) -> dict[str, tuple[float, float]]:
    root = ElementTree.parse(path).getroot()
    limits: dict[str, tuple[float, float]] = {}
    for joint in root.findall("joint"):
        limit = joint.find("limit")
        if limit is None or "lower" not in limit.attrib or "upper" not in limit.attrib:
            continue
        limits[joint.attrib["name"]] = (
            float(limit.attrib["lower"]),
            float(limit.attrib["upper"]),
        )
    return limits


def _bounded_joint_perturbation(
    joint_name: str,
    value: float,
    limits: dict[str, tuple[float, float]],
) -> float:
    lower, upper = limits[joint_name]
    down_margin = value - lower
    up_margin = upper - value
    direction, available = (1.0, up_margin) if up_margin >= down_margin else (-1.0, down_margin)
    delta = min(0.1, 0.5 * available)
    assert delta >= 1.0e-3
    candidate = value + direction * delta
    assert lower < candidate < upper
    return candidate


def _box_projection(
    geometry_id: str,
    center_world_m: tuple[float, float, float],
) -> WorldMeshProjection:
    local_vertices = (
        (-0.1, -0.1, -0.1),
        (0.1, -0.1, -0.1),
        (0.1, 0.1, -0.1),
        (-0.1, 0.1, -0.1),
        (-0.1, -0.1, 0.1),
        (0.1, -0.1, 0.1),
        (0.1, 0.1, 0.1),
        (-0.1, 0.1, 0.1),
    )
    digest = sha256()
    for vertex in local_vertices:
        digest.update(struct.pack("<3d", *vertex))
    for triangle in _BOX_TRIANGLES:
        digest.update(struct.pack("<3Q", *triangle))
    return WorldMeshProjection(
        geometry_id,
        digest.hexdigest(),
        tuple(tuple(center_world_m[index] + vertex[index] for index in range(3)) for vertex in local_vertices),
        _BOX_TRIANGLES,
    )


def _sphere_projection(
    geometry_id: str,
    center_world_m: tuple[float, float, float],
    radius_m: float,
) -> WorldMeshProjection:
    vertices, triangles = _native_primitive_mesh(Sphere(radius_m))
    digest = sha256()
    for vertex in vertices:
        digest.update(struct.pack("<3d", *vertex))
    for triangle in triangles:
        digest.update(struct.pack("<3Q", *triangle))
    return WorldMeshProjection(
        geometry_id,
        digest.hexdigest(),
        tuple(tuple(center_world_m[index] + vertex[index] for index in range(3)) for vertex in vertices),
        triangles,
    )


def _franka_config() -> dict[str, object]:
    import curobo

    config_path = Path(curobo.__file__).parent / "content/configs/robot/franka.yml"
    with config_path.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    assert isinstance(config, dict)
    return config


def test_model_bindings_use_only_the_curobo_v2_public_api() -> None:
    bindings = load_model_bindings()

    assert bindings.device_config_cls.__module__ == "curobo._src.types.device_cfg"
    assert bindings.kinematics_config_cls.__module__.startswith("curobo._src.robot")
    assert bindings.kinematics_cls.__module__.startswith("curobo._src.robot")
    assert bindings.robot_config_cls is None
    assert bindings.robot_model_cls is None

    motion_bindings = load_motion_bindings()
    assert motion_bindings.motion_planner_cls.__module__.startswith("curobo._src.motion")
    assert motion_bindings.motion_planner_config_cls.__module__.startswith("curobo._src.motion")
    assert motion_bindings.goal_tool_pose_cls.__module__ == "curobo._src.types.tool_pose"
    assert motion_bindings.scene_cls.__module__ == "curobo._src.geom.types"
    assert motion_bindings.warp.__name__ == "warp"
    assert not hasattr(motion_bindings, "loaded_scene_snapshot_cls")
    assert not hasattr(motion_bindings, "loaded_mesh_snapshot_cls")
    assert not hasattr(motion_bindings, "loaded_cuboid_snapshot_cls")


@pytest.mark.parametrize(
    ("loader", "feature"),
    (
        (load_ik_bindings, "inverse kinematics"),
    ),
)
def test_removed_v1_solver_apis_are_not_used_as_fallback(loader, feature: str) -> None:
    with pytest.raises(BackendNotAvailableError, match=f"v2 {feature}"):
        loader()


def test_mpc_bindings_use_v2_public_classes():
    bindings = load_mpc_bindings()
    assert bindings.mpc_solver_cls.__module__ == "curobo._src.solver.solver_mpc"
    assert bindings.mpc_solver_config_cls.__module__ == "curobo._src.solver.solver_mpc_cfg"
    assert bindings.goal_cls is None
    assert bindings.goal_tool_pose_cls is not None


def _g2_configuration(profile: str, locked_joints: dict | None = None) -> dict:
    compiled = compile_solver_assets({
        "robot": str(_G2_ROOT / "configs/robot.yaml"),
        "solver": str(_G2_ROOT / "configs/solvers/curobo.yaml"),
        "profile": f"{_G2_ROOT / 'configs/profiles.yaml'}#{profile}",
    })
    # These native model tests have no captured scenario/filter frame. Legacy
    # lock overlays must also remove the corresponding absolute velocity axes.
    locks = {} if locked_joints is None else locked_joints
    return {
        **compiled.config, "warmup": False, "world_filter_link": None,
        "joint_velocity_limits": {n: v for n, v in compiled.config["joint_velocity_limits"].items() if n not in locks},
    }


@pytest.mark.skipif(
    not torch.cuda.is_available() or not (_G2_ROOT / "configs/solvers/curobo.yaml").is_file(),
    reason="real G2 cuRobo integration requires CUDA and a G2 config root",
)
def test_real_g2_lock_update_retains_motion_buffers_and_updates_all_rollouts() -> None:
    backend = CuroboBackend(CuroboConfig(**_g2_configuration("mobile_manipulation_right")))
    root = RobotRootState.identity("g2", FrameId.world())
    try:
        _, motion = backend._ensure_motion(None, root, CollisionPolicy())
        params = motion.kinematics.config.kinematics_config
        transforms_ptr = params.fixed_transforms.data_ptr()
        spheres_ptr = params.link_spheres.data_ptr()
        old_transforms = params.fixed_transforms.clone()
        locks = dict(backend.locked_joint_positions)
        locks["idx71_gripper_r_inner_joint1"] = 0.0
        assert backend.apply_locked_joint_positions(tuple(sorted(locks.items())))
        assert backend._motion is motion
        assert params.fixed_transforms.data_ptr() == transforms_ptr
        assert params.link_spheres.data_ptr() == spheres_ptr
        assert not torch.equal(params.fixed_transforms, old_transforms)
        for solver in (motion.ik_solver, motion.trajopt_solver):
            assert solver.kinematics.config.kinematics_config is params
        if motion.graph_planner is not None:
            assert motion.graph_planner.kinematics.config.kinematics_config is params
        assert backend._ensure_motion(None, root, CollisionPolicy())[1] is motion
        assert not backend.apply_locked_joint_positions(tuple(sorted(locks.items())))
    finally:
        backend.close()


@pytest.mark.skipif(
    not torch.cuda.is_available() or not (_G2_ROOT / "configs/solvers/curobo.yaml").is_file(),
    reason="real G2 cuRobo integration requires CUDA and a G2 config root",
)
@pytest.mark.parametrize(
    ("config_name", "locked_joints", "root_link", "ee_link", "expected_joints"),
    _G2_CASES,
    ids=tuple(case[0] for case in _G2_CASES),
)
def test_real_g2_configs_load_fk_spheres_and_same_state_cspace_planner(
    config_name,
    locked_joints,
    root_link,
    ee_link,
    expected_joints,
) -> None:
    backend = CuroboBackend(
        CuroboConfig(**{
            **_g2_configuration(config_name),
            "device": "cuda",
            "locked_joints": locked_joints,
            "publish_model_descriptor": True,
            "ik_num_seeds": 4,
            "use_cuda_graph": False,
        })
    )
    kinematics = backend.robot_config["robot_cfg"]["kinematics"]
    cspace = kinematics["cspace"]
    names = backend.plannable_joint_names
    assert kinematics["base_link"] == root_link
    expected_tool_frames = [ee_link]
    if config_name != "base_navigation":
        expected_tool_frames.append("attached_object")
    assert kinematics["tool_frames"] == expected_tool_frames
    assert "retract_config" not in cspace
    declared_positions = dict(zip(cspace["joint_names"], cspace["default_joint_position"], strict=True))
    positions = tuple(float(declared_positions[name]) for name in names)
    state = JointState(
        "g2",
        FrameId.world(),
        names,
        positions,
    )

    fk = backend.solve_fk(FkRequest(state, (root_link, ee_link)))
    spheres = backend.compute_collision_spheres(FkRequest(state))
    plan = backend.plan_to_joints(JointPlanRequest(state, state))
    mobile_plan = None
    mobile_goal_positions = None
    if names[:3] == _G2_FROZEN_CARRIER:
        mobile_goal_positions = list(positions)
        mobile_goal_positions[0] += 0.30
        mobile_goal_positions[1] += 0.25
        mobile_goal_positions[2] += 0.30
        mobile_plan = backend.plan_to_joints(
            JointPlanRequest(
                state,
                JointState(
                    "g2",
                    FrameId.world(),
                    names,
                    tuple(mobile_goal_positions),
                ),
                options=MotionPlanOptions(
                    max_attempts=4,
                    graph_attempt=1,
                    enable_graph=False,
                ),
            )
        )

    assert backend.robot_alignment_source.root_link == root_link
    assert backend.robot_alignment_source.joint_ids == names
    assert names == expected_joints
    assert set(fk.link_poses) == {root_link, ee_link}
    assert len(spheres) == len(backend.robot_alignment_source.sphere_templates)
    assert len(spheres) > 0
    authored_spheres = backend.robot_config["robot_cfg"]["kinematics"]["collision_spheres"]
    assert len(spheres) == sum(len(values) for values in authored_spheres.values())
    extra_sphere_slots = backend.robot_config["robot_cfg"]["kinematics"].get("extra_collision_spheres", {})
    assert backend._motion is not None
    attachment_manager = backend._motion.attachment_manager
    if config_name == "base_navigation":
        assert "attached_object" not in extra_sphere_slots
        assert "attached_object" not in backend.robot_config["robot_cfg"]["kinematics"]["collision_link_names"]
    else:
        assert extra_sphere_slots["attached_object"] == 32
        assert attachment_manager.kinematics_params.get_number_of_spheres("attached_object") == 32
        assert torch.all(attachment_manager.kinematics_params.get_link_spheres("attached_object")[:, 3] < 0)
    assert {item.link_id for item in spheres} == {
        item.link_id for item in backend.robot_alignment_source.sphere_templates
    }
    assert plan.success
    assert plan.trajectory is not None
    assert plan.trajectory.joint_names == expected_joints
    assert all(len(row) == len(expected_joints) for row in plan.trajectory.position)
    if mobile_plan is not None:
        assert mobile_plan.success
        assert mobile_plan.trajectory is not None
        final_positions = dict(
            zip(
                mobile_plan.trajectory.joint_names,
                mobile_plan.trajectory.position[-1],
                strict=True,
            )
        )
        assert mobile_goal_positions is not None
        assert (
            max(abs(final_positions[name] - goal) for name, goal in zip(names, mobile_goal_positions, strict=True))
            < 1.0e-3
        )
    assert set(locked_joints.items()) <= set(backend.locked_joint_positions)
    assert len(backend.arm_model_descriptor.model_sha256) == 64
    assert len(backend.robot_alignment_source.joint_layout_sha256) == 64
    backend.close()


@pytest.mark.skipif(
    not torch.cuda.is_available() or not (_G2_ROOT / "configs/solvers/curobo.yaml").is_file(),
    reason="real G2 cuRobo integration requires CUDA and a G2 config root",
)
@pytest.mark.parametrize(
    "config_name",
    tuple(_G2_RUNTIME_LOCK_OVERLAYS),
)
def test_real_g2_each_runtime_locked_joint_rebuilds_matching_collision_spheres(
    config_name: str,
) -> None:
    """Every non-carrier lock value must affect the loaded empty-world model."""

    config_kwargs = {
        **_g2_configuration(config_name, _G2_RUNTIME_LOCK_OVERLAYS[config_name]),
        "device": "cuda",
        "locked_joints": _G2_RUNTIME_LOCK_OVERLAYS[config_name],
        "publish_model_descriptor": True,
        "use_cuda_graph": False,
    }
    backend = CuroboBackend(CuroboConfig(**config_kwargs))
    try:
        cspace = backend.robot_config["robot_cfg"]["kinematics"]["cspace"]
        declared = dict(
            zip(
                cspace["joint_names"],
                cspace["default_joint_position"],
                strict=True,
            )
        )
        active_names = backend.plannable_joint_names
        active_state = JointState(
            "g2",
            FrameId.world(),
            active_names,
            tuple(float(declared[name]) for name in active_names),
        )
        baseline_locks = dict(backend.locked_joint_positions)
        assert len(baseline_locks) == _G2_EFFECTIVE_LOCK_COUNTS[config_name]
        baseline_spheres = {
            item.sphere_id: item
            for item in backend.compute_collision_spheres(FkRequest(active_state))
        }
        baseline_model_sha256 = backend.arm_model_descriptor.model_sha256
        joint_limits = _urdf_joint_limits(
            backend.robot_config["robot_cfg"]["kinematics"]["urdf_path"],
        )
        frozen_carrier = set(_G2_FROZEN_CARRIER) & set(baseline_locks)
        assert all(baseline_locks[name] == 0.0 for name in frozen_carrier)
        tested_names: list[str] = []

        for joint_name in sorted(set(baseline_locks) - frozen_carrier):
            candidate_locks = dict(baseline_locks)
            candidate_locks[joint_name] = _bounded_joint_perturbation(
                joint_name,
                baseline_locks[joint_name],
                joint_limits,
            )
            candidate_positions = tuple(sorted(candidate_locks.items()))

            assert backend.apply_locked_joint_positions(candidate_positions) is True
            assert backend.locked_joint_positions == candidate_positions
            assert backend.arm_model_descriptor.model_sha256 != baseline_model_sha256
            assert backend.robot_alignment_source.joint_ids == active_names
            assert all(backend.locked_joints[name] == 0.0 for name in frozen_carrier)

            actual = {
                item.sphere_id: item
                for item in backend.compute_collision_spheres(FkRequest(active_state))
            }
            assert actual.keys() == baseline_spheres.keys()
            changed_centers = tuple(
                sphere_id
                for sphere_id, sphere in actual.items()
                if math.dist(sphere.center, baseline_spheres[sphere_id].center) > 1.0e-5
            )
            assert changed_centers, f"{config_name}:{joint_name} did not move a collision sphere"
            assert max(
                math.dist(sphere.center, baseline_spheres[sphere_id].center)
                for sphere_id, sphere in actual.items()
            ) > 1.0e-3
            assert all(
                actual[sphere_id].link_id == baseline_spheres[sphere_id].link_id
                and actual[sphere_id].radius == pytest.approx(
                    baseline_spheres[sphere_id].radius,
                    abs=1.0e-6,
                )
                for sphere_id in actual
            )

            reference = CuroboBackend(
                CuroboConfig(**{**config_kwargs, "locked_joints": candidate_locks})
            )
            try:
                expected = {
                    item.sphere_id: item
                    for item in reference.compute_collision_spheres(FkRequest(active_state))
                }
                assert expected.keys() == actual.keys()
                assert max(
                    math.dist(actual[sphere_id].center, expected[sphere_id].center)
                    for sphere_id in actual
                ) <= 2.0e-6
                assert max(
                    abs(actual[sphere_id].radius - expected[sphere_id].radius)
                    for sphere_id in actual
                ) <= 1.0e-6
                assert (
                    reference.arm_model_descriptor.model_sha256
                    == backend.arm_model_descriptor.model_sha256
                )
            finally:
                reference.close()
            tested_names.append(joint_name)

        assert tuple(tested_names) == tuple(sorted(set(baseline_locks) - frozen_carrier))
        last_model = backend._native_robot_model
        assert backend.apply_locked_joint_positions(backend.locked_joint_positions) is False
        assert backend._native_robot_model is last_model
    finally:
        backend.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="cuRobo v2 requires CUDA")
def test_real_v2_alignment_before_plan_rebuilds_same_name_mesh_geometry(monkeypatch: pytest.MonkeyPatch) -> None:
    robot_config = _franka_config()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config,
            device="cuda",
            publish_model_descriptor=True,
            world_filter_radius=3.0,
            collision_cache={"obb": 1, "mesh": 4},
            use_cuda_graph=False,
        )
    )
    try:
        frame = FrameId.world()
        names = backend.plannable_joint_names
        cspace = robot_config["robot_cfg"]["kinematics"]["cspace"]
        declared = dict(
            zip(
                cspace["joint_names"],
                cspace["default_joint_position"],
                strict=True,
            )
        )
        state = JointState(
            "franka",
            frame,
            names,
            tuple(float(declared[name]) for name in names),
        )
        source = backend.robot_alignment_source
        authored_links = tuple(sorted({item.link_id for item in source.sphere_templates}))

        def context(revision: int, radius: float, x: float) -> ArmPlanningContext:
            obstacle = CollisionObject(
                "mutable",
                Pose(frame, (x, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("mutable/geometry", Sphere(radius)),),
                    ),
                ),
            )
            return ArmPlanningContext(
                revision,
                CollisionWorld(frame, revision, (obstacle,)),
                RobotRootState.identity("franka", frame, revision=revision),
                RobotAttachmentState.empty("franka", revision=revision),
            )

        def simulation(
            planning_context: ArmPlanningContext,
            radius: float,
            x: float,
        ) -> SimulationAlignmentFacts:
            link_poses = backend.solve_fk(
                FkRequest(
                    state,
                    authored_links,
                    robot_root=planning_context.robot_root,
                )
            ).link_poses
            return SimulationAlignmentFacts(
                AlignmentIdentity(
                    frame.value,
                    source.model_sha256,
                    source.joint_layout_sha256,
                ),
                solver_joint_state_sha256(
                    state.robot_id,
                    state.joint_names,
                    state.position,
                ),
                WorldPose(
                    planning_context.robot_root.pose.position,
                    planning_context.robot_root.pose.quaternion,
                ),
                tuple(
                    LinkPoseFact(
                        link_id,
                        WorldPose(
                            link_poses[link_id].position,
                            link_poses[link_id].quaternion,
                        ),
                    )
                    for link_id in authored_links
                ),
                source.sphere_templates,
                ("mutable/geometry",),
                    (_sphere_projection("mutable/geometry", (x, 0.0, 0.2), radius),),
            )

        first_context = context(1, 0.1, 2.0)
        assert backend.apply_arm_planning_context(first_context).value is None
        assert backend._motion is None
        first_facts = backend.capture_alignment_facts(
            FkRequest(state, robot_root=first_context.robot_root),
            simulation(first_context, 0.1, 2.0),
        )
        first_solver = backend._motion
        assert first_solver is not None
        assert first_solver.scene_collision_checker.get_obstacle_names() == ["mutable/geometry"]

        resized_context = context(2, 0.2, 2.0)
        assert backend.apply_arm_planning_context(resized_context).value is None
        resized_facts = backend.capture_alignment_facts(
            FkRequest(state, robot_root=resized_context.robot_root),
            simulation(resized_context, 0.2, 2.0),
        )
        resized_solver = backend._motion
        assert resized_solver is first_solver
        assert first_facts.obstacle_meshes[0].mesh_sha256 != (resized_facts.obstacle_meshes[0].mesh_sha256)
        assert resized_solver.scene_collision_checker.get_obstacle_names() == ["mutable/geometry"]

        pose_updates = []
        checker = resized_solver.scene_collision_checker
        update_pose = checker.update_obstacle_pose
        mesh_ids = checker.data.meshes.mesh_ids.clone()

        def pose_only(name, pose, *, env_idx):
            pose_updates.append(name)
            return update_pose(name, pose, env_idx=env_idx)

        def forbidden_reload(*_args, **_kwargs):
            raise AssertionError("pose-only update must not clear or reload the real native mesh")

        monkeypatch.setattr(checker, "update_obstacle_pose", pose_only)
        monkeypatch.setattr(resized_solver, "update_world", forbidden_reload)
        monkeypatch.setattr(resized_solver, "clear_scene_cache", forbidden_reload)
        moved_context = context(3, 0.2, 2.2)
        assert backend.apply_arm_planning_context(moved_context).value is None
        moved_simulation = simulation(moved_context, 0.2, 2.2)
        moved_facts = backend.capture_alignment_facts(
            FkRequest(state, robot_root=moved_context.robot_root),
            moved_simulation,
        )
        assert backend._motion is resized_solver
        assert pose_updates == ["mutable/geometry"]
        assert torch.equal(checker.data.meshes.mesh_ids, mesh_ids)
        report = evaluate_alignment(AlignmentBatch((AlignmentSample("pose-only", moved_simulation, moved_facts),)))
        assert report.disposition is AlignmentDisposition.ACCEPT, report.issues
    finally:
        backend.close()


@pytest.mark.skipif(not torch.cuda.is_available(), reason="cuRobo v2 requires CUDA")
def test_real_v2_alignment_accepts_optionally_processed_duplicate_mesh_vertices(
    tmp_path: Path,
) -> None:
    mesh_digest = "9" * 64
    mesh_path = tmp_path / f"{mesh_digest}.obj"
    mesh_path.write_text(
        """v 0 0 0
v 1 0 0
v 0 1 0
v 0 0 0
v 1 0 0
v 0 1 0
f 1 2 3
f 4 5 6
f 1 4 2
""",
        encoding="ascii",
    )
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=_franka_config(),
            device="cuda",
            publish_model_descriptor=True,
            world_filter_radius=3.0,
            collision_cache={"obb": 1, "mesh": 2},
            use_cuda_graph=False,
        )
    )
    try:
        frame = FrameId.world()
        names = backend.plannable_joint_names
        cspace = backend.robot_config["robot_cfg"]["kinematics"]["cspace"]
        declared = dict(
            zip(
                cspace["joint_names"],
                cspace["default_joint_position"],
                strict=True,
            )
        )
        state = JointState(
            "franka",
            frame,
            names,
            tuple(float(declared[name]) for name in names),
        )
        root = RobotRootState.identity("franka", frame, revision=1)
        geometry = TriangleMesh(str(mesh_path), (1.0, 1.0, 1.0), math.sqrt(2.0))
        obstacle = CollisionObject(
            "processed",
            Pose(frame, (2.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
            (
                CollisionLink(
                    "root",
                    (CollisionElement("processed/geometry", geometry),),
                ),
            ),
        )
        context = ArmPlanningContext(
            1,
            CollisionWorld(frame, 1, (obstacle,)),
            root,
            RobotAttachmentState.empty("franka", revision=1),
        )
        assert backend.apply_arm_planning_context(context).value is None
        source = backend.robot_alignment_source
        authored_links = tuple(sorted({item.link_id for item in source.sphere_templates}))
        link_poses = backend.solve_fk(FkRequest(state, authored_links, robot_root=root)).link_poses
        source_vertices = (
            (2.0, 0.0, 0.2),
            (3.0, 0.0, 0.2),
            (2.0, 1.0, 0.2),
            (2.0, 0.0, 0.2),
            (3.0, 0.0, 0.2),
            (2.0, 1.0, 0.2),
        )
        simulation = SimulationAlignmentFacts(
            AlignmentIdentity(
                frame.value,
                source.model_sha256,
                source.joint_layout_sha256,
            ),
            solver_joint_state_sha256(
                state.robot_id,
                state.joint_names,
                state.position,
            ),
            WorldPose(root.pose.position, root.pose.quaternion),
            tuple(
                LinkPoseFact(
                    link_id,
                    WorldPose(
                        link_poses[link_id].position,
                        link_poses[link_id].quaternion,
                    ),
                )
                for link_id in authored_links
            ),
            source.sphere_templates,
            ("processed/geometry",),
            (
                WorldMeshProjection(
                    "processed/geometry",
                    mesh_digest,
                    source_vertices,
                    ((0, 1, 2), (3, 4, 5), (0, 3, 1)),
                ),
            ),
        )

        facts = backend.capture_alignment_facts(
            FkRequest(state, robot_root=root),
            simulation,
        )
        report = evaluate_alignment(AlignmentBatch((AlignmentSample("process-merged", simulation, facts),)))

        assert report.accepted
        assert report.issues == ()
        loaded_mesh = facts.obstacle_meshes[0]
        topology_changed = (
            len(loaded_mesh.vertices_world_m) != len(source_vertices)
            or loaded_mesh.triangles != simulation.obstacle_meshes[0].triangles
        )
        expected_diagnostics = (AlignmentIssueCode.OBSTACLE_TOPOLOGY_MISMATCH,) if topology_changed else ()
        assert tuple(item.code for item in report.diagnostics) == expected_diagnostics
        assert loaded_mesh.content_sha256 == simulation.obstacle_meshes[0].content_sha256
    finally:
        backend.close()


@pytest.mark.skipif(
    _REAL_SCENE_MESH_CACHE is None,
    reason="set FASTSIM_CUROBO_REAL_MESH_CACHE to scan a captured OBJ cache",
)
def test_real_scene_mesh_cache_process_surfaces_close_within_one_micrometre_per_axis() -> None:
    from curobo.scene import Mesh

    assert _REAL_SCENE_MESH_CACHE is not None
    paths = tuple(sorted(Path(_REAL_SCENE_MESH_CACHE).glob("*.obj")))
    assert len(paths) == 1_995
    mismatched: list[str] = []
    for path in paths:
        raw_vertices_value, raw_faces_value = Mesh(
            name=path.stem,
            file_path=str(path),
        ).get_mesh_data(process=False)
        loaded_vertices_value, loaded_faces_value = Mesh(
            name=path.stem,
            file_path=str(path),
        ).get_mesh_data(process=True)
        raw_vertices = tuple(tuple(float(value) for value in row) for row in raw_vertices_value.tolist())
        raw_faces = tuple(tuple(int(value) for value in row) for row in raw_faces_value.tolist())
        loaded_vertices = tuple(tuple(float(value) for value in row) for row in loaded_vertices_value.tolist())
        loaded_faces = tuple(tuple(int(value) for value in row) for row in loaded_faces_value.tolist())
        if not oriented_triangle_surfaces_within_tolerance(
            raw_vertices,
            raw_faces,
            loaded_vertices,
            loaded_faces,
            tolerance_m=1.0e-6,
        ):
            mismatched.append(path.name)
    assert mismatched == []


@pytest.mark.skipif(not torch.cuda.is_available(), reason="cuRobo v2 FK requires CUDA")
def test_real_v2_robot_config_fk_and_collision_spheres_follow_robot_root(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    robot_config = _franka_config()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config,
            device="cuda",
            publish_model_descriptor=True,
            world_filter_radius=3.0,
        )
    )
    names = backend.plannable_joint_names
    kinematics = robot_config["robot_cfg"]["kinematics"]
    cspace = kinematics["cspace"]
    declared_position = dict(zip(cspace["joint_names"], cspace["default_joint_position"], strict=True))
    state = JointState(
        robot_id="franka",
        frame_id=FrameId.world(),
        joint_names=names,
        position=tuple(declared_position[name] for name in names),
    )
    identity_request = FkRequest(state, ("panda_hand",))

    identity_fk = backend.solve_fk(identity_request)
    collision_link_fk = backend.solve_fk(FkRequest(state, ("panda_link3",)))
    identity_spheres = backend.compute_collision_spheres(identity_request)
    same_state_plan = backend.plan_to_joints(JointPlanRequest(state, state))
    same_pose_plan = backend.plan_to_pose(
        PosePlanRequest(
            state,
            (identity_fk.end_effector_pose,),
            options=MotionPlanOptions(max_attempts=2, graph_attempt=1),
        )
    )

    assert backend.arm_model_descriptor.root_link == "panda_link0"
    assert backend.arm_model_descriptor.joint_names == names
    assert backend.robot_alignment_source.model_sha256 == (backend.arm_model_descriptor.model_sha256)
    assert backend.robot_alignment_source.joint_ids == names
    assert backend.robot_alignment_source.sphere_templates
    assert identity_fk.link_poses["panda_hand"] == identity_fk.end_effector_pose
    assert collision_link_fk.link_poses["panda_link3"].frame_id == FrameId.world()
    assert len(identity_spheres) > 0
    assert all(sphere.radius > 0.0 for sphere in identity_spheres)
    sphere_by_id = {sphere.sphere_id: sphere for sphere in identity_spheres}
    assert sphere_by_id["panda_link0/sphere_0"].link_id == "panda_link0"
    assert same_state_plan.success
    assert same_pose_plan.success

    half_angle = math.pi / 4.0
    root = RobotRootState(
        robot_id="franka",
        pose=Pose(
            FrameId.world(),
            (1.0, 2.0, 3.0),
            (math.cos(half_angle), 0.0, 0.0, math.sin(half_angle)),
        ),
    )
    moved_request = FkRequest(state, ("panda_hand",), robot_root=root)
    moved_fk = backend.solve_fk(moved_request)
    moved_spheres = backend.compute_collision_spheres(moved_request)

    x, y, z = identity_fk.end_effector_pose.position
    assert moved_fk.end_effector_pose.position == pytest.approx((1.0 - y, 2.0 + x, 3.0 + z))
    assert [sphere.sphere_id for sphere in moved_spheres] == [sphere.sphere_id for sphere in identity_spheres]
    first = identity_spheres[0]
    moved_first = moved_spheres[0]
    assert moved_first.center == pytest.approx((1.0 - first.center[1], 2.0 + first.center[0], 3.0 + first.center[2]))
    assert moved_first.radius == pytest.approx(first.radius)
    assert moved_first.frame_id == FrameId.world()

    near = CollisionObject(
        "near",
        Pose(FrameId.world(), (1.0, 4.0, 3.2), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "near-link",
                (CollisionElement("near-geometry", Cuboid((0.2, 0.2, 0.2))),),
            ),
        ),
    )
    far = CollisionObject(
        "far",
        Pose(FrameId.world(), (1.0, 7.0, 3.2), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "far-link",
                (CollisionElement("far-geometry", Cuboid((0.2, 0.2, 0.2))),),
            ),
        ),
    )
    context = ArmPlanningContext(
        1,
        CollisionWorld(FrameId.world(), 1, (near, far)),
        root,
        RobotAttachmentState.empty("franka", revision=1),
    )
    assert backend.apply_arm_planning_context(context).value is None
    source = backend.robot_alignment_source
    authored_links = tuple(sorted({item.link_id for item in source.sphere_templates}))
    simulated_links = backend.solve_fk(FkRequest(state, authored_links, robot_root=root)).link_poses
    simulation = SimulationAlignmentFacts(
        AlignmentIdentity(
            "world",
            source.model_sha256,
            source.joint_layout_sha256,
        ),
        solver_joint_state_sha256(
            state.robot_id,
            state.joint_names,
            state.position,
        ),
        WorldPose(root.pose.position, root.pose.quaternion),
        tuple(
            LinkPoseFact(
                link_id,
                WorldPose(
                    simulated_links[link_id].position,
                    simulated_links[link_id].quaternion,
                ),
            )
            for link_id in authored_links
        ),
        source.sphere_templates,
        ("far-geometry", "near-geometry"),
        (
                _box_projection("far-geometry", (1.0, 7.0, 3.2)),
                _box_projection("near-geometry", (1.0, 4.0, 3.2)),
        ),
    )

    with pytest.raises(ConfigurationError, match="joint state differs"):
        backend.capture_alignment_facts(
            moved_request,
            replace(simulation, joint_state_sha256="d" * 64),
        )
    with pytest.raises(ConfigurationError, match="applied arm context"):
        backend.capture_alignment_facts(
            moved_request,
            replace(
                simulation,
                expected_obstacle_ids=("near-geometry",),
            ),
        )

    facts = backend.capture_alignment_facts(moved_request, simulation)
    report = evaluate_alignment(AlignmentBatch((AlignmentSample("root-rotated", simulation, facts),)))

    assert report.disposition is AlignmentDisposition.ACCEPT, report.issues
    assert {item.geometry_id for item in facts.obstacle_meshes} == {"near-geometry"}
    assert facts.admitted_obstacle_ids == ("near-geometry",)
    assert facts.excluded_obstacle_ids == ("far-geometry",)
    assert {item.link_id for item in facts.collision_spheres} == {item.link_id for item in source.sphere_templates}

    # A healthy cached input must never hide a changed live checker pose.
    loaded = backend._motion_pose_materialization[1].geometries[0]
    checker = backend._motion.scene_collision_checker
    bindings = backend._motion_bindings
    for offset in (0.01, 0.0):
        position = loaded.robot_root_from_geometry.position
        checker.update_obstacle_pose("near-geometry", bindings.pose_cls(
            position=torch.tensor((position[0] + offset, *position[1:]), device="cuda", dtype=torch.float32),
            quaternion=torch.tensor(loaded.robot_root_from_geometry.quaternion, device="cuda", dtype=torch.float32),
        ))
        if offset:
            with pytest.raises(ConfigurationError, match="pose differs"):
                backend.capture_alignment_facts(moved_request, simulation)
        else:
            backend.capture_alignment_facts(moved_request, simulation)

    original_materialize = CuroboWorldMaterializer.materialize_with_facts

    def _tampered_materialize(self, *args, **kwargs):
        materialized = original_materialize(self, *args, **kwargs)
        geometries = tuple(
            replace(
                item,
                robot_root_from_geometry=Transform(
                    (
                        item.robot_root_from_geometry.position[0] + 0.01,
                        item.robot_root_from_geometry.position[1],
                        item.robot_root_from_geometry.position[2],
                    ),
                    item.robot_root_from_geometry.quaternion,
                ),
            )
            if item.collision_id == "near-geometry"
            else item
            for item in materialized.geometries
        )
        return replace(materialized, geometries=geometries)

    monkeypatch.setattr(
        CuroboWorldMaterializer,
        "materialize_with_facts",
        _tampered_materialize,
    )
    # Inject a newly built bad input, rather than bypassing the healthy cached input.
    backend._materialization_cache = None
    with pytest.raises(ConfigurationError, match="pose differs"):
        backend.capture_alignment_facts(moved_request, simulation)
