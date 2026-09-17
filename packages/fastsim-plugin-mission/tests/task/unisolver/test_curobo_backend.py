from __future__ import annotations

import math
import struct
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace
from typing import ClassVar

import pytest
import torch

from fastsim_plugin_mission.task.unisolver.arm import (
    ArmPlanningContext,
    FkRequest,
    FkResult,
    IkRequest,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentBatch,
    AlignmentDisposition,
    AlignmentIdentity,
    AlignmentIssueCode,
    AlignmentSample,
    CollisionSphereTemplate,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldMeshProjection,
    WorldPose,
    evaluate_alignment,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import (
    CuroboWorkspace,
    RobotCollisionSphere,
    _loaded_world_vertices,
    _urdf_fixed_root_references,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import CuroboBindings
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    RobotAlignmentSource,
    solver_joint_state_sha256,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    _primitive_mesh as _native_primitive_mesh,
)
from fastsim_plugin_mission.task.unisolver.core import (
    ArmContextErrorCode,
    AttachedObject,
    Capability,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    CollisionWorldConsumer,
    Cuboid,
    Err,
    FrameId,
    JointState,
    Ok,
    Pose,
    RobotAttachmentState,
    RobotRootConsumer,
    RobotRootState,
    RobotStateUpdateErrorCode,
    Sphere,
    Transform,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


class FakeWorldConfig:
    @classmethod
    def from_dict(cls, data):
        return data


def test_fixed_root_references_resolve_curobo_relative_urdf(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    urdf = tmp_path / "robot" / "g2.urdf"
    urdf.parent.mkdir()
    urdf.write_text(
        """<robot name="g2">
  <link name="base_link"/>
  <link name="base_x_link"/>
  <joint name="base_fixed" type="fixed">
    <parent link="base_link"/>
    <child link="base_x_link"/>
    <origin xyz="0 0 0.040822" rpy="0 0 0"/>
  </joint>
</robot>
""",
        encoding="utf-8",
    )
    monkeypatch.setattr("curobo.content.get_assets_path", lambda: tmp_path)

    references = _urdf_fixed_root_references(
        {
            "robot_cfg": {
                "kinematics": {
                    "urdf_path": "robot/g2.urdf",
                }
            }
        },
        "base_link",
    )

    assert references is not None
    assert tuple(item.link_id for item in references) == (
        "base_link",
        "base_x_link",
    )
    assert references[0].solver_root_to_link_neutral == Transform()
    assert references[1].solver_root_to_link_neutral == Transform(
        (0.0, 0.0, 0.040822)
    )


class FakePose:
    def __init__(self, *, position, quaternion):
        self.position = position
        self.quaternion = quaternion


class FakeJointState:
    def __init__(self, *, position, joint_names, **kwargs):
        self.position = position
        self.joint_names = list(joint_names)
        for name, value in kwargs.items():
            setattr(self, name, value)

    @classmethod
    def from_position(cls, *, position, joint_names):
        return cls(position=position, joint_names=joint_names)

    def get_ordered_joint_state(self, names):
        indices = [self.joint_names.index(name) for name in names]
        return FakeJointState(
            position=self.position[:, indices],
            joint_names=names,
        )


class FakeMotionConfig:
    @classmethod
    def load_from_robot_config(cls, robot, world, **kwargs):
        return SimpleNamespace(robot=robot, world=world, kwargs=kwargs)


class FakePlanConfig:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


class FakeMotionSolver:
    def __init__(self, config):
        self.config = config
        self.kinematics = SimpleNamespace(joint_names=["joint_a", "joint_b"])
        self.worlds = []

    def update_world(self, world):
        self.worlds.append(world)

    def plan_single(self, start, goal, plan_config):
        assert start.joint_names == ["joint_a", "joint_b"]
        assert goal.position.tolist() == pytest.approx([0.4, 0.1, 0.5])
        assert plan_config.kwargs["max_attempts"] == 30
        trajectory = SimpleNamespace(
            position=torch.tensor([[0.0, 0.1], [0.2, 0.3]]),
            velocity=torch.tensor([[0.0, 0.0], [0.1, 0.1]]),
            acceleration=torch.zeros((2, 2)),
            jerk=torch.zeros((2, 2)),
            joint_names=["joint_a", "joint_b"],
        )
        return SimpleNamespace(
            success=torch.tensor([True]),
            status="success",
            position_error=torch.tensor([0.001]),
            rotation_error=torch.tensor([0.002]),
            goalset_index=None,
            get_interpolated_plan=lambda: trajectory,
        )


class FakeScene:
    @staticmethod
    def create(data):
        return data


class FakeDeviceConfig:
    def __init__(self, *, device):
        self.device = device


class FakeV2MotionConfig:
    calls: ClassVar[list[dict[str, object]]] = []

    @classmethod
    def create(cls, **kwargs):
        cls.calls.append(kwargs)
        return SimpleNamespace(**kwargs)


class FakeWarp:
    @staticmethod
    def to_torch(value):
        return value


class FakeSceneChecker:
    pose_offset_x: ClassVar[float] = 0.0
    pose_offset_y: ClassVar[float] = 0.0
    pose_offset_z: ClassVar[float] = 0.0
    vertex_offset_x: ClassVar[float] = 0.0

    def __init__(self):
        self.names = []
        self._world = {}

    def get_obstacle_names(self):
        return list(self.names)

    @staticmethod
    def _inverse_pose(pose):
        values = tuple(float(value) for value in pose)
        if any(not math.isfinite(value) for value in values):
            return (*values, 0.0)
        inverse = Transform(
            values[:3],
            values[3:],
        ).inverse()
        return (*inverse.position, *inverse.quaternion, 0.0)

    def _forward_pose(self, spec):
        return (
            float(spec["pose"][0]) + self.pose_offset_x,
            float(spec["pose"][1]) + self.pose_offset_y,
            float(spec["pose"][2]) + self.pose_offset_z,
            *(float(value) for value in spec["pose"][3:]),
        )

    @property
    def data(self):
        cuboid_items = tuple(sorted(self._world.get("cuboid", {}).items()))
        cuboids = None
        if cuboid_items:
            cuboid_dims = [(*tuple(float(value) for value in spec["dims"]), 0.0) for _, spec in cuboid_items]
            cuboids = SimpleNamespace(
                count=torch.tensor([len(cuboid_items)], dtype=torch.int32),
                enable=torch.ones((1, len(cuboid_items)), dtype=torch.uint8),
                dims=torch.tensor([cuboid_dims], dtype=torch.float64),
                inv_pose=torch.tensor(
                    [[self._inverse_pose(self._forward_pose(spec)) for _, spec in cuboid_items]],
                    dtype=torch.float64,
                ),
                names=[[name for name, _ in cuboid_items]],
                max_n=len(cuboid_items),
                num_envs=1,
            )

        mesh_items = tuple(sorted(self._world.get("mesh", {}).items()))
        meshes = None
        if mesh_items:
            mesh_ids = []
            mesh_dims = []
            inverse_poses = []
            wp_cache = {}
            for mesh_id, (name, spec) in enumerate(mesh_items, start=1):
                vertices = tuple(
                    (
                        float(vertex[0]) + self.vertex_offset_x,
                        float(vertex[1]),
                        float(vertex[2]),
                    )
                    for vertex in spec["vertices"]
                )
                points = torch.tensor(vertices, dtype=torch.float64)
                indices = torch.tensor(spec["faces"], dtype=torch.int64)
                mesh_ids.append(mesh_id)
                mesh_dims.append(
                    (
                        *(
                            max(vertex[axis] for vertex in vertices) - min(vertex[axis] for vertex in vertices)
                            for axis in range(3)
                        ),
                        0.0,
                    )
                )
                inverse_poses.append(self._inverse_pose(self._forward_pose(spec)))
                wp_cache[name] = SimpleNamespace(
                    name=name,
                    mesh_id=mesh_id,
                    mesh=SimpleNamespace(
                        id=mesh_id,
                        points=points,
                        indices=indices,
                    ),
                )
            meshes = SimpleNamespace(
                count=torch.tensor([len(mesh_items)], dtype=torch.int32),
                enable=torch.ones((1, len(mesh_items)), dtype=torch.uint8),
                mesh_ids=torch.tensor([mesh_ids], dtype=torch.int64),
                dims=torch.tensor([[*mesh_dims]], dtype=torch.float64),
                inv_pose=torch.tensor([[*inverse_poses]], dtype=torch.float64),
                names=[[name for name, _ in mesh_items]],
                wp_cache=wp_cache,
                max_n=len(mesh_items),
                num_envs=1,
            )
        return SimpleNamespace(
            cuboids=cuboids,
            meshes=meshes,
            voxels=None,
            num_envs=1,
        )

    def load_world(self, world):
        self._world = world

    def update_obstacle_poses(self, names, poses, env_idx=0):
        assert env_idx == 0
        objects = {name: spec for bucket in self._world.values() for name, spec in bucket.items()}
        assert all(name in objects for name in names)
        positions, quaternions = poses.position.tolist(), poses.quaternion.tolist()
        for name, position, quaternion in zip(names, positions, quaternions, strict=True):
            objects[name]["pose"] = [*position, *quaternion]

    def clear_cache(self):
        self.names.clear()
        self._world = {}


class FakeV2MotionSolver:
    instances: ClassVar[list[FakeV2MotionSolver]] = []
    omit_last_obstacle: ClassVar[bool] = False
    fail_warmup: ClassVar[bool] = False
    fail_reset: ClassVar[bool] = False

    def __init__(self, config):
        self.config = config
        self.scene_collision_checker = FakeSceneChecker()
        self.worlds = []
        self.reset_called = False
        self.destroy_called = False
        self.warmup_called = False
        self.__class__.instances.append(self)

    def update_world(self, world):
        self.worlds.append(world)
        names = sorted(collision_id for bucket in world.values() for collision_id in bucket)
        if self.omit_last_obstacle and names:
            names.pop()
        self.scene_collision_checker.names = names
        self.scene_collision_checker.load_world(world)

    def clear_scene_cache(self):
        self.scene_collision_checker.clear_cache()

    def warmup(self, **_kwargs):
        self.warmup_called = True
        if self.fail_warmup:
            raise RuntimeError("warmup failed")

    def reset(self):
        self.reset_called = True
        if self.fail_reset:
            raise RuntimeError("reset failed")

    def destroy(self):
        self.destroy_called = True


class PersistentWorldChecker:
    def __init__(self, world):
        self.obstacles = {collision_id for bucket in world.values() for collision_id in bucket}

    def clear_cache(self):
        self.obstacles.clear()


class PersistentWorldMotionSolver(FakeMotionSolver):
    def __init__(self, config):
        super().__init__(config)
        self.world_coll_checker = PersistentWorldChecker(config.world)

    def update_world(self, world):
        super().update_world(world)
        self.world_coll_checker.obstacles.update(collision_id for bucket in world.values() for collision_id in bucket)

    def plan_single(self, start, goal, plan_config):
        if self.world_coll_checker.obstacles:
            return SimpleNamespace(success=False, status="world collision")
        return super().plan_single(start, goal, plan_config)


class FakeIkConfig:
    @classmethod
    def load_from_robot_config(cls, robot, world, **kwargs):
        return SimpleNamespace(robot=robot, world=world, kwargs=kwargs)


class FakeIkSolver:
    def __init__(self, config):
        self.config = config
        self.joint_names = ["joint_a", "joint_b"]

    def solve_single(self, *, goal_pose, seed_config, retract_config):
        assert seed_config is None
        return SimpleNamespace(
            success=torch.tensor([True]),
            status="success",
            js_solution=SimpleNamespace(
                position=torch.tensor([[0.2, 0.3]]),
                joint_names=["joint_a", "joint_b"],
            ),
            position_error=torch.tensor([0.001]),
            rotation_error=torch.tensor([0.002]),
            solve_time=0.01,
            goalset_index=torch.tensor([0]),
        )

    def fk(self, position):
        assert position.tolist() == pytest.approx([0.2, 0.3])
        return SimpleNamespace(
            ee_position=torch.tensor([0.4, 0.1, 0.5]),
            ee_quaternion=torch.tensor([1.0, 0.0, 0.0, 0.0]),
            links_position=torch.tensor([[0.1, 0.0, 0.2]]),
            links_quaternion=torch.tensor([[1.0, 0.0, 0.0, 0.0]]),
            link_names=["wrist"],
        )


def robot_config():
    return {
        "robot_cfg": {
            "kinematics": {
                "cspace": {"joint_names": ["joint_a", "joint_b"]},
                "lock_joints": {},
            }
        }
    }


def test_profiles_remain_resident_and_warm_once_before_switch():
    workspace = CuroboWorkspace()
    backends = [CuroboBackend(CuroboConfig(robot_config=robot_config()), motion_bindings_loader=v2_motion_bindings)
                for _ in range(4)]
    for backend in backends:
        backend.bind_workspace(workspace)
        backend.prepare()
    planners = [backend._motion for backend in backends]
    assert all(planner is not None and planner.warmup_called for planner in planners)
    root = RobotRootState.identity("robot", FrameId.world())
    for index in (1, 2, 0, 3, 1):
        with workspace.lock:
            _, current = backends[index]._ensure_motion(None, root, CollisionPolicy())
        assert current is planners[index]
        assert all(not planner.destroy_called for planner in planners)
    for backend in backends:
        backend.close()
    assert all(planner.destroy_called for planner in planners)
    assert workspace.owner is None


def test_profile_switch_rejects_active_mpc_without_releasing_its_owner():
    workspace = CuroboWorkspace()
    first = CuroboBackend(CuroboConfig(robot_config=robot_config()), motion_bindings_loader=v2_motion_bindings)
    second = CuroboBackend(CuroboConfig(robot_config=robot_config()), motion_bindings_loader=v2_motion_bindings)
    first.bind_workspace(workspace)
    second.bind_workspace(workspace)
    first.prepare()
    planner = first._motion
    first._active_mpc_session = object()
    with pytest.raises(RuntimeError, match="MPC session is active"), workspace.lock:
        second._assert_open()
    assert workspace.owner is first
    assert not planner.destroy_called
    first._active_mpc_session = None
    first.close()
    second.close()


def motion_bindings():
    return CuroboBindings(
        torch=torch,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        motion_gen_cls=FakeMotionSolver,
        motion_gen_config_cls=FakeMotionConfig,
        motion_plan_config_cls=FakePlanConfig,
    )


def persistent_world_motion_bindings():
    return CuroboBindings(
        torch=torch,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        motion_gen_cls=PersistentWorldMotionSolver,
        motion_gen_config_cls=FakeMotionConfig,
        motion_plan_config_cls=FakePlanConfig,
    )


def v2_motion_bindings():
    return CuroboBindings(
        torch=torch,
        warp=FakeWarp,
        world_config_cls=None,
        collision_checker_mesh=None,
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        device_config_cls=FakeDeviceConfig,
        scene_cls=FakeScene,
        motion_planner_cls=FakeV2MotionSolver,
        motion_planner_config_cls=FakeV2MotionConfig,
    )


@pytest.mark.parametrize("native_v2", [False, True])
@pytest.mark.parametrize("enable_graph", [False, True])
@pytest.mark.parametrize("warmup_result", [None, True])
def test_motion_warmup_preserves_native_api_and_runs_once(
    native_v2: bool, enable_graph: bool, warmup_result: object,
) -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            warmup_graph=enable_graph,
            warmup_js_trajopt=False,
        ),
    )
    backend._motion_bindings = v2_motion_bindings() if native_v2 else motion_bindings()
    calls: list[dict[str, object]] = []

    def warmup(**kwargs: object) -> object:
        calls.append(kwargs)
        return warmup_result

    solver = SimpleNamespace(warmup=warmup)
    backend._warmup_motion(solver)
    backend._warmup_motion(solver)

    expected: dict[str, object] = {"enable_graph": enable_graph}
    if native_v2:
        expected["num_warmup_iterations"] = 1
    else:
        expected["warmup_js_trajopt"] = False
    assert calls == [expected]
    assert backend._motion_warmup_completed


def test_v2_motion_false_warmup_destroys_unpublished_solver(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(FakeV2MotionSolver, "warmup", lambda _self, **_kwargs: False)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", warmup=True),
        motion_bindings_loader=v2_motion_bindings,
    )

    with pytest.raises(ConfigurationError, match="warmup failed"):
        backend.prepare()

    failed = FakeV2MotionSolver.instances[-1]
    assert failed.reset_called and failed.destroy_called
    assert backend._motion is None
    assert not backend._motion_warmup_completed


def _large_native_world(revision: int, *, mesh_count: int) -> CollisionWorld:
    frame = FrameId.world()
    entries = [
        CollisionObject(
            f"sphere-{index}",
            Pose(frame, (0.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
            (
                CollisionLink(
                    "root",
                    (
                        CollisionElement(
                            f"sphere-{index}/collision/0",
                            Sphere(0.01),
                        ),
                    ),
                ),
            ),
        )
        for index in range(mesh_count)
    ]
    entries.extend(
        CollisionObject(
            f"cuboid-{index}",
            Pose(frame, (0.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
            (
                CollisionLink(
                    "root",
                    (
                        CollisionElement(
                            f"cuboid-{index}/collision/0",
                            Cuboid((0.01, 0.01, 0.01)),
                        ),
                    ),
                ),
            ),
        )
        for index in range(4)
    )
    return CollisionWorld(frame, revision, tuple(entries))


def _cuboid_projection(
    geometry_id: str,
    center_world_m: tuple[float, float, float],
    size_m: tuple[float, float, float],
) -> WorldMeshProjection:
    vertices, triangles = _native_primitive_mesh(Cuboid(size_m))
    digest = sha256()
    for vertex in vertices:
        digest.update(struct.pack("<3d", *vertex))
    for triangle in triangles:
        digest.update(struct.pack("<3Q", *triangle))
    return WorldMeshProjection(
        geometry_id,
        digest.hexdigest(),
        tuple(tuple(center_world_m[axis] + vertex[axis] for axis in range(3)) for vertex in vertices),
        triangles,
    )


def _floor_cutoff_world(revision: int = 1) -> CollisionWorld:
    frame = FrameId.world()
    return CollisionWorld(
        frame,
        revision,
        (
            CollisionObject(
                "floor",
                Pose(frame, (0.0, 0.0, 0.066), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "floor/collision/0",
                                Cuboid((1.0, 1.0, 0.132)),
                            ),
                        ),
                    ),
                ),
            ),
            CollisionObject(
                "obstacle",
                Pose(frame, (0.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "obstacle/collision/0",
                                Cuboid((0.02, 0.02, 0.02)),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )


def _single_native_mesh_world(
    revision: int,
    geometry: Sphere | TriangleMesh,
    *,
    collision_id: str = "mesh/collision/0",
    pose_x: float = 0.0,
) -> CollisionWorld:
    frame = FrameId.world()
    return CollisionWorld(
        frame,
        revision,
        (
            CollisionObject(
                "obstacle",
                Pose(frame, (pose_x, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement(collision_id, geometry),),
                    ),
                ),
            ),
        ),
    )


def test_v2_motion_cache_grows_to_exact_scene_and_rebuilds_when_needed() -> None:
    FakeV2MotionConfig.calls.clear()
    FakeV2MotionSolver.instances.clear()
    FakeV2MotionSolver.omit_last_obstacle = False
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 1, "mesh": 2},
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    root = RobotRootState.identity("robot", FrameId.world())

    _, first = backend._ensure_motion(
        _large_native_world(1, mesh_count=105),
        root,
        CollisionPolicy(),
    )

    assert FakeV2MotionConfig.calls[-1]["collision_cache"] == {
        "obb": 4,
        "mesh": 105,
    }
    assert len(first.scene_collision_checker.get_obstacle_names()) == 109

    _, second = backend._ensure_motion(
        _large_native_world(2, mesh_count=106),
        root,
        CollisionPolicy(),
    )

    assert second is not first
    assert first.reset_called and first.destroy_called
    assert FakeV2MotionConfig.calls[-1]["collision_cache"] == {
        "obb": 4,
        "mesh": 106,
    }
    assert len(second.scene_collision_checker.get_obstacle_names()) == 110


def test_alignment_accepts_floor_cutoff_as_an_exact_loaded_world_partition(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    FakeV2MotionSolver.instances.clear()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 2, "mesh": 0},
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    frame = FrameId.world()
    root = RobotRootState(
        "robot",
        Pose(frame, (0.0, 0.0, -0.040822), (1.0, 0.0, 0.0, 0.0)),
        revision=1,
    )
    native_root = RobotRootState.identity("robot", frame, revision=1)
    world = _floor_cutoff_world()
    context = ArmPlanningContext(
        1,
        world,
        root,
        RobotAttachmentState.empty("robot", revision=1),
        native_filter_root=native_root,
    )
    assert backend.apply_arm_planning_context(context) == Ok(None)

    source = RobotAlignmentSource(
        "a" * 64,
        "b" * 64,
        "root",
        ("joint_a", "joint_b"),
        (
            CollisionSphereTemplate(
                "root/sphere/0",
                "root",
                (0.0, 0.0, 0.0),
                0.1,
            ),
        ),
    )
    state = JointState(
        "robot",
        frame,
        source.joint_ids,
        (0.0, 0.0),
    )
    request = FkRequest(state)
    identity = AlignmentIdentity(
        frame.value,
        source.model_sha256,
        source.joint_layout_sha256,
    )
    simulation = SimulationAlignmentFacts(
        identity,
        solver_joint_state_sha256(
            state.robot_id,
            state.joint_names,
            state.position,
        ),
        WorldPose(root.pose.position, root.pose.quaternion),
        (LinkPoseFact("root", WorldPose(root.pose.position, root.pose.quaternion)),),
        source.sphere_templates,
        ("floor/collision/0", "obstacle/collision/0"),
        (
            _cuboid_projection(
                "floor/collision/0",
                (0.0, 0.0, 0.066),
                (1.0, 1.0, 0.132),
            ),
            _cuboid_projection(
                "obstacle/collision/0",
                (0.0, 0.0, 0.2),
                (0.02, 0.02, 0.02),
            ),
        ),
    )
    monkeypatch.setattr(
        backend,
        "solve_fk",
        lambda _request: FkResult(
            root.pose,
            {
                "root": root.pose,
            },
        ),
    )
    monkeypatch.setattr(
        backend,
        "compute_collision_spheres",
        lambda _request: (
            RobotCollisionSphere(
                "root/sphere/0",
                "root",
                frame,
                root.pose.position,
                0.1,
            ),
        ),
    )

    facts = backend._capture_alignment_facts(request, simulation, source)
    report = evaluate_alignment(AlignmentBatch((AlignmentSample("floor-cutoff", simulation, facts),)))

    solver = FakeV2MotionSolver.instances[-1]
    assert set(solver.worlds[-1]["cuboid"]) == {"obstacle/collision/0"}
    assert solver.worlds[-1]["cuboid"]["obstacle/collision/0"]["pose"][2] == pytest.approx(0.240822)
    assert tuple(item.geometry_id for item in facts.obstacle_meshes) == ("obstacle/collision/0",)
    assert facts.admitted_obstacle_ids == ("obstacle/collision/0",)
    assert facts.excluded_obstacle_ids == ("floor/collision/0",)
    assert report.disposition is AlignmentDisposition.ACCEPT, report.issues

    wrong_partition = replace(facts, excluded_obstacle_ids=())
    rejected = evaluate_alignment(
        AlignmentBatch(
            (
                AlignmentSample(
                    "floor-cutoff-wrong-partition",
                    simulation,
                    wrong_partition,
                ),
            )
        )
    )
    assert rejected.disposition is AlignmentDisposition.REJECT
    assert AlignmentIssueCode.OBSTACLE_SET_MISMATCH in {issue.code for issue in rejected.issues}


def test_v2_motion_root_change_recomputes_floor_admission_without_stale_world() -> None:
    FakeV2MotionSolver.instances.clear()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 2, "mesh": 0},
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    frame = FrameId.world()
    world = _floor_cutoff_world()
    root_at_floor = RobotRootState.identity("robot", frame, revision=1)

    _, first = backend._ensure_motion(
        world,
        root_at_floor,
        CollisionPolicy(),
    )
    assert set(first.worlds[-1]["cuboid"]) == {"obstacle/collision/0"}

    root_below_floor = RobotRootState(
        "robot",
        Pose(frame, (0.0, 0.0, -0.15), (1.0, 0.0, 0.0, 0.0)),
        revision=2,
    )
    _, moved = backend._ensure_motion(
        world,
        root_below_floor,
        CollisionPolicy(),
    )

    assert moved is first
    assert len(moved.worlds) == 2
    assert set(moved.worlds[-1]["cuboid"]) == {
        "floor/collision/0",
        "obstacle/collision/0",
    }
    assert moved.worlds[-1]["cuboid"]["floor/collision/0"]["pose"][2] == (pytest.approx(0.216))

    _, repeated = backend._ensure_motion(
        world,
        root_below_floor,
        CollisionPolicy(),
    )
    assert repeated is moved
    assert len(repeated.worlds) == 2


def test_v2_world_key_and_sync_track_native_filter_root_independently() -> None:
    FakeV2MotionSolver.instances.clear()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 2, "mesh": 0},
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    frame = FrameId.world()
    world = _floor_cutoff_world()
    solver_root = RobotRootState(
        "robot",
        Pose(frame, (0.0, 0.0, -0.040822), (1.0, 0.0, 0.0, 0.0)),
        revision=1,
    )
    attachments = RobotAttachmentState.empty("robot", revision=1)
    first_context = ArmPlanningContext(
        1,
        world,
        solver_root,
        attachments,
        native_filter_root=RobotRootState.identity("robot", frame, revision=1),
    )
    assert backend.apply_arm_planning_context(first_context) == Ok(None)
    first_key = backend._world_key(world, solver_root, CollisionPolicy())

    _, solver = backend._ensure_motion(
        world,
        solver_root,
        CollisionPolicy(),
    )
    assert set(solver.worlds[-1]["cuboid"]) == {"obstacle/collision/0"}

    moved_native_context = ArmPlanningContext(
        2,
        world,
        solver_root,
        attachments,
        native_filter_root=RobotRootState(
            "robot",
            Pose(frame, (0.0, 0.0, -0.15), (1.0, 0.0, 0.0, 0.0)),
            revision=2,
        ),
    )
    assert backend.apply_arm_planning_context(moved_native_context) == Ok(None)
    second_key = backend._world_key(world, solver_root, CollisionPolicy())
    assert second_key != first_key

    _, resynced = backend._ensure_motion(
        world,
        solver_root,
        CollisionPolicy(),
    )
    assert resynced is solver
    assert len(resynced.worlds) == 2
    assert set(resynced.worlds[-1]["cuboid"]) == {
        "floor/collision/0",
        "obstacle/collision/0",
    }


def test_world_filter_root_uses_the_captured_visual_link_pose() -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
        )
    )
    frame = FrameId.world()
    solver_root = RobotRootState.identity("robot", frame, revision=1)
    visual_base = RobotRootState(
        "robot",
        Pose(frame, (5.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=1,
    )
    world = CollisionWorld.empty(frame, revision=1)
    context = ArmPlanningContext(
        1,
        world,
        solver_root,
        RobotAttachmentState.empty("robot", revision=1),
        world_filter_root=visual_base,
    )

    assert backend.apply_arm_planning_context(context) == Ok(None)
    assert backend._world_filter_root(world, solver_root) is visual_base
    assert not hasattr(context, "world_filter_link")
    with pytest.raises(ConfigurationError, match="matching planning context"):
        backend._world_filter_root(CollisionWorld.empty(frame, revision=2), solver_root)


def test_moving_radius_filter_root_reselects_the_cached_motion_world() -> None:
    FakeV2MotionSolver.instances.clear()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 2, "mesh": 0},
            world_filter_radius=2.0,
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    frame = FrameId.world()
    world = CollisionWorld(
        frame,
        1,
        tuple(
            CollisionObject(
                object_id,
                Pose(frame, (x, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                f"{object_id}/collision/0",
                                Cuboid((0.2, 0.2, 0.2)),
                            ),
                        ),
                    ),
                ),
            )
            for object_id, x in (("old-nearby", 1.0), ("new-nearby", 11.0))
        ),
    )
    solver_root = RobotRootState.identity("robot", frame, revision=1)
    old_filter_root = RobotRootState.identity("robot", frame, revision=1)
    moved_filter_root = RobotRootState(
        "robot",
        Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=2,
    )
    attachments = RobotAttachmentState.empty("robot", revision=1)
    assert backend.apply_arm_planning_context(
        ArmPlanningContext(
            1,
            world,
            solver_root,
            attachments,
            world_filter_root=old_filter_root,
        )
    ) == Ok(None)

    _, solver = backend._ensure_motion(
        world,
        solver_root,
        CollisionPolicy(),
        radius_filter_root=backend._world_filter_root(world, solver_root),
    )
    assert set(solver.worlds[-1]["cuboid"]) == {"old-nearby/collision/0"}

    assert backend.apply_arm_planning_context(
        ArmPlanningContext(
            2,
            world,
            solver_root,
            attachments,
            world_filter_root=moved_filter_root,
        )
    ) == Ok(None)
    _, resynced = backend._ensure_motion(
        world,
        solver_root,
        CollisionPolicy(),
        radius_filter_root=backend._world_filter_root(world, solver_root),
    )

    assert resynced is solver
    assert len(resynced.worlds) == 2
    assert set(resynced.worlds[-1]["cuboid"]) == {"new-nearby/collision/0"}
    assert resynced.worlds[-1]["cuboid"]["new-nearby/collision/0"][
        "pose"
    ][:3] == pytest.approx((11.0, 0.0, 0.2))


def test_v2_motion_rejects_a_native_world_with_missing_loaded_ids(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    FakeV2MotionConfig.calls.clear()
    FakeV2MotionSolver.instances.clear()
    monkeypatch.setattr(FakeV2MotionSolver, "omit_last_obstacle", True)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cuda"),
        motion_bindings_loader=v2_motion_bindings,
    )

    with pytest.raises(ConfigurationError, match="world attestation failed"):
        backend._ensure_motion(
            _large_native_world(1, mesh_count=1),
            RobotRootState.identity("robot", FrameId.world()),
            CollisionPolicy(),
        )

    failed = FakeV2MotionSolver.instances[-1]
    assert FakeV2MotionConfig.calls[-1]["device_cfg"].device == "cuda:0"
    assert failed.reset_called and failed.destroy_called
    assert backend._motion is None


def test_v2_motion_warmup_failure_destroys_unpublished_solver(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    FakeV2MotionSolver.instances.clear()
    monkeypatch.setattr(FakeV2MotionSolver, "fail_warmup", True)
    monkeypatch.setattr(FakeV2MotionSolver, "fail_reset", True)
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            warmup=True,
        ),
        motion_bindings_loader=v2_motion_bindings,
    )

    with pytest.raises(RuntimeError, match="warmup failed") as captured:
        backend._ensure_motion(
            _single_native_mesh_world(1, Sphere(0.1)),
            RobotRootState.identity("robot", FrameId.world()),
            CollisionPolicy(),
        )

    failed = FakeV2MotionSolver.instances[-1]
    assert failed.warmup_called
    assert failed.reset_called and failed.destroy_called
    assert backend._motion is None
    assert backend._motion_collision_cache is None
    assert backend._motion_native_mesh_signatures is None
    assert any("cleanup also failed" in note for note in captured.value.__notes__)


def test_v2_motion_reuses_pose_only_mesh_and_rebuilds_same_name_geometry() -> None:
    FakeV2MotionSolver.instances.clear()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 1, "mesh": 4},
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    root = RobotRootState.identity("robot", FrameId.world())

    _, first = backend._ensure_motion(
        _single_native_mesh_world(1, Sphere(0.1)),
        root,
        CollisionPolicy(),
    )
    _, pose_only = backend._ensure_motion(
        _single_native_mesh_world(2, Sphere(0.1), pose_x=1.0),
        root,
        CollisionPolicy(),
    )
    assert pose_only is first
    assert not first.destroy_called
    assert first.scene_collision_checker.get_obstacle_names() == ["mesh/collision/0"]

    _, resized = backend._ensure_motion(
        _single_native_mesh_world(3, Sphere(0.2), pose_x=1.0),
        root,
        CollisionPolicy(),
    )
    assert resized is first
    assert not first.destroy_called
    assert resized.scene_collision_checker.get_obstacle_names() == ["mesh/collision/0"]


def test_v2_motion_rebuilds_same_name_obj_scale_and_source_digest() -> None:
    FakeV2MotionSolver.instances.clear()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 1, "mesh": 4},
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    root = RobotRootState.identity("robot", FrameId.world())
    first_shape = TriangleMesh(f"/capture/{'a' * 64}.obj", bounding_radius=1.0)

    _, first = backend._ensure_motion(
        _single_native_mesh_world(1, first_shape),
        root,
        CollisionPolicy(),
    )
    _, rescaled = backend._ensure_motion(
        _single_native_mesh_world(
            2,
            TriangleMesh(
                f"/capture/{'a' * 64}.obj",
                (2.0, 1.0, 1.0),
                bounding_radius=1.0,
            ),
        ),
        root,
        CollisionPolicy(),
    )
    assert rescaled is first
    assert not first.destroy_called

    _, replaced = backend._ensure_motion(
        _single_native_mesh_world(
            3,
            TriangleMesh(
                f"/capture/{'b' * 64}.obj",
                (2.0, 1.0, 1.0),
                bounding_radius=1.0,
            ),
        ),
        root,
        CollisionPolicy(),
    )
    assert replaced is rescaled
    assert not rescaled.destroy_called
    assert replaced.scene_collision_checker.get_obstacle_names() == ["mesh/collision/0"]


def test_v2_motion_bounds_name_churn_against_native_mesh_cache() -> None:
    FakeV2MotionSolver.instances.clear()
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 1, "mesh": 1},
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    root = RobotRootState.identity("robot", FrameId.world())

    _, first = backend._ensure_motion(
        _single_native_mesh_world(1, Sphere(0.1), collision_id="first"),
        root,
        CollisionPolicy(),
    )
    _, second = backend._ensure_motion(
        _single_native_mesh_world(2, Sphere(0.1), collision_id="second"),
        root,
        CollisionPolicy(),
    )

    assert second is first
    assert not first.destroy_called
    assert second.scene_collision_checker.get_obstacle_names() == ["second"]


def ik_bindings():
    return CuroboBindings(
        torch=torch,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        ik_solver_cls=FakeIkSolver,
        ik_solver_config_cls=FakeIkConfig,
    )


def test_typed_motion_ik_and_fk_results() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    assert isinstance(backend, CollisionWorldConsumer)
    assert isinstance(backend, RobotRootConsumer)
    assert backend.supports(Capability.WORLD_COLLISION_CONTROL)
    frame = FrameId.planning("robot", 1, "runtime")
    state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )
    goal = Pose(frame, (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0))

    motion = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
    assert motion.status is PlanStatus.SUCCESS
    assert motion.trajectory.position[-1] == pytest.approx((0.2, 0.3))

    ik = backend.solve_ik(IkRequest((goal,), state))
    assert ik.success
    assert ik.solution.position == pytest.approx((0.2, 0.3))

    fk_state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.2, 0.3),
    )
    fk = backend.solve_fk(FkRequest(fk_state, ("wrist",)))
    assert fk.end_effector_pose.position == pytest.approx((0.4, 0.1, 0.5))
    assert set(fk.link_poses) == {"wrist"}


def _native_trajectory_result(
    *,
    joint_names: tuple[str, ...],
    position: tuple[tuple[float, ...], ...],
    velocity: tuple[tuple[float, ...], ...] | None = None,
) -> SimpleNamespace:
    width = len(joint_names)
    native_position = torch.tensor(position).unsqueeze(0).unsqueeze(0)
    native_velocity = None if velocity is None else torch.tensor(velocity).unsqueeze(0).unsqueeze(0)
    trajectory = SimpleNamespace(
        joint_names=list(joint_names),
        position=native_position,
        velocity=native_velocity,
        acceleration=torch.zeros((1, 1, len(position), width)),
        jerk=torch.zeros((1, 1, len(position), width)),
    )
    return SimpleNamespace(
        success=torch.tensor([True]),
        status="success",
        goalset_index=None,
        get_interpolated_plan=lambda: trajectory,
    )


def test_motion_result_projects_locked_native_joints_to_requested_group() -> None:
    config = robot_config()
    config["robot_cfg"]["kinematics"]["lock_joints"] = {"locked_joint": 0.75}
    backend = CuroboBackend(
        CuroboConfig(robot_config=config, device="cpu"),
        motion_bindings_loader=motion_bindings,
    )
    frame = FrameId.planning("robot", 1, "runtime")
    state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_b", "joint_a"),
        position=(0.1, 0.0),
    )
    result = _native_trajectory_result(
        joint_names=("locked_joint", "joint_a", "joint_b"),
        position=((0.75, 0.0, 0.1), (0.75, 0.2, 0.3)),
        velocity=((0.0, 0.0, 0.0), (0.0, 0.1, 0.2)),
    )

    motion = backend._motion_result(state, result, 0.01)

    assert motion.success
    assert motion.trajectory is not None
    assert motion.trajectory.joint_names == ("joint_b", "joint_a")
    assert motion.trajectory.position[0] == pytest.approx((0.1, 0.0))
    assert motion.trajectory.position[1] == pytest.approx((0.3, 0.2))
    assert motion.trajectory.velocity is not None
    assert motion.trajectory.velocity[0] == pytest.approx((0.0, 0.0))
    assert motion.trajectory.velocity[1] == pytest.approx((0.2, 0.1))


def test_motion_result_preserves_native_failure_evidence() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=motion_bindings,
    )
    state = JointState(
        robot_id="robot",
        frame_id=FrameId.planning("robot", 1, "runtime"),
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )
    result = SimpleNamespace(
        success=torch.tensor([[False, False]]),
        feasible=torch.tensor([[False, True]]),
        status="",
        attempts=torch.tensor([3]),
        position_error=torch.tensor([[0.012, 0.004]]),
        rotation_error=torch.tensor([[0.21, 0.03]]),
        debug_info={"solver": {"debug": []}},
        metrics=SimpleNamespace(
            costs_and_constraints=SimpleNamespace(
                constraints=SimpleNamespace(
                    names=["scene_collision", "joint_limits"],
                    values=[
                        torch.tensor([[[-0.02], [0.006]]]),
                        torch.tensor([[[-0.4], [-0.1]]]),
                    ],
                ),
                hybrid_costs_constraints=SimpleNamespace(names=[], values=[]),
            )
        ),
    )

    motion = backend._motion_result(state, result, 0.25)

    assert motion.status is PlanStatus.INFEASIBLE
    assert motion.position_error == pytest.approx(0.012)
    assert motion.rotation_error == pytest.approx(0.21)
    assert motion.diagnostics == {
        "backend_status": "",
        "attempts": 3,
        "debug_info": "{'solver': {'debug': []}}",
        "success": [[False, False]],
        "feasible": [[False, True]],
        "constraint_bounds": {
            "constraints.scene_collision": {
                "minimum": pytest.approx(-0.02),
                "maximum": pytest.approx(0.006),
            },
            "constraints.joint_limits": {
                "minimum": pytest.approx(-0.4),
                "maximum": pytest.approx(-0.1),
            },
        },
    }


@pytest.mark.parametrize(
    ("joint_names", "position", "velocity", "message"),
    (
        (
            ("locked_joint", "joint_a"),
            ((0.75, 0.0), (0.75, 0.2)),
            None,
            "omitted requested joints",
        ),
        (
            ("unknown_joint", "joint_a", "joint_b"),
            ((0.75, 0.0, 0.1), (0.75, 0.2, 0.3)),
            None,
            "uncontrolled joints outside the requested group",
        ),
        (
            ("locked_joint", "joint_a", "joint_b"),
            ((0.75, 0.0, 0.1), (0.76, 0.2, 0.3)),
            None,
            "moved uncontrolled joint",
        ),
        (
            ("locked_joint", "joint_a", "joint_b"),
            ((0.75, 0.0, 0.1), (math.nan, 0.2, 0.3)),
            None,
            "moved uncontrolled joint",
        ),
        (
            ("locked_joint", "joint_a", "joint_b"),
            ((0.75, 0.0, 0.1), (0.75, 0.2, 0.3)),
            ((0.0, 0.0, 0.0), (0.01, 0.1, 0.2)),
            "non-zero velocity",
        ),
        (
            ("locked_joint", "joint_a", "joint_b"),
            ((0.75, 0.0, 0.1), (0.75, 0.2, 0.3)),
            ((0.0, 0.0, 0.0), (math.nan, 0.1, 0.2)),
            "non-zero velocity",
        ),
        (
            ("locked_joint", "joint_a", "joint_a", "joint_b"),
            ((0.75, 0.0, 0.0, 0.1), (0.75, 0.2, 0.2, 0.3)),
            None,
            "duplicate or empty trajectory joint names",
        ),
    ),
)
def test_motion_result_rejects_unsafe_native_projection(
    joint_names: tuple[str, ...],
    position: tuple[tuple[float, ...], ...],
    velocity: tuple[tuple[float, ...], ...] | None,
    message: str,
) -> None:
    config = robot_config()
    config["robot_cfg"]["kinematics"]["lock_joints"] = {"locked_joint": 0.75}
    backend = CuroboBackend(
        CuroboConfig(robot_config=config, device="cpu"),
        motion_bindings_loader=motion_bindings,
    )
    state = JointState(
        robot_id="robot",
        frame_id=FrameId.planning("robot", 1, "runtime"),
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )

    with pytest.raises(RuntimeError, match=message):
        backend._motion_result(
            state,
            _native_trajectory_result(
                joint_names=joint_names,
                position=position,
                velocity=velocity,
            ),
            0.01,
        )


def test_collision_policy_clears_disabled_obstacle_from_native_cache() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=persistent_world_motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    frame = FrameId.world()
    state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )
    goal = Pose(frame, (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0))
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "box",
                Pose(frame, (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "box/collision/0",
                                Cuboid((0.2, 0.2, 0.2)),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )
    assert backend.update_collision_world(world) == Ok(None)

    blocked = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
    assert blocked.status is PlanStatus.INFEASIBLE

    allowed = backend.plan_to_pose(
        PosePlanRequest(
            state,
            (goal,),
            collision_policy=CollisionPolicy(frozenset({"box/collision/0"})),
        )
    )
    assert allowed.status is PlanStatus.SUCCESS

    restored = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
    assert restored.status is PlanStatus.INFEASIBLE


def test_robot_root_moves_goal_world_and_fk_across_curobo_origin() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    frame = FrameId.world()
    state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )
    root = RobotRootState(
        "robot",
        Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=1,
    )
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "box",
                Pose(frame, (11.0, 0.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("box/collision/0", Cuboid((0.2, 0.2, 0.2))),),
                    ),
                ),
            ),
        ),
    )
    assert backend.update_collision_world(world) == Ok(None)
    assert backend.update_robot_root(root) == Ok(None)

    result = backend.plan_to_pose(
        PosePlanRequest(
            state,
            (Pose(frame, (10.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),),
        )
    )
    assert result.success
    assert backend._motion.config.world["cuboid"]["box/collision/0"]["pose"][:3] == pytest.approx((1.0, 0.0, 0.2))

    moved_root = RobotRootState(
        "robot",
        Pose(frame, (11.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=2,
    )
    assert backend.update_robot_root(moved_root) == Ok(None)
    stale_root_result = backend.update_robot_root(root)
    assert isinstance(stale_root_result, Err)
    assert stale_root_result.error.code is RobotStateUpdateErrorCode.STALE_REVISION
    backend.plan_to_pose(
        PosePlanRequest(
            state,
            (Pose(frame, (11.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),),
        )
    )
    assert backend._motion.worlds[-1]["cuboid"]["box/collision/0"]["pose"][:3] == pytest.approx((0.0, 0.0, 0.2))

    fk_state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.2, 0.3),
    )
    fk = backend.solve_fk(FkRequest(fk_state, robot_root=moved_root))
    assert fk.end_effector_pose.position == pytest.approx((11.4, 0.1, 0.5))


def _arm_context(
    revision: int,
    *,
    root_x: float = 0.0,
    attached: bool = False,
) -> ArmPlanningContext:
    frame = FrameId.world()
    collision_object = CollisionObject(
        "box",
        Pose(frame, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "root",
                (
                    CollisionElement(
                        "box/collision/0",
                        Cuboid((0.2, 0.2, 0.2)),
                    ),
                ),
            ),
        ),
    )
    attachments = (
        (
            AttachedObject(
                object_id="box",
                robot_id="robot",
                robot_link="wrist",
                link_from_object=Transform(
                    (0.0, 0.0, 0.0),
                    (1.0, 0.0, 0.0, 0.0),
                ),
            ),
        )
        if attached
        else ()
    )
    return ArmPlanningContext(
        revision=revision,
        collision_world=CollisionWorld(frame, revision, (collision_object,)),
        robot_root=RobotRootState(
            "robot",
            Pose(frame, (root_x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            revision=revision,
        ),
        attachments=RobotAttachmentState(
            "robot",
            revision,
            attachments,
        ),
    )


def test_arm_context_update_is_atomic_and_rejects_unsupported_attachments() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    accepted = _arm_context(2)

    assert backend.apply_arm_planning_context(accepted) == Ok(None)
    assert backend.arm_planning_context == accepted
    assert backend.collision_world == accepted.collision_world
    assert backend.robot_root_state == accepted.robot_root
    assert backend.supports(Capability.WORLD_ATTACHMENT_CONTROL)

    stale = backend.apply_arm_planning_context(_arm_context(1))
    assert isinstance(stale, Err)
    assert stale.error.code is ArmContextErrorCode.STALE_REVISION

    conflict = backend.apply_arm_planning_context(_arm_context(2, root_x=1.0))
    assert isinstance(conflict, Err)
    assert conflict.error.code is ArmContextErrorCode.REVISION_CONFLICT

    unsupported = backend.apply_arm_planning_context(_arm_context(3, attached=True))
    assert isinstance(unsupported, Err)
    assert unsupported.error.code is ArmContextErrorCode.ATTACHMENT_SLOT_CAPACITY
    assert "positive" in unsupported.error.message

    assert backend.arm_planning_context == accepted
    assert backend.collision_world == accepted.collision_world
    assert backend.robot_root_state == accepted.robot_root


def test_alignment_capture_uses_attested_private_checker_readback(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    FakeV2MotionSolver.instances.clear()
    FakeV2MotionSolver.omit_last_obstacle = False
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_x", 0.0173e-6)
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_y", -0.67985e-6)
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_z", -1.004847e-6)
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=robot_config(),
            device="cpu",
            collision_cache={"obb": 1, "mesh": 4},
            world_filter_radius=200.0,
        ),
        motion_bindings_loader=v2_motion_bindings,
    )
    frame = FrameId.world()
    source = RobotAlignmentSource(
        "a" * 64,
        "b" * 64,
        "root",
        ("joint_a", "joint_b"),
        (),
    )
    state = JointState(
        "robot",
        frame,
        source.joint_ids,
        (0.0, 0.0),
    )
    request = FkRequest(state)
    identity = AlignmentIdentity(frame.value, source.model_sha256, source.joint_layout_sha256)

    def context(revision: int, radius: float) -> ArmPlanningContext:
        return ArmPlanningContext(
            revision,
            _single_native_mesh_world(revision, Sphere(radius), pose_x=130.06),
            RobotRootState.identity("robot", frame, revision=revision),
            RobotAttachmentState("robot", revision, ()),
        )

    def simulation() -> SimulationAlignmentFacts:
        return SimulationAlignmentFacts(
            identity,
            solver_joint_state_sha256(
                state.robot_id,
                state.joint_names,
                state.position,
            ),
            WorldPose((0.0, 0.0, 0.0)),
            (),
            (),
            ("mesh/collision/0",),
            (
                WorldMeshProjection(
                    "mesh/collision/0",
                    "c" * 64,
                    ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)),
                    ((0, 1, 2),),
                ),
            ),
        )

    monkeypatch.setattr(
        backend,
        "solve_fk",
        lambda _request: FkResult(
            Pose(frame, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            {},
        ),
    )
    monkeypatch.setattr(backend, "compute_collision_spheres", lambda _request: ())
    snapshots = []
    original_materialized_world = backend._materialized_world

    def materialized_world_spy(
        bindings,
        world,
        robot_root,
        policy,
        *,
        radius_filter_root=None,
        include_geometry_facts=False,
    ):
        snapshot = original_materialized_world(
            bindings,
            world,
            robot_root,
            policy,
            radius_filter_root=radius_filter_root,
            include_geometry_facts=include_geometry_facts,
        )
        snapshots.append(snapshot)
        return snapshot

    monkeypatch.setattr(backend, "_materialized_world", materialized_world_spy)

    first_context = context(1, 0.1)
    assert backend.apply_arm_planning_context(first_context) == Ok(None)
    first_facts = backend._capture_alignment_facts(request, simulation(), source)
    first_solver = backend._motion
    assert first_solver is not None
    assert len(snapshots) == 1
    assert first_solver.worlds[-1] is snapshots[-1].native_world
    assert first_facts.obstacle_meshes[0].mesh_sha256 == (snapshots[-1].geometries[0].mesh_sha256)
    assert first_facts.source == "curobo-loaded-collision-checker"
    assert first_facts.scale_baked is True
    pose_attestation = first_facts.loaded_pose_attestation
    assert pose_attestation is not None
    assert pose_attestation.obstacle_count == 1
    assert pose_attestation.position_float32_ulp_multiplier == 32
    assert pose_attestation.position_linf_error_max_m == pytest.approx(1.004847e-6)
    assert pose_attestation.position_axis_abs_max_m == pytest.approx((0.0173e-6, 0.67985e-6, 1.004847e-6))
    assert pose_attestation.worst_position_scale_m == pytest.approx(130.06)
    assert pose_attestation.worst_position_float32_ulp_m == pytest.approx(2.0**-16)
    assert pose_attestation.worst_position_limit_m == pytest.approx(32 * 2.0**-16)
    assert len(first_facts.obstacle_meshes[0].content_sha256) == 64
    assert first_facts.obstacle_meshes[0].vertices_world_m[0][0] == pytest.approx(
        snapshots[-1].geometries[0].vertices_geometry_m[0][0]
        + snapshots[-1].geometries[0].robot_root_from_geometry.position[0]
        + 0.0173e-6
    )
    assert first_solver.scene_collision_checker.get_obstacle_names() == ["mesh/collision/0"]

    with monkeypatch.context() as warm_check:
        def unexpected_surface_comparison(*args, **kwargs):
            pytest.fail("unchanged loaded geometry was normalized again")

        warm_check.setattr(
            "fastsim_plugin_mission.task.unisolver.backends.curobo.alignment."
            "oriented_triangle_surfaces_within_tolerance", unexpected_surface_comparison,
        )
        repeated_facts = backend._capture_alignment_facts(request, simulation(), source)
        assert repeated_facts.obstacle_meshes == first_facts.obstacle_meshes
        assert repeated_facts.loaded_pose_attestation == first_facts.loaded_pose_attestation

    second_context = context(2, 0.2)
    assert backend.apply_arm_planning_context(second_context) == Ok(None)
    second_facts = backend._capture_alignment_facts(request, simulation(), source)
    second_solver = backend._motion
    assert second_solver is first_solver
    assert not first_solver.destroy_called
    assert len(snapshots) == 3
    assert second_solver.worlds[-1] is snapshots[-1].native_world
    assert second_facts.obstacle_meshes[0].mesh_sha256 == (snapshots[-1].geometries[0].mesh_sha256)
    assert first_facts.obstacle_meshes[0].mesh_sha256 != (second_facts.obstacle_meshes[0].mesh_sha256)
    # The bound uses one vector-wide scale, so a near-zero Y axis inherits the
    # finite float32 round-trip envelope dictated by the large X coordinate.
    position_limit = 32 * 2.0**-16
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_x", 0.0)
    monkeypatch.setattr(
        FakeSceneChecker,
        "pose_offset_y",
        position_limit - 0.1e-6,
    )
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_z", 0.0)
    backend._capture_alignment_facts(request, simulation(), source)
    monkeypatch.setattr(
        FakeSceneChecker,
        "pose_offset_x",
        position_limit + 0.1e-6,
    )
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_y", 0.0)
    with pytest.raises(ConfigurationError, match="pose differs"):
        backend._capture_alignment_facts(request, simulation(), source)
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_x", math.inf)
    with pytest.raises(ConfigurationError, match="finite"):
        backend._capture_alignment_facts(request, simulation(), source)
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_x", 0.0173e-6)
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_y", -0.67985e-6)
    monkeypatch.setattr(FakeSceneChecker, "pose_offset_z", -1.004847e-6)
    monkeypatch.setattr(FakeSceneChecker, "vertex_offset_x", 0.01)
    with pytest.raises(ConfigurationError, match="oriented surface differs"):
        backend._capture_alignment_facts(request, simulation(), source)


@pytest.mark.parametrize("quaternion", [(1.0, 0.0, 0.0, 0.0), (1.0, 2.0, -3.0, 4.0), (0.0, 0.0, 0.0, 1.0)])
def test_loaded_vertex_projection_preserves_exact_transform_positions(quaternion):
    vertices = ((0.0, 0.0, 0.0), (1.0, -2.0, 3.0), (1e-12, -1e6, 1e-4))
    transform = Transform((10.0, -4.0, 0.3), quaternion)
    expected = tuple(transform.compose(Transform(vertex)).position for vertex in vertices)
    assert _loaded_world_vertices(vertices, transform) == expected
