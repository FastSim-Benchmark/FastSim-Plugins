from __future__ import annotations

import math
import os
from dataclasses import replace
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import torch
import trimesh

from fastsim_plugin_mission.task.unisolver.arm import (
    ArmMpcStartRequest,
    ArmPlanningContext,
    BatchIkRequest,
    IkRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentBatch,
    AlignmentIdentity,
    AlignmentSample,
    CollisionSphereTemplate,
    CuroboAlignmentFacts,
    ExpectedAttachedObject,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldPose,
    alignment_event_payload,
    evaluate_alignment,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import CuroboBindings
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import (
    ArmContextErrorCode,
    AttachedObject,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    Cuboid,
    Err,
    FrameId,
    JointState,
    Ok,
    Pose,
    RobotAttachmentState,
    RobotRootState,
    Transform,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.core.attachments import (
    attached_object_geometry_sha256,
)
from fastsim_plugin_mission.task.unisolver.core.errors import (
    ConfigurationError,
    UnsupportedCapabilityError,
)
from fastsim_plugin_mission.task.unisolver.core.math import multiply_quaternions

_G2_CONFIG_ROOT = Path(
    os.environ.get(
        "G2_TASK_READY_ROOT",
        "/home/ubuntu/benchmark/trunk/data/robots/G2",
    )
)
_DEMO_ROOT = Path(
    os.environ.get(
        "FASTSIM_DEMO_ROOT",
        "/home/ubuntu/Code/BenchMark/FastSim-Demo",
    )
)
_REAL_ATTACHMENT_ASSETS = (
    (
        "dish",
        _DEMO_ROOT
        / "assets/normalized/usd-physics-rigid-v2"
        / "fd8020fd9cc7359e5ec78a05d281a120352da0bddc06c628c4caebf264142bce"
        / "normalized.usdc",
        0.1,
    ),
    (
        "fork",
        _DEMO_ROOT
        / "assets/normalized/usd-physics-rigid-v2"
        / "e4b651ff1e8c9874448df3f2947fccf46b739f940fdb8c7476c351df3cebabcb"
        / "normalized.usdc",
        0.12,
    ),
)


class _WorldConfig:
    @classmethod
    def from_dict(cls, value):
        return value


class _DeviceConfig:
    def __init__(self, *, device):
        self.device = device


class _SphereFitType:
    FAST = object()
    BOUNDED = object()
    RIM = object()
    MORPHIT = object()
    SURFACE = object()


class _KinematicsParams:
    def __init__(self, capacity: int = 16) -> None:
        self.capacity = capacity
        self.link_spheres = torch.zeros((1, 2 + capacity, 4), dtype=torch.float32)
        self.link_spheres[0, :2, 3] = 0.03
        self.link_spheres[0, 2:, 3] = -100.0

    def get_sphere_index_from_link_name(self, link_name: str) -> torch.Tensor:
        assert link_name == "attached_object"
        return torch.arange(2, 2 + self.capacity, dtype=torch.int64)

    def get_number_of_spheres(self, link_name: str) -> int:
        self.get_link_spheres(link_name)
        return self.capacity

    def get_link_spheres(self, link_name: str) -> torch.Tensor:
        return self.link_spheres[0, self.get_sphere_index_from_link_name(link_name)]

    def reset_link_spheres(self, link_name: str) -> None:
        self.get_link_spheres(link_name)
        self.link_spheres[0, 2:, :] = 0.0
        self.link_spheres[0, 2:, 3] = -100.0


class _AttachmentManager:
    def __init__(self, params: _KinematicsParams) -> None:
        self.kinematics_params = params

    def update(
        self,
        sphere_tensor,
        _joint_states,
        *,
        link_name,
        world_objects_pose_offset,
    ) -> None:
        assert link_name == "attached_object"
        assert world_objects_pose_offset is None
        count = sphere_tensor.shape[0]
        self.kinematics_params.link_spheres[0, 2 : 2 + count, :] = sphere_tensor
        self.kinematics_params.link_spheres[0, 2 + count :, :] = 0.0
        self.kinematics_params.link_spheres[0, 2 + count :, 3] = -100.0

    def detach(self, *, link_name) -> None:
        self.kinematics_params.reset_link_spheres(link_name)


class _Kinematics:
    joint_names = ("joint_a",)

    def __init__(self, params: _KinematicsParams) -> None:
        self._params = params

    def get_link_poses(self, position, link_names):
        assert position.shape == (1, 1)
        assert link_names == ["wrist", "attached_object"]
        return SimpleNamespace(
            position=torch.tensor([[[0.5, 0.0, 0.0], [0.5, 0.0, 0.0]]]),
            quaternion=torch.tensor([[[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]]),
        )

    def compute_kinematics(self, _joint_state):
        spheres = self._params.link_spheres.clone()
        spheres[0, 2:, 0] += 0.5
        return SimpleNamespace(robot_spheres=spheres)


class _Solver:
    def __init__(self, capacity: int = 16) -> None:
        params = _KinematicsParams(capacity)
        self.attachment_manager = _AttachmentManager(params)
        self.kinematics = _Kinematics(params)
        self.reset_called = False
        self.destroy_called = False

    def compute_kinematics(self, state):
        return self.kinematics.compute_kinematics(state)

    def reset(self) -> None:
        self.reset_called = True

    def destroy(self) -> None:
        self.destroy_called = True


class _RebuildConfig:
    @classmethod
    def create(cls, **kwargs):
        return kwargs


class _RebuiltSolver(_Solver):
    def __init__(self, _config) -> None:
        super().__init__()

    def update_world(self, _world) -> None:
        return None


def _enable_motion_rebuild(backend: CuroboBackend) -> None:
    backend._motion_bindings = replace(
        _bindings(),
        motion_planner_cls=_RebuiltSolver,
        motion_planner_config_cls=_RebuildConfig,
    )


def _robot_config(*, slots: int, anchor: str = "wrist") -> dict[str, object]:
    return {
        "robot_cfg": {
            "kinematics": {
                "cspace": {"joint_names": ["joint_a"]},
                "collision_spheres": {
                    "base": [
                        {"center": [0.0, 0.0, 0.0], "radius": 0.03},
                        {"center": [0.1, 0.0, 0.0], "radius": 0.03},
                    ]
                },
                "extra_collision_spheres": {"attached_object": slots},
                "extra_links": {
                    "attached_object": {
                        "parent_link_name": anchor,
                        "link_name": "attached_object",
                        "fixed_transform": [0, 0, 0, 1, 0, 0, 0],
                        "joint_type": "FIXED",
                        "joint_name": "attachment_joint",
                    }
                },
                "lock_joints": {},
            }
        }
    }


def _context(
    revision: int,
    *,
    attached: bool,
) -> tuple[ArmPlanningContext, CollisionObject, AttachedObject | None]:
    frame = FrameId.world()
    payload = CollisionObject(
        "payload",
        Pose(frame, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "payload-root",
                (CollisionElement("payload/collision", Cuboid((0.1, 0.1, 0.1))),),
            ),
        ),
        revision,
    )
    obstacle = CollisionObject(
        "table",
        Pose(frame, (0.0, 1.0, 0.2), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "table-root",
                (CollisionElement("table/collision", Cuboid((1.0, 1.0, 0.1))),),
            ),
        ),
        revision,
    )
    attachment = (
        AttachedObject(
            "payload",
            "robot",
            "wrist",
            Transform((0.1, 0.0, 0.0)),
        )
        if attached
        else None
    )
    context = ArmPlanningContext(
        revision,
        CollisionWorld(frame, revision, (payload, obstacle)),
        RobotRootState.identity("robot", frame, revision=revision),
        RobotAttachmentState(
            "robot",
            revision,
            () if attachment is None else (attachment,),
        ),
    )
    return context, payload, attachment


def _fit_spheres(mesh, **kwargs):
    requested_budget = kwargs["num_spheres"]
    assert type(requested_budget) is int
    assert requested_budget > 0
    assert kwargs["compute_metrics"] is True
    assert kwargs["fit_type"] is _SphereFitType.FAST
    assert kwargs["max_bottom_protrusion_m"] == .002
    assert np.asarray(mesh.centroid) == pytest.approx((0.0, 0.0, 0.0))
    centers = torch.tensor(
        [
            [0.08 + 0.001 * np.random.random(), 0.0, 0.0],
            [0.12 + 0.001 * torch.rand(1).item(), 0.0, 0.0],
        ],
        dtype=torch.float32,
    )
    return SimpleNamespace(
        centers=centers,
        radii=torch.tensor([0.04, 0.04]),
        num_spheres=2,
        debug_info={
            "fallback_used": False,
            "used_convex_hull": True,
            "auto_n_spheres": False,
            "requested_n_spheres": requested_budget,
            "resolved_n_spheres": requested_budget,
            "fit_type": "fast",
        },
        metrics=SimpleNamespace(
            coverage=0.99,
            protrusion=0.1,
            protrusion_dist_mean=0.001,
            protrusion_dist_p95=0.002,
            surface_gap_mean=0.0005,
            surface_gap_p95=0.001,
            max_uncovered_gap=0.002,
            volume_ratio=1.1,
        ),
    )


def _fit_nine_spheres(mesh, **kwargs):
    result = _fit_spheres(mesh, **kwargs)
    result.centers = torch.tensor(
        [[0.01 * index, 0.0, 0.0] for index in range(9)],
        dtype=torch.float32,
    )
    result.radii = torch.full((9,), 0.01, dtype=torch.float32)
    result.num_spheres = 9
    return result



def _bindings(*, fit_spheres=_fit_spheres) -> CuroboBindings:
    return CuroboBindings(
        torch=torch,
        numpy=np,
        trimesh=trimesh,
        fit_spheres_to_mesh=fit_spheres,
        sphere_fit_type_cls=_SphereFitType,
        device_config_cls=_DeviceConfig,
        world_config_cls=_WorldConfig,
        collision_checker_mesh=None,
        pose_cls=object,
        joint_state_cls=object,
    )


def _compound_context():
    context, payload, attachment = _context(1, attached=True)
    second = replace(
        payload, object_id="second",
        links=(CollisionLink("second-root", (CollisionElement("second/collision", Cuboid((.1, .1, .1))),)),),
    )
    other = replace(attachment, object_id="second", link_from_object=Transform((.4, 0., 0.)))
    return replace(context,
                   collision_world=replace(context.collision_world, objects=(*context.collision_world.objects, second)),
                   attachments=RobotAttachmentState("robot", 1, (attachment, other)))


def test_same_anchor_compound_is_opt_in_and_attests_every_member_without_truncating():
    context = _compound_context()
    legacy = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=16), device="cpu"))
    assert isinstance(legacy.apply_arm_planning_context(context), Err)
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=16), device="cpu",
                                        compound_payloads=True, seed=17))
    assert backend.apply_arm_planning_context(context) == Ok(None)
    solver = _Solver()
    backend._motion = solver
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.,))
    native = SimpleNamespace(position=torch.zeros((1, 1)))
    assert backend._sync_motion_attachment(_bindings(), solver, state, native, context.robot_root) is None
    attestations = backend._payload_attestations
    assert [a.object_id for a in attestations] == ["payload", "second"]
    assert [a.actual_count for a in attestations] == [2, 2]
    assert sum(int(s[3] > 0) for s in solver.attachment_manager.kinematics_params.link_spheres[0]) == 6
    assert len({s.sphere_id for a in attestations for s in a.local_spheres}) == 4
    for a in attestations:
        assert len(a.world_spheres) == len(a.local_spheres) == a.actual_count
        assert all(world.center_world_m[0] == pytest.approx(local.center_link_m[0] + .5)
                   for local, world in zip(a.local_spheres, a.world_spheres, strict=True))
    facts = dict(
        identity=AlignmentIdentity("world", "a" * 64, "b" * 64),
        joint_state_sha256="c" * 64, solver_root_world_pose=WorldPose((0., 0., 0.)),
        link_world_poses=(), collision_spheres=(), obstacle_meshes=(),
        admitted_obstacle_ids=(), excluded_obstacle_ids=(), attached_payload_spheres=attestations,
    )
    with pytest.raises(ValueError, match="distinct collision links"):
        CuroboAlignmentFacts(**facts)
    proven = CuroboAlignmentFacts(**facts, compound_payloads=True)
    assert sum(member.actual_count for member in proven.payload_spheres) == 4
    for changed in (
        replace(attestations[1], anchor_link_id="another-anchor"),
    ):
        with pytest.raises(ValueError, match="same captured carrier"):
            CuroboAlignmentFacts(**{**facts, "attached_payload_spheres": (attestations[0], changed)},
                                compound_payloads=True)
    with pytest.raises(ValueError, match="FK does not close"):
        replace(attestations[1], anchor_world_pose=WorldPose((.1, 0., 0.)))
    with pytest.raises(ValueError, match="sphere IDs must be disjoint"):
        CuroboAlignmentFacts(**{**facts, "attached_payload_spheres": (
            attestations[0], replace(attestations[0], object_id="other"))}, compound_payloads=True)
    backend._detach_motion_attachment(solver)
    assert not backend._payload_fits and not backend._payload_attestations
    assert sum(int(s[3] > 0) for s in solver.attachment_manager.kinematics_params.link_spheres[0]) == 2


def test_compound_capacity_failure_never_silently_discards_member_geometry():
    context = _compound_context()
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=16), device="cpu",
                                        compound_payloads=True))
    assert backend.apply_arm_planning_context(context) == Ok(None)
    solver = _Solver()
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.,))
    with pytest.raises(ConfigurationError, match="all certified member spheres"):
        backend._sync_motion_attachment(_bindings(fit_spheres=_fit_nine_spheres), solver, state,
                                         SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root)
    assert not backend._payload_fits and not backend._payload_attestations
    assert sum(int(s[3] > 0) for s in solver.attachment_manager.kinematics_params.link_spheres[0]) == 2


@pytest.mark.parametrize("value", [1, None, "true"])
def test_compound_option_is_explicit_boolean(value):
    with pytest.raises(TypeError, match="compound_payloads"):
        CuroboConfig(robot_config={}, compound_payloads=value)


def _collision_mesh_artifact_from_normalized_usd(
    source: Path,
    scale: float,
    output_dir: Path,
) -> Path:
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(source))
    assert stage is not None
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath("/Asset/Collision"))
    vertices = np.asarray(mesh.GetPointsAttr().Get(), dtype=np.float64) * scale
    counts = tuple(int(value) for value in mesh.GetFaceVertexCountsAttr().Get())
    indices = tuple(int(value) for value in mesh.GetFaceVertexIndicesAttr().Get())
    triangles: list[tuple[int, int, int]] = []
    offset = 0
    for count in counts:
        polygon = indices[offset : offset + count]
        triangles.extend((polygon[0], polygon[index], polygon[index + 1]) for index in range(1, count - 1))
        offset += count
    assert offset == len(indices)
    collision_mesh = trimesh.Trimesh(
        vertices=vertices,
        faces=np.asarray(triangles, dtype=np.int64),
        process=False,
    )
    encoded = collision_mesh.export(file_type="obj")
    payload = encoded.encode("utf-8") if isinstance(encoded, str) else encoded
    target = output_dir / f"{sha256(payload).hexdigest()}.obj"
    target.write_bytes(payload)
    return target


@pytest.mark.parametrize("anchor", ("left_gripper_center", "right_gripper_center"))
def test_eight_slot_g2_shape_is_overlaid_with_public_sphere_budget(anchor: str) -> None:
    source = _robot_config(slots=8, anchor=anchor)
    backend = CuroboBackend(CuroboConfig(robot_config=source, device="cpu"))
    context, payload, _ = _context(1, attached=True)
    attachment = AttachedObject(
        "payload",
        "robot",
        anchor,
        Transform((0.1, 0.0, 0.0)),
    )
    context = replace(
        context,
        attachments=RobotAttachmentState("robot", 1, (attachment,)),
    )

    result = backend.apply_arm_planning_context(context)

    assert result == Ok(None)
    assert backend.arm_planning_context == context
    assert backend.robot_config["robot_cfg"]["kinematics"]["extra_collision_spheres"] == {"attached_object": 16}
    assert source["robot_cfg"]["kinematics"]["extra_collision_spheres"] == {"attached_object": 8}
    assert payload.object_id == "payload"


def test_public_fit_update_readback_fk_world_exclusion_and_detach_close() -> None:
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu", seed=17))
    context, payload, attachment = _context(1, attached=True)
    assert attachment is not None
    assert backend.apply_arm_planning_context(context) == Ok(None)
    bindings = _bindings()
    solver = _Solver()
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.0,))
    native_state = SimpleNamespace(position=torch.zeros((1, 1)))

    numpy_state = np.random.get_state()
    torch_state = torch.random.get_rng_state().clone()
    attestation = backend._sync_motion_attachment(
        bindings,
        solver,
        state,
        native_state,
        context.robot_root,
    )

    assert attestation is not None
    assert attestation.object_id == "payload"
    assert attestation.geometry_sha256 == attached_object_geometry_sha256(
        payload,
        attachment,
    )
    assert len(attestation.local_spheres) == 2
    assert len(attestation.world_spheres) == 2
    assert attestation.requested_mode == "explicit_budget"
    assert attestation.requested_budget == 16
    assert attestation.actual_count == 2
    assert attestation.configured_capacity == 16
    assert not attestation.fallback_used
    assert attestation.used_convex_hull
    assert attestation.fit_type == "fast"
    assert attestation.seed == 17
    assert all(
        world.center_world_m[0] == pytest.approx(local.center_link_m[0] + 0.5)
        for local, world in zip(
            attestation.local_spheres,
            attestation.world_spheres,
            strict=True,
        )
    )
    assert np.random.get_state()[1].tolist() == numpy_state[1].tolist()
    assert torch.equal(torch.random.get_rng_state(), torch_state)

    equal_but_distinct_world = replace(context.collision_world)
    assert equal_but_distinct_world is not context.collision_world
    materialized = backend._materialized_world(
        bindings,
        equal_but_distinct_world,
        context.robot_root,
        CollisionPolicy(),
    )
    assert materialized.obstacle_ids == ("table/collision",)
    assert "payload/collision" not in materialized.obstacle_ids

    backend._motion = solver
    updated_world = replace(context.collision_world, revision=2)
    assert backend.update_collision_world(updated_world) == Ok(None)
    assert backend.arm_planning_context is None
    assert torch.all(solver.attachment_manager.kinematics_params.link_spheres[0, 2:, 3] < 0)
    assert int(torch.count_nonzero(solver.attachment_manager.kinematics_params.link_spheres[0, :, 3] > 0)) == 2

    reattached, _, _ = _context(3, attached=True)
    assert backend.apply_arm_planning_context(reattached) == Ok(None)
    assert (
        backend._sync_motion_attachment(
            bindings,
            solver,
            state,
            native_state,
            reattached.robot_root,
        )
        is not None
    )
    assert backend.update_robot_root(RobotRootState.identity("robot", FrameId.world(), revision=4)) == Ok(None)
    assert backend.arm_planning_context is None
    assert torch.all(solver.attachment_manager.kinematics_params.link_spheres[0, 2:, 3] < 0)


@pytest.mark.parametrize("object_id", ["payload", "another-payload"])
def test_attachment_clip_plane_is_forwarded_only_for_the_named_object(object_id) -> None:
    plane = ((0.0, 0.0, 1.0), -0.07)
    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=8), device="cpu",
        attached_object_sphere_clip_planes={object_id: plane},
    ))
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    calls = []

    def fit(mesh, **kwargs):
        calls.append(kwargs)
        return _fit_spheres(mesh, **kwargs)

    result = backend._sync_motion_attachment(
        _bindings(fit_spheres=fit), _Solver(),
        JointState("robot", FrameId.world(), ("joint_a",), (0.0,)),
        SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root,
    )
    assert result is not None and result.actual_count == 2
    assert len(calls) == 1
    if object_id == "payload":
        assert calls[0]["clip_plane"] == plane
    else:
        assert "clip_plane" not in calls[0]


def test_legacy_fixed_radius_interface_is_rejected() -> None:
    with pytest.raises(TypeError, match="attached_object_sphere_radius"):
        CuroboConfig(robot_config=_robot_config(slots=8), attached_object_sphere_radius=.0005)


def test_identical_attachment_context_preserves_native_spheres_but_refreshes_readback(monkeypatch) -> None:
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    bindings, solver = _bindings(), _Solver()
    backend._motion = solver
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.0,))
    native = SimpleNamespace(position=torch.zeros((1, 1)))
    first = backend._sync_motion_attachment(bindings, solver, state, native, context.robot_root)
    assert first is not None

    def forbidden(*_args, **_kwargs):
        raise AssertionError("unchanged attachment must not detach, refit or upload again")

    monkeypatch.setattr(solver.attachment_manager, "detach", forbidden)
    monkeypatch.setattr(solver.attachment_manager, "update", forbidden)
    monkeypatch.setattr(backend, "_fit_attachment_spheres", forbidden)
    new, _, _ = _context(2, attached=True)
    assert backend.apply_arm_planning_context(new) == Ok(None)
    second = backend._sync_motion_attachment(bindings, solver, state, native, new.robot_root)
    assert second is not None and second is not first
    assert second.attachment_revision == 2
    assert second.world_spheres == first.world_spheres
    # A warm hit still reads native local spheres. Corruption must not be repaired silently.
    solver.attachment_manager.kinematics_params.link_spheres[0, 2, 0] += 1.0
    monkeypatch.undo()
    with pytest.raises(ConfigurationError):
        backend._sync_motion_attachment(bindings, solver, state, native, new.robot_root)
    backend.close()


@pytest.mark.skipif(
    not torch.cuda.is_available()
    or not (_G2_CONFIG_ROOT / "configs/solvers/curobo.yaml").is_file()
    or not all(source.is_file() for _, source, _ in _REAL_ATTACHMENT_ASSETS),
    reason="real G2 dish/fork attachment smoke requires CUDA and canonical assets",
)
@pytest.mark.parametrize(
    ("object_id", "source", "scale"),
    _REAL_ATTACHMENT_ASSETS,
    ids=tuple(item[0] for item in _REAL_ATTACHMENT_ASSETS),
)
def test_real_g2_public_budget_fit_update_fk_and_detach(
    object_id: str,
    source: Path,
    scale: float,
    tmp_path: Path,
) -> None:
    artifact = _collision_mesh_artifact_from_normalized_usd(
        source,
        scale,
        tmp_path,
    )
    frame = FrameId.world()
    payload = CollisionObject(
        object_id,
        Pose(frame, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                f"{object_id}-root",
                (
                    CollisionElement(
                        f"{object_id}/collision",
                        TriangleMesh(artifact),
                    ),
                ),
            ),
        ),
        1,
    )
    attachment = AttachedObject(
        object_id,
        "g2",
        "left_gripper_center",
        Transform(),
    )
    context = ArmPlanningContext(
        1,
        CollisionWorld(frame, 1, (payload,)),
        RobotRootState.identity("g2", frame, revision=1),
        RobotAttachmentState("g2", 1, (attachment,)),
    )
    from fastsim_plugin_mission.robot_configuration import compile_solver_assets

    compiled = compile_solver_assets({
        "robot": str(_G2_CONFIG_ROOT / "configs/robot.yaml"),
        "solver": str(_G2_CONFIG_ROOT / "configs/solvers/curobo.yaml"),
        "profile": f"{_G2_CONFIG_ROOT / 'configs/profiles.yaml'}#split_left",
    })
    backend = CuroboBackend(CuroboConfig(**{
        **compiled.config, "device": "cuda", "seed": 0, "warmup": False,
        "attached_object_sphere_budget": 16, "use_cuda_graph": False, "ik_num_seeds": 4,
    }))
    try:
        assert backend.apply_arm_planning_context(context) == Ok(None)
        cspace = backend.robot_config["robot_cfg"]["kinematics"]["cspace"]
        declared = dict(
            zip(
                cspace["joint_names"],
                cspace["default_joint_position"],
                strict=True,
            )
        )
        state = JointState(
            "g2",
            frame,
            backend.plannable_joint_names,
            tuple(float(declared[name]) for name in backend.plannable_joint_names),
        )
        bindings, solver = backend._ensure_motion(
            context.collision_world,
            context.robot_root,
            CollisionPolicy(),
        )
        native_state = backend._joint_state(
            state,
            bindings,
            expected_names=tuple(str(name) for name in solver.kinematics.joint_names),
        )
        native_spheres = solver.attachment_manager.kinematics_params.link_spheres.reshape(-1, 4)
        authored_spheres = native_spheres.clone()
        authored_count = int(torch.count_nonzero(authored_spheres[:, 3] > 0).item())
        assert authored_count > 0
        assert torch.all(solver.attachment_manager.kinematics_params.get_link_spheres("attached_object")[:, 3] < 0)
        attestation = backend._sync_motion_attachment(
            bindings,
            solver,
            state,
            native_state,
            context.robot_root,
        )

        assert attestation is not None
        assert attestation.requested_mode == "explicit_budget"
        assert attestation.requested_budget == 16
        assert 1 <= attestation.actual_count <= 16
        assert attestation.configured_capacity == 16
        assert len(attestation.local_spheres) == attestation.actual_count
        assert len(attestation.world_spheres) == attestation.actual_count
        assert int(torch.count_nonzero(native_spheres[:, 3] > 0).item()) == (authored_count + attestation.actual_count)

        fit = backend._attached_sphere_fit
        locks = dict(backend.locked_joint_positions)
        locks["idx71_gripper_r_inner_joint1"] = 0.0
        assert backend.apply_locked_joint_positions(tuple(sorted(locks.items())))
        assert backend._motion is solver
        assert backend._attached_sphere_fit is None
        assert backend._attachment_fit_cache is fit
        assert backend._attached_sphere_attestation is None
        updated_authored_spheres = native_spheres.clone()
        assert int(torch.count_nonzero(updated_authored_spheres[:, 3] > 0).item()) == authored_count
        assert backend.apply_arm_planning_context(context) == Ok(None)
        updated = backend._sync_motion_attachment(bindings, solver, state, native_state, context.robot_root)
        assert updated is not None and updated.actual_count == attestation.actual_count
        assert backend._attached_sphere_fit is fit
        assert int(torch.count_nonzero(native_spheres[:, 3] > 0).item()) == (authored_count + updated.actual_count)

        backend._detach_motion_attachment(solver)
        assert torch.equal(native_spheres, updated_authored_spheres)
        assert torch.all(solver.attachment_manager.kinematics_params.get_link_spheres("attached_object")[:, 3] < 0)
    finally:
        backend.close()


def test_explicit_budget_fit_over_current_capacity_fails_closed_with_actual_requirement() -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=_robot_config(slots=8),
            device="cpu",
            seed=17,
            attached_object_sphere_budget=8,
        )
    )
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    solver = _Solver(capacity=8)

    with pytest.raises(
        ConfigurationError,
        match=r"required=9, current=8",
    ):
        backend._sync_motion_attachment(
            _bindings(fit_spheres=_fit_nine_spheres),
            solver,
            JointState("robot", FrameId.world(), ("joint_a",), (0.0,)),
            SimpleNamespace(position=torch.zeros((1, 1))),
            context.robot_root,
        )

    assert torch.all(solver.attachment_manager.kinematics_params.link_spheres[0, 2:, 3] < 0)


def test_attachment_context_rejects_ik_batch_ik_and_mpc_without_native_sync() -> None:
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.0,))
    goal = Pose(FrameId.world(), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))

    for operation in (
        lambda: backend.solve_ik(IkRequest((goal,), state)),
        lambda: backend.solve_batch_ik(BatchIkRequest((goal,), state)),
        lambda: backend.start_arm_mpc(ArmMpcStartRequest((goal,), state)),
    ):
        with pytest.raises(
            UnsupportedCapabilityError,
            match="synchronized only through MotionPlanner",
        ):
            operation()


def test_pose_goal_duplicates_primary_pose_for_identity_attached_tool_frame() -> None:
    class NativePose:
        def __init__(self, *, position, quaternion) -> None:
            self.position = position
            self.quaternion = quaternion

    class GoalToolPose:
        @classmethod
        def from_poses(
            cls,
            poses,
            *,
            ordered_tool_frames,
            num_goalset,
        ):
            return poses, ordered_tool_frames, num_goalset

    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))
    bindings = replace(
        _bindings(),
        pose_cls=NativePose,
        goal_tool_pose_cls=GoalToolPose,
    )

    poses, ordered, count = backend._goal_tool_pose(
        (Pose(FrameId.world(), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
        bindings,
        RobotRootState.identity("robot", FrameId.world()),
        ("wrist", "attached_object"),
    )

    assert ordered == ["wrist", "attached_object"]
    assert count == 1
    assert set(poses) == {"wrist", "attached_object"}
    assert poses["wrist"] is poses["attached_object"]


def test_slender_payload_budget_fit_is_object_local_and_grasp_pose_invariant() -> None:
    frame = FrameId.world()
    payload = CollisionObject(
        "fork-like",
        Pose(frame, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "fork-root",
                (
                    CollisionElement(
                        "fork/collision",
                        Cuboid((0.02, 0.02, 0.2)),
                    ),
                ),
            ),
        ),
    )
    identity = AttachedObject(
        "fork-like",
        "robot",
        "wrist",
        Transform(),
    )
    rotated_transform = Transform(
        (0.1, -0.2, 0.3),
        (2.0**-0.5, 0.0, 0.0, 2.0**-0.5),
    )
    rotated = replace(identity, link_from_object=rotated_transform)
    fits = []
    for attachment in (identity, rotated):
        backend = CuroboBackend(
            CuroboConfig(
                robot_config=_robot_config(slots=8),
                device="cpu",
                seed=29,
            )
        )
        fits.append(
            backend._fit_attachment_spheres(
                _bindings(),
                payload,
                attachment,
                16,
            )
        )
    identity_fit, rotated_fit = fits

    assert identity_fit.actual_count == rotated_fit.actual_count
    assert identity_fit.fit_mesh_sha256 == rotated_fit.fit_mesh_sha256
    assert identity_fit.coverage == rotated_fit.coverage
    assert identity_fit.max_uncovered_gap_m == rotated_fit.max_uncovered_gap_m
    assert identity_fit.protrusion_p95_m == rotated_fit.protrusion_p95_m
    assert identity_fit.geometry_sha256 != rotated_fit.geometry_sha256
    for identity_sphere, rotated_sphere in zip(
        identity_fit.spheres_link,
        rotated_fit.spheres_link,
        strict=True,
    ):
        expected_center = rotated_transform.compose(Transform(identity_sphere[:3])).position
        assert rotated_sphere[:3] == pytest.approx(expected_center)
        assert rotated_sphere[3] == pytest.approx(identity_sphere[3])


def test_seeded_public_fit_is_repeatable_and_alignment_requires_mission_fact() -> None:
    context, payload, attachment = _context(1, attached=True)
    assert attachment is not None
    fits = []
    for _ in range(2):
        backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu", seed=23))
        fits.append(
            backend._fit_attachment_spheres(
                _bindings(),
                payload,
                attachment,
                16,
            )
        )
    assert fits[0].spheres_link == fits[1].spheres_link
    assert fits[0].sphere_set_sha256 == fits[1].sphere_set_sha256

    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu", seed=23))
    assert backend.apply_arm_planning_context(context) == Ok(None)
    attached = backend._sync_motion_attachment(
        _bindings(),
        _Solver(),
        JointState("robot", FrameId.world(), ("joint_a",), (0.0,)),
        SimpleNamespace(position=torch.zeros((1, 1))),
        context.robot_root,
    )
    assert attached is not None
    identity = AlignmentIdentity("world", "a" * 64, "b" * 64)
    expected = ExpectedAttachedObject(
        "payload",
        attached.geometry_sha256,
        1,
        "wrist",
        attached.anchor_world_pose,
        WorldPose((0.1, 0.0, 0.0)),
    )
    simulation = SimulationAlignmentFacts(
        identity,
        "c" * 64,
        WorldPose((0.0, 0.0, 0.0)),
        (LinkPoseFact("base", WorldPose((0.0, 0.0, 0.0))),),
        (CollisionSphereTemplate("base/0", "base", (0.0, 0.0, 0.0), 0.03),),
        (),
        (),
        (expected,),
    )
    curobo = CuroboAlignmentFacts(
        identity,
        "c" * 64,
        WorldPose((0.0, 0.0, 0.0)),
        (LinkPoseFact("base", WorldPose((0.0, 0.0, 0.0))),),
        (WorldCollisionSphere("base/0", "base", (0.0, 0.0, 0.0), 0.03),),
        (),
        (),
        (),
        attached_spheres=attached,
    )
    accepted = evaluate_alignment(AlignmentBatch((AlignmentSample("ok", simulation, curobo),)))
    missing = evaluate_alignment(
        AlignmentBatch(
            (
                AlignmentSample(
                    "missing",
                    replace(simulation, expected_attachments=()),
                    curobo,
                ),
            )
        )
    )
    shifted_anchor = replace(
        expected,
        anchor_world_pose=WorldPose(
            (
                expected.anchor_world_pose.position_m[0] + 0.003,
                expected.anchor_world_pose.position_m[1],
                expected.anchor_world_pose.position_m[2],
            ),
            expected.anchor_world_pose.quaternion_wxyz,
        ),
    )
    anchor_mismatch = evaluate_alignment(
        AlignmentBatch(
            (
                AlignmentSample(
                    "anchor-mismatch",
                    replace(
                        simulation,
                        expected_attachments=(shifted_anchor,),
                    ),
                    curobo,
                ),
            )
        )
    )

    assert accepted.accepted
    assert accepted.metrics.sphere_count == 3
    assert "wrist" not in {template.link_id for template in simulation.sphere_templates}
    fit_event = dict(alignment_event_payload(accepted).fields)["attached_sphere_fits"][0]
    assert fit_event["requested_mode"] == "explicit_budget"
    assert fit_event["requested_budget"] == 16
    assert fit_event["actual_count"] == 2
    assert fit_event["configured_capacity"] == 16
    assert fit_event["fallback_used"] is False
    assert fit_event["used_convex_hull"] is True
    assert fit_event["sphere_set_sha256"] == attached.sphere_set_sha256
    assert len(fit_event["sphere_sample"]) == 2
    with pytest.raises(ValueError, match="positive requested budget"):
        replace(attached, requested_budget=None)
    with pytest.raises(ValueError, match="cannot declare a requested budget"):
        replace(attached, requested_mode="auto")
    assert not missing.accepted
    assert {issue.code.value for issue in missing.issues} == {"attachment_facts_missing"}
    assert not anchor_mismatch.accepted
    assert {issue.code.value for issue in anchor_mismatch.issues} == {"attachment_anchor_pose_mismatch"}

    relative_pose = WorldPose((0.1, 0.0, 0.0), (1.0, 2.0, 3.0, 4.0))
    rotated_expected = replace(expected, link_from_object=relative_pose)
    for angle, sign, should_accept in (
        (0.0, 1.0, True), (0.0, -1.0, True), (5e-10, 1.0, True), (2e-9, 1.0, False)
    ):
        quaternion = relative_pose.quaternion_wxyz
        if angle:
            quaternion = multiply_quaternions(
                quaternion, (math.cos(angle / 2.0), 0.0, 0.0, math.sin(angle / 2.0))
            )
        rotated_actual = replace(
            attached,
            link_from_object=WorldPose(relative_pose.position_m, tuple(sign * value for value in quaternion)),
        )
        report = evaluate_alignment(
            AlignmentBatch((
                AlignmentSample(
                    "attachment-angular-identity",
                    replace(simulation, expected_attachments=(rotated_expected,)),
                    replace(curobo, attached_spheres=rotated_actual),
                ),
            ))
        )
        assert report.accepted is should_accept
        if not should_accept:
            assert {issue.code.value for issue in report.issues} == {"attachment_identity_mismatch"}
            assert report.issues[0].limit == 1.0e-9


def test_post_update_fk_failure_rolls_back_every_attached_sphere() -> None:
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    solver = _Solver()
    solver.kinematics.get_link_poses = lambda _position, _names: SimpleNamespace(
        position=torch.tensor([[[0.5, 0.0, 0.0], [0.51, 0.0, 0.0]]]),
        quaternion=torch.tensor([[[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]]),
    )

    with pytest.raises(ConfigurationError, match="does not close"):
        backend._sync_motion_attachment(
            _bindings(),
            solver,
            JointState("robot", FrameId.world(), ("joint_a",), (0.0,)),
            SimpleNamespace(position=torch.zeros((1, 1))),
            context.robot_root,
        )

    assert torch.all(solver.attachment_manager.kinematics_params.link_spheres[0, 2:, 3] < 0)
    assert int(torch.count_nonzero(solver.attachment_manager.kinematics_params.link_spheres[0, :, 3] > 0)) == 2


def test_failed_attachment_rollback_poisons_motion_solver_and_rebuild_keys() -> None:
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    solver = _Solver()
    backend._motion = solver
    backend._motion_world_key = ("stale-world",)
    backend._motion_collision_cache = {"mesh": 7}
    backend._motion_native_mesh_signatures = {"payload": "stale"}
    backend._motion_native_mesh_scene_sha256 = "f" * 64
    backend._motion_attachment_key = ("stale-attachment",)
    solver.kinematics.get_link_poses = lambda _position, _names: SimpleNamespace(
        position=torch.tensor([[[0.5, 0.0, 0.0], [0.51, 0.0, 0.0]]]),
        quaternion=torch.tensor([[[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]]),
    )

    def fail_detach(*, link_name: str) -> None:
        assert link_name == "attached_object"
        raise RuntimeError("native detach failed")

    solver.attachment_manager.detach = fail_detach

    with pytest.raises(ConfigurationError, match="does not close") as captured:
        backend._sync_motion_attachment(
            _bindings(),
            solver,
            JointState("robot", FrameId.world(), ("joint_a",), (0.0,)),
            SimpleNamespace(position=torch.zeros((1, 1))),
            context.robot_root,
        )

    assert any("attachment rollback also failed" in note for note in captured.value.__notes__)
    assert backend._motion is None
    assert backend._motion_world_key is None
    assert backend._motion_collision_cache is None
    assert backend._motion_native_mesh_signatures is None
    assert backend._motion_native_mesh_scene_sha256 is None
    assert backend._motion_attachment_key is None
    assert backend._attached_sphere_fit is None
    assert backend._attached_sphere_attestation is None
    assert solver.reset_called
    assert solver.destroy_called
    assert int(torch.count_nonzero(solver.attachment_manager.kinematics_params.link_spheres[0, :, 3] > 0)) > 2

    _enable_motion_rebuild(backend)

    _, rebuilt = backend._ensure_motion(
        context.collision_world,
        context.robot_root,
        CollisionPolicy(),
    )

    assert isinstance(rebuilt, _RebuiltSolver)
    assert rebuilt is backend._motion
    assert rebuilt is not solver


@pytest.mark.parametrize("failure_mode", ("detach", "readback"))
def test_apply_empty_context_detach_failure_poisons_and_rebuilds_motion(
    failure_mode: str,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))
    attached_context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(attached_context) == Ok(None)
    solver = _Solver()
    backend._motion = solver
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.0,))
    native_state = SimpleNamespace(position=torch.zeros((1, 1)))
    assert (
        backend._sync_motion_attachment(
            _bindings(),
            solver,
            state,
            native_state,
            attached_context.robot_root,
        )
        is not None
    )
    backend._motion_world_key = ("stale-world",)
    backend._motion_collision_cache = {"mesh": 7}
    backend._motion_native_mesh_signatures = {"payload": "stale"}
    backend._motion_native_mesh_scene_sha256 = "f" * 64

    if failure_mode == "detach":

        def fail_detach(*, link_name: str) -> None:
            assert link_name == "attached_object"
            raise RuntimeError("native detach failed")

        monkeypatch.setattr(solver.attachment_manager, "detach", fail_detach)
    else:
        monkeypatch.setattr(
            solver.attachment_manager.kinematics_params,
            "reset_link_spheres",
            lambda _link_name: None,
        )

    empty_context, _, _ = _context(2, attached=False)
    result = backend.apply_arm_planning_context(empty_context)

    assert isinstance(result, Err)
    assert result.error.code is ArmContextErrorCode.ATTACHMENT_GEOMETRY_INVALID
    assert "detach/readback failed" in result.error.message
    assert backend.arm_planning_context == attached_context
    assert backend._motion is None
    assert backend._motion_world_key is None
    assert backend._motion_collision_cache is None
    assert backend._motion_native_mesh_signatures is None
    assert backend._motion_native_mesh_scene_sha256 is None
    assert backend._motion_attachment_key is None
    assert backend._attached_sphere_fit is None
    assert backend._attached_sphere_attestation is None
    assert solver.reset_called
    assert solver.destroy_called
    assert int(torch.count_nonzero(solver.attachment_manager.kinematics_params.link_spheres[0, :, 3] > 0)) > 2

    _enable_motion_rebuild(backend)
    _, rebuilt = backend._ensure_motion(
        attached_context.collision_world,
        attached_context.robot_root,
        CollisionPolicy(),
    )

    assert isinstance(rebuilt, _RebuiltSolver)
    assert rebuilt is backend._motion
    assert rebuilt is not solver


def test_attachment_context_switch_detaches_before_direct_world_mutation() -> None:
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=8), device="cpu"))
    context_a, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context_a) == Ok(None)
    solver = _Solver()
    backend._motion = solver
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.0,))
    native_state = SimpleNamespace(position=torch.zeros((1, 1)))
    assert (
        backend._sync_motion_attachment(
            _bindings(),
            solver,
            state,
            native_state,
            context_a.robot_root,
        )
        is not None
    )

    context_b, _, attachment_b = _context(2, attached=True)
    assert attachment_b is not None
    context_b = replace(
        context_b,
        attachments=RobotAttachmentState(
            "robot",
            2,
            (replace(attachment_b, link_from_object=Transform((0.2, 0.0, 0.0))),),
        ),
    )
    assert backend.apply_arm_planning_context(context_b) == Ok(None)
    assert torch.all(solver.attachment_manager.kinematics_params.link_spheres[0, 2:, 3] < 0)
    assert backend._motion_attachment_key is None
    assert backend._attached_sphere_fit is None
    assert backend._attached_sphere_attestation is None

    updated_world = replace(context_b.collision_world, revision=3)
    assert backend.update_collision_world(updated_world) == Ok(None)
    assert backend.arm_planning_context is None
    assert (
        backend._sync_motion_attachment(
            _bindings(),
            solver,
            state,
            native_state,
            context_b.robot_root,
        )
        is None
    )
    assert torch.all(solver.attachment_manager.kinematics_params.link_spheres[0, 2:, 3] < 0)


@pytest.mark.parametrize("override", [{"fit_type": "morphit"}, {"fit_type": "surface"}, {"fallback_used": True}])
def test_attachment_rejects_legacy_algorithm_or_fallback(override) -> None:
    def bad_fit(mesh, **kwargs):
        result = _fit_spheres(mesh, **kwargs)
        result.debug_info.update(override)
        return result

    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=16), device="cpu"))
    _, payload, attachment = _context(1, attached=True)
    with pytest.raises(ConfigurationError, match="algorithm attestation"):
        backend._fit_attachment_spheres(_bindings(fit_spheres=bad_fit), payload, attachment, 16)


def test_attachment_rejects_spheres_crossing_bottom_bound() -> None:
    def bad_fit(mesh, **kwargs):
        result = _fit_spheres(mesh, **kwargs)
        result.centers[:, 2] = float(np.asarray(mesh.vertices)[:, 2].min()) - .01
        return result
    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=16), device="cpu"))
    _, payload, attachment = _context(1, attached=True)
    with pytest.raises(ConfigurationError, match="invalid centers or radii"):
        backend._fit_attachment_spheres(_bindings(fit_spheres=bad_fit), payload, attachment, 16)


@pytest.mark.parametrize('bound', [0.0, 0.001, 0.002, 0.002001, 0.0149, 0.015])
def test_attachment_bottom_budget_is_forwarded_and_checked(bound):
    def bounded_fit(mesh, **kwargs):
        assert kwargs['max_bottom_protrusion_m'] == bound
        result = _fit_spheres(mesh, **{**kwargs, 'max_bottom_protrusion_m': .002})
        result.centers[:, 2] = float(np.asarray(mesh.vertices)[:, 2].min()) + .04 - bound + 1e-5
        return result

    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=16), device='cpu',
        attached_object_max_bottom_protrusion_m=bound,
    ))
    _, payload, attachment = _context(1, attached=True)
    backend._fit_attachment_spheres(_bindings(fit_spheres=bounded_fit), payload, attachment, 16)


def test_zero_bottom_budget_rejects_formerly_admitted_extra_protrusion():
    def protruding_fit(mesh, **kwargs):
        result = _fit_spheres(mesh, **{**kwargs, 'max_bottom_protrusion_m': .002})
        result.centers[:, 2] = float(np.asarray(mesh.vertices)[:, 2].min()) + .04 - .001
        return result

    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=16), device='cpu',
        attached_object_max_bottom_protrusion_m=0.,
    ))
    _, payload, attachment = _context(1, attached=True)
    with pytest.raises(ConfigurationError, match='invalid centers or radii'):
        backend._fit_attachment_spheres(_bindings(fit_spheres=protruding_fit), payload, attachment, 16)


@pytest.mark.parametrize('bound', [-.001, .015001, float('inf'), float('nan'), True, False, '0'])
def test_attachment_bottom_budget_cannot_exceed_public_cap_or_be_non_numeric(bound):
    with pytest.raises(ValueError, match='attached_object_max_bottom_protrusion_m'):
        CuroboConfig(robot_config=_robot_config(slots=16), attached_object_max_bottom_protrusion_m=bound)


def test_native_bottom_budget_preserves_room_for_small_physical_support_contact():
    from dataclasses import replace

    sphere_fit = pytest.importorskip('curobo.sphere_fit')
    types = pytest.importorskip('curobo.types')
    bindings = replace(_bindings(), fit_spheres_to_mesh=sphere_fit.fit_spheres_to_mesh,
                       sphere_fit_type_cls=sphere_fit.SphereFitType, device_config_cls=types.DeviceCfg)
    _, payload, attachment = _context(1, attached=True)
    gaps = {}
    for bound in (.002, 0.):
        backend = CuroboBackend(CuroboConfig(
            robot_config=_robot_config(slots=32), device='cpu', seed=5,
            attached_object_sphere_budget=32, attached_object_max_bottom_protrusion_m=bound))
        fit = backend._fit_attachment_spheres(bindings, payload, attachment, 32)
        # The cube bottom physically overlaps the support by only 18 micrometres.
        # The same 2 mm + 10 micrometre admission threshold is used for both fits.
        gaps[bound] = min(s[2] - s[3] + .05 - .000018 for s in fit.spheres_link)
    assert gaps[.002] < -.002010
    assert gaps[0.] >= -.002010
    assert gaps[0.] == pytest.approx(-.000018, abs=1e-6)


def _bounded_fit_spheres(mesh, **kwargs):
    assert kwargs["fit_type"] is _SphereFitType.BOUNDED
    assert kwargs["max_protrusion_m"] == .002
    result = _fit_spheres(mesh, **{**kwargs, "fit_type": _SphereFitType.FAST})
    result.debug_info.update(
        fit_type="bounded", used_convex_hull=False,
        bounded={"full_volume_covered": True, "max_protrusion_m": .002,
                 "containment_margin_m": 1e-7,
                 "verified_max_protrusion_m": .00199},
    )
    return result


def test_bounded_attachment_forwards_public_bound_and_checks_certificate():
    _, payload, attachment = _context(1, attached=True)
    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=16), device="cpu",
        attached_object_sphere_fit_type="bounded", attached_object_max_protrusion_m=.002,
    ))
    result = backend._fit_attachment_spheres(_bindings(fit_spheres=_bounded_fit_spheres), payload, attachment, 16)
    assert result.fit_type == "bounded"
    assert result.actual_count == 2
    assert result.full_volume_covered
    assert .00199 <= result.verified_max_protrusion_m <= .002
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    state = JointState("robot", FrameId.world(), ("joint_a",), (0.0,))
    attestation = backend._sync_motion_attachment(
        _bindings(fit_spheres=_bounded_fit_spheres), _Solver(), state,
        SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root,
    )
    assert attestation is not None and attestation.full_volume_covered
    assert .00199 <= attestation.verified_max_protrusion_m <= .002
    with pytest.raises(ValueError, match="approximate"):
        replace(attestation, fit_type="fast")
    with pytest.raises(ValueError, match="certificate"):
        replace(attestation, full_volume_covered=False)


@pytest.mark.parametrize("change", [
    {"full_volume_covered": False}, {"full_volume_covered": 1},
    {"verified_max_protrusion_m": .00201}, {"verified_max_protrusion_m": float("nan")},
    {"verified_max_protrusion_m": True}, {"max_protrusion_m": .003},
    {"containment_margin_m": None}, {"containment_margin_m": True},
    {"containment_margin_m": 0.},
])
def test_bounded_attachment_rejects_invalid_certificate(change):
    def invalid(mesh, **kwargs):
        result = _bounded_fit_spheres(mesh, **kwargs)
        result.debug_info["bounded"].update(change)
        return result

    _, payload, attachment = _context(1, attached=True)
    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=16), device="cpu",
        attached_object_sphere_fit_type="bounded", attached_object_max_protrusion_m=.002,
    ))
    with pytest.raises(ConfigurationError, match="certificate"):
        backend._fit_attachment_spheres(_bindings(fit_spheres=invalid), payload, attachment, 16)


@pytest.mark.parametrize("kwargs", [
    {"attached_object_sphere_fit_type": "unknown"},
    {"attached_object_max_protrusion_m": .002},
    {"attached_object_sphere_fit_type": "bounded"},
    {"attached_object_sphere_fit_type": "bounded", "attached_object_max_protrusion_m": True},
    {"attached_object_sphere_fit_type": "bounded", "attached_object_max_protrusion_m": .002,
     "attached_object_max_bottom_protrusion_m": 0.},
])
def test_bounded_attachment_configuration_rejects_unsupported_requests(kwargs):
    with pytest.raises(ValueError):
        CuroboConfig(robot_config=_robot_config(slots=16), **kwargs)


def test_bounded_attachment_rejects_frame_rounding_that_loses_coverage():
    _, payload, attachment = _context(1, attached=True)
    attachment = replace(attachment, link_from_object=Transform((1000000.01, 0., 0.)))
    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=16), device="cpu",
        attached_object_sphere_fit_type="bounded", attached_object_max_protrusion_m=.002,
    ))
    with pytest.raises(ConfigurationError, match="centers or radii"):
        backend._fit_attachment_spheres(_bindings(fit_spheres=_bounded_fit_spheres), payload, attachment, 16)


def _rim_fit_spheres(mesh, **kwargs):
    assert kwargs["fit_type"] is _SphereFitType.RIM
    assert "max_protrusion_m" not in kwargs
    result = _fit_spheres(mesh, **{**kwargs, "fit_type": _SphereFitType.FAST})
    count = kwargs["num_spheres"]
    result.centers = torch.zeros((count, 3), dtype=torch.float32)
    result.radii = torch.full((count,), .04, dtype=torch.float32)
    result.num_spheres = count
    corners = [[-.01, -.01, 0.], [-.01, .01, 0.], [.01, -.01, .001], [.01, .01, .001]]
    result.debug_info.update(
        fit_type="rim", used_convex_hull=False,
        rim={
            "schema": "curobo-rim-fit/1", "frame": "mesh_local",
            "contour_kind": "outer_convex_projected_contour",
            "concavity_handling": "outer_convex_projection_bridges_concavities",
            "full_volume_covered": False, "whole_plate_volume_covered": False,
            "outer_contour_height_band_covered": True, "boundary_vertices_covered": True,
            "sphere_count": count, "uncovered_boundary_vertices": 0,
            "maximum_assigned_outer_contour_gap_m": 0., "maximum_boundary_vertex_gap_m": 0.,
            "containment_margin_m": .02, "minimum_boundary_vertex_margin_m": .02,
            "minimum_assigned_outer_contour_margin_m": .02,
            "section_corners_m": [corners for _ in range(count)], "boundary_vertices_m": corners,
        },
    )
    return result


def _rim_backend(**overrides):
    return CuroboBackend(CuroboConfig(**{
        "robot_config": _robot_config(slots=16), "device": "cpu",
        "attached_object_sphere_fit_overrides": {"payload": "rim"}, **overrides,
    }))


def test_exact_object_fit_override_preserves_default_for_unmatched_ids():
    _, payload, attachment = _context(1, attached=True)
    calls = []

    def fit(mesh, **kwargs):
        calls.append(kwargs["fit_type"])
        return (_rim_fit_spheres if kwargs["fit_type"] is _SphereFitType.RIM else _fit_spheres)(mesh, **kwargs)

    backend = _rim_backend()
    fitted = backend._fit_attachment_spheres(_bindings(fit_spheres=fit), payload, attachment, 16)
    assert fitted.fit_type == "rim"
    assert fitted.rim_witness_link is not None and fitted.rim_verified_margin_m > 0
    assert fitted.full_volume_covered is False
    other = replace(payload, object_id="payload-child")
    other_attachment = replace(attachment, object_id="payload-child")
    assert backend._fit_attachment_spheres(_bindings(fit_spheres=fit), other, other_attachment, 16).fit_type == "fast"
    assert calls == [_SphereFitType.RIM, _SphereFitType.FAST]


def test_rim_native_readback_attests_contour_without_claiming_volume():
    context, _, _ = _context(1, attached=True)
    backend = _rim_backend()
    assert backend.apply_arm_planning_context(context) == Ok(None)
    attestation = backend._sync_motion_attachment(
        _bindings(fit_spheres=_rim_fit_spheres), _Solver(),
        JointState("robot", FrameId.world(), ("joint_a",), (0.,)),
        SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root,
    )
    assert attestation.fit_type == "rim" and attestation.rim_contour_covered
    assert attestation.rim_verified_margin_m > 0
    assert not attestation.full_volume_covered
    assert attestation.verified_max_protrusion_m is None
    for change in ({"rim_contour_covered": False}, {"rim_verified_margin_m": 0.},
                   {"rim_verified_margin_m": True}, {"full_volume_covered": True}, {"fit_type": "fast"}):
        with pytest.raises(ValueError):
            replace(attestation, **change)


@pytest.mark.parametrize("change", [
    {"schema": "unknown"}, {"frame": "world"}, {"full_volume_covered": True},
    {"whole_plate_volume_covered": True}, {"outer_contour_height_band_covered": False},
    {"boundary_vertices_covered": 1}, {"sphere_count": 15}, {"sphere_count": True},
    {"uncovered_boundary_vertices": 1}, {"containment_margin_m": float("nan")},
    {"maximum_assigned_outer_contour_gap_m": .001}, {"maximum_boundary_vertex_gap_m": True},
    {"containment_margin_m": True}, {"containment_margin_m": 0.},
    {"minimum_boundary_vertex_margin_m": 0.}, {"section_corners_m": []},
    {"minimum_boundary_vertex_margin_m": .03}, {"minimum_assigned_outer_contour_margin_m": .03},
    {"section_corners_m": [[(0., 0., 0.)] * 4] * 16}, {"boundary_vertices_m": []},
    {"boundary_vertices_m": [(100., 0., 0.), (101., 0., 0.), (102., 0., 0.)]},
    {"boundary_vertices_m": [(True, 0., 0.), (0., 1., 0.), (1., 0., 0.)]},
    {"concavity_handling": "ignored"},
])
def test_rim_attachment_rejects_invalid_coverage_certificate(change):
    def invalid(mesh, **kwargs):
        result = _rim_fit_spheres(mesh, **kwargs)
        result.debug_info["rim"].update(change)
        return result

    _, payload, attachment = _context(1, attached=True)
    with pytest.raises(ConfigurationError, match="rim"):
        _rim_backend()._fit_attachment_spheres(_bindings(fit_spheres=invalid), payload, attachment, 16)


def test_rim_attachment_rejects_missing_public_enum_without_fallback():
    _, payload, attachment = _context(1, attached=True)
    bindings = replace(_bindings(fit_spheres=_rim_fit_spheres), sphere_fit_type_cls=SimpleNamespace(FAST=object()))
    with pytest.raises(ConfigurationError, match="'rim' is unavailable"):
        _rim_backend()._fit_attachment_spheres(bindings, payload, attachment, 16)


def test_attachment_fit_cache_isolated_by_effective_fit_policy():
    context, payload, attachment = _context(1, attached=True)
    backend = _rim_backend()
    fit = backend._fit_attachment_spheres(_bindings(fit_spheres=_rim_fit_spheres), payload, attachment, 16)
    backend._attachment_fit_cache = replace(fit, fit_policy_key=("fast", *fit.fit_policy_key[1:]))
    assert backend.apply_arm_planning_context(context) == Ok(None)
    calls = []

    def fit_again(mesh, **kwargs):
        calls.append(kwargs["fit_type"])
        return _rim_fit_spheres(mesh, **kwargs)

    backend._sync_motion_attachment(
        _bindings(fit_spheres=fit_again), _Solver(),
        JointState("robot", FrameId.world(), ("joint_a",), (0.,)),
        SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root,
    )
    assert calls == [_SphereFitType.RIM]


def test_rim_attachment_rejects_float32_frame_conversion_that_loses_coverage():
    _, payload, attachment = _context(1, attached=True)
    attachment = replace(attachment, link_from_object=Transform((1000000.03, 0., 0.)))
    with pytest.raises(ConfigurationError, match=r"rim.*coverage"):
        _rim_backend()._fit_attachment_spheres(_bindings(fit_spheres=_rim_fit_spheres), payload, attachment, 16)


def test_rim_attachment_rejects_fk_readback_that_loses_contour_coverage():
    context, _, _ = _context(1, attached=True)
    backend = _rim_backend()
    assert backend.apply_arm_planning_context(context) == Ok(None)
    solver = _Solver()
    original = solver.compute_kinematics

    def moved(state):
        result = original(state)
        result.robot_spheres[:, 2:, 0] += .05
        return result

    solver.compute_kinematics = moved
    with pytest.raises(ConfigurationError, match=r"rim.*coverage"):
        backend._sync_motion_attachment(
            _bindings(fit_spheres=_rim_fit_spheres), solver,
            JointState("robot", FrameId.world(), ("joint_a",), (0.,)),
            SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root,
        )


def test_public_rim_cpu_fit_passes_mission_frame_and_native_fk_attestation():
    sphere_fit = pytest.importorskip("curobo.sphere_fit")
    types = pytest.importorskip("curobo.types")
    bindings = replace(_bindings(), fit_spheres_to_mesh=sphere_fit.fit_spheres_to_mesh,
                       sphere_fit_type_cls=sphere_fit.SphereFitType, device_config_cls=types.DeviceCfg)
    context, payload, attachment = _context(1, attached=True)
    payload = replace(payload, links=(CollisionLink(
        "payload-root", (CollisionElement("payload/collision", Cuboid((.1, .1, .01))),),
    ),))
    context = replace(context, collision_world=replace(
        context.collision_world, objects=(payload, context.collision_world.objects[1]),
    ))
    backend = _rim_backend(attached_object_sphere_budget=50)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    attestation = backend._sync_motion_attachment(
        bindings, _Solver(50), JointState("robot", FrameId.world(), ("joint_a",), (0.,)),
        SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root,
    )
    assert attestation.actual_count == 50
    assert attestation.rim_contour_covered and attestation.rim_verified_margin_m > 0
    assert not attestation.full_volume_covered
    clipped = _rim_backend(attached_object_sphere_budget=50,
                           attached_object_sphere_clip_planes={"payload": ((0., 0., 1.), .003)})
    with pytest.raises(ValueError, match="RIM"):
        clipped._fit_attachment_spheres(bindings, payload, attachment, 50)


@pytest.mark.parametrize("object_id", ["payload", "another-payload"])
def test_object_fit_budget_is_forwarded_without_changing_native_capacity(object_id) -> None:
    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=8), device="cpu",
        attached_object_sphere_budget_overrides={object_id: 4},
    ))
    context, _, _ = _context(1, attached=True)
    assert backend.apply_arm_planning_context(context) == Ok(None)
    calls = []

    def fit(mesh, **kwargs):
        calls.append(kwargs)
        return _fit_spheres(mesh, **kwargs)

    backend._sync_motion_attachment(
        _bindings(fit_spheres=fit), _Solver(),
        JointState("robot", FrameId.world(), ("joint_a",), (0.0,)),
        SimpleNamespace(position=torch.zeros((1, 1))), context.robot_root,
    )
    assert len(calls) == 1
    assert calls[0]["num_spheres"] == (4 if object_id == "payload" else 16)
    assert backend.config.attached_object_sphere_budget == 16
