"""Strict FastSim planning-capture projection for CuRobo inputs.

This module deliberately stops at backend-neutral UniSolver values and the
simulator side of the alignment contract.  Radius filtering remains owned by
``CuroboWorldMaterializer``; no spatial selection is repeated here.
"""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
import os
import struct
import tempfile
from collections import OrderedDict
from collections.abc import Callable
from dataclasses import dataclass, replace
from pathlib import Path
from threading import RLock
from typing import Protocol, TypeVar, cast, runtime_checkable

from fastsim_plugin_mission._geometry_cache import (
    _capture_cache_scope,
    _Mesh,
    _resource_mesh_key,
    _ResourceMeshCache,
    _ResourceMeshKey,
)
from fastsim_plugin_mission._thread_runner import run_one_shot_thread
from fastsim_plugin_mission.curobo_fastsim import (
    GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES,
    CollisionFilterMetadata,
    FastSimPose,
    GeometryAttachmentRecord,
    GeometryAxis,
    GeometryAxisConvention,
    GeometryCatalogEntry,
    GeometryContentProfile,
    GeometryDType,
    GeometryPurpose,
    GeometryRepresentation,
    GeometryResourceLeaseDescriptor,
    GeometryResourceReadRequest,
    GeometryResourceReadResult,
    InlineBox,
    InlineCapsule,
    InlineCompound,
    InlineCylinder,
    InlineHalfspace,
    InlinePrimitive,
    InlineSphere,
    MeshResourceSchema,
    PlanningCaptureView,
    PlanningGeometryResourceRef,
    ResolvedGeometryResourceBatch,
    SceneGeometryError,
    SignedGeometryAxis,
    validate_geometry_projection,
)
from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.task.unisolver.arm.model import (
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentIdentity,
    CollisionSphereTemplate,
    ExpectedAttachedObject,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldMeshProjection,
    WorldPose,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    _mesh_file_identity,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.world import (
    _primitive_mesh as _materialized_primitive_mesh,
)
from fastsim_plugin_mission.task.unisolver.core.attachments import (
    AttachedObject,
    RobotAttachmentState,
    attached_object_geometry_sha256,
)
from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    CollisionElement,
    CollisionFilter,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
)
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.geometry import (
    Capsule,
    Cuboid,
    Cylinder,
    Sphere,
    TriangleMesh,
)
from fastsim_plugin_mission.task.unisolver.core.models import Pose, RobotRootState, Transform

Vector3 = tuple[float, float, float]
Triangle = tuple[int, int, int]
_BlockingResultT = TypeVar("_BlockingResultT")

_MAX_GEOMETRIES = 100_000
_MAX_VERTICES = 250_000
_MAX_TRIANGLES = 500_000
_GEOMETRY_PROJECTION_CACHE_BYTES = 1024 * 1024 * 1024
_RESOURCE_MESH_CACHE_ENTRIES = 4096


class CuroboCaptureError(ValueError):
    """A fail-closed planning-capture conversion failure."""


async def _run_blocking(
    label: str,
    function: Callable[..., _BlockingResultT],
    *args: object,
) -> _BlockingResultT:
    """Run bounded blocking capture work without starving or leaking its worker."""

    worker = asyncio.create_task(
        run_one_shot_thread(f"fastsim-curobo-capture-{label}", function, *args),
        name=f"fastsim-curobo-capture:{label}",
    )
    try:
        return await asyncio.shield(worker)
    except asyncio.CancelledError as cancellation:
        repeated_cancellations = 0
        while True:
            try:
                await asyncio.shield(worker)
            except asyncio.CancelledError as repeated:
                if worker.cancelled():
                    cancellation.add_note(f"cuRobo capture worker {label!r} was cancelled before its thread drained")
                    break
                repeated_cancellations += 1
                cancellation.add_note(
                    f"additional cancellation while draining cuRobo capture worker {label!r}: {type(repeated).__name__}"
                )
                continue
            except BaseException as drain_error:
                cancellation.add_note(
                    f"cuRobo capture worker {label!r} failed while draining: "
                    f"{type(drain_error).__name__}: {drain_error}"
                )
                break
            else:
                break
        if repeated_cancellations:
            cancellation.add_note(
                f"cuRobo capture worker {label!r} drained after "
                f"{repeated_cancellations} additional cancellation request(s)"
            )
        raise cancellation


@runtime_checkable
class GeometryBatchResolver(Protocol):
    async def resolve_many(
        self,
        refs: tuple[PlanningGeometryResourceRef, ...] | None = None,
        *,
        timeout: float | None = None,
    ) -> ResolvedGeometryResourceBatch: ...


@runtime_checkable
class MeshArtifactStore(Protocol):
    """Materialize one verified canonical mesh for path-based backends."""

    def materialize_obj(
        self,
        mesh_sha256: str,
        vertices_m: tuple[Vector3, ...],
        triangles: tuple[Triangle, ...],
    ) -> str: ...


class DirectoryMeshArtifactStore:
    """Atomic, content-checked OBJ cache rooted in a caller-owned directory."""

    __slots__ = ("_directory",)

    def __init__(self, directory: str | Path) -> None:
        path = Path(directory)
        path.mkdir(parents=True, exist_ok=True)
        if not path.is_dir():
            raise CuroboCaptureError("mesh artifact directory is not a directory")
        self._directory = path.resolve()

    def materialize_obj(
        self,
        mesh_sha256: str,
        vertices_m: tuple[Vector3, ...],
        triangles: tuple[Triangle, ...],
    ) -> str:
        if len(mesh_sha256) != 64 or any(character not in "0123456789abcdef" for character in mesh_sha256):
            raise CuroboCaptureError("mesh artifact requires a lowercase SHA-256 digest")
        payload = _obj_payload(vertices_m, triangles)
        target = self._directory / f"{mesh_sha256}.obj"
        if target.exists():
            try:
                if target.read_bytes() == payload:
                    return str(target)
            except OSError as error:
                raise CuroboCaptureError("existing mesh artifact cannot be verified") from error
            raise CuroboCaptureError("existing mesh artifact conflicts with verified mesh content")
        descriptor, temporary_name = tempfile.mkstemp(
            prefix=f".{mesh_sha256}.",
            suffix=".tmp",
            dir=self._directory,
        )
        temporary = Path(temporary_name)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, target)
        except Exception:
            temporary.unlink(missing_ok=True)
            raise
        return str(target)


@dataclass(frozen=True, slots=True)
class RobotAlignmentSource:
    """Digest-pinned solver-model facts not owned by FastSim."""

    model_sha256: str
    joint_layout_sha256: str
    root_link: str
    joint_ids: tuple[str, ...]
    sphere_templates: tuple[CollisionSphereTemplate, ...]
    attachment_link: str | None = None
    reference_links: tuple[ArmSolverReferenceLink, ...] = ()
    attachment_links: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        for name in ("model_sha256", "joint_layout_sha256"):
            value = getattr(self, name)
            if len(value) != 64 or any(character not in "0123456789abcdef" for character in value):
                raise CuroboCaptureError(f"{name} must be a lowercase SHA-256 digest")
        if type(self.root_link) is not str or not self.root_link:
            raise CuroboCaptureError("root_link must be non-empty exact text")
        joint_ids = tuple(self.joint_ids)
        if not joint_ids or any(type(item) is not str or not item for item in joint_ids):
            raise CuroboCaptureError("joint_ids must be a non-empty exact string tuple")
        if len(set(joint_ids)) != len(joint_ids):
            raise CuroboCaptureError("joint_ids must be unique and preserve solver order")
        object.__setattr__(self, "joint_ids", joint_ids)
        values = tuple(self.sphere_templates)
        if any(not isinstance(item, CollisionSphereTemplate) for item in values):
            raise TypeError("sphere_templates must contain CollisionSphereTemplate values")
        if len({item.sphere_id for item in values}) != len(values):
            raise CuroboCaptureError("sphere template IDs must be unique")
        object.__setattr__(self, "sphere_templates", values)
        if self.attachment_link is not None and (
            type(self.attachment_link) is not str or not self.attachment_link
        ):
            raise CuroboCaptureError("attachment_link must be non-empty exact text or None")
        if type(self.reference_links) is not tuple or any(
            type(item) is not ArmSolverReferenceLink for item in self.reference_links
        ):
            raise CuroboCaptureError(
                "reference_links must be an exact ArmSolverReferenceLink tuple"
            )
        if (len(set(self.attachment_links)) != len(self.attachment_links)
                or any(type(link) is not str or not link for link in self.attachment_links)):
            raise CuroboCaptureError("attachment_links must contain unique non-empty link names")
        names = tuple(item.link_id for item in self.reference_links)
        if len(names) != len(set(names)):
            raise CuroboCaptureError("reference link names must be unique")


@dataclass(frozen=True, slots=True)
class CuroboAttachmentSelection:
    """One explicitly requested payload; its anchor is solver-owned."""

    object_entity_id: str
    robot_link: str | None = None

    def __post_init__(self) -> None:
        if type(self.object_entity_id) is not str or not self.object_entity_id:
            raise CuroboCaptureError("attachment object_entity_id must be non-empty exact text")
        if self.robot_link is not None and (type(self.robot_link) is not str or not self.robot_link):
            raise CuroboCaptureError("attachment robot_link must be non-empty exact text")


@dataclass(frozen=True, slots=True)
class CapturedGeometryEvidence:
    geometry_id: str
    entity_id: str
    provenance_sha256: str
    source_mesh_sha256: str | None
    scale_xyz: Vector3
    world_pose: WorldPose


@dataclass(frozen=True, slots=True)
class CuroboCaptureProjection:
    collision_world: CollisionWorld
    robot_root: RobotRootState
    native_filter_root: RobotRootState
    attachments: RobotAttachmentState
    simulator_alignment: SimulationAlignmentFacts
    geometry_evidence: tuple[CapturedGeometryEvidence, ...]
    excluded_payload_entity_ids: tuple[str, ...]
    world_filter_link: str | None = None
    world_filter_root: RobotRootState | None = None

    # Raw simulator observations remain in simulator_alignment after rebasing.
    projected_alignment: SimulationAlignmentFacts | None = None

    @property
    def planning_alignment(self) -> SimulationAlignmentFacts:
        """The explicitly derived comparison view, or unchanged physical facts."""
        return self.simulator_alignment if self.projected_alignment is None else self.projected_alignment

    def __post_init__(self) -> None:
        if type(self.native_filter_root) is not RobotRootState:
            raise TypeError("native_filter_root must be an exact RobotRootState")
        if self.native_filter_root.frame_id != self.robot_root.frame_id:
            raise ValueError("native filter root and solver root must share one frame")
        if self.native_filter_root.robot_id != self.robot_root.robot_id:
            raise ValueError("native filter root and solver root must belong to one robot")
        if self.world_filter_link is not None:
            if type(self.world_filter_link) is not str:
                raise TypeError("world_filter_link must be an exact string or None")
            if not self.world_filter_link or self.world_filter_link != self.world_filter_link.strip():
                raise ValueError("world_filter_link must be a non-empty exact link name")
        if self.world_filter_root is not None and type(self.world_filter_root) is not RobotRootState:
            raise TypeError("world_filter_root must be an exact RobotRootState or None")
        if (self.world_filter_link is None) != (self.world_filter_root is None):
            raise ValueError("world_filter_link and world_filter_root must be provided together")
        if self.world_filter_root is not None:
            if self.world_filter_root.frame_id != self.robot_root.frame_id:
                raise ValueError("world filter root and solver root must share one frame")
            if self.world_filter_root.robot_id != self.robot_root.robot_id:
                raise ValueError("world filter root and solver root must belong to one robot")


def alignment_source_from_model_descriptor(
    descriptor: ArmSolverModelDescriptor,
    sphere_templates: tuple[CollisionSphereTemplate, ...],
    *,
    attachment_link: str | None = None,
    attachment_links: tuple[str, ...] = (),
) -> RobotAlignmentSource:
    """Bind backend-authored sphere templates to its public model descriptor.

    ``ArmSolverModelDescriptor`` intentionally does not expose collision
    geometry, so callers must obtain ``sphere_templates`` from the same loaded
    backend model.  This function never derives spheres from simulator meshes.
    """

    if type(descriptor) is not ArmSolverModelDescriptor:
        raise TypeError("descriptor must be an exact ArmSolverModelDescriptor")
    layout_payload = {
        "joint_ids": descriptor.joint_names,
        "schema": "fastsim-plugin-mission.curobo-joint-layout/1",
    }
    layout_sha256 = hashlib.sha256(
        json.dumps(
            layout_payload,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        ).encode()
    ).hexdigest()
    return RobotAlignmentSource(
        descriptor.model_sha256,
        layout_sha256,
        descriptor.root_link,
        descriptor.joint_names,
        sphere_templates,
        attachment_link,
        descriptor.reference_links,
        attachment_links,
    )


@dataclass(frozen=True, slots=True)
class _EffectiveEntry:
    entry: GeometryCatalogEntry
    scale_xyz: Vector3
    world_pose: FastSimPose




_Shapes = tuple[tuple[str, Cuboid | Sphere | Cylinder | Capsule | TriangleMesh, Transform], ...]


@dataclass(frozen=True, slots=True)
class _GeometryProjectionEntry:
    entry: GeometryCatalogEntry
    scale: Vector3
    resource: _Mesh | None
    store: MeshArtifactStore
    shapes: _Shapes
    local_mesh: _Mesh
    mesh_digest: str
    file_identity: tuple[int | bytes, ...] | None
    world_pose: FastSimPose | None = None
    projections: tuple[WorldMeshProjection, ...] = ()


class _GeometryProjectionCache:
    """Bounded derived geometry, keyed by fresh content and exact world pose.

    This cache holds no capture, authority lease, robot state or loaded-checker
    attestation. Resource descriptors must already have passed admission.
    """

    def __init__(
        self, *, max_bytes: int = _GEOMETRY_PROJECTION_CACHE_BYTES, max_entries: int = _RESOURCE_MESH_CACHE_ENTRIES,
    ) -> None:
        if type(max_bytes) is not int or max_bytes <= 0 or type(max_entries) is not int or max_entries <= 0:
            raise ValueError("projection cache limits must be positive exact integers")
        self._max_bytes = max_bytes
        self._max_entries = max_entries
        self._entries: OrderedDict[tuple[object, ...], tuple[_GeometryProjectionEntry, int]] = OrderedDict()
        self._retained_bytes = 0
        self._lock = RLock()

    def get(
        self, key: tuple[object, ...], item: _EffectiveEntry, resource: _Mesh | None, store: MeshArtifactStore,
    ) -> _GeometryProjectionEntry | None:
        with self._lock:
            found = self._entries.get(key)
            if found is None:
                return None
            value = found[0]
            if value.entry != item.entry or value.scale != item.scale_xyz or value.resource is not resource:
                return None
            if value.store is not store:
                return None
            for _, shape, _ in value.shapes:
                if isinstance(shape, TriangleMesh) and (
                    value.file_identity is None or _mesh_file_identity(shape.file_path) != value.file_identity
                ):
                    return None
            self._entries.move_to_end(key)
            return value

    def put(self, key: tuple[object, ...], value: _GeometryProjectionEntry) -> None:
        meshes = (value.local_mesh,) if value.resource is None else (value.local_mesh, value.resource)
        # Deliberately overcount shared tuples, so retained derived geometry is bounded.
        size = 2048 + 256 * (
            sum(len(mesh.vertices) + len(mesh.triangles) for mesh in meshes)
            + sum(len(mesh.vertices_world_m) + len(mesh.triangles) for mesh in value.projections)
        )
        with self._lock:
            previous = self._entries.pop(key, None)
            if previous is not None:
                self._retained_bytes -= previous[1]
            if size > self._max_bytes:
                return
            while self._entries and (
                len(self._entries) >= self._max_entries or self._retained_bytes + size > self._max_bytes
            ):
                _, (_, removed) = self._entries.popitem(last=False)
                self._retained_bytes -= removed
            self._entries[key] = (value, size)
            self._retained_bytes += size

    def clear(self) -> None:
        with self._lock:
            self._entries.clear()
            self._retained_bytes = 0



def _fail(message: str) -> CuroboCaptureError:
    return CuroboCaptureError(message)


def _core_transform(pose: FastSimPose) -> Transform:
    x, y, z, w = pose.quat_xyzw
    return Transform(pose.xyz_m, (w, x, y, z))


def _core_pose(frame_id: FrameId, pose: FastSimPose) -> Pose:
    transform = _core_transform(pose)
    return Pose(frame_id, transform.position, transform.quaternion)


def _world_pose(pose: FastSimPose) -> WorldPose:
    transform = _core_transform(pose)
    return WorldPose(transform.position, transform.quaternion)


def _compose_fastsim(parent: FastSimPose, child: FastSimPose) -> FastSimPose:
    value = _core_transform(parent).compose(_core_transform(child))
    w, x, y, z = value.quaternion
    return FastSimPose(parent.frame_id, value.position, (x, y, z, w))


def _validate_capture(planning: PlanningCaptureView) -> tuple[tuple[GeometryCatalogEntry, ...], dict[str, FastSimPose]]:
    catalog = planning.geometry_catalog
    transforms = planning.geometry_transforms
    if planning.profile != "collision-aware" or catalog is None or transforms is None:
        raise _fail("CuRobo capture requires a collision-aware PlanningCaptureView")
    if type(planning) is PlanningCaptureView:
        try:
            validate_geometry_projection(
                planning.scene_catalog,
                planning.scene_state,
                planning.frame_catalog,
                catalog,
                transforms,
                frame_transforms=planning.frame_transforms,
            )
        except (SceneGeometryError, TypeError, ValueError) as error:
            raise _fail(f"planning geometry projection is incoherent: {error}") from error
    entries = catalog.entries
    if (
        type(entries) is not tuple
        or len(entries) > _MAX_GEOMETRIES
        or any(type(entry) is not GeometryCatalogEntry for entry in entries)
    ):
        raise _fail("planning geometry catalog is not a bounded exact entry tuple")
    geometry_ids = tuple(entry.geometry_id for entry in entries)
    transform_ids = tuple(item.geometry_id for item in transforms.transforms)
    if geometry_ids != transform_ids or len(set(geometry_ids)) != len(geometry_ids):
        raise _fail("geometry transforms must exactly close the catalog in canonical order")
    if (
        transforms.catalog_revision != catalog.catalog_revision
        or transforms.geometry_revision != catalog.geometry_revision
        or transforms.catalog_content_sha256 != catalog.content_sha256
        or transforms.world_revision < catalog.world_revision
    ):
        raise _fail("geometry catalog and transforms do not share one captured revision")
    return entries, {item.geometry_id: item.world_pose for item in transforms.transforms}


def _effective_entries(
    planning: PlanningCaptureView,
    entries: tuple[GeometryCatalogEntry, ...],
    world_poses: dict[str, FastSimPose],
    entity_scales: NavigationEntityScales,
) -> tuple[_EffectiveEntry, ...]:
    """Pass through effective physical geometry from the validated capture.

    The public planning catalog owns effective collider scale/local pose and
    the transform batch owns effective world pose.  ``entity_scales`` remains
    accepted for internal caller compatibility; reapplying the locked Scenario
    scale here would corrupt the provider's already-effective geometry.
    """

    del planning, entity_scales
    return tuple(_EffectiveEntry(entry, entry.scale_xyz, world_poses[entry.geometry_id]) for entry in entries)


def _moving_entities(
    planning: PlanningCaptureView,
    robot_entity_id: str,
    collision_entries: tuple[_EffectiveEntry, ...],
) -> tuple[tuple[str, ...], dict[str, str]]:
    transforms = planning.geometry_transforms
    assert transforms is not None
    collision_ids: dict[str, set[str]] = {}
    for item in collision_entries:
        collision_ids.setdefault(item.entry.entity_id, set()).add(item.entry.geometry_id)
    if robot_entity_id not in collision_ids:
        raise _fail("planning capture has no collision geometry for the target robot")
    records_by_child: dict[str, list[GeometryAttachmentRecord]] = {}
    for record in transforms.attachments:
        if record.child_entity_id == robot_entity_id:
            raise _fail("the target robot cannot be an attached payload")
        records_by_child.setdefault(record.child_entity_id, []).append(record)
    moving = {robot_entity_id}
    anchor_by_entity: dict[str, str] = {}
    changed = True
    while changed:
        changed = False
        for child_id in sorted(records_by_child):
            if child_id in moving:
                continue
            records = records_by_child[child_id]
            parent_ids = {record.parent_entity_id for record in records}
            if len(parent_ids) != 1:
                raise _fail(f"attached entity {child_id!r} has ambiguous parents")
            parent_id = next(iter(parent_ids))
            if parent_id not in moving:
                continue
            payload_collision_ids = collision_ids.get(child_id)
            if not payload_collision_ids:
                raise _fail(f"attached entity {child_id!r} has no collision geometry")
            covered = {geometry_id for record in records for geometry_id in record.geometry_ids}
            if not payload_collision_ids <= covered:
                raise _fail(f"attachment records do not cover payload {child_id!r} collision geometry")
            if parent_id == robot_entity_id:
                link_ids = {record.parent_link_id for record in records}
                if len(link_ids) != 1 or None in link_ids:
                    raise _fail(f"payload {child_id!r} does not have one robot-link anchor")
                anchor = cast(str, next(iter(link_ids)))
            else:
                anchor = anchor_by_entity[parent_id]
            moving.add(child_id)
            anchor_by_entity[child_id] = anchor
            changed = True
    payload_ids = tuple(sorted(moving - {robot_entity_id}))
    return payload_ids, anchor_by_entity


def _captured_attachment_anchor(
    planning: PlanningCaptureView,
    robot_entity_id: str,
    selector: str,
    *,
    by_id: bool = False,
) -> tuple[str, str, FastSimPose]:
    """Resolve a physical link or declared TCP using the same captured world."""
    robot_links = tuple(item for item in planning.scene_catalog.links if item.entity_id == robot_entity_id)
    links = tuple(
        item for item in robot_links
        if (item.link_id if by_id else item.authored_name) == selector
    )
    if links:
        if len(links) != 1:
            raise _fail(f"attachment anchor {selector!r} does not map uniquely through SceneCatalog")
        link = links[0]
        poses = tuple(item.pose for item in planning.scene_state.link_states if item.link_id == link.link_id)
        anchor_id, name = link.link_id, link.authored_name
    else:
        link_ids = {item.link_id for item in robot_links}
        frames = tuple(
            item for item in planning.frame_catalog.frames
            if item.owner_entity_id == robot_entity_id
            and item.owner_link_id in link_ids
            and (item.frame_id if by_id else item.name) == selector
        )
        if len(frames) != 1 or frames[0].name is None:
            raise _fail(f"attachment anchor {selector!r} does not map uniquely through SceneCatalog or named frames")
        anchor_id, name = frames[0].frame_id, frames[0].name
        assert planning.geometry_transforms is not None
        poses = tuple(
            item.target_T_source for item in planning.frame_transforms
            if item.source_frame == anchor_id
            and item.target_frame == planning.geometry_transforms.world_frame_id
        )
    if len(poses) != 1:
        raise _fail(f"attachment anchor {selector!r} has no unique captured world pose")
    assert planning.geometry_transforms is not None
    if poses[0].frame_id != planning.geometry_transforms.world_frame_id:
        raise _fail(f"attachment anchor {selector!r} pose is not expressed in the captured world")
    return anchor_id, name, poses[0]


def _selected_moving_entities(
    planning: PlanningCaptureView,
    robot_entity_id: str,
    collision_entries: tuple[_EffectiveEntry, ...],
    selections: tuple[CuroboAttachmentSelection, ...],
    attachment_link: str | None,
    attachment_links: tuple[str, ...] = (),
) -> tuple[tuple[str, ...], dict[str, str]]:
    anchors: dict[str, str] = {}
    for selection in selections:
        object_id = selection.object_entity_id
        anchor = selection.robot_link or attachment_link
        if anchor is None:
            raise _fail("selected cuRobo solver does not publish an attachment link")
        if attachment_links and anchor not in attachment_links:
            raise _fail(f"payload anchor {anchor!r} has no declared solver collision slot")
        if object_id == robot_entity_id:
            raise _fail("the target robot cannot be its own cuRobo payload")
        if not any(item.entry.entity_id == object_id for item in collision_entries):
            raise _fail(f"explicit cuRobo payload {object_id!r} has no collision geometry")
        anchor_id, _, _ = _captured_attachment_anchor(planning, robot_entity_id, anchor)
        if object_id in anchors and anchors[object_id] != anchor_id:
            raise _fail("explicit payload has conflicting attachment anchors")
        anchors[object_id] = anchor_id
    return tuple(sorted(anchors)), anchors


def _authored_attachment_links(
    planning: PlanningCaptureView,
    robot_entity_id: str,
    anchor_by_entity: dict[str, str],
) -> dict[str, str]:
    return {
        payload_id: _captured_attachment_anchor(planning, robot_entity_id, anchor_id, by_id=True)[1]
        for payload_id, anchor_id in sorted(anchor_by_entity.items())
    }


def _interacts(left: CollisionFilterMetadata, right: CollisionFilterMetadata) -> bool:
    return right.layer in left.collides_with and left.layer in right.collides_with


def _selected_obstacles(
    entries: tuple[_EffectiveEntry, ...],
    moving_ids: frozenset[str],
) -> tuple[_EffectiveEntry, ...]:
    moving = tuple(item for item in entries if item.entry.entity_id in moving_ids)
    return tuple(
        item
        for item in entries
        if item.entry.entity_id not in moving_ids
        and any(_interacts(item.entry.collision_filter, source.entry.collision_filter) for source in moving)
    )


def _axis_indices(axis: GeometryAxis) -> tuple[int, tuple[int, int]]:
    axial = {"x": 0, "y": 1, "z": 2}.get(axis.value)
    if axial is None:
        raise _fail("primitive axis is unsupported")
    radial = tuple(index for index in range(3) if index != axial)
    return axial, cast(tuple[int, int], radial)


def _primitive_shape(primitive: InlinePrimitive, scale: Vector3) -> Cuboid | Sphere | Cylinder | Capsule:
    if isinstance(primitive, InlineBox):
        return Cuboid(cast(Vector3, tuple(primitive.size_xyz_m[i] * scale[i] for i in range(3))))
    if isinstance(primitive, InlineSphere):
        if scale[0] != scale[1] or scale[0] != scale[2]:
            raise _fail("non-uniform sphere scale is not representable")
        return Sphere(primitive.radius_m * scale[0])
    if isinstance(primitive, (InlineCylinder, InlineCapsule)):
        axial, radial = _axis_indices(primitive.axis)
        if scale[radial[0]] != scale[radial[1]]:
            raise _fail("non-uniform radial primitive scale is not representable")
        radius = primitive.radius_m * scale[radial[0]]
        length = primitive.axial_length_m * scale[axial]
        if isinstance(primitive, InlineCylinder):
            return Cylinder(radius, length)
        base = [0.0, 0.0, 0.0]
        tip = [0.0, 0.0, 0.0]
        base[axial] = -0.5 * length
        tip[axial] = 0.5 * length
        return Capsule(radius, cast(Vector3, tuple(base)), cast(Vector3, tuple(tip)))
    raise _fail("unsupported inline collision representation")


def _primitive_axis_pose(primitive: InlinePrimitive) -> Transform:
    """Map canonical Z-axis cylinders onto their authored unsigned axis."""

    if not isinstance(primitive, InlineCylinder) or primitive.axis.value == "z":
        return Transform()
    half_sqrt_two = math.sqrt(0.5)
    if primitive.axis.value == "x":
        return Transform(quaternion=(half_sqrt_two, 0.0, half_sqrt_two, 0.0))
    if primitive.axis.value == "y":
        return Transform(quaternion=(half_sqrt_two, -half_sqrt_two, 0.0, 0.0))
    raise _fail("primitive axis is unsupported")


def _transform_mesh(mesh: _Mesh, transform: Transform) -> _Mesh:
    pose = WorldPose(transform.position, transform.quaternion)
    return _Mesh(tuple(pose.transform_point(vertex) for vertex in mesh.vertices), mesh.triangles)


def _merge_meshes(values: tuple[_Mesh, ...]) -> _Mesh:
    vertices: list[Vector3] = []
    triangles: list[Triangle] = []
    for mesh in values:
        offset = len(vertices)
        vertices.extend(mesh.vertices)
        triangles.extend(cast(Triangle, tuple(index + offset for index in triangle)) for triangle in mesh.triangles)
    return _Mesh(tuple(vertices), tuple(triangles))


def _primitive_mesh(shape: Cuboid | Sphere | Cylinder | Capsule) -> _Mesh:
    vertices, triangles = _materialized_primitive_mesh(shape)
    return _Mesh(vertices, triangles)


def _canonical_resource_point(point: Vector3, convention: GeometryAxisConvention) -> Vector3:
    def vector(axis: SignedGeometryAxis) -> Vector3:
        values = [0.0, 0.0, 0.0]
        values[{"x": 0, "y": 1, "z": 2}[axis.value[-1]]] = -1.0 if axis.value.startswith("-") else 1.0
        return cast(Vector3, tuple(values))

    forward = vector(convention.forward_axis)
    up = vector(convention.up_axis)
    left = (
        up[1] * forward[2] - up[2] * forward[1],
        up[2] * forward[0] - up[0] * forward[2],
        up[0] * forward[1] - up[1] * forward[0],
    )

    def dot(value: Vector3) -> float:
        return sum(point[i] * value[i] for i in range(3))

    return dot(forward), dot(left), dot(up)


def _decode_mesh(payload: bytes, descriptor: GeometryResourceLeaseDescriptor) -> _Mesh:
    schema = descriptor.schema
    if type(schema) is not MeshResourceSchema or type(descriptor.axis_convention) is not GeometryAxisConvention:
        raise _fail("resolved mesh descriptor lacks an exact mesh schema or axis convention")
    vertex_count = schema.vertex_shape[0]
    triangle_count = schema.index_shape[0]
    if not 0 < vertex_count <= _MAX_VERTICES or not 0 < triangle_count <= _MAX_TRIANGLES:
        raise _fail("resolved mesh exceeds fixed topology limits")
    if len(payload) != schema.decoded_byte_size:
        raise _fail("resolved mesh byte count differs from its schema")
    vertex_code = {GeometryDType.FLOAT32: "f", GeometryDType.FLOAT64: "d"}.get(schema.vertex_dtype)
    index_code = {GeometryDType.UINT16: "H", GeometryDType.UINT32: "I", GeometryDType.UINT64: "Q"}.get(
        schema.index_dtype
    )
    if vertex_code is None or index_code is None:
        raise _fail("resolved mesh dtype is unsupported")
    vertices = tuple(
        _canonical_resource_point(cast(Vector3, tuple(float(item) for item in values)), descriptor.axis_convention)
        for values in struct.iter_unpack(f"<3{vertex_code}", payload[: schema.index_byte_offset])
    )
    triangles = tuple(
        cast(Triangle, tuple(int(item) for item in values))
        for values in struct.iter_unpack(f"<3{index_code}", payload[schema.index_byte_offset :])
    )
    if (
        len(vertices) != vertex_count
        or len(triangles) != triangle_count
        or any(
            len(set(triangle)) != 3 or any(index < 0 or index >= vertex_count for index in triangle)
            for triangle in triangles
        )
    ):
        raise _fail("resolved mesh contains invalid topology")
    if any(not all(math.isfinite(value) for value in vertex) for vertex in vertices):
        raise _fail("resolved mesh contains non-finite vertices")
    return _Mesh(vertices, triangles)


def _read_and_decode_resource_meshes(
    batch: ResolvedGeometryResourceBatch,
    reads: tuple[GeometryResourceReadRequest, ...],
    total: int,
    descriptors: tuple[GeometryResourceLeaseDescriptor, ...],
    requests: tuple[tuple[_EffectiveEntry, PlanningGeometryResourceRef], ...],
    cache: _ResourceMeshCache | None = None,
    cache_keys: tuple[_ResourceMeshKey, ...] = (),
) -> dict[str, _Mesh]:
    values: dict[int, _Mesh] = {}
    source_indices: list[int] = []
    representatives: dict[_ResourceMeshKey | int, int] = {}
    missing: list[int] = []
    for index in range(len(requests)):
        key = index if cache is None else cache_keys[index]
        source = representatives.setdefault(key, index)
        source_indices.append(source)
        if source != index:
            continue
        cached = None if cache is None else cache.get(cache_keys[index])
        if cached is None:
            missing.append(index)
        else:
            values[index] = cached
    if not missing:
        return {item.entry.geometry_id: values[source_indices[index]] for index, (item, _) in enumerate(requests)}
    missing_reads = tuple(reads[index] for index in missing)
    results = batch.read_many(missing_reads, max_total_bytes=total)
    if (
        type(results) is not tuple
        or len(results) != len(missing)
        or any(type(result) is not GeometryResourceReadResult for result in results)
    ):
        raise _fail("resolved resource read results differ from the request")
    for result, index in zip(results, missing, strict=True):
        descriptor = descriptors[index]
        item, _ = requests[index]
        if result.request != reads[index] or hashlib.sha256(result.data).hexdigest() != item.entry.sha256:
            raise _fail(f"resource bytes for {item.entry.geometry_id!r} failed verification")
        values[index] = _decode_mesh(result.data, descriptor)
    # Publish only after every missing payload in this batch passed verification.
    if cache is not None:
        for index in missing:
            cache.put(cache_keys[index], values[index])
    return {item.entry.geometry_id: values[source_indices[index]] for index, (item, _) in enumerate(requests)}


def _close_resource_batch(batch: ResolvedGeometryResourceBatch) -> None:
    batch.close()
    if batch.closed is not True:
        raise _fail("geometry resource batch did not close synchronously")


async def _resource_meshes(
    planning: PlanningCaptureView,
    resolver: GeometryBatchResolver,
    entries: tuple[_EffectiveEntry, ...],
    timeout: float | None,
    cache: _ResourceMeshCache | None = None,
) -> dict[str, _Mesh]:
    resources = tuple(item for item in entries if item.entry.sha256 is not None)
    if not resources:
        return {}
    refs = {ref.geometry_id: ref for ref in planning.geometry_resources}
    requests: list[tuple[_EffectiveEntry, PlanningGeometryResourceRef]] = []
    catalog = planning.geometry_catalog
    assert catalog is not None
    for index, item in enumerate(resources):
        if index % 32 == 0:
            await asyncio.sleep(0)
        entry = item.entry
        if (
            entry.representation not in {GeometryRepresentation.CONVEX_MESH, GeometryRepresentation.TRIANGLE_MESH}
            or entry.content_profile is not GeometryContentProfile.MESH_RAW_LE_V1
        ):
            raise _fail(f"unsupported resource representation {entry.representation.value!r}")
        ref = refs.get(entry.geometry_id)
        if ref is None:
            raise _fail(f"resource-backed geometry {entry.geometry_id!r} has no captured ref")
        if (ref.representation, ref.content_profile, ref.sha256, ref.catalog_revision, ref.geometry_revision) != (
            entry.representation,
            entry.content_profile,
            entry.sha256,
            catalog.catalog_revision,
            catalog.geometry_revision,
        ):
            raise _fail(f"resource ref for {entry.geometry_id!r} differs from the catalog")
        requests.append((item, ref))
    batch: ResolvedGeometryResourceBatch | None = None
    try:
        batch = await resolver.resolve_many(tuple(ref for _, ref in requests), timeout=timeout)
        if batch.closed is not False:
            raise _fail("resolved resource batch is not open")
        descriptors = batch.descriptors
        if type(descriptors) is not tuple or len(descriptors) != len(requests):
            raise _fail("resolved resource batch differs from the requested refs")
        reads: list[GeometryResourceReadRequest] = []
        total = 0
        for index, (descriptor, (item, ref)) in enumerate(zip(descriptors, requests, strict=True)):
            if index % 32 == 0:
                await asyncio.sleep(0)
            entry = item.entry
            if type(descriptor) is not GeometryResourceLeaseDescriptor:
                raise _fail("resolved resource descriptor must be an exact FastSim value")
            if type(descriptor.schema) is not MeshResourceSchema:
                raise _fail(f"resolved descriptor for {entry.geometry_id!r} lacks a mesh schema")
            if (
                descriptor.geometry_id != entry.geometry_id
                or descriptor.resource_id != entry.resource_id
                or descriptor.representation is not entry.representation
                or descriptor.format is not GeometryContentProfile.MESH_RAW_LE_V1
                or descriptor.sha256 != entry.sha256
                or descriptor.sha256 != ref.sha256
                or descriptor.catalog_revision != catalog.catalog_revision
                or descriptor.geometry_revision != catalog.geometry_revision
                or descriptor.catalog_content_sha256 != catalog.content_sha256
                or descriptor.run_id != planning.run_id
                or descriptor.plan_digest != planning.plan_digest
                or descriptor.generation != planning.generation
                or descriptor.units != "m"
                or descriptor.byte_size != descriptor.schema.decoded_byte_size
            ):
                raise _fail(f"resolved descriptor for {entry.geometry_id!r} differs from the capture")
            total += descriptor.byte_size
            if total > GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES:
                raise _fail("resolved mesh batch exceeds the fixed byte limit")
            reads.append(GeometryResourceReadRequest(entry.geometry_id, 0, descriptor.byte_size))
        return await _run_blocking(
            "resource-read-decode",
            _read_and_decode_resource_meshes,
            batch,
            tuple(reads),
            total,
            descriptors,
            tuple(requests),
            cache,
            () if cache is None else tuple(_resource_mesh_key(planning, descriptor) for descriptor in descriptors),
        )
    except CuroboCaptureError:
        raise
    except SceneGeometryError as error:
        raise _fail(f"geometry resource batch failed: {error.code}: {error.message}") from error
    except Exception as error:
        raise _fail(f"geometry resource batch failed: {type(error).__name__}") from error
    finally:
        if batch is not None:
            try:
                await _run_blocking("resource-batch-close", _close_resource_batch, batch)
            except CuroboCaptureError:
                raise
            except Exception as error:
                raise _fail(f"geometry resource batch close failed: {type(error).__name__}") from error


def _obj_payload(vertices: tuple[Vector3, ...], triangles: tuple[Triangle, ...]) -> bytes:
    lines = ["# FastSim digest-verified canonical mesh\n"]
    lines.extend(f"v {x:.17g} {y:.17g} {z:.17g}\n" for x, y, z in vertices)
    lines.extend(f"f {a + 1} {b + 1} {c + 1}\n" for a, b, c in triangles)
    return "".join(lines).encode("ascii")


def _mesh_digest(mesh: _Mesh) -> str:
    digest = hashlib.sha256()
    for vertex in mesh.vertices:
        digest.update(struct.pack("<3d", *vertex))
    for triangle in mesh.triangles:
        digest.update(struct.pack("<3Q", *triangle))
    return digest.hexdigest()


def _scaled_mesh(mesh: _Mesh, scale: Vector3) -> _Mesh:
    return _Mesh(
        tuple(cast(Vector3, tuple(vertex[i] * scale[i] for i in range(3))) for vertex in mesh.vertices), mesh.triangles
    )


def _entry_shapes_and_mesh(
    item: _EffectiveEntry,
    resource_meshes: dict[str, _Mesh],
    mesh_store: MeshArtifactStore,
) -> tuple[tuple[tuple[str, Cuboid | Sphere | Cylinder | Capsule | TriangleMesh, Transform], ...], _Mesh, str]:
    entry = item.entry
    inline = entry.inline
    if type(inline) is InlineHalfspace:
        raise _fail("halfspace collision geometry is unsupported by CuRobo capture")
    if type(inline) is InlineCompound:
        if item.scale_xyz[0] != item.scale_xyz[1] or item.scale_xyz[0] != item.scale_xyz[2]:
            raise _fail("non-uniform compound scale can introduce shear")
        shapes = []
        meshes = []
        for part in inline.parts:
            part_scale = cast(Vector3, tuple(item.scale_xyz[i] * part.scale_xyz[i] for i in range(3)))
            shape = _primitive_shape(part.primitive, part_scale)
            x, y, z, w = part.local_pose.quat_xyzw
            local = Transform(
                cast(Vector3, tuple(part.local_pose.xyz_m[i] * item.scale_xyz[i] for i in range(3))),
                (w, x, y, z),
            ).compose(_primitive_axis_pose(part.primitive))
            shapes.append((f"{entry.geometry_id}/{part.part_id}", shape, local))
            meshes.append(_transform_mesh(_primitive_mesh(shape), local))
        combined_mesh = _merge_meshes(tuple(meshes))
        return tuple(shapes), combined_mesh, _mesh_digest(combined_mesh)
    if inline is not None:
        primitive = cast(InlinePrimitive, inline)
        primitive_shape = _primitive_shape(primitive, item.scale_xyz)
        primitive_pose = _primitive_axis_pose(primitive)
        primitive_mesh = _transform_mesh(
            _primitive_mesh(primitive_shape),
            primitive_pose,
        )
        return (
            ((entry.geometry_id, primitive_shape, primitive_pose),),
            primitive_mesh,
            _mesh_digest(primitive_mesh),
        )
    resource_mesh = resource_meshes.get(entry.geometry_id)
    if resource_mesh is None or entry.sha256 is None:
        raise _fail(f"resource mesh {entry.geometry_id!r} was not resolved")
    # TriangleMesh.scale is preserved for the native CuRobo scene.  Keep the
    # bound in the same unscaled local coordinates so the world materializer
    # applies that scale exactly once when filtering against its root ball.
    bounding_radius = max(math.sqrt(sum(vertex[i] ** 2 for i in range(3))) for vertex in resource_mesh.vertices)
    path = mesh_store.materialize_obj(entry.sha256, resource_mesh.vertices, resource_mesh.triangles)
    if type(path) is not str or not path:
        raise _fail("mesh artifact store returned an invalid path")
    triangle_shape = TriangleMesh(path, item.scale_xyz, bounding_radius)
    return (
        ((entry.geometry_id, triangle_shape, Transform()),),
        _scaled_mesh(resource_mesh, item.scale_xyz),
        entry.sha256,
    )


def _project_geometry(
    item: _EffectiveEntry,
    resource_meshes: dict[str, _Mesh],
    mesh_store: MeshArtifactStore,
    is_obstacle: bool,
    cache: _GeometryProjectionCache | None,
    scope: tuple[object, ...],
    cached: _GeometryProjectionEntry | None = None,
) -> _GeometryProjectionEntry:
    key = (*scope, item.entry.geometry_id)
    resource = resource_meshes.get(item.entry.geometry_id)
    value = cached
    if value is None:
        shapes, local_mesh, digest = _entry_shapes_and_mesh(item, resource_meshes, mesh_store)
        file_identity = next(
            (_mesh_file_identity(shape.file_path) for _, shape, _ in shapes if isinstance(shape, TriangleMesh)), None,
        )
        value = _GeometryProjectionEntry(
            item.entry, item.scale_xyz, resource, mesh_store, shapes, local_mesh, digest, file_identity,
        )
    if is_obstacle and value.world_pose != item.world_pose:
        projections = []
        for collision_id, shape, geometry_from_shape in value.shapes:
            mesh = value.local_mesh if isinstance(shape, TriangleMesh) else _primitive_mesh(shape)
            digest = value.mesh_digest if isinstance(shape, TriangleMesh) else _mesh_digest(mesh)
            world_mesh = _transform_mesh(mesh, _core_transform(item.world_pose).compose(geometry_from_shape))
            projections.append(WorldMeshProjection(collision_id, digest, world_mesh.vertices, world_mesh.triangles))
        value = replace(value, world_pose=item.world_pose, projections=tuple(projections))
    if cache is not None:
        cache.put(key, value)
    return value


def solver_joint_state_sha256(
    robot_id: str,
    joint_ids: tuple[str, ...],
    positions: tuple[float, ...],
) -> str:
    """Hash one solver-normalized SI joint vector in declared joint order."""

    if type(robot_id) is not str or not robot_id:
        raise TypeError("robot_id must be non-empty exact text")
    if (
        type(joint_ids) is not tuple
        or not joint_ids
        or any(type(item) is not str or not item for item in joint_ids)
        or len(set(joint_ids)) != len(joint_ids)
    ):
        raise TypeError("joint_ids must be a unique non-empty exact string tuple")
    if type(positions) is not tuple or len(positions) != len(joint_ids):
        raise TypeError("positions must be an exact tuple matching joint_ids")
    normalized_positions = tuple(float(value) for value in positions)
    if any(not math.isfinite(value) for value in normalized_positions):
        raise ValueError("joint positions must be finite")
    payload = {
        "joint_ids": joint_ids,
        "positions_si": normalized_positions,
        "robot_id": robot_id,
        "schema": "fastsim-plugin-mission.curobo-joint-state/1",
    }
    return hashlib.sha256(
        json.dumps(
            payload,
            sort_keys=True,
            separators=(",", ":"),
            allow_nan=False,
        ).encode()
    ).hexdigest()


def robot_joint_state_sha256(
    planning: PlanningCaptureView,
    robot_entity_id: str,
    expected_joint_ids: tuple[str, ...],
) -> str:
    """Hash the exact captured position vector in the solver's declared order."""

    articulations = tuple(item for item in planning.scene_catalog.articulations if item.entity_id == robot_entity_id)
    if len(articulations) != 1:
        raise _fail("planning capture must contain exactly one robot articulation descriptor")
    joint_by_authored_name = {joint.authored_name: joint for joint in articulations[0].joints}
    if len(joint_by_authored_name) != len(articulations[0].joints):
        raise _fail("captured robot authored joint names are ambiguous")
    if not set(expected_joint_ids) <= set(joint_by_authored_name):
        raise _fail("solver joint names do not close against captured authored joint names")
    states = tuple(item for item in planning.scene_state.articulation_states if item.entity_id == robot_entity_id)
    if len(states) != 1:
        raise _fail("planning capture must contain exactly one robot articulation state")
    state = states[0]
    position_by_id = dict(zip(state.joint_ids, state.positions, strict=True))
    unit_by_id = dict(zip(state.joint_ids, state.position_units, strict=True))
    canonical_ids = tuple(joint_by_authored_name[name].joint_id for name in expected_joint_ids)
    if not set(canonical_ids) <= set(position_by_id):
        raise _fail("captured robot joint state does not close the solver joint mapping")
    units = tuple(unit_by_id[joint_id] for joint_id in canonical_ids)
    if any(unit not in {"m", "rad"} for unit in units):
        raise _fail("captured robot joint positions are not normalized to SI units")
    return solver_joint_state_sha256(
        robot_entity_id,
        expected_joint_ids,
        tuple(float(position_by_id[joint_id]) for joint_id in canonical_ids),
    )


def _assemble_projection(
    planning: PlanningCaptureView,
    world_entries: tuple[_EffectiveEntry, ...],
    obstacle_geometry_ids: frozenset[str],
    payload_ids: tuple[str, ...],
    anchor_by_entity: dict[str, str],
    authored_anchor_by_entity: dict[str, str],
    robot_entity_id: str,
    alignment_source: RobotAlignmentSource,
    mesh_store: MeshArtifactStore,
    resource_meshes: dict[str, _Mesh],
    root_world_pose: FastSimPose,
    joint_state_digest: str,
    world_filter_link: str | None,
    projection_cache: _GeometryProjectionCache | None = None,
) -> CuroboCaptureProjection:
    transforms = planning.geometry_transforms
    assert transforms is not None
    frame_id = FrameId(transforms.world_frame_id)
    entity_states = {item.entity_id: item for item in planning.scene_state.entity_states}
    link_states = {item.link_id: item for item in planning.scene_state.link_states}
    robot_state = entity_states.get(robot_entity_id)
    if robot_state is None:
        raise _fail("planning capture has no target robot entity state")
    robot_root = RobotRootState(
        robot_entity_id,
        _core_pose(frame_id, root_world_pose),
        revision=transforms.sequence,
        timestamp_s=transforms.sim_time_s,
    )
    native_filter_root = RobotRootState(
        robot_entity_id,
        _core_pose(frame_id, robot_state.pose),
        revision=transforms.sequence,
        timestamp_s=transforms.sim_time_s,
    )

    attachments: list[AttachedObject] = []
    attachment_poses: dict[str, FastSimPose] = {}
    for payload_id in payload_ids:
        payload_state = entity_states.get(payload_id)
        anchor_id = anchor_by_entity[payload_id]
        _, anchor_name, anchor_pose = _captured_attachment_anchor(planning, robot_entity_id, anchor_id, by_id=True)
        attachment_poses[anchor_name] = anchor_pose
        if payload_state is None:
            raise _fail(f"payload {payload_id!r} lacks an entity pose or robot-link anchor pose")
        relative = _core_transform(anchor_pose).inverse().compose(_core_transform(payload_state.pose))
        attachments.append(
            AttachedObject(
                payload_id,
                robot_entity_id,
                authored_anchor_by_entity[payload_id],
                relative,
            )
        )
    attachment_state = RobotAttachmentState(robot_entity_id, transforms.attachment_revision, tuple(attachments))

    by_entity: dict[str, list[_EffectiveEntry]] = {}
    for item in world_entries:
        by_entity.setdefault(item.entry.entity_id, []).append(item)
    objects: list[CollisionObject] = []
    projections: list[WorldMeshProjection] = []
    evidence: list[CapturedGeometryEvidence] = []
    cache_scope = () if projection_cache is None else _capture_cache_scope(planning)
    # Resolve every potential hit before inserting misses. A sequential scene
    # scan larger than the LRU must not evict the entries it will read later.
    # These are immutable geometry values, never leases or live capture state.
    cached_projections = {} if projection_cache is None else {
        item.entry.geometry_id: projection_cache.get(
            (*cache_scope, item.entry.geometry_id), item,
            resource_meshes.get(item.entry.geometry_id), mesh_store,
        )
        for item in world_entries
    }
    for entity_id in sorted(by_entity):
        entity_state = entity_states.get(entity_id)
        if entity_state is None:
            raise _fail(f"obstacle entity {entity_id!r} has no captured root pose")
        object_world = _core_transform(entity_state.pose)
        link_entries: dict[str, list[_EffectiveEntry]] = {}
        for item in by_entity[entity_id]:
            link_entries.setdefault(item.entry.link_id or f"{entity_id}::base", []).append(item)
        links: list[CollisionLink] = []
        for link_id in sorted(link_entries):
            link_world = object_world if link_id.endswith("::base") else _core_transform(link_states[link_id].pose)
            collisions: list[CollisionElement] = []
            for item in sorted(link_entries[link_id], key=lambda value: value.entry.geometry_id):
                geometry = _project_geometry(
                    item, resource_meshes, mesh_store, item.entry.geometry_id in obstacle_geometry_ids,
                    projection_cache, cache_scope, cached_projections.get(item.entry.geometry_id),
                )
                # Core already verifies this exact owning-link local pose against
                # the captured world transform. Reconstructing it from world poses
                # adds pose-dependent rounding to an otherwise immutable mesh.
                link_from_geometry = _core_transform(item.entry.local_pose)
                for collision_id, shape, geometry_from_shape in geometry.shapes:
                    collisions.append(
                        CollisionElement(
                            collision_id, shape, link_from_geometry.compose(geometry_from_shape),
                            CollisionFilter(
                                item.entry.collision_filter.layer,
                                item.entry.collision_filter.collides_with,
                            ),
                        )
                    )
                if item.entry.geometry_id in obstacle_geometry_ids:
                    projections.extend(geometry.projections)
                evidence.append(
                    CapturedGeometryEvidence(
                        item.entry.geometry_id,
                        entity_id,
                        item.entry.provenance_sha256,
                        item.entry.sha256,
                        item.scale_xyz,
                        _world_pose(item.world_pose),
                    )
                )
            links.append(
                CollisionLink(
                    link_id, tuple(collisions),
                    Transform() if object_world == link_world else object_world.inverse().compose(link_world),
                    transforms.sequence,
                )
            )
        objects.append(
            CollisionObject(entity_id, _core_pose(frame_id, entity_state.pose), tuple(links), transforms.sequence)
        )
    world = CollisionWorld(frame_id, transforms.sequence, tuple(objects))
    objects_by_id = {item.object_id: item for item in world.objects}
    robot_links = tuple(item for item in planning.scene_catalog.links if item.entity_id == robot_entity_id)
    robot_link_by_authored_name = {item.authored_name: item for item in robot_links}
    authored_pose_by_name = {
        authored_name: link_states[descriptor.link_id].pose
        for authored_name, descriptor in robot_link_by_authored_name.items()
        if descriptor.link_id in link_states
    }
    # A solver model may have a virtual root above the first physical rigid
    # link. Its digest-locked URDF fixed transform maps that physical root back
    # to the exact solver root without changing the simulator asset.
    authored_pose_by_name.setdefault(alignment_source.root_link, root_world_pose)
    authored_pose_by_name.update(attachment_poses)
    expected_attachments: list[ExpectedAttachedObject] = []
    for attachment in sorted(
        attachment_state.attachments,
        key=lambda item: item.object_id,
    ):
        payload = objects_by_id.get(attachment.object_id)
        if payload is None:
            raise _fail(f"attached payload {attachment.object_id!r} is absent from the Mission collision world")
        anchor_pose = attachment_poses[attachment.robot_link]
        expected_attachments.append(
            ExpectedAttachedObject(
                object_id=attachment.object_id,
                geometry_sha256=attached_object_geometry_sha256(
                    payload,
                    attachment,
                ),
                attachment_revision=attachment_state.revision,
                anchor_link_id=attachment.robot_link,
                anchor_world_pose=_world_pose(anchor_pose),
                link_from_object=WorldPose(
                    attachment.link_from_object.position,
                    attachment.link_from_object.quaternion,
                ),
            )
        )

    required_links = {
        alignment_source.root_link,
        *(sphere.link_id for sphere in alignment_source.sphere_templates),
        *(attachment.robot_link for attachment in attachment_state.attachments),
    }
    if world_filter_link is not None:
        physical_reference = robot_link_by_authored_name.get(world_filter_link)
        physical_state = None if physical_reference is None else link_states.get(physical_reference.link_id)
        if physical_state is None or physical_state.pose.frame_id != transforms.world_frame_id:
            raise _fail("robot.reference_link requires a measured world physical link pose")
        required_links.add(world_filter_link)
    if not required_links <= set(authored_pose_by_name):
        raise _fail("sphere templates reference links absent from captured authored link names")
    link_facts = tuple(
        LinkPoseFact(
            authored_name,
            _world_pose(authored_pose_by_name[authored_name]),
        )
        for authored_name in sorted(required_links)
    )
    if {fact.link_id for fact in link_facts} != required_links:
        raise _fail("captured robot link poses do not close the cuRobo collision model")
    world_filter_root = (
        None
        if world_filter_link is None
        else RobotRootState(
            robot_entity_id,
            _core_pose(frame_id, authored_pose_by_name[world_filter_link]),
            revision=transforms.sequence,
            timestamp_s=transforms.sim_time_s,
        )
    )
    alignment = SimulationAlignmentFacts(
        identity=AlignmentIdentity(
            transforms.world_frame_id, alignment_source.model_sha256, alignment_source.joint_layout_sha256
        ),
        joint_state_sha256=joint_state_digest,
        solver_root_world_pose=_world_pose(root_world_pose),
        link_world_poses=link_facts,
        sphere_templates=alignment_source.sphere_templates,
        expected_obstacle_ids=tuple(sorted(item.geometry_id for item in projections)),
        obstacle_meshes=tuple(sorted(projections, key=lambda item: item.geometry_id)),
        expected_attachments=tuple(expected_attachments),
    )
    return CuroboCaptureProjection(
        collision_world=world,
        robot_root=robot_root,
        native_filter_root=native_filter_root,
        attachments=attachment_state,
        simulator_alignment=alignment,
        geometry_evidence=tuple(sorted(evidence, key=lambda item: item.geometry_id)),
        excluded_payload_entity_ids=payload_ids,
        world_filter_link=world_filter_link,
        world_filter_root=world_filter_root,
    )


async def capture_curobo_projection(
    planning: PlanningCaptureView,
    resolver: GeometryBatchResolver,
    entity_scales: NavigationEntityScales,
    *,
    robot_entity_id: str,
    alignment_source: RobotAlignmentSource,
    mesh_store: MeshArtifactStore,
    attachment_selections: tuple[CuroboAttachmentSelection, ...] | None = None,
    world_filter_link: str | None = None,
    timeout: float | None = None,
    resource_cache: _ResourceMeshCache | None = None,
    projection_cache: _GeometryProjectionCache | None = None,
) -> CuroboCaptureProjection:
    """Convert one coherent capture without applying CuRobo's radius filter."""

    if type(robot_entity_id) is not str or not robot_entity_id:
        raise TypeError("robot_entity_id must be non-empty text")
    if not isinstance(resolver, GeometryBatchResolver):
        raise TypeError("resolver must implement GeometryBatchResolver")
    if type(entity_scales) is not NavigationEntityScales:
        raise TypeError("entity_scales must be exact locked NavigationEntityScales")
    if type(alignment_source) is not RobotAlignmentSource:
        raise TypeError("alignment_source must be exact RobotAlignmentSource")
    if not isinstance(mesh_store, MeshArtifactStore):
        raise TypeError("mesh_store must implement MeshArtifactStore")
    if world_filter_link is not None and (
        type(world_filter_link) is not str
        or not world_filter_link
        or world_filter_link != world_filter_link.strip()
    ):
        raise ValueError("world_filter_link must be a non-empty exact link name or None")
    entries, world_poses = _validate_capture(planning)
    geometry_transforms = planning.geometry_transforms
    assert geometry_transforms is not None
    effective = _effective_entries(planning, entries, world_poses, entity_scales)
    collision_entries = tuple(item for item in effective if item.entry.purpose is GeometryPurpose.COLLISION)
    if attachment_selections is None:
        payload_ids, anchor_by_entity = _moving_entities(
            planning,
            robot_entity_id,
            collision_entries,
        )
    else:
        if type(attachment_selections) is not tuple or any(
            type(item) is not CuroboAttachmentSelection for item in attachment_selections
        ):
            raise TypeError("attachment_selections must be an exact CuroboAttachmentSelection tuple")
        payload_ids, anchor_by_entity = _selected_moving_entities(
            planning,
            robot_entity_id,
            collision_entries,
            attachment_selections,
            alignment_source.attachment_link,
            alignment_source.attachment_links,
        )
    moving_ids = frozenset((robot_entity_id, *payload_ids))
    selected = _selected_obstacles(collision_entries, moving_ids)
    obstacle_geometry_ids = frozenset(item.entry.geometry_id for item in selected)
    payload_entity_ids = frozenset(payload_ids)
    world_entries = tuple(
        item
        for item in collision_entries
        if item.entry.geometry_id in obstacle_geometry_ids or item.entry.entity_id in payload_entity_ids
    )
    authored_anchor_by_entity = _authored_attachment_links(
        planning,
        robot_entity_id,
        anchor_by_entity,
    )
    robot_links = tuple(item for item in planning.scene_catalog.links if item.entity_id == robot_entity_id)
    robot_link_by_authored_name = {item.authored_name: item for item in robot_links}
    if len(robot_link_by_authored_name) != len(robot_links):
        raise _fail("captured robot authored link names are ambiguous")
    root_descriptor = robot_link_by_authored_name.get(alignment_source.root_link)
    if root_descriptor is not None:
        root_states = tuple(
            item for item in planning.scene_state.link_states if item.link_id == root_descriptor.link_id
        )
        if len(root_states) != 1:
            raise _fail("solver root link has no unique captured live pose")
        root_world_pose = root_states[0].pose
    else:
        native_roots = tuple(
            item for item in robot_links if item.parent_link_id is None
        )
        reference_by_name = {
            item.link_id: item for item in alignment_source.reference_links
        }
        candidates = tuple(
            (descriptor, reference_by_name[descriptor.authored_name])
            for descriptor in native_roots
            if descriptor.authored_name in reference_by_name
        )
        if len(candidates) != 1:
            raise _fail(
                "solver root is absent from captured authored links and does not map "
                "through one digest-locked fixed URDF reference to the physical root"
            )
        root_states = tuple(
            item
            for item in planning.scene_state.link_states
            if item.link_id == candidates[0][0].link_id
        )
        if len(root_states) != 1:
            raise _fail("physical root link has no unique captured live pose")
        world_from_physical = _core_transform(root_states[0].pose)
        world_from_solver = world_from_physical.compose(
            candidates[0][1].solver_root_to_link_neutral.inverse()
        )
        w, x, y, z = world_from_solver.quaternion
        root_world_pose = FastSimPose(
            root_states[0].pose.frame_id,
            world_from_solver.position,
            (x, y, z, w),
        )
    joint_state_digest = robot_joint_state_sha256(
        planning,
        robot_entity_id,
        alignment_source.joint_ids,
    )
    resource_meshes = await _resource_meshes(planning, resolver, world_entries, timeout, resource_cache)
    return await _run_blocking(
        "projection-assembly",
        _assemble_projection,
        planning,
        world_entries,
        obstacle_geometry_ids,
        payload_ids,
        anchor_by_entity,
        authored_anchor_by_entity,
        robot_entity_id,
        alignment_source,
        mesh_store,
        resource_meshes,
        root_world_pose,
        joint_state_digest,
        world_filter_link,
        projection_cache,
    )


__all__ = [
    "CapturedGeometryEvidence",
    "CuroboAttachmentSelection",
    "CuroboCaptureError",
    "CuroboCaptureProjection",
    "DirectoryMeshArtifactStore",
    "GeometryBatchResolver",
    "MeshArtifactStore",
    "RobotAlignmentSource",
    "alignment_source_from_model_descriptor",
    "capture_curobo_projection",
    "robot_joint_state_sha256",
    "solver_joint_state_sha256",
]
