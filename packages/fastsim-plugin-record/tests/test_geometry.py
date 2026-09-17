from __future__ import annotations

import asyncio
import hashlib
import json
import struct
import zlib
from types import SimpleNamespace

from fastsim.api.geometry import (
    CollisionFilterMetadata,
    GeometryCatalogEntry,
    GeometryContentProfile,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryRepresentation,
    GeometryResourceReadResult,
    GeometryTransform,
    GeometryTransformSnapshot,
    InlineBox,
)
from fastsim.api.scene import Pose
from fastsim.runtime import GeometryRenderState, RecordedRenderStateEnvelope, RigidRenderState

from fastsim_plugin_record.geometry import SCENE_GEOMETRY_INDEX_ASSET_ID, capture_geometry_assets
from fastsim_plugin_record.model import RenderStateCapture
from fastsim_plugin_record.pumps import RenderStateTranslator


class _GeometryService:
    def __init__(self) -> None:
        self.queries = []
        entry = GeometryCatalogEntry(
            geometry_id="geometry.box",
            entity_id="objects.box",
            link_id=None,
            purpose=GeometryPurpose.VISUAL,
            representation=GeometryRepresentation.BOX,
            local_pose=Pose("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            scale_xyz=(1.0, 1.0, 1.0),
            motion_class=GeometryMotionClass.DYNAMIC,
            collision_filter=CollisionFilterMetadata("default", ()),
            provenance_sha256="a" * 64,
            inline=InlineBox((0.2, 0.3, 0.4)),
        )
        self._catalog = SimpleNamespace(
            catalog_revision=2,
            content_sha256="b" * 64,
            entries=(entry,),
            generation=1,
            geometry_revision=3,
            plan_digest="c" * 64,
            run_id="run-1",
            world_revision=4,
        )
        self._transforms = SimpleNamespace(
            generation=1,
            sequence=5,
            sim_tick=6,
            sim_time_s=0.1,
            transform_revision=7,
            transforms=(
                SimpleNamespace(
                    geometry_id="geometry.box",
                    world_pose=Pose("world", (1.0, 2.0, 3.0), (0.0, 0.0, 0.0, 1.0)),
                ),
            ),
            world_frame_id="world",
        )

    def catalog(self, query):
        self.queries.append(query)
        return self._catalog

    def transforms(self, query):
        self.queries.append(query)
        return self._transforms


class _Lease:
    def __init__(self, geometry_id: str, raw: bytes) -> None:
        digest = hashlib.sha256(raw).hexdigest()
        self.descriptor = SimpleNamespace(
            axis_convention={"forward_axis": "+x", "handedness": "right_handed", "up_axis": "+z"},
            byte_size=len(raw),
            format=GeometryContentProfile.MESH_RAW_LE_V1,
            geometry_id=geometry_id,
            schema={
                "index_dtype": "uint32",
                "index_shape": (1, 3),
                "vertex_dtype": "float32",
                "vertex_shape": (3, 3),
            },
            sha256=digest,
            units="m",
        )
        self.raw = raw
        self.closed = False

    def read(self, offset: int, length: int) -> bytes:
        return self.raw[offset : offset + length]

    def close(self) -> None:
        self.closed = True


class _MeshGeometryService(_GeometryService):
    def __init__(self) -> None:
        super().__init__()
        self.raw = struct.pack("<9f3I", 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0, 1, 2)
        digest = hashlib.sha256(self.raw).hexdigest()
        entry = GeometryCatalogEntry(
            geometry_id="geometry.triangle",
            entity_id="objects.triangle",
            link_id=None,
            purpose=GeometryPurpose.VISUAL,
            representation=GeometryRepresentation.TRIANGLE_MESH,
            local_pose=Pose("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            scale_xyz=(1.0, 1.0, 1.0),
            motion_class=GeometryMotionClass.STATIC,
            collision_filter=CollisionFilterMetadata("default", ()),
            provenance_sha256="a" * 64,
            resource_id="resources.triangle",
            sha256=digest,
            content_profile=GeometryContentProfile.MESH_RAW_LE_V1,
        )
        self._catalog.entries = (entry,)
        self._transforms.transforms = (
            SimpleNamespace(
                geometry_id="geometry.triangle",
                world_pose=Pose("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            ),
        )
        self.leases: list[_Lease] = []

    async def resolve(self, geometry_id, representation):
        assert geometry_id == "geometry.triangle"
        assert representation is GeometryRepresentation.TRIANGLE_MESH
        lease = _Lease(geometry_id, self.raw)
        self.leases.append(lease)
        return lease


class _BatchLease:
    def __init__(self, geometry_id: str, raw: bytes) -> None:
        lease = _Lease(geometry_id, raw)
        lease.descriptor.representation = GeometryRepresentation.TRIANGLE_MESH
        self.descriptors = (lease.descriptor,)
        self.raw = raw
        self.requests = []
        self.closed = False

    def read_many(self, requests, *, max_total_bytes):
        self.requests.append((requests, max_total_bytes))
        return tuple(
            GeometryResourceReadResult(request, self.raw[request.offset : request.offset + request.length])
            for request in requests
        )

    def close(self) -> None:
        self.closed = True


class _BatchMeshGeometryService(_MeshGeometryService):
    def __init__(self) -> None:
        super().__init__()
        self.batch = None
        self.resolved_ids = None

    async def resolve(self, geometry_id, representation):
        raise AssertionError("point resolve must not be used when resolve_many is available")

    async def resolve_many(self, geometry_ids):
        self.resolved_ids = geometry_ids
        self.batch = _BatchLease(geometry_ids[0], self.raw)
        return self.batch


class _TransformGeometryService:
    def __init__(self) -> None:
        self.calls: list[object] = []
        self.snapshot = GeometryTransformSnapshot(
            run_id="run-1",
            generation=1,
            sim_tick=1,
            sim_time_s=0.0,
            sequence=1,
            captured_monotonic_ns=1,
            world_revision=1,
            catalog_revision=1,
            geometry_revision=1,
            catalog_content_sha256="a" * 64,
            transform_revision=1,
            attachment_revision=1,
            world_frame_id="world",
            transforms=(
                GeometryTransform(
                    "geometry.box",
                    Pose("world", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
                ),
            ),
            attachments=(),
        )

    def transforms(self, query: object) -> GeometryTransformSnapshot:
        self.calls.append(query)
        return self.snapshot


def _render_envelope(sequence: int, sim_time_s: float, *, generation: int = 1) -> RecordedRenderStateEnvelope:
    return RecordedRenderStateEnvelope(
        sequence=sequence,
        record_sequence=sequence,
        run_id="run-1",
        generation=generation,
        sim_tick=sequence - 1,
        sim_time_s=sim_time_s,
        articulations=(),
        rigids=(
            RigidRenderState(
                entity_id="objects.box",
                position_m=(0.0, 0.0, 0.0),
                orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
                linear_velocity_m_s=(0.0, 0.0, 0.0),
                angular_velocity_rad_s=(0.0, 0.0, 0.0),
            ),
        ),
        particle_fluids=(),
        estimated_size_bytes=1024,
        geometry_states=(GeometryRenderState("geometry.box", (sim_time_s, 0., 0.), (0., 0., 0., 1.)),),
    )


def test_geometry_capture_writes_one_index_asset_and_dynamic_transform_query() -> None:
    service = _GeometryService()
    bundle = asyncio.run(capture_geometry_assets(service))

    assert bundle.entry_count == 1
    assert len(bundle.assets) == 1
    asset = bundle.assets[0]
    assert asset.asset_id == SCENE_GEOMETRY_INDEX_ASSET_ID
    index = json.loads(zlib.decompress(asset.payload))
    assert index["selected_purpose"] == "visual"
    assert index["entries"][0]["inline"]["size_xyz_m"] == [0.2, 0.3, 0.4]
    assert index["entries"][0]["initial_world_pose"]["xyz_m"] == [1.0, 2.0, 3.0]
    assert bundle.transform_query.motion_classes == (
        GeometryMotionClass.DYNAMIC,
        GeometryMotionClass.KINEMATIC,
    )
    assert bundle.transform_query.purposes == (GeometryPurpose.VISUAL,)


def test_render_state_translator_respects_independent_geometry_rate_and_generation() -> None:
    service = _TransformGeometryService()
    translator = RenderStateTranslator(
        geometry_ids=("geometry.box",), world_frame_id="world",
        render_state_enabled=True, render_state_rate_hz=30.0,
        geometry_enabled=True, geometry_rate_hz=5.0,
    )

    emissions = (
        translator(_render_envelope(1, 0.0)),
        translator(_render_envelope(2, 0.1)),
        translator(_render_envelope(3, 0.2)),
        translator(_render_envelope(4, 0.4)),
        translator(_render_envelope(5, 0.0, generation=2)),
    )

    captures = []
    for emission in emissions:
        payload = emission.capture.payload
        assert hasattr(payload, "value")
        capture = payload.value
        assert isinstance(capture, RenderStateCapture)
        captures.append(capture.geometry_transforms)

    assert [capture is not None for capture in captures] == [True, False, True, True, True]
    assert service.calls == []


def test_mesh_geometry_is_bounded_compressed_and_referenced_by_the_index() -> None:
    service = _MeshGeometryService()
    bundle = asyncio.run(capture_geometry_assets(service))

    assert len(bundle.assets) == 2
    resource, index_asset = bundle.assets
    assert resource.asset_id.startswith("scene.geometry.resource.")
    assert zlib.decompress(resource.payload) == service.raw
    index = json.loads(zlib.decompress(index_asset.payload))
    recorded = index["entries"][0]["resource"]
    assert recorded["sha256"] == hashlib.sha256(service.raw).hexdigest()
    assert recorded["chunks"] == [{"asset_id": resource.asset_id, "raw_length": len(service.raw), "raw_offset": 0}]
    assert service.leases[0].closed is True


def test_mesh_geometry_uses_bounded_batch_resource_operations_when_available() -> None:
    service = _BatchMeshGeometryService()
    bundle = asyncio.run(capture_geometry_assets(service))

    assert service.resolved_ids == ("geometry.triangle",)
    assert service.batch is not None
    assert service.batch.closed is True
    assert len(service.batch.requests) == 1
    requests, max_total_bytes = service.batch.requests[0]
    assert len(requests) == 1
    assert requests[0].geometry_id == "geometry.triangle"
    assert max_total_bytes == len(service.raw)
    assert zlib.decompress(bundle.assets[0].payload) == service.raw
