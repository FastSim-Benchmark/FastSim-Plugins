"""Opt-in projection of public ``scene.geometry@2`` values into portable FSR assets."""

from __future__ import annotations

import dataclasses
import hashlib
import json
import zlib
from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
from types import MappingProxyType
from typing import Any

from fastsim.api.geometry import (
    GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryQuery,
    GeometryResourceReadRequest,
    GeometryResourceReadResult,
)

from .model import EmbeddedAsset

SCENE_GEOMETRY_INDEX_ASSET_ID = "scene.geometry.index"
SCENE_GEOMETRY_INDEX_SCHEMA = "fastsim-scene-geometry/1"
SCENE_GEOMETRY_INDEX_CODEC = "fastsim-scene-geometry-zlib-json-v1"
SCENE_GEOMETRY_CHUNK_CODEC = "fastsim-scene-geometry-zlib-v1"
_RESOURCE_CHUNK_BYTES = 32 << 20
_MAX_FSR_ASSET_BYTES = 64 << 20


@dataclass(frozen=True, slots=True)
class GeometryCaptureBundle:
    assets: tuple[EmbeddedAsset, ...]
    transform_query: GeometryQuery
    entry_count: int
    geometry_ids: tuple[str, ...]
    world_frame_id: str


async def capture_geometry_assets(service: object) -> GeometryCaptureBundle:
    """Capture one catalog, initial poses and deduplicated raw geometry resources."""

    selected_purpose = GeometryPurpose.VISUAL
    query = GeometryQuery(purposes=(selected_purpose,))
    catalog = service.catalog(query)  # type: ignore[attr-defined]
    if not catalog.entries:
        selected_purpose = GeometryPurpose.COLLISION
        query = GeometryQuery(purposes=(selected_purpose,))
        catalog = service.catalog(query)  # type: ignore[attr-defined]
    if not catalog.entries:
        selected_purpose = GeometryPurpose.PLANNING_PROXY
        query = GeometryQuery(purposes=(selected_purpose,))
        catalog = service.catalog(query)  # type: ignore[attr-defined]
    initial = service.transforms(query)  # type: ignore[attr-defined]
    initial_by_id = {item.geometry_id: item for item in initial.transforms}

    resource_entries: dict[tuple[str, str], Any] = {}
    for entry in catalog.entries:
        if entry.sha256 is not None:
            resource_entries.setdefault((entry.sha256, entry.representation.value), entry)
    resources, resource_assets = await _capture_resources(service, tuple(resource_entries.values()))
    assets: list[EmbeddedAsset] = list(resource_assets)
    entries: list[dict[str, Any]] = []
    for entry in catalog.entries:
        resource = None
        if entry.sha256 is not None:
            resource_key = (entry.sha256, entry.representation.value)
            resource = resources[resource_key]
        transform = initial_by_id.get(entry.geometry_id)
        entries.append(
            {
                "entity_id": entry.entity_id,
                "geometry_id": entry.geometry_id,
                "initial_world_pose": None if transform is None else _pose(transform.world_pose),
                "inline": _portable(entry.inline),
                "link_id": entry.link_id,
                "local_pose": _pose(entry.local_pose),
                "motion_class": entry.motion_class.value,
                "purpose": entry.purpose.value,
                "representation": entry.representation.value,
                "resource": resource,
                "scale_xyz": list(entry.scale_xyz),
            }
        )

    index = {
        "catalog": {
            "catalog_revision": catalog.catalog_revision,
            "content_sha256": catalog.content_sha256,
            "generation": catalog.generation,
            "geometry_revision": catalog.geometry_revision,
            "plan_digest": catalog.plan_digest,
            "run_id": catalog.run_id,
            "world_revision": catalog.world_revision,
        },
        "entries": entries,
        "initial_transform": {
            "generation": initial.generation,
            "sequence": initial.sequence,
            "sim_tick": initial.sim_tick,
            "sim_time_s": initial.sim_time_s,
            "transform_revision": initial.transform_revision,
            "world_frame_id": initial.world_frame_id,
        },
        "schema": SCENE_GEOMETRY_INDEX_SCHEMA,
        "selected_purpose": selected_purpose.value,
    }
    index_payload = zlib.compress(_canonical_json(index), level=1)
    if len(index_payload) > _MAX_FSR_ASSET_BYTES:
        raise RuntimeError("compressed scene geometry index exceeds the 64 MiB FSR asset limit")
    assets.append(
        EmbeddedAsset(
            asset_id=SCENE_GEOMETRY_INDEX_ASSET_ID,
            media_type="application/vnd.fastsim.scene-geometry+json",
            payload_codec=SCENE_GEOMETRY_INDEX_CODEC,
            attributes=MappingProxyType(
                {
                    "entry_count": len(entries),
                    "generation": catalog.generation,
                    "purpose": selected_purpose.value,
                    "schema": SCENE_GEOMETRY_INDEX_SCHEMA,
                }
            ),
            payload=index_payload,
        )
    )
    dynamic_query = GeometryQuery(
        motion_classes=(GeometryMotionClass.DYNAMIC, GeometryMotionClass.KINEMATIC),
        purposes=(selected_purpose,),
    )
    geometry_ids = tuple(sorted(
        entry.geometry_id for entry in catalog.entries
        if entry.motion_class in (GeometryMotionClass.DYNAMIC, GeometryMotionClass.KINEMATIC)
    ))
    return GeometryCaptureBundle(tuple(assets), dynamic_query, len(entries), geometry_ids, initial.world_frame_id)


async def _capture_resources(
    service: object,
    entries: tuple[Any, ...],
) -> tuple[dict[tuple[str, str], Mapping[str, Any]], tuple[EmbeddedAsset, ...]]:
    if not entries:
        return {}, ()
    resolve_many = getattr(service, "resolve_many", None)
    if callable(resolve_many):
        return await _capture_resource_batch(resolve_many, entries)

    resources: dict[tuple[str, str], Mapping[str, Any]] = {}
    assets: list[EmbeddedAsset] = []
    emitted_resource_assets: set[str] = set()
    for entry in entries:
        resource, chunks = await _capture_resource(service, entry)
        resources[(entry.sha256, entry.representation.value)] = resource
        if entry.sha256 not in emitted_resource_assets:
            assets.extend(chunks)
            emitted_resource_assets.add(entry.sha256)
    return resources, tuple(assets)


async def _capture_resource_batch(
    resolve_many: Any,
    entries: tuple[Any, ...],
) -> tuple[dict[tuple[str, str], Mapping[str, Any]], tuple[EmbeddedAsset, ...]]:
    """Read one static catalog through bounded batch authority operations."""

    geometry_ids = tuple(entry.geometry_id for entry in entries)
    batch = await resolve_many(geometry_ids)
    try:
        descriptors = tuple(batch.descriptors)
        descriptor_by_id = {descriptor.geometry_id: descriptor for descriptor in descriptors}
        if len(descriptor_by_id) != len(descriptors) or set(descriptor_by_id) != set(geometry_ids):
            raise RuntimeError("scene geometry batch descriptors differ from the requested resources")

        planned: list[tuple[Any, GeometryResourceReadRequest, int]] = []
        digests: dict[str, Any] = {}
        chunk_refs: dict[str, list[dict[str, Any]]] = {}
        chunks: dict[str, list[EmbeddedAsset]] = {}
        for entry in entries:
            descriptor = descriptor_by_id[entry.geometry_id]
            if descriptor.sha256 != entry.sha256 or descriptor.representation is not entry.representation:
                raise RuntimeError(f"scene geometry resource {entry.geometry_id!r} differs from its catalog entry")
            digests[entry.geometry_id] = hashlib.sha256()
            chunk_refs[entry.geometry_id] = []
            chunks[entry.geometry_id] = []
            offset = 0
            chunk_index = 0
            while offset < descriptor.byte_size:
                length = min(_RESOURCE_CHUNK_BYTES, descriptor.byte_size - offset)
                request = GeometryResourceReadRequest(entry.geometry_id, offset, length)
                planned.append((descriptor, request, chunk_index))
                offset += length
                chunk_index += 1

        next_index = 0
        while next_index < len(planned):
            group_end = next_index
            group_bytes = 0
            while group_end < len(planned):
                request = planned[group_end][1]
                assert request.length is not None
                if group_bytes and group_bytes + request.length > GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES:
                    break
                group_bytes += request.length
                group_end += 1
            requests = tuple(item[1] for item in planned[next_index:group_end])
            results = batch.read_many(requests, max_total_bytes=group_bytes)
            if (
                type(results) is not tuple
                or len(results) != len(requests)
                or any(type(result) is not GeometryResourceReadResult for result in results)
            ):
                raise RuntimeError("scene geometry batch returned invalid ordered read results")
            for result, (descriptor, request, chunk_index) in zip(
                results,
                planned[next_index:group_end],
                strict=True,
            ):
                if result.request != request or len(result.data) != request.length:
                    raise RuntimeError("scene geometry batch returned bytes outside the requested span")
                raw = result.data
                digests[descriptor.geometry_id].update(raw)
                encoded = zlib.compress(raw, level=1)
                asset_id = f"scene.geometry.resource.{descriptor.sha256}.part.{chunk_index}"
                chunks[descriptor.geometry_id].append(
                    EmbeddedAsset(
                        asset_id=asset_id,
                        media_type="application/vnd.fastsim.geometry-resource",
                        payload_codec=SCENE_GEOMETRY_CHUNK_CODEC,
                        attributes=MappingProxyType(
                            {
                                "chunk_index": chunk_index,
                                "geometry_id": descriptor.geometry_id,
                                "raw_length": len(raw),
                                "raw_offset": request.offset,
                                "resource_sha256": descriptor.sha256,
                            }
                        ),
                        payload=encoded,
                    )
                )
                chunk_refs[descriptor.geometry_id].append(
                    {
                        "asset_id": asset_id,
                        "raw_length": len(raw),
                        "raw_offset": request.offset,
                    }
                )
            next_index = group_end

        resources: dict[tuple[str, str], Mapping[str, Any]] = {}
        assets: list[EmbeddedAsset] = []
        emitted_resource_assets: set[str] = set()
        for entry in entries:
            descriptor = descriptor_by_id[entry.geometry_id]
            if digests[entry.geometry_id].hexdigest() != descriptor.sha256:
                raise RuntimeError(f"scene geometry resource {entry.geometry_id!r} differs from its SHA-256")
            resources[(entry.sha256, entry.representation.value)] = _resource_mapping(
                descriptor,
                chunk_refs[entry.geometry_id],
            )
            if descriptor.sha256 not in emitted_resource_assets:
                assets.extend(chunks[entry.geometry_id])
                emitted_resource_assets.add(descriptor.sha256)
        return resources, tuple(assets)
    finally:
        batch.close()


async def _capture_resource(service: object, entry: Any) -> tuple[Mapping[str, Any], tuple[EmbeddedAsset, ...]]:
    lease = await service.resolve(entry.geometry_id, entry.representation)  # type: ignore[attr-defined]
    try:
        descriptor = lease.descriptor
        chunks: list[EmbeddedAsset] = []
        chunk_refs: list[dict[str, Any]] = []
        digest = hashlib.sha256()
        offset = 0
        chunk_index = 0
        while offset < descriptor.byte_size:
            raw = lease.read(offset, min(_RESOURCE_CHUNK_BYTES, descriptor.byte_size - offset))
            if not raw:
                raise RuntimeError(f"scene geometry resource {entry.geometry_id!r} returned an empty chunk")
            digest.update(raw)
            encoded = zlib.compress(raw, level=1)
            asset_id = f"scene.geometry.resource.{descriptor.sha256}.part.{chunk_index}"
            chunks.append(
                EmbeddedAsset(
                    asset_id=asset_id,
                    media_type="application/vnd.fastsim.geometry-resource",
                    payload_codec=SCENE_GEOMETRY_CHUNK_CODEC,
                    attributes=MappingProxyType(
                        {
                            "chunk_index": chunk_index,
                            "geometry_id": descriptor.geometry_id,
                            "raw_length": len(raw),
                            "raw_offset": offset,
                            "resource_sha256": descriptor.sha256,
                        }
                    ),
                    payload=encoded,
                )
            )
            chunk_refs.append(
                {
                    "asset_id": asset_id,
                    "raw_length": len(raw),
                    "raw_offset": offset,
                }
            )
            offset += len(raw)
            chunk_index += 1
        if digest.hexdigest() != descriptor.sha256:
            raise RuntimeError(f"scene geometry resource {entry.geometry_id!r} differs from its SHA-256")
        return _resource_mapping(descriptor, chunk_refs), tuple(chunks)
    finally:
        lease.close()


def _resource_mapping(descriptor: Any, chunks: list[dict[str, Any]]) -> Mapping[str, Any]:
    return {
        "axis_convention": _portable(descriptor.axis_convention),
        "byte_size": descriptor.byte_size,
        "chunks": chunks,
        "content_profile": descriptor.format.value,
        "schema": _portable(descriptor.schema),
        "sha256": descriptor.sha256,
        "units": descriptor.units,
    }


def _pose(value: object) -> dict[str, Any]:
    return {
        "frame_id": value.frame_id,  # type: ignore[attr-defined]
        "quat_xyzw": list(value.quat_xyzw),  # type: ignore[attr-defined]
        "xyz_m": list(value.xyz_m),  # type: ignore[attr-defined]
    }


def _portable(value: object) -> Any:
    if value is None or type(value) in {bool, int, float, str}:
        return value
    if isinstance(value, Enum):
        return value.value
    if dataclasses.is_dataclass(value):
        return {field.name: _portable(getattr(value, field.name)) for field in dataclasses.fields(value)}
    if isinstance(value, tuple | list):
        return [_portable(item) for item in value]
    if isinstance(value, Mapping):
        return {str(key): _portable(item) for key, item in value.items()}
    raise TypeError(f"unsupported portable scene geometry value {type(value).__name__}")


def _canonical_json(value: Mapping[str, Any]) -> bytes:
    return json.dumps(
        value,
        allow_nan=False,
        ensure_ascii=False,
        separators=(",", ":"),
        sort_keys=True,
    ).encode("utf-8")


__all__ = (
    "SCENE_GEOMETRY_CHUNK_CODEC",
    "SCENE_GEOMETRY_INDEX_ASSET_ID",
    "SCENE_GEOMETRY_INDEX_CODEC",
    "SCENE_GEOMETRY_INDEX_SCHEMA",
    "GeometryCaptureBundle",
    "capture_geometry_assets",
)
