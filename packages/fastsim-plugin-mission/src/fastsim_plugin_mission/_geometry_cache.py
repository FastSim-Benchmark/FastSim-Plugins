"""Mission-owned immutable mesh cache shared by all solver projections.

Entries are scoped to an authorized capture identity and verified content,
never to a simulator or native solver handle. Fresh descriptor validation is
required before lookup. Local vertices are canonical and unscaled.
"""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
from threading import RLock

from fastsim.api.geometry import (
    GeometryAxisConvention,
    GeometryRepresentation,
    GeometryResourceLeaseDescriptor,
    MeshResourceSchema,
)
from fastsim.api.planning import PlanningCaptureView

Vector3 = tuple[float, float, float]
Triangle = tuple[int, int, int]
_RESOURCE_MESH_CACHE_BYTES = 256 * 1024 * 1024
_RESOURCE_MESH_CACHE_ENTRIES = 4096


@dataclass(frozen=True, slots=True)
class _Mesh:
    vertices: tuple[Vector3, ...]
    triangles: tuple[Triangle, ...]


def _capture_cache_scope(planning: PlanningCaptureView) -> tuple[str, str, int, str, str, str, int]:
    return (
        planning.run_id, planning.plan_digest, planning.generation, planning.plugin_instance_id,
        planning.session_id, planning.authorization_digest, planning.publication.environment_index,
    )


@dataclass(frozen=True, slots=True)
class _ResourceMeshKey:
    scope: tuple[str, str, int, str, str, str, int]
    sha256: str
    representation: GeometryRepresentation
    schema: MeshResourceSchema
    axis_convention: GeometryAxisConvention


class _ResourceMeshCache:
    """Mission-owned LRU of verified immutable local meshes, never live leases.

    Admission must validate a newly resolved descriptor before each lookup.
    A conservative 256 bytes per vertex/triangle accounts for Python tuple and
    scalar storage, not just the much smaller packed resource payload.
    """

    def __init__(
        self, *, max_bytes: int = _RESOURCE_MESH_CACHE_BYTES, max_entries: int = _RESOURCE_MESH_CACHE_ENTRIES,
    ) -> None:
        if type(max_bytes) is not int or max_bytes <= 0 or type(max_entries) is not int or max_entries <= 0:
            raise ValueError("mesh cache limits must be positive exact integers")
        self._max_bytes = max_bytes
        self._max_entries = max_entries
        self._entries: OrderedDict[_ResourceMeshKey, tuple[_Mesh, int]] = OrderedDict()
        self._retained_bytes = 0
        self._hits = 0
        self._misses = 0
        self._lock = RLock()

    def get(self, key: _ResourceMeshKey) -> _Mesh | None:
        with self._lock:
            value = self._entries.get(key)
            if value is None:
                self._misses += 1
                return None
            self._entries.move_to_end(key)
            self._hits += 1
            return value[0]

    def put(self, key: _ResourceMeshKey, mesh: _Mesh) -> None:
        size = 1024 + 256 * (len(mesh.vertices) + len(mesh.triangles))
        with self._lock:
            if size > self._max_bytes:
                return
            previous = self._entries.pop(key, None)
            if previous is not None:
                self._retained_bytes -= previous[1]
            while self._entries and (
                len(self._entries) >= self._max_entries or self._retained_bytes + size > self._max_bytes
            ):
                _, (_, removed_bytes) = self._entries.popitem(last=False)
                self._retained_bytes -= removed_bytes
            self._entries[key] = (mesh, size)
            self._retained_bytes += size

    def clear(self) -> None:
        with self._lock:
            self._entries.clear()
            self._retained_bytes = 0

    @property
    def stats(self) -> dict[str, int]:
        with self._lock:
            return {
                "hits": self._hits, "misses": self._misses,
                "entries": len(self._entries), "retained_bytes": self._retained_bytes,
            }


def _resource_mesh_key(planning: PlanningCaptureView, descriptor: GeometryResourceLeaseDescriptor) -> _ResourceMeshKey:
    assert type(descriptor.schema) is MeshResourceSchema
    return _ResourceMeshKey(
        _capture_cache_scope(planning),
        descriptor.sha256, descriptor.representation, descriptor.schema, descriptor.axis_convention,
    )
