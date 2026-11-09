"""Backend-independent CuRobo/world alignment acceptance values.

The real CuRobo adapter is deliberately outside this module.  It supplies native
FK, collision-sphere, and projected-obstacle facts through the protocol below;
this module performs deterministic comparison and produces portable evidence.
"""

from __future__ import annotations

import hashlib
import math
import struct
from collections import OrderedDict
from dataclasses import dataclass, field
from enum import StrEnum
from itertools import product
from typing import Protocol, cast, runtime_checkable

from fastsim_plugin_mission.task.unisolver.core.math import (
    finite_tuple,
    normalize_quaternion,
    rotate_vector,
)

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]
Triangle = tuple[int, int, int]
QuantizedPoint = tuple[int, int, int]
QuantizedTriangle = tuple[QuantizedPoint, QuantizedPoint, QuantizedPoint]


class _Digest(Protocol):
    def update(self, data: bytes, /) -> None: ...


_MAX_LINKS = 4_096
# Include base and payload facts up to the native signed-int16 index capacity.
_MAX_SPHERES = 32_768
# Scene006 has 8,340 non-robot collision elements in its public capture.
# Keep a bounded evidence catalog without truncating scene geometry or weakening
# identity, topology, and selected/excluded partition validation.
_MAX_MESHES = 16_384
_MAX_VERTICES_PER_MESH = 250_000
_MAX_TRIANGLES_PER_MESH = 500_000
_SURFACE_QUANTIZATION_PER_M = 1_000_000.0
_MAX_SURFACE_POINT_CANDIDATES = 4_096
CUROBO_LOADED_COLLISION_SOURCE = "curobo-loaded-collision-checker"


def _name(value: object, label: str) -> str:
    if type(value) is not str or not value.strip() or "\x00" in value:
        raise TypeError(f"{label} must be non-empty text")
    return value.strip()


def _sha256(value: object, label: str) -> str:
    text = _name(value, label)
    if len(text) != 64 or any(character not in "0123456789abcdef" for character in text):
        raise ValueError(f"{label} must be a lowercase SHA-256 digest")
    return text


def _bounded_unique(values: tuple[object, ...], label: str, maximum: int) -> None:
    if type(values) is not tuple or len(values) > maximum:
        raise TypeError(f"{label} must be a bounded tuple")


def _distance(left: Vector3, right: Vector3) -> float:
    return math.sqrt(sum((a - b) ** 2 for a, b in zip(left, right, strict=True)))


def _quaternion_angle(left: Quaternion, right: Quaternion) -> float:
    """Compare normalized rotations without acos cancellation near identity."""
    difference = math.hypot(*(a - b for a, b in zip(left, right, strict=True)))
    total = math.hypot(*(a + b for a, b in zip(left, right, strict=True)))
    # q and -q encode the same rotation; select the shorter quaternion arc.
    return 4.0 * math.atan2(min(difference, total), max(difference, total))


@dataclass(frozen=True, slots=True)
class WorldPose:
    """World pose in metres with a wxyz quaternion."""

    position_m: Vector3
    quaternion_wxyz: Quaternion = (1.0, 0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        position = finite_tuple(self.position_m, length=3, name="world pose position")
        quaternion = normalize_quaternion(self.quaternion_wxyz)
        object.__setattr__(self, "position_m", position)
        object.__setattr__(self, "quaternion_wxyz", quaternion)

    def transform_point(self, point_m: Vector3) -> Vector3:
        point = cast(Vector3, finite_tuple(point_m, length=3, name="local point"))
        rotated = rotate_vector(self.quaternion_wxyz, point)
        return tuple(origin + component for origin, component in zip(self.position_m, rotated, strict=True))  # type: ignore[return-value]


@dataclass(frozen=True, slots=True)
class AlignmentIdentity:
    world_frame_id: str
    model_sha256: str
    joint_layout_sha256: str

    def __post_init__(self) -> None:
        object.__setattr__(self, "world_frame_id", _name(self.world_frame_id, "world_frame_id"))
        object.__setattr__(self, "model_sha256", _sha256(self.model_sha256, "model_sha256"))
        object.__setattr__(
            self,
            "joint_layout_sha256",
            _sha256(self.joint_layout_sha256, "joint_layout_sha256"),
        )


@dataclass(frozen=True, slots=True)
class LinkPoseFact:
    link_id: str
    world_pose: WorldPose

    def __post_init__(self) -> None:
        object.__setattr__(self, "link_id", _name(self.link_id, "link_id"))
        if not isinstance(self.world_pose, WorldPose):
            raise TypeError("link world_pose must be a WorldPose")


@dataclass(frozen=True, slots=True)
class CollisionSphereTemplate:
    """One CuRobo collision sphere expressed in its physical link frame."""

    sphere_id: str
    link_id: str
    center_link_m: Vector3
    radius_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "sphere_id", _name(self.sphere_id, "sphere_id"))
        object.__setattr__(self, "link_id", _name(self.link_id, "sphere link_id"))
        object.__setattr__(
            self,
            "center_link_m",
            finite_tuple(self.center_link_m, length=3, name="sphere link center"),
        )
        radius = float(self.radius_m)
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError("sphere radius_m must be finite and positive")
        object.__setattr__(self, "radius_m", radius)


@dataclass(frozen=True, slots=True)
class WorldCollisionSphere:
    sphere_id: str
    link_id: str
    center_world_m: Vector3
    radius_m: float

    def __post_init__(self) -> None:
        object.__setattr__(self, "sphere_id", _name(self.sphere_id, "sphere_id"))
        object.__setattr__(self, "link_id", _name(self.link_id, "sphere link_id"))
        object.__setattr__(
            self,
            "center_world_m",
            finite_tuple(self.center_world_m, length=3, name="sphere world center"),
        )
        radius = float(self.radius_m)
        if not math.isfinite(radius) or radius <= 0.0:
            raise ValueError("sphere radius_m must be finite and positive")
        object.__setattr__(self, "radius_m", radius)


def collision_sphere_set_sha256(
    spheres: tuple[CollisionSphereTemplate, ...],
) -> str:
    """Digest ordered link-local sphere values without CuRobo tensor identity."""

    values = tuple(spheres)
    if any(not isinstance(item, CollisionSphereTemplate) for item in values):
        raise TypeError("sphere digest requires CollisionSphereTemplate values")
    digest = hashlib.sha256(b"fastsim-curobo-attached-sphere-set-v1\0")
    digest.update(len(values).to_bytes(8, "big"))
    for sphere in values:
        _update_digest_text(digest, sphere.sphere_id)
        _update_digest_text(digest, sphere.link_id)
        digest.update(struct.pack(">4d", *sphere.center_link_m, sphere.radius_m))
    return digest.hexdigest()


@dataclass(frozen=True, slots=True)
class ExpectedAttachedObject:
    """Mission-side identity expected from central attachment/world facts."""

    object_id: str
    geometry_sha256: str
    attachment_revision: int
    anchor_link_id: str
    anchor_world_pose: WorldPose
    link_from_object: WorldPose

    def __post_init__(self) -> None:
        object.__setattr__(self, "object_id", _name(self.object_id, "expected attached object_id"))
        object.__setattr__(
            self,
            "geometry_sha256",
            _sha256(self.geometry_sha256, "expected attached geometry_sha256"),
        )
        revision = int(self.attachment_revision)
        if revision < 0:
            raise ValueError("expected attachment revision must be non-negative")
        object.__setattr__(self, "attachment_revision", revision)
        object.__setattr__(
            self,
            "anchor_link_id",
            _name(self.anchor_link_id, "expected attached anchor_link_id"),
        )
        if not isinstance(self.anchor_world_pose, WorldPose):
            raise TypeError("expected anchor_world_pose must be a typed pose fact")
        if not isinstance(self.link_from_object, WorldPose):
            raise TypeError("expected link_from_object must be a typed transform fact")


@dataclass(frozen=True, slots=True)
class AttachedCollisionSphereAttestation:
    """Mission-owned proof for one fitted payload sphere set.

    Base robot spheres remain in :class:`CuroboAlignmentFacts.collision_spheres`.
    Keeping attached spheres in this separate, digest-bound fact prevents a
    payload from being silently counted as authored robot geometry.
    """

    object_id: str
    geometry_sha256: str
    fit_mesh_sha256: str
    attachment_revision: int
    world_frame_id: str
    anchor_link_id: str
    sphere_link_id: str
    link_from_object: WorldPose
    anchor_world_pose: WorldPose
    sphere_link_world_pose: WorldPose
    requested_mode: str
    requested_budget: int | None
    actual_count: int
    configured_capacity: int
    fallback_used: bool
    used_convex_hull: bool
    fit_type: str
    seed: int
    local_spheres: tuple[CollisionSphereTemplate, ...]
    world_spheres: tuple[WorldCollisionSphere, ...]
    sphere_set_sha256: str
    coverage: float
    protrusion: float
    protrusion_mean_m: float
    max_uncovered_gap_m: float
    protrusion_p95_m: float
    surface_gap_mean_m: float
    surface_gap_p95_m: float
    volume_ratio: float
    full_volume_covered: bool = False
    verified_max_protrusion_m: float | None = None
    rim_contour_covered: bool = False
    rim_verified_margin_m: float | None = None

    def __post_init__(self) -> None:
        if type(self.full_volume_covered) is not bool:
            raise ValueError("attached full_volume_covered must be a bool")
        if self.fit_type == "bounded":
            value = self.verified_max_protrusion_m
            if (not self.full_volume_covered or value is None or type(value) not in (int, float)
                    or not math.isfinite(value) or value < 0):
                raise ValueError("bounded attached spheres require a full-volume/outward certificate")
        elif self.full_volume_covered or self.verified_max_protrusion_m is not None:
            raise ValueError("approximate fitting cannot claim bounded full-volume coverage")
        if type(self.rim_contour_covered) is not bool:
            raise ValueError("attached rim_contour_covered must be a bool")
        if self.fit_type == "rim":
            value = self.rim_verified_margin_m
            if (self.rim_contour_covered is not True or value is None or type(value) not in (int, float)
                    or not math.isfinite(value) or value <= 0):
                raise ValueError("rim attached spheres require a positive outer-contour coverage certificate")
        elif self.rim_contour_covered or self.rim_verified_margin_m is not None:
            raise ValueError("only rim fitting may claim certified outer-contour coverage")
        object.__setattr__(self, "object_id", _name(self.object_id, "attached object_id"))
        object.__setattr__(
            self,
            "geometry_sha256",
            _sha256(self.geometry_sha256, "attached geometry_sha256"),
        )
        object.__setattr__(
            self,
            "fit_mesh_sha256",
            _sha256(self.fit_mesh_sha256, "attached fit_mesh_sha256"),
        )
        revision = int(self.attachment_revision)
        if revision < 0:
            raise ValueError("attached attachment_revision must be non-negative")
        object.__setattr__(self, "attachment_revision", revision)
        object.__setattr__(
            self,
            "world_frame_id",
            _name(self.world_frame_id, "attached world_frame_id"),
        )
        object.__setattr__(
            self,
            "anchor_link_id",
            _name(self.anchor_link_id, "attached anchor_link_id"),
        )
        object.__setattr__(
            self,
            "sphere_link_id",
            _name(self.sphere_link_id, "attached sphere_link_id"),
        )
        if not isinstance(self.anchor_world_pose, WorldPose) or not isinstance(
            self.sphere_link_world_pose,
            WorldPose,
        ):
            raise TypeError("attached anchor and sphere-link poses must be WorldPose values")
        if not isinstance(self.link_from_object, WorldPose):
            raise TypeError("attached link_from_object must be a typed transform fact")
        requested_mode = _name(
            self.requested_mode,
            "attached requested_mode",
        )
        requested_budget = self.requested_budget
        if requested_mode == "auto":
            if requested_budget is not None:
                raise ValueError("auto-fit attachment attestation cannot declare a requested budget")
        elif requested_mode == "explicit_budget":
            if type(requested_budget) is not int or requested_budget < 1:
                raise ValueError("explicit-budget attachment attestation requires a positive requested budget")
        else:
            raise ValueError("attached sphere attestation requested_mode is unsupported")
        actual_count = int(self.actual_count)
        configured_capacity = int(self.configured_capacity)
        if (
            type(self.actual_count) is not int
            or type(self.configured_capacity) is not int
            or actual_count < 1
            or configured_capacity < actual_count
        ):
            raise ValueError("attached sphere count/capacity attestation is invalid")
        if requested_mode == "explicit_budget":
            assert requested_budget is not None
            if actual_count > requested_budget or configured_capacity < requested_budget:
                raise ValueError("explicit-budget attachment count and budget must fit its configured capacity")
        if type(self.fallback_used) is not bool or type(self.used_convex_hull) is not bool:
            raise TypeError("attached sphere algorithm flags must be bool values")
        fit_type = _name(self.fit_type, "attached fit_type")
        if fit_type not in ("fast", "bounded", "rim"):
            raise ValueError("attached sphere attestation must identify a supported public fit type")
        if fit_type == "rim" and (
            requested_mode != "explicit_budget" or requested_budget is None
            or not 4 <= actual_count == requested_budget <= 50
            or self.fallback_used or self.used_convex_hull
        ):
            raise ValueError(
                "rim attachment requires explicit 4..50 spheres without source-hull replacement or fallback"
            )
        if type(self.seed) is not int:
            raise TypeError("attached sphere seed must be an int")
        local = tuple(self.local_spheres)
        world = tuple(self.world_spheres)
        if len(local) != actual_count or len(world) != actual_count:
            raise ValueError("attached sphere attestation count must match local/world spheres")
        if any(not isinstance(item, CollisionSphereTemplate) for item in local) or any(
            not isinstance(item, WorldCollisionSphere) for item in world
        ):
            raise TypeError("attached sphere attestation contains invalid sphere facts")
        local_by_id = {item.sphere_id: item for item in local}
        world_by_id = {item.sphere_id: item for item in world}
        if len(local_by_id) != len(local) or set(local_by_id) != set(world_by_id):
            raise ValueError("attached local/world sphere IDs must close exactly")
        if any(item.link_id != self.sphere_link_id for item in local) or any(
            item.link_id != self.sphere_link_id for item in world
        ):
            raise ValueError("attached spheres must belong only to the configured sphere link")
        object.__setattr__(
            self,
            "sphere_set_sha256",
            _sha256(self.sphere_set_sha256, "attached sphere_set_sha256"),
        )
        if self.sphere_set_sha256 != collision_sphere_set_sha256(local):
            raise ValueError("attached sphere_set_sha256 does not match local sphere facts")
        anchor_position_error = _distance(
            self.anchor_world_pose.position_m,
            self.sphere_link_world_pose.position_m,
        )
        anchor_angle_error = _quaternion_angle(
            self.anchor_world_pose.quaternion_wxyz,
            self.sphere_link_world_pose.quaternion_wxyz,
        )
        if anchor_position_error > 1.0e-5 or anchor_angle_error > 1.0e-6:
            raise ValueError("attached_object FK does not close against its authored anchor")
        for sphere_id, template in local_by_id.items():
            observed = world_by_id[sphere_id]
            expected_center = self.sphere_link_world_pose.transform_point(template.center_link_m)
            if (
                _distance(expected_center, observed.center_world_m) > 1.0e-5
                or abs(template.radius_m - observed.radius_m) > 1.0e-6
            ):
                raise ValueError("attached link-local spheres do not close through public FK")
        coverage = float(self.coverage)
        protrusion = float(self.protrusion)
        protrusion_mean = float(self.protrusion_mean_m)
        max_gap = float(self.max_uncovered_gap_m)
        protrusion_p95 = float(self.protrusion_p95_m)
        surface_gap_mean = float(self.surface_gap_mean_m)
        surface_gap_p95 = float(self.surface_gap_p95_m)
        volume_ratio = float(self.volume_ratio)
        if (
            not math.isfinite(coverage)
            or not 0.0 <= coverage <= 1.0
            or not math.isfinite(protrusion)
            or not 0.0 <= protrusion <= 1.0
            or not math.isfinite(protrusion_mean)
            or protrusion_mean < 0.0
            or not math.isfinite(max_gap)
            or max_gap < 0.0
            or not math.isfinite(protrusion_p95)
            or protrusion_p95 < 0.0
            or not math.isfinite(surface_gap_mean)
            or surface_gap_mean < 0.0
            or not math.isfinite(surface_gap_p95)
            or surface_gap_p95 < 0.0
            or not math.isfinite(volume_ratio)
            or volume_ratio < 0.0
        ):
            raise ValueError("attached sphere fit metrics are invalid")
        object.__setattr__(self, "local_spheres", local)
        object.__setattr__(self, "world_spheres", world)
        object.__setattr__(self, "requested_mode", requested_mode)
        object.__setattr__(self, "requested_budget", requested_budget)
        object.__setattr__(self, "actual_count", actual_count)
        object.__setattr__(self, "configured_capacity", configured_capacity)
        object.__setattr__(self, "fit_type", fit_type)
        object.__setattr__(self, "coverage", coverage)
        object.__setattr__(self, "protrusion", protrusion)
        object.__setattr__(self, "protrusion_mean_m", protrusion_mean)
        object.__setattr__(self, "max_uncovered_gap_m", max_gap)
        object.__setattr__(self, "protrusion_p95_m", protrusion_p95)
        object.__setattr__(self, "surface_gap_mean_m", surface_gap_mean)
        object.__setattr__(self, "surface_gap_p95_m", surface_gap_p95)
        object.__setattr__(self, "volume_ratio", volume_ratio)


def _quantized_surface_point(vertex: Vector3) -> QuantizedPoint:
    try:
        float32 = tuple(struct.unpack("<f", struct.pack("<f", float(value)))[0] for value in vertex)
        point = tuple(round(value * _SURFACE_QUANTIZATION_PER_M) for value in float32)
        struct.pack(">3q", *point)
    except (OverflowError, struct.error) as error:
        raise ValueError("mesh values exceed canonical surface bounds") from error
    return cast(QuantizedPoint, point)


def _canonical_triangle_surface(
    vertices: tuple[Vector3, ...],
    triangles: tuple[Triangle, ...],
) -> tuple[QuantizedTriangle, ...]:
    surface: set[QuantizedTriangle] = set()
    # Shared vertices have identical float32/quantization semantics in every face.
    # Populate lazily so unreferenced vertices retain their existing semantics.
    quantized: dict[int, QuantizedPoint] = {}
    for triangle in triangles:
        for index in triangle:
            if index not in quantized:
                quantized[index] = _quantized_surface_point(vertices[index])
        points = cast(
            QuantizedTriangle,
            tuple(quantized[index] for index in triangle),
        )
        first, second, third = points
        edge_a = tuple(second[index] - first[index] for index in range(3))
        edge_b = tuple(third[index] - first[index] for index in range(3))
        cross = (
            edge_a[1] * edge_b[2] - edge_a[2] * edge_b[1],
            edge_a[2] * edge_b[0] - edge_a[0] * edge_b[2],
            edge_a[0] * edge_b[1] - edge_a[1] * edge_b[0],
        )
        if len(set(points)) != 3 or cross == (0, 0, 0):
            continue
        surface.add(
            min(
                points,
                (points[1], points[2], points[0]),
                (points[2], points[0], points[1]),
            )
        )
    if not surface:
        raise ValueError("mesh has no canonical collision surface")
    return tuple(sorted(surface))


def canonical_triangle_surface_sha256(
    vertices: tuple[Vector3, ...],
    triangles: tuple[Triangle, ...],
) -> str:
    """Hash collision-equivalent triangles independent of raw mesh topology.

    Coordinates first follow float32 native semantics and are quantized to one
    micrometre. Vertex IDs, face order, same-winding duplicate faces, and
    degenerate faces do not participate. Cyclic rotations are equivalent, while
    reversed winding remains distinct because collision sign can depend on it.
    """

    surface = _canonical_triangle_surface(vertices, triangles)
    digest = hashlib.sha256(b"fastsim-oriented-triangle-surface-v2\0")
    digest.update(struct.pack(">Q", len(surface)))
    for triangle in surface:
        digest.update(struct.pack(">9q", *(value for point in triangle for value in point)))
    return digest.hexdigest()


def _oriented_triangle_distance_q(
    expected: QuantizedTriangle,
    observed: QuantizedTriangle,
) -> int:
    best = 2**63 - 1
    for offset in range(3):
        distance = max(
            abs(expected[vertex_index][axis] - observed[(vertex_index + offset) % 3][axis])
            for axis in range(3)
            for vertex_index in range(3)
        )
        best = min(best, distance)
    return best


def _triangle_centroid_cell(
    triangle: QuantizedTriangle,
    cell_width_q: int,
) -> QuantizedPoint:
    return cast(
        QuantizedPoint,
        tuple(sum(point[axis] for point in triangle) // cell_width_q for axis in range(3)),
    )


def oriented_triangle_surfaces_within_tolerance(
    expected_vertices: tuple[Vector3, ...],
    expected_triangles: tuple[Triangle, ...],
    observed_vertices: tuple[Vector3, ...],
    observed_triangles: tuple[Triangle, ...],
    *,
    tolerance_m: float,
) -> bool:
    """Compare oriented collision surfaces without depending on raw topology.

    The comparison is symmetric and preserves winding. Exact duplicates may be
    merged, while every retained triangle must have a cyclically corresponding
    triangle within ``tolerance_m`` on every coordinate (an L-infinity bound).
    """

    tolerance = float(tolerance_m)
    if not math.isfinite(tolerance) or tolerance <= 0.0:
        raise ValueError("surface tolerance_m must be finite and positive")
    tolerance_q = round(tolerance * _SURFACE_QUANTIZATION_PER_M)
    if tolerance_q < 1:
        raise ValueError("surface tolerance_m must be at least one micrometre")
    expected = _canonical_triangle_surface(expected_vertices, expected_triangles)
    observed = _canonical_triangle_surface(observed_vertices, observed_triangles)
    if expected == observed:
        return True
    cell_width_q = 3 * tolerance_q

    def directed(
        source: tuple[QuantizedTriangle, ...],
        target: tuple[QuantizedTriangle, ...],
    ) -> bool:
        buckets: dict[QuantizedPoint, list[QuantizedTriangle]] = {}
        for triangle in target:
            buckets.setdefault(
                _triangle_centroid_cell(triangle, cell_width_q),
                [],
            ).append(triangle)
        for triangle in source:
            cell = _triangle_centroid_cell(triangle, cell_width_q)
            if not any(
                _oriented_triangle_distance_q(triangle, candidate) <= tolerance_q
                for offsets in product((-1, 0, 1), repeat=3)
                for candidate in buckets.get(
                    cast(
                        QuantizedPoint,
                        tuple(cell[axis] + offsets[axis] for axis in range(3)),
                    ),
                    (),
                )
            ):
                return False
        return True

    return directed(expected, observed) and directed(observed, expected)


@dataclass(frozen=True, slots=True)
class _SurfaceComparison:
    expected_vertices: tuple[Vector3, ...]
    expected_triangles: tuple[Triangle, ...]
    observed_vertices: tuple[Vector3, ...]
    observed_triangles: tuple[Triangle, ...]
    tolerance_m: float


class _OrientedSurfaceCache:
    """Bounded memoization of pure comparisons of frozen geometry arrays.

    Callers serialize access and supply validated immutable scalar tuples.
    Each lookup compares fresh arrays, including every vertex and face, with
    the previous inputs. This retains no checker, pose or readback attestation;
    current native IDs, storage, dimensions and poses still need validation.
    """

    def __init__(self, *, max_bytes: int = 256 * 1024 * 1024, max_entries: int = 4096) -> None:
        if type(max_bytes) is not int or max_bytes <= 0 or type(max_entries) is not int or max_entries <= 0:
            raise ValueError("surface cache limits must be positive exact integers")
        self._max_bytes = max_bytes
        self._max_entries = max_entries
        self._entries: OrderedDict[str, tuple[_SurfaceComparison, int]] = OrderedDict()
        self._retained_bytes = 0

    def matches(
        self,
        geometry_id: str,
        expected_vertices: tuple[Vector3, ...],
        expected_triangles: tuple[Triangle, ...],
        observed_vertices: tuple[Vector3, ...],
        observed_triangles: tuple[Triangle, ...],
        *,
        tolerance_m: float,
    ) -> bool:
        inputs = _SurfaceComparison(
            expected_vertices, expected_triangles, observed_vertices, observed_triangles, tolerance_m,
        )
        previous = self._entries.get(geometry_id)
        if previous is not None and previous[0] == inputs:
            self._entries.move_to_end(geometry_id)
            return True
        if not oriented_triangle_surfaces_within_tolerance(
            expected_vertices, expected_triangles, observed_vertices, observed_triangles, tolerance_m=tolerance_m,
        ):
            return False
        size = 1024 + 256 * sum(len(values) for values in (
            expected_vertices, expected_triangles, observed_vertices, observed_triangles,
        ))
        previous = self._entries.pop(geometry_id, None)
        if previous is not None:
            self._retained_bytes -= previous[1]
        if size <= self._max_bytes:
            while self._entries and (
                len(self._entries) >= self._max_entries or self._retained_bytes + size > self._max_bytes
            ):
                _, (_, removed) = self._entries.popitem(last=False)
                self._retained_bytes -= removed
            self._entries[geometry_id] = (inputs, size)
            self._retained_bytes += size
        return True

    def clear(self) -> None:
        self._entries.clear()
        self._retained_bytes = 0


@dataclass(frozen=True, slots=True)
class WorldMeshProjection:
    """Asset-pinned world mesh with a derived projection-content digest."""

    geometry_id: str
    mesh_sha256: str
    vertices_world_m: tuple[Vector3, ...]
    triangles: tuple[Triangle, ...]
    content_sha256: str = field(init=False)

    def __post_init__(self) -> None:
        object.__setattr__(self, "geometry_id", _name(self.geometry_id, "geometry_id"))
        object.__setattr__(self, "mesh_sha256", _sha256(self.mesh_sha256, "mesh_sha256"))
        vertices = tuple(
            cast(Vector3, finite_tuple(vertex, length=3, name="mesh vertex")) for vertex in self.vertices_world_m
        )
        triangles = tuple(cast(Triangle, tuple(int(index) for index in triangle)) for triangle in self.triangles)
        if not vertices or len(vertices) > _MAX_VERTICES_PER_MESH:
            raise ValueError("mesh vertices must be non-empty and bounded")
        if not triangles or len(triangles) > _MAX_TRIANGLES_PER_MESH:
            raise ValueError("mesh triangles must be non-empty and bounded")
        if any(
            len(triangle) != 3 or any(index < 0 or index >= len(vertices) for index in triangle)
            for triangle in triangles
        ):
            raise ValueError("mesh triangles contain invalid vertex indices")
        object.__setattr__(self, "vertices_world_m", vertices)
        object.__setattr__(self, "triangles", triangles)
        object.__setattr__(
            self,
            "content_sha256",
            canonical_triangle_surface_sha256(vertices, triangles),
        )


@dataclass(frozen=True, slots=True)
class SimulationAlignmentFacts:
    identity: AlignmentIdentity
    joint_state_sha256: str
    solver_root_world_pose: WorldPose
    link_world_poses: tuple[LinkPoseFact, ...]
    sphere_templates: tuple[CollisionSphereTemplate, ...]
    expected_obstacle_ids: tuple[str, ...]
    obstacle_meshes: tuple[WorldMeshProjection, ...]
    expected_attachments: tuple[ExpectedAttachedObject, ...] = ()

    def __post_init__(self) -> None:
        if not isinstance(self.identity, AlignmentIdentity):
            raise TypeError("simulation identity must be an AlignmentIdentity")
        object.__setattr__(
            self,
            "joint_state_sha256",
            _sha256(self.joint_state_sha256, "joint_state_sha256"),
        )
        if not isinstance(self.solver_root_world_pose, WorldPose):
            raise TypeError("simulation solver root must be a WorldPose")
        _validate_fact_tuple(self.link_world_poses, LinkPoseFact, "simulation links", _MAX_LINKS, "link_id")
        _validate_fact_tuple(
            self.sphere_templates,
            CollisionSphereTemplate,
            "sphere templates",
            _MAX_SPHERES,
            "sphere_id",
        )
        expected = tuple(_name(item, "expected obstacle id") for item in self.expected_obstacle_ids)
        if expected != tuple(sorted(set(expected))) or len(expected) > _MAX_MESHES:
            raise ValueError(
                "expected obstacle IDs must be a sorted unique bounded tuple "
                f"(count={len(expected)}, unique={len(set(expected))}, limit={_MAX_MESHES})"
            )
        object.__setattr__(self, "expected_obstacle_ids", expected)
        _validate_fact_tuple(
            self.obstacle_meshes,
            WorldMeshProjection,
            "simulation obstacle meshes",
            _MAX_MESHES,
            "geometry_id",
        )
        available = {mesh.geometry_id for mesh in self.obstacle_meshes}
        if not set(expected) <= available:
            raise ValueError("expected obstacle IDs require simulation mesh facts")
        expected_attachments = tuple(self.expected_attachments)
        if any(not isinstance(item, ExpectedAttachedObject) for item in expected_attachments):
            raise TypeError("expected_attachments must contain Mission attachment facts")
        object_ids = tuple(item.object_id for item in expected_attachments)
        if object_ids != tuple(sorted(set(object_ids))):
            raise ValueError("expected_attachments must be sorted and unique by object_id")
        object.__setattr__(self, "expected_attachments", expected_attachments)


@dataclass(frozen=True, slots=True)
class LoadedObstaclePoseAttestation:
    """Bounded numeric evidence for one loaded-checker pose snapshot."""

    obstacle_count: int
    position_float32_ulp_multiplier: int
    position_linf_error_p50_m: float
    position_linf_error_p95_m: float
    position_linf_error_p99_m: float
    position_linf_error_max_m: float
    position_axis_abs_max_m: Vector3
    position_euclidean_error_max_m: float
    angle_error_max_rad: float
    position_limit_min_m: float
    position_limit_max_m: float
    worst_geometry_id: str
    worst_position_delta_m: Vector3
    worst_position_scale_m: float
    worst_position_float32_ulp_m: float
    worst_position_limit_m: float

    def __post_init__(self) -> None:
        if type(self.obstacle_count) is not int or self.obstacle_count <= 0:
            raise ValueError("loaded pose attestation obstacle_count must be positive")
        if type(self.position_float32_ulp_multiplier) is not int or self.position_float32_ulp_multiplier <= 0:
            raise ValueError("loaded pose attestation ULP multiplier must be positive")
        axis_maxima = finite_tuple(
            self.position_axis_abs_max_m,
            length=3,
            name="loaded pose axis maxima",
        )
        worst_delta = finite_tuple(
            self.worst_position_delta_m,
            length=3,
            name="loaded pose worst delta",
        )
        object.__setattr__(self, "position_axis_abs_max_m", axis_maxima)
        object.__setattr__(self, "worst_position_delta_m", worst_delta)
        object.__setattr__(
            self,
            "worst_geometry_id",
            _name(self.worst_geometry_id, "loaded pose worst geometry_id"),
        )
        nonnegative = (
            "position_linf_error_p50_m",
            "position_linf_error_p95_m",
            "position_linf_error_p99_m",
            "position_linf_error_max_m",
            "position_euclidean_error_max_m",
            "angle_error_max_rad",
        )
        positive = (
            "position_limit_min_m",
            "position_limit_max_m",
            "worst_position_scale_m",
            "worst_position_float32_ulp_m",
            "worst_position_limit_m",
        )
        for field_name in (*nonnegative, *positive):
            value = float(getattr(self, field_name))
            minimum_invalid = value < 0.0 if field_name in nonnegative else value <= 0.0
            if not math.isfinite(value) or minimum_invalid:
                raise ValueError(f"loaded pose attestation {field_name} is invalid")
            object.__setattr__(self, field_name, value)
        if any(value < 0.0 for value in axis_maxima):
            raise ValueError("loaded pose axis maxima must be non-negative")
        if not (
            self.position_linf_error_p50_m
            <= self.position_linf_error_p95_m
            <= self.position_linf_error_p99_m
            <= self.position_linf_error_max_m
        ):
            raise ValueError("loaded pose error percentiles must be ordered")
        if self.position_limit_min_m > self.position_limit_max_m:
            raise ValueError("loaded pose position limits must be ordered")

    def to_dict(self) -> dict[str, object]:
        return {
            "obstacle_count": self.obstacle_count,
            "position_float32_ulp_multiplier": self.position_float32_ulp_multiplier,
            "position_linf_error_p50_m": self.position_linf_error_p50_m,
            "position_linf_error_p95_m": self.position_linf_error_p95_m,
            "position_linf_error_p99_m": self.position_linf_error_p99_m,
            "position_linf_error_max_m": self.position_linf_error_max_m,
            "position_axis_abs_max_m": self.position_axis_abs_max_m,
            "position_euclidean_error_max_m": self.position_euclidean_error_max_m,
            "angle_error_max_rad": self.angle_error_max_rad,
            "position_limit_min_m": self.position_limit_min_m,
            "position_limit_max_m": self.position_limit_max_m,
            "worst_geometry_id": self.worst_geometry_id,
            "worst_position_delta_m": self.worst_position_delta_m,
            "worst_position_scale_m": self.worst_position_scale_m,
            "worst_position_float32_ulp_m": self.worst_position_float32_ulp_m,
            "worst_position_limit_m": self.worst_position_limit_m,
        }


@dataclass(frozen=True, slots=True)
class CuroboAlignmentFacts:
    identity: AlignmentIdentity
    joint_state_sha256: str
    solver_root_world_pose: WorldPose
    link_world_poses: tuple[LinkPoseFact, ...]
    collision_spheres: tuple[WorldCollisionSphere, ...]
    obstacle_meshes: tuple[WorldMeshProjection, ...]
    admitted_obstacle_ids: tuple[str, ...]
    excluded_obstacle_ids: tuple[str, ...]
    source: str = CUROBO_LOADED_COLLISION_SOURCE
    scale_baked: bool = True
    loaded_pose_attestation: LoadedObstaclePoseAttestation | None = None
    attached_spheres: AttachedCollisionSphereAttestation | None = None
    attached_payload_spheres: tuple[AttachedCollisionSphereAttestation, ...] = ()
    compound_payloads: bool = False

    def __post_init__(self) -> None:
        if not isinstance(self.identity, AlignmentIdentity):
            raise TypeError("CuRobo identity must be an AlignmentIdentity")
        object.__setattr__(
            self,
            "joint_state_sha256",
            _sha256(self.joint_state_sha256, "joint_state_sha256"),
        )
        if not isinstance(self.solver_root_world_pose, WorldPose):
            raise TypeError("CuRobo solver root must be a WorldPose")
        if type(self.source) is not str or self.source != CUROBO_LOADED_COLLISION_SOURCE:
            raise ValueError("CuRobo obstacle facts must come from the loaded collision checker")
        if self.scale_baked is not True:
            raise ValueError("CuRobo loaded obstacle vertices must have scale baked")
        _validate_fact_tuple(self.link_world_poses, LinkPoseFact, "CuRobo links", _MAX_LINKS, "link_id")
        _validate_fact_tuple(
            self.collision_spheres,
            WorldCollisionSphere,
            "CuRobo spheres",
            _MAX_SPHERES,
            "sphere_id",
        )
        attachments = self.payload_spheres
        if type(self.compound_payloads) is not bool:
            raise TypeError("compound_payloads must be a bool")
        if len({item.object_id for item in attachments}) != len(attachments):
            raise ValueError("payload attestations must have unique object IDs")
        if len({item.sphere_link_id for item in attachments}) != len(attachments):
            if not self.compound_payloads:
                raise ValueError("independent payload attestations require distinct collision links")
            carriers: dict[str, AttachedCollisionSphereAttestation] = {}
            for item in attachments:
                previous = carriers.setdefault(item.sphere_link_id, item)
                if (item.anchor_link_id != previous.anchor_link_id
                        or item.anchor_world_pose != previous.anchor_world_pose
                        or item.sphere_link_world_pose != previous.sphere_link_world_pose):
                    raise ValueError("compound payload attestations require the same captured carrier")
        base_ids = {item.sphere_id for item in self.collision_spheres}
        for attachment in attachments:
            attached_ids = {item.sphere_id for item in attachment.world_spheres}
            if base_ids & attached_ids:
                raise ValueError("base and attached collision-sphere IDs must be disjoint")
            base_ids.update(attached_ids)
        if len(base_ids) > _MAX_SPHERES:
            raise ValueError("combined base and attached sphere facts exceed the fixed bound")
        _validate_fact_tuple(
            self.obstacle_meshes,
            WorldMeshProjection,
            "CuRobo obstacle meshes",
            _MAX_MESHES,
            "geometry_id",
        )
        admitted = tuple(_name(item, "admitted obstacle id") for item in self.admitted_obstacle_ids)
        excluded = tuple(_name(item, "excluded obstacle id") for item in self.excluded_obstacle_ids)
        if (
            admitted != tuple(sorted(set(admitted)))
            or excluded != tuple(sorted(set(excluded)))
            or set(admitted) & set(excluded)
            or len(admitted) + len(excluded) > _MAX_MESHES
        ):
            raise ValueError("admitted/excluded obstacle IDs must be sorted, unique, disjoint, and bounded")
        if set(admitted) != {mesh.geometry_id for mesh in self.obstacle_meshes}:
            raise ValueError("admitted obstacle IDs must exactly match CuRobo meshes")
        if self.loaded_pose_attestation is not None and (
            not isinstance(
                self.loaded_pose_attestation,
                LoadedObstaclePoseAttestation,
            )
            or self.loaded_pose_attestation.obstacle_count != len(self.obstacle_meshes)
        ):
            raise ValueError("loaded pose attestation must cover every CuRobo obstacle mesh")
        object.__setattr__(self, "admitted_obstacle_ids", admitted)
        object.__setattr__(self, "excluded_obstacle_ids", excluded)

    @property
    def payload_spheres(self) -> tuple[AttachedCollisionSphereAttestation, ...]:
        if type(self.attached_payload_spheres) is not tuple:
            raise TypeError("attached_payload_spheres must be a typed tuple")
        values = (() if self.attached_spheres is None else (self.attached_spheres,)) + self.attached_payload_spheres
        if any(not isinstance(item, AttachedCollisionSphereAttestation) for item in values):
            raise TypeError("attached_spheres must be an attachment attestation")
        return values


def _validate_fact_tuple(
    values: tuple[object, ...],
    value_type: type[object],
    label: str,
    maximum: int,
    id_attribute: str,
) -> None:
    _bounded_unique(values, label, maximum)
    if any(not isinstance(item, value_type) for item in values):
        raise TypeError(f"{label} contain an invalid value")
    ids = tuple(getattr(item, id_attribute) for item in values)
    if len(ids) != len(set(ids)):
        raise ValueError(f"{label} IDs must be unique")


@dataclass(frozen=True, slots=True)
class AlignmentSample:
    sample_id: str
    simulation: SimulationAlignmentFacts
    curobo: CuroboAlignmentFacts

    def __post_init__(self) -> None:
        object.__setattr__(self, "sample_id", _name(self.sample_id, "sample_id"))
        if not isinstance(self.simulation, SimulationAlignmentFacts) or not isinstance(
            self.curobo, CuroboAlignmentFacts
        ):
            raise TypeError("alignment sample requires typed simulation and CuRobo facts")


@dataclass(frozen=True, slots=True)
class AlignmentBatch:
    samples: tuple[AlignmentSample, ...]

    def __post_init__(self) -> None:
        samples = tuple(self.samples)
        if not samples or len(samples) > 1_024 or any(not isinstance(sample, AlignmentSample) for sample in samples):
            raise TypeError("alignment batch requires a non-empty bounded sample tuple")
        ids = tuple(sample.sample_id for sample in samples)
        if len(ids) != len(set(ids)):
            raise ValueError("alignment sample IDs must be unique")
        first = samples[0]
        expected = (first.simulation.identity, first.curobo.identity)
        if any((sample.simulation.identity, sample.curobo.identity) != expected for sample in samples[1:]):
            raise ValueError("all alignment samples must use one immutable model/layout basis")
        object.__setattr__(self, "samples", samples)


@runtime_checkable
class AlignmentFactsProvider(Protocol):
    """Adapter seam for a real simulator/CuRobo v2 integration."""

    def capture_alignment_batch(self, sample_ids: tuple[str, ...]) -> AlignmentBatch: ...


@dataclass(frozen=True, slots=True)
class AlignmentThresholds:
    """Fixed acceptance thresholds; callers cannot weaken them at runtime."""

    root_position_m: float = 1.0e-6
    root_angle_rad: float = 1.0e-6
    link_position_m: float = 2.0e-3
    link_angle_rad: float = math.radians(0.5)
    sphere_center_m: float = 2.0e-3
    sphere_radius_m: float = 1.0e-6
    obstacle_vertex_m: float = 1.0e-3


ALIGNMENT_THRESHOLDS = AlignmentThresholds()


class AlignmentIssueCode(StrEnum):
    IDENTITY_MISMATCH = "identity_mismatch"
    JOINT_STATE_MISMATCH = "joint_state_mismatch"
    ROOT_POSE_MISMATCH = "root_pose_mismatch"
    LINK_FACTS_MISSING = "link_facts_missing"
    LINK_POSE_MISMATCH = "link_pose_mismatch"
    SPHERE_FACTS_MISSING = "sphere_facts_missing"
    SPHERE_LINK_MISSING = "sphere_link_missing"
    SPHERE_MISMATCH = "sphere_mismatch"
    ATTACHMENT_FACTS_MISSING = "attachment_facts_missing"
    ATTACHMENT_IDENTITY_MISMATCH = "attachment_identity_mismatch"
    ATTACHMENT_ANCHOR_POSE_MISMATCH = "attachment_anchor_pose_mismatch"
    ATTACHED_SPHERE_MISMATCH = "attached_sphere_mismatch"
    OBSTACLE_SET_MISMATCH = "obstacle_set_mismatch"
    OBSTACLE_DIGEST_MISMATCH = "obstacle_digest_mismatch"
    OBSTACLE_CONTENT_DIGEST_MISMATCH = "obstacle_content_digest_mismatch"
    OBSTACLE_TOPOLOGY_MISMATCH = "obstacle_topology_mismatch"
    OBSTACLE_VERTEX_MISMATCH = "obstacle_vertex_mismatch"


@dataclass(frozen=True, slots=True)
class AlignmentIssue:
    sample_id: str
    code: AlignmentIssueCode
    subject_id: str
    measured: float | None = None
    limit: float | None = None


@dataclass(frozen=True, slots=True)
class AlignmentMetrics:
    """Alignment maxima, including a thresholded symmetric surface error.

    ``max_obstacle_vertex_error_m`` is the symmetric nearest-vertex maximum over
    unique vertices from the 1 micrometre canonical collision surfaces. The
    fixed 1 mm acceptance neighborhood is evaluated with a spatial hash. A
    surface with no neighbor in that envelope reports a deterministic
    one-quantum-above-limit value rather than a misleading sorted-pair distance.
    """

    max_root_position_error_m: float = 0.0
    max_root_angle_error_rad: float = 0.0
    max_link_position_error_m: float = 0.0
    max_link_angle_error_rad: float = 0.0
    max_sphere_center_error_m: float = 0.0
    max_sphere_radius_error_m: float = 0.0
    max_obstacle_vertex_error_m: float = 0.0
    sample_count: int = 0
    link_count: int = 0
    sphere_count: int = 0
    obstacle_count: int = 0


class AlignmentDisposition(StrEnum):
    ACCEPT = "accept"
    REJECT = "reject"


class AlignmentAlarmState(StrEnum):
    UNKNOWN = "unknown"
    HEALTHY = "healthy"
    FAILED = "failed"


@dataclass(frozen=True, slots=True)
class AlignmentReport:
    disposition: AlignmentDisposition
    metrics: AlignmentMetrics
    issues: tuple[AlignmentIssue, ...]
    diagnostics: tuple[AlignmentIssue, ...]
    model_sha256: str
    joint_layout_sha256: str
    curobo_obstacle_content_sha256: str
    loaded_pose_attestations: tuple[tuple[str, LoadedObstaclePoseAttestation], ...]
    attached_sphere_fit_attestations: tuple[tuple[str, AttachedCollisionSphereAttestation], ...]

    @property
    def accepted(self) -> bool:
        return self.disposition is AlignmentDisposition.ACCEPT


def evaluate_alignment(batch: AlignmentBatch) -> AlignmentReport:
    """Evaluate all poses and reject on any missing, stale, or mismatched fact."""

    if not isinstance(batch, AlignmentBatch):
        raise TypeError("alignment evaluation requires an AlignmentBatch")
    issues: list[AlignmentIssue] = []
    diagnostics: list[AlignmentIssue] = []
    maxima = [0.0] * 7
    counts = [0, 0, 0]
    for sample in batch.samples:
        _evaluate_sample(sample, issues, diagnostics, maxima, counts)
    simulation_identity = batch.samples[0].simulation.identity
    metrics = AlignmentMetrics(
        max_root_position_error_m=maxima[0],
        max_root_angle_error_rad=maxima[1],
        max_link_position_error_m=maxima[2],
        max_link_angle_error_rad=maxima[3],
        max_sphere_center_error_m=maxima[4],
        max_sphere_radius_error_m=maxima[5],
        max_obstacle_vertex_error_m=maxima[6],
        sample_count=len(batch.samples),
        link_count=counts[0],
        sphere_count=counts[1],
        obstacle_count=counts[2],
    )
    return AlignmentReport(
        disposition=(AlignmentDisposition.REJECT if issues else AlignmentDisposition.ACCEPT),
        metrics=metrics,
        issues=tuple(issues),
        diagnostics=tuple(diagnostics),
        model_sha256=simulation_identity.model_sha256,
        joint_layout_sha256=simulation_identity.joint_layout_sha256,
        curobo_obstacle_content_sha256=_curobo_obstacle_content_sha256(batch),
        loaded_pose_attestations=_loaded_pose_attestations(batch),
        attached_sphere_fit_attestations=tuple(
            (sample.sample_id, attached)
            for sample in batch.samples
            for attached in sample.curobo.payload_spheres
        ),
    )


def _curobo_obstacle_content_sha256(batch: AlignmentBatch) -> str:
    digest = hashlib.sha256(b"fastsim-curobo-loaded-obstacle-content-v1\0")
    digest.update(len(batch.samples).to_bytes(8, "big"))
    for sample in batch.samples:
        _update_digest_text(digest, sample.sample_id)
        meshes = tuple(sorted(sample.curobo.obstacle_meshes, key=lambda item: item.geometry_id))
        digest.update(len(meshes).to_bytes(8, "big"))
        for mesh in meshes:
            _update_digest_text(digest, mesh.geometry_id)
            digest.update(bytes.fromhex(mesh.content_sha256))
    return digest.hexdigest()


def _loaded_pose_attestations(
    batch: AlignmentBatch,
) -> tuple[tuple[str, LoadedObstaclePoseAttestation], ...]:
    attestations = tuple(
        (sample.sample_id, sample.curobo.loaded_pose_attestation)
        for sample in batch.samples
        if sample.curobo.loaded_pose_attestation is not None
    )
    if not attestations:
        return ()
    if len(attestations) != len(batch.samples):
        raise ValueError("loaded pose attestation must be present for every alignment sample")
    multipliers = {item.position_float32_ulp_multiplier for _, item in attestations}
    if len(multipliers) != 1:
        raise ValueError("loaded pose attestations use different float32 ULP multipliers")
    return attestations


def _evaluate_sample(
    sample: AlignmentSample,
    issues: list[AlignmentIssue],
    diagnostics: list[AlignmentIssue],
    maxima: list[float],
    counts: list[int],
) -> None:
    simulation = sample.simulation
    curobo = sample.curobo
    if simulation.identity != curobo.identity:
        issues.append(_issue(sample, AlignmentIssueCode.IDENTITY_MISMATCH, "basis"))
    if simulation.joint_state_sha256 != curobo.joint_state_sha256:
        issues.append(_issue(sample, AlignmentIssueCode.JOINT_STATE_MISMATCH, "joint_state"))

    expected_attachments = {item.object_id: item for item in simulation.expected_attachments}
    actual_attachments = {item.object_id: item for item in curobo.payload_spheres}
    missing_attachment_ids = tuple(sorted(set(expected_attachments) ^ set(actual_attachments)))
    for subject in missing_attachment_ids:
        issues.append(
            _issue(
                sample,
                AlignmentIssueCode.ATTACHMENT_FACTS_MISSING,
                subject,
            )
        )
    for object_id in sorted(set(expected_attachments) & set(actual_attachments)):
        expected_attachment = expected_attachments[object_id]
        actual_attachment = actual_attachments[object_id]
        link_position_error = _distance(
            expected_attachment.link_from_object.position_m,
            actual_attachment.link_from_object.position_m,
        )
        link_angle_error = _quaternion_angle(
            expected_attachment.link_from_object.quaternion_wxyz,
            actual_attachment.link_from_object.quaternion_wxyz,
        )
        if (
            expected_attachment.object_id != actual_attachment.object_id
            or expected_attachment.geometry_sha256 != actual_attachment.geometry_sha256
            or expected_attachment.attachment_revision != actual_attachment.attachment_revision
            or expected_attachment.anchor_link_id != actual_attachment.anchor_link_id
            or link_position_error > 1.0e-9
            or link_angle_error > 1.0e-9
        ):
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.ATTACHMENT_IDENTITY_MISMATCH,
                    expected_attachment.object_id,
                    max(link_position_error, link_angle_error),
                    1.0e-9,
                )
            )
        anchor_position_error = _distance(
            expected_attachment.anchor_world_pose.position_m,
            actual_attachment.anchor_world_pose.position_m,
        )
        anchor_angle_error = _quaternion_angle(
            expected_attachment.anchor_world_pose.quaternion_wxyz,
            actual_attachment.anchor_world_pose.quaternion_wxyz,
        )
        maxima[2] = max(maxima[2], anchor_position_error)
        maxima[3] = max(maxima[3], anchor_angle_error)
        if anchor_position_error > ALIGNMENT_THRESHOLDS.link_position_m:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.ATTACHMENT_ANCHOR_POSE_MISMATCH,
                    f"{object_id}:position",
                    anchor_position_error,
                    ALIGNMENT_THRESHOLDS.link_position_m,
                )
            )
        if anchor_angle_error > ALIGNMENT_THRESHOLDS.link_angle_rad:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.ATTACHMENT_ANCHOR_POSE_MISMATCH,
                    f"{object_id}:orientation",
                    anchor_angle_error,
                    ALIGNMENT_THRESHOLDS.link_angle_rad,
                )
            )

    root_position = _distance(
        simulation.solver_root_world_pose.position_m,
        curobo.solver_root_world_pose.position_m,
    )
    root_angle = _quaternion_angle(
        simulation.solver_root_world_pose.quaternion_wxyz,
        curobo.solver_root_world_pose.quaternion_wxyz,
    )
    maxima[0] = max(maxima[0], root_position)
    maxima[1] = max(maxima[1], root_angle)
    if root_position > ALIGNMENT_THRESHOLDS.root_position_m:
        issues.append(
            _issue(
                sample,
                AlignmentIssueCode.ROOT_POSE_MISMATCH,
                "position",
                root_position,
                ALIGNMENT_THRESHOLDS.root_position_m,
            )
        )
    if root_angle > ALIGNMENT_THRESHOLDS.root_angle_rad:
        issues.append(
            _issue(
                sample,
                AlignmentIssueCode.ROOT_POSE_MISMATCH,
                "orientation",
                root_angle,
                ALIGNMENT_THRESHOLDS.root_angle_rad,
            )
        )

    simulation_links = {fact.link_id: fact for fact in simulation.link_world_poses}
    curobo_links = {fact.link_id: fact for fact in curobo.link_world_poses}
    missing_links = tuple(sorted(set(curobo_links) ^ set(simulation_links)))
    if not curobo_links or missing_links:
        issues.extend(
            _issue(sample, AlignmentIssueCode.LINK_FACTS_MISSING, link_id) for link_id in (missing_links or ("*",))
        )
    for link_id in sorted(set(curobo_links) & set(simulation_links)):
        counts[0] += 1
        expected = simulation_links[link_id].world_pose
        actual = curobo_links[link_id].world_pose
        position_error = _distance(expected.position_m, actual.position_m)
        angle_error = _quaternion_angle(expected.quaternion_wxyz, actual.quaternion_wxyz)
        maxima[2] = max(maxima[2], position_error)
        maxima[3] = max(maxima[3], angle_error)
        if position_error > ALIGNMENT_THRESHOLDS.link_position_m:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.LINK_POSE_MISMATCH,
                    link_id,
                    position_error,
                    ALIGNMENT_THRESHOLDS.link_position_m,
                )
            )
        if angle_error > ALIGNMENT_THRESHOLDS.link_angle_rad:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.LINK_POSE_MISMATCH,
                    link_id,
                    angle_error,
                    ALIGNMENT_THRESHOLDS.link_angle_rad,
                )
            )

    templates = {sphere.sphere_id: sphere for sphere in simulation.sphere_templates}
    spheres = {sphere.sphere_id: sphere for sphere in curobo.collision_spheres}
    missing_spheres = tuple(sorted(set(templates) ^ set(spheres)))
    if not templates or missing_spheres:
        issues.extend(
            _issue(sample, AlignmentIssueCode.SPHERE_FACTS_MISSING, sphere_id)
            for sphere_id in (missing_spheres or ("*",))
        )
    for sphere_id in sorted(set(templates) & set(spheres)):
        template = templates[sphere_id]
        sphere = spheres[sphere_id]
        link = simulation_links.get(template.link_id)
        if link is None or sphere.link_id != template.link_id:
            issues.append(_issue(sample, AlignmentIssueCode.SPHERE_LINK_MISSING, sphere_id))
            continue
        counts[1] += 1
        expected_center = link.world_pose.transform_point(template.center_link_m)
        center_error = _distance(expected_center, sphere.center_world_m)
        radius_error = abs(template.radius_m - sphere.radius_m)
        maxima[4] = max(maxima[4], center_error)
        maxima[5] = max(maxima[5], radius_error)
        if center_error > ALIGNMENT_THRESHOLDS.sphere_center_m:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.SPHERE_MISMATCH,
                    sphere_id,
                    center_error,
                    ALIGNMENT_THRESHOLDS.sphere_center_m,
                )
            )
        if radius_error > ALIGNMENT_THRESHOLDS.sphere_radius_m:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.SPHERE_MISMATCH,
                    sphere_id,
                    radius_error,
                    ALIGNMENT_THRESHOLDS.sphere_radius_m,
                )
            )

    for attached in curobo.payload_spheres:
        if attached.world_frame_id != simulation.identity.world_frame_id:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.ATTACHED_SPHERE_MISMATCH,
                    attached.object_id,
                )
            )
        local_by_id = {item.sphere_id: item for item in attached.local_spheres}
        for sphere in attached.world_spheres:
            template = local_by_id[sphere.sphere_id]
            expected_center = attached.sphere_link_world_pose.transform_point(template.center_link_m)
            center_error = _distance(expected_center, sphere.center_world_m)
            radius_error = abs(template.radius_m - sphere.radius_m)
            maxima[4] = max(maxima[4], center_error)
            maxima[5] = max(maxima[5], radius_error)
            counts[1] += 1
            if (
                center_error > ALIGNMENT_THRESHOLDS.sphere_center_m
                or radius_error > ALIGNMENT_THRESHOLDS.sphere_radius_m
            ):
                issues.append(
                    _issue(
                        sample,
                        AlignmentIssueCode.ATTACHED_SPHERE_MISMATCH,
                        sphere.sphere_id,
                        max(center_error, radius_error),
                        max(
                            ALIGNMENT_THRESHOLDS.sphere_center_m,
                            ALIGNMENT_THRESHOLDS.sphere_radius_m,
                        ),
                    )
                )

    source_meshes = {mesh.geometry_id: mesh for mesh in simulation.obstacle_meshes}
    curobo_meshes = {mesh.geometry_id: mesh for mesh in curobo.obstacle_meshes}
    expected_ids = set(simulation.expected_obstacle_ids)
    admitted_ids = set(curobo.admitted_obstacle_ids)
    excluded_ids = set(curobo.excluded_obstacle_ids)
    represented_ids = admitted_ids | excluded_ids
    if expected_ids != represented_ids or admitted_ids != set(curobo_meshes):
        mismatch = (expected_ids ^ represented_ids) | (admitted_ids ^ set(curobo_meshes))
        for geometry_id in sorted(mismatch):
            issues.append(_issue(sample, AlignmentIssueCode.OBSTACLE_SET_MISMATCH, geometry_id))
    for geometry_id in sorted(expected_ids & admitted_ids & set(curobo_meshes)):
        counts[2] += 1
        source_mesh = source_meshes[geometry_id]
        actual_mesh = curobo_meshes[geometry_id]
        if source_mesh.mesh_sha256 != actual_mesh.mesh_sha256:
            issues.append(_issue(sample, AlignmentIssueCode.OBSTACLE_DIGEST_MISMATCH, geometry_id))
        if source_mesh.content_sha256 != actual_mesh.content_sha256:
            diagnostics.append(
                _issue(
                    sample,
                    AlignmentIssueCode.OBSTACLE_CONTENT_DIGEST_MISMATCH,
                    geometry_id,
                )
            )
        if (
            len(source_mesh.vertices_world_m) != len(actual_mesh.vertices_world_m)
            or source_mesh.triangles != actual_mesh.triangles
        ):
            diagnostics.append(
                _issue(
                    sample,
                    AlignmentIssueCode.OBSTACLE_TOPOLOGY_MISMATCH,
                    geometry_id,
                )
            )
        vertex_error = _canonical_surface_vertex_error(source_mesh, actual_mesh)
        maxima[6] = max(maxima[6], vertex_error)
        if vertex_error > ALIGNMENT_THRESHOLDS.obstacle_vertex_m:
            issues.append(
                _issue(
                    sample,
                    AlignmentIssueCode.OBSTACLE_VERTEX_MISMATCH,
                    geometry_id,
                    vertex_error,
                    ALIGNMENT_THRESHOLDS.obstacle_vertex_m,
                )
            )


def _canonical_surface_vertex_error(
    expected: WorldMeshProjection,
    observed: WorldMeshProjection,
) -> float:
    """Compare all quantized vertices referenced by collision triangles.

    Vertex distance intentionally keeps points from triangles that become
    degenerate after one-micrometre quantization.  Degenerate-face filtering is
    part of oriented surface identity, but applying it here can remove a whole
    cluster on only one side of a sub-micrometre weld.  Fully unreferenced mesh
    vertices remain outside the collision surface and do not participate.
    """

    def points(mesh: WorldMeshProjection) -> tuple[QuantizedPoint, ...]:
        referenced_indices = {vertex_index for triangle in mesh.triangles for vertex_index in triangle}
        return tuple(
            sorted(
                {_quantized_surface_point(mesh.vertices_world_m[vertex_index]) for vertex_index in referenced_indices}
            )
        )

    expected_points = points(expected)
    observed_points = points(observed)
    if set(expected_points) == set(observed_points):
        return 0.0
    limit_q = round(ALIGNMENT_THRESHOLDS.obstacle_vertex_m * _SURFACE_QUANTIZATION_PER_M)

    def directed(
        source: tuple[QuantizedPoint, ...],
        target: tuple[QuantizedPoint, ...],
    ) -> float:
        target_lookup = set(target)
        buckets: dict[QuantizedPoint, list[QuantizedPoint]] = {}
        for point in target:
            x, y, z = point
            cell = (x // limit_q, y // limit_q, z // limit_q)
            buckets.setdefault(cell, []).append(point)
        maximum_squared = 0
        for point in source:
            if point in target_lookup:
                continue
            x, y, z = point
            cell = (x // limit_q, y // limit_q, z // limit_q)
            nearest_squared: int | None = None
            candidate_count = 0
            cell_x, cell_y, cell_z = cell
            for offset_x, offset_y, offset_z in product((-1, 0, 1), repeat=3):
                neighbor = (cell_x + offset_x, cell_y + offset_y, cell_z + offset_z)
                candidates = buckets.get(neighbor, ())
                candidate_count += len(candidates)
                if candidate_count > _MAX_SURFACE_POINT_CANDIDATES:
                    return (limit_q + 1) / _SURFACE_QUANTIZATION_PER_M
                for candidate in candidates:
                    delta_x = x - candidate[0]
                    delta_y = y - candidate[1]
                    delta_z = z - candidate[2]
                    squared = delta_x * delta_x + delta_y * delta_y + delta_z * delta_z
                    if nearest_squared is None or squared < nearest_squared:
                        nearest_squared = squared
            if nearest_squared is None or nearest_squared > limit_q * limit_q:
                return (limit_q + 1) / _SURFACE_QUANTIZATION_PER_M
            maximum_squared = max(maximum_squared, nearest_squared)
        return math.sqrt(maximum_squared) / _SURFACE_QUANTIZATION_PER_M

    return max(
        directed(expected_points, observed_points),
        directed(observed_points, expected_points),
    )


def _issue(
    sample: AlignmentSample,
    code: AlignmentIssueCode,
    subject_id: str,
    measured: float | None = None,
    limit: float | None = None,
) -> AlignmentIssue:
    return AlignmentIssue(sample.sample_id, code, subject_id, measured, limit)


@dataclass(frozen=True, slots=True)
class AlignmentEventPayload:
    event_id: str
    category: str
    severity: str
    message: str
    fields: tuple[tuple[str, object], ...]

    def to_dict(self) -> dict[str, object]:
        return {
            "event_id": self.event_id,
            "category": self.category,
            "severity": self.severity,
            "message": self.message,
            "fields": dict(self.fields),
        }


def alignment_event_payload(report: AlignmentReport) -> AlignmentEventPayload:
    """Build a bounded transition event suitable for ``event.publish`` adapters."""

    if not isinstance(report, AlignmentReport):
        raise TypeError("alignment event requires an AlignmentReport")
    failed_codes = tuple(sorted({issue.code.value for issue in report.issues}))
    diagnostic_codes = tuple(sorted({diagnostic.code.value for diagnostic in report.diagnostics}))
    accepted = report.accepted
    return AlignmentEventPayload(
        event_id="curobo.alignment.accepted" if accepted else "curobo.alignment.rejected",
        category="mission.curobo.alignment",
        severity="info" if accepted else "error",
        message="CuRobo geometry aligns with the captured world" if accepted else "CuRobo geometry alignment failed",
        fields=(
            ("disposition", report.disposition.value),
            ("model_sha256", report.model_sha256),
            ("joint_layout_sha256", report.joint_layout_sha256),
            (
                "curobo_obstacle_content_sha256",
                report.curobo_obstacle_content_sha256,
            ),
            (
                "loaded_obstacle_pose_attestations",
                tuple(
                    {
                        "sample_id": sample_id,
                        **attestation.to_dict(),
                    }
                    for sample_id, attestation in report.loaded_pose_attestations
                ),
            ),
            (
                "attached_sphere_fits",
                tuple(
                    {
                        "sample_id": sample_id,
                        "object_id": attestation.object_id,
                        "geometry_sha256": attestation.geometry_sha256,
                        "fit_mesh_sha256": attestation.fit_mesh_sha256,
                        "sphere_set_sha256": attestation.sphere_set_sha256,
                        "requested_mode": attestation.requested_mode,
                        "requested_budget": attestation.requested_budget,
                        "actual_count": attestation.actual_count,
                        "configured_capacity": attestation.configured_capacity,
                        "fallback_used": attestation.fallback_used,
                        "used_convex_hull": attestation.used_convex_hull,
                        "fit_type": attestation.fit_type,
                        "full_volume_covered": attestation.full_volume_covered,
                        "verified_max_protrusion_m": attestation.verified_max_protrusion_m,
                        "rim_contour_covered": attestation.rim_contour_covered,
                        "rim_verified_margin_m": attestation.rim_verified_margin_m,
                        "seed": attestation.seed,
                        "coverage": attestation.coverage,
                        "protrusion": attestation.protrusion,
                        "protrusion_mean_m": attestation.protrusion_mean_m,
                        "protrusion_p95_m": attestation.protrusion_p95_m,
                        "surface_gap_mean_m": attestation.surface_gap_mean_m,
                        "surface_gap_p95_m": attestation.surface_gap_p95_m,
                        "max_uncovered_gap_m": attestation.max_uncovered_gap_m,
                        "volume_ratio": attestation.volume_ratio,
                        "sphere_sample": tuple(
                            {
                                "sphere_id": sphere.sphere_id,
                                "center_link_m": sphere.center_link_m,
                                "radius_m": sphere.radius_m,
                            }
                            for sphere in attestation.local_spheres[:4]
                        ),
                    }
                    for sample_id, attestation in report.attached_sphere_fit_attestations
                ),
            ),
            ("sample_count", report.metrics.sample_count),
            ("max_link_position_error_m", report.metrics.max_link_position_error_m),
            ("max_link_angle_error_rad", report.metrics.max_link_angle_error_rad),
            ("max_sphere_center_error_m", report.metrics.max_sphere_center_error_m),
            ("max_obstacle_vertex_error_m", report.metrics.max_obstacle_vertex_error_m),
            ("issue_codes", failed_codes),
            ("diagnostic_codes", diagnostic_codes),
        ),
    )


class AlignmentAlarm:
    """Transition-only alarm with immediate failure and fixed recovery hysteresis."""

    recovery_samples = 3

    def __init__(self) -> None:
        self._state = AlignmentAlarmState.UNKNOWN
        self._accepted_streak = 0

    @property
    def state(self) -> AlignmentAlarmState:
        return self._state

    def observe(self, report: AlignmentReport) -> AlignmentEventPayload | None:
        if not isinstance(report, AlignmentReport):
            raise TypeError("alignment alarm requires an AlignmentReport")
        if not report.accepted:
            self._accepted_streak = 0
            if self._state is AlignmentAlarmState.FAILED:
                return None
            self._state = AlignmentAlarmState.FAILED
            return alignment_event_payload(report)
        if self._state is AlignmentAlarmState.FAILED:
            self._accepted_streak += 1
            if self._accepted_streak < self.recovery_samples:
                return None
            self._state = AlignmentAlarmState.HEALTHY
            self._accepted_streak = 0
            accepted = alignment_event_payload(report)
            return AlignmentEventPayload(
                event_id="curobo.alignment.recovered",
                category=accepted.category,
                severity="info",
                message="CuRobo geometry alignment recovered",
                fields=accepted.fields,
            )
        if self._state is AlignmentAlarmState.HEALTHY:
            return None
        self._state = AlignmentAlarmState.HEALTHY
        return alignment_event_payload(report)


@dataclass(frozen=True, slots=True)
class AlignmentRenderData:
    sample_id: str
    world_frame_id: str
    admitted_obstacle_ids: tuple[str, ...]
    excluded_obstacle_ids: tuple[str, ...]


def alignment_render_data(sample: AlignmentSample) -> AlignmentRenderData:
    """Select the loaded cuRobo collision-world partition for entity rendering."""

    if not isinstance(sample, AlignmentSample):
        raise TypeError("alignment rendering requires an AlignmentSample")
    return AlignmentRenderData(
        sample_id=sample.sample_id,
        world_frame_id=sample.simulation.identity.world_frame_id,
        admitted_obstacle_ids=sample.curobo.admitted_obstacle_ids,
        excluded_obstacle_ids=sample.curobo.excluded_obstacle_ids,
    )


def _update_digest_text(digest: _Digest, value: str) -> None:
    encoded = value.encode("utf-8")
    digest.update(len(encoded).to_bytes(8, "big"))
    digest.update(encoded)


__all__ = [
    "ALIGNMENT_THRESHOLDS",
    "CUROBO_LOADED_COLLISION_SOURCE",
    "AlignmentAlarm",
    "AlignmentAlarmState",
    "AlignmentBatch",
    "AlignmentDisposition",
    "AlignmentEventPayload",
    "AlignmentFactsProvider",
    "AlignmentIdentity",
    "AlignmentIssue",
    "AlignmentIssueCode",
    "AlignmentMetrics",
    "AlignmentRenderData",
    "AlignmentReport",
    "AlignmentSample",
    "AlignmentThresholds",
    "AttachedCollisionSphereAttestation",
    "CollisionSphereTemplate",
    "CuroboAlignmentFacts",
    "ExpectedAttachedObject",
    "LinkPoseFact",
    "LoadedObstaclePoseAttestation",
    "SimulationAlignmentFacts",
    "WorldCollisionSphere",
    "WorldMeshProjection",
    "WorldPose",
    "alignment_event_payload",
    "alignment_render_data",
    "canonical_triangle_surface_sha256",
    "collision_sphere_set_sha256",
    "evaluate_alignment",
]
