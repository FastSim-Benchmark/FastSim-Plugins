from __future__ import annotations

import math
import struct
from collections import OrderedDict
from contextlib import suppress
from dataclasses import dataclass
from hashlib import file_digest, sha256
from pathlib import Path
from typing import Any, cast

from fastsim_plugin_mission.task.unisolver.core.collision_world import (
    CollisionPolicy,
    CollisionWorld,
    flatten_collision_world,
)
from fastsim_plugin_mission.task.unisolver.core.errors import FrameMismatchError, UnsupportedCapabilityError
from fastsim_plugin_mission.task.unisolver.core.geometry import Capsule, Cuboid, Cylinder, Sphere, TriangleMesh
from fastsim_plugin_mission.task.unisolver.core.math import rotate_vector
from fastsim_plugin_mission.task.unisolver.core.models import Pose, RobotRootState, Transform

Vector3 = tuple[float, float, float]
Triangle = tuple[int, int, int]


def _mesh_file_identity(path: str | Path) -> tuple[int | bytes, ...] | None:
    """Verify retained path inputs without parsing or serializing their meshes.

    Timestamps alone can miss same-size rewrites on coarse-resolution filesystems.
    Keep the streaming byte digest even on a warm hit; the cache skips expensive
    geometry work, not detection of changed externally accessible files.
    """

    try:
        value = Path(path).stat()
        with Path(path).open("rb") as stream:
            digest = file_digest(stream, "sha256").digest()
    except FileNotFoundError:
        return None
    return (value.st_dev, value.st_ino, value.st_size, value.st_mtime_ns, value.st_ctime_ns, digest)


_NATIVE_ROOT_FLOOR_CUTOFF_M = 0.15
# Quaternion normalization and support projection can accumulate a few dozen
# ULPs at an analytically exact boundary; this guard is still below 2e-15 m.
_NATIVE_ROOT_FLOOR_CUTOFF_ROUNDING_GUARD_M = 64.0 * math.ulp(
    _NATIVE_ROOT_FLOOR_CUTOFF_M
)


def _pose_values(transform: Transform) -> list[float]:
    return [*transform.position, *transform.quaternion]


def _robot_relative_pose(pose: Pose, robot_root: RobotRootState) -> Transform:
    return pose.relative_to(robot_root.pose)


def _bounding_radius(shape: Any) -> float | None:
    """Return a conservative local bounding radius when it is known."""

    if isinstance(shape, Cuboid):
        return math.sqrt(sum((value * 0.5) ** 2 for value in shape.size))
    if isinstance(shape, Sphere):
        return shape.radius
    if isinstance(shape, Cylinder):
        return math.hypot(shape.radius, shape.height * 0.5)
    if isinstance(shape, Capsule):
        endpoint_radius = max(
            math.sqrt(sum(value * value for value in endpoint))
            for endpoint in (shape.base, shape.tip)
        )
        return endpoint_radius + shape.radius
    if isinstance(shape, TriangleMesh):
        if shape.bounding_radius <= 0.0:
            return None
        return shape.bounding_radius * max(shape.scale)
    return None


def _inside_filter(pose: Transform, shape: Any, radius: float | None) -> bool:
    """Test the shape's nearest conservative bound against a closed root ball."""

    if radius is None:
        return True
    bounds = _bounding_radius(shape)
    if bounds is None:
        raise UnsupportedCapabilityError(
            "a finite cuRobo world filter requires a conservative geometry bound"
        )
    centre_distance = math.sqrt(sum(value * value for value in pose.position))
    return centre_distance - bounds <= radius


def _primitive_highest_z(
    pose: Transform,
    shape: Cuboid | Sphere | Cylinder | Capsule,
) -> float:
    """Return the exact support height of a primitive in the root frame."""

    if isinstance(shape, Sphere):
        return pose.position[2] + shape.radius
    local_x_z = rotate_vector(pose.quaternion, (1.0, 0.0, 0.0))[2]
    local_y_z = rotate_vector(pose.quaternion, (0.0, 1.0, 0.0))[2]
    local_z_z = rotate_vector(pose.quaternion, (0.0, 0.0, 1.0))[2]
    if isinstance(shape, Cuboid):
        support = 0.5 * (
            abs(local_x_z) * shape.size[0]
            + abs(local_y_z) * shape.size[1]
            + abs(local_z_z) * shape.size[2]
        )
        return pose.position[2] + support
    if isinstance(shape, Cylinder):
        radial_support = shape.radius * math.hypot(local_x_z, local_y_z)
        axial_support = 0.5 * shape.height * abs(local_z_z)
        return pose.position[2] + radial_support + axial_support
    return max(
        pose.position[2] + rotate_vector(pose.quaternion, endpoint)[2]
        for endpoint in (shape.base, shape.tip)
    ) + shape.radius


def _is_content_addressed_obj(shape: TriangleMesh) -> bool:
    source_digest = Path(shape.file_path).stem
    return len(source_digest) == 64 and all(
        character in "0123456789abcdef" for character in source_digest
    )


def _conservative_highest_z(
    pose: Transform,
    shape: Cuboid | Sphere | Cylinder | Capsule | TriangleMesh,
    materialized_mesh: tuple[
        tuple[Vector3, ...],
        tuple[Triangle, ...],
        str,
    ]
    | None,
) -> float | None:
    """Return a root-frame upper Z bound, or ``None`` when it is unknown."""

    if not isinstance(shape, TriangleMesh):
        return _primitive_highest_z(pose, shape)
    if materialized_mesh is not None:
        vertices, _, _ = materialized_mesh
        return max(
            pose.position[2] + rotate_vector(pose.quaternion, vertex)[2]
            for vertex in vertices
        )
    bounds = _bounding_radius(shape)
    if bounds is None:
        return None
    return pose.position[2] + bounds


def _box_mesh(size: Vector3) -> tuple[tuple[Vector3, ...], tuple[Triangle, ...]]:
    hx, hy, hz = (value * 0.5 for value in size)
    return (
        (
            (-hx, -hy, -hz),
            (hx, -hy, -hz),
            (hx, hy, -hz),
            (-hx, hy, -hz),
            (-hx, -hy, hz),
            (hx, -hy, hz),
            (hx, hy, hz),
            (-hx, hy, hz),
        ),
        (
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
        ),
    )


def _inscribed_sphere_mesh(
    radius: float,
    *,
    latitude_count: int = 8,
    longitude_count: int = 16,
) -> tuple[tuple[Vector3, ...], tuple[Triangle, ...]]:
    vertices: list[Vector3] = [(0.0, 0.0, radius), (0.0, 0.0, -radius)]
    for latitude in range(1, latitude_count):
        phi = math.pi * latitude / latitude_count
        for longitude in range(longitude_count):
            theta = 2.0 * math.pi * longitude / longitude_count
            vertices.append(
                (
                    radius * math.sin(phi) * math.cos(theta),
                    radius * math.sin(phi) * math.sin(theta),
                    radius * math.cos(phi),
                )
            )
    triangles: list[Triangle] = []
    first_ring = 2
    for longitude in range(longitude_count):
        following = (longitude + 1) % longitude_count
        triangles.append((0, first_ring + longitude, first_ring + following))
        last_ring = first_ring + (latitude_count - 2) * longitude_count
        triangles.append((1, last_ring + following, last_ring + longitude))
    for latitude in range(latitude_count - 2):
        lower = first_ring + latitude * longitude_count
        upper = lower + longitude_count
        for longitude in range(longitude_count):
            following = (longitude + 1) % longitude_count
            triangles.extend(
                (
                    (lower + longitude, upper + longitude, upper + following),
                    (lower + longitude, upper + following, lower + following),
                )
            )
    return tuple(vertices), tuple(triangles)


def _sphere_outer_scale(
    vertices: tuple[Vector3, ...],
    triangles: tuple[Triangle, ...],
) -> float:
    """Scale a unit convex sphere tessellation until every face is supporting."""

    minimum_plane_distance = math.inf
    for triangle in triangles:
        first, second, third = (vertices[index] for index in triangle)
        edge_a = tuple(second[index] - first[index] for index in range(3))
        edge_b = tuple(third[index] - first[index] for index in range(3))
        normal = (
            edge_a[1] * edge_b[2] - edge_a[2] * edge_b[1],
            edge_a[2] * edge_b[0] - edge_a[0] * edge_b[2],
            edge_a[0] * edge_b[1] - edge_a[1] * edge_b[0],
        )
        normal_length = math.sqrt(sum(value * value for value in normal))
        plane_distance = abs(
            sum(first[index] * normal[index] for index in range(3))
        ) / normal_length
        minimum_plane_distance = min(minimum_plane_distance, plane_distance)
    return math.nextafter(1.0 / minimum_plane_distance, math.inf)


_UNIT_SPHERE_VERTICES, _UNIT_SPHERE_TRIANGLES = _inscribed_sphere_mesh(1.0)
_SPHERE_OUTER_SCALE = _sphere_outer_scale(
    _UNIT_SPHERE_VERTICES,
    _UNIT_SPHERE_TRIANGLES,
)


def _sphere_mesh(
    radius: float,
    *,
    latitude_count: int = 8,
    longitude_count: int = 16,
) -> tuple[tuple[Vector3, ...], tuple[Triangle, ...]]:
    if latitude_count == 8 and longitude_count == 16:
        vertices = _UNIT_SPHERE_VERTICES
        triangles = _UNIT_SPHERE_TRIANGLES
        outer_scale = _SPHERE_OUTER_SCALE
    else:
        vertices, triangles = _inscribed_sphere_mesh(
            1.0,
            latitude_count=latitude_count,
            longitude_count=longitude_count,
        )
        outer_scale = _sphere_outer_scale(vertices, triangles)
    scaled_radius = radius * outer_scale
    return (
        tuple(
            cast(Vector3, tuple(value * scaled_radius for value in vertex))
            for vertex in vertices
        ),
        triangles,
    )


def _primitive_mesh(
    shape: Cuboid | Sphere | Cylinder | Capsule,
) -> tuple[tuple[Vector3, ...], tuple[Triangle, ...]]:
    """Return a deterministic surface that conservatively contains ``shape``."""

    if isinstance(shape, Cuboid):
        return _box_mesh(shape.size)
    if isinstance(shape, Sphere):
        return _sphere_mesh(shape.radius)
    if isinstance(shape, Cylinder):
        ring = 16
        outer_radius = shape.radius * math.nextafter(
            1.0 / math.cos(math.pi / ring),
            math.inf,
        )
        vertices: list[Vector3] = [
            (0.0, 0.0, -shape.height * 0.5),
            (0.0, 0.0, shape.height * 0.5),
        ]
        for z in (-shape.height * 0.5, shape.height * 0.5):
            vertices.extend(
                (
                    outer_radius * math.cos(2 * math.pi * i / ring),
                    outer_radius * math.sin(2 * math.pi * i / ring),
                    z,
                )
                for i in range(ring)
            )
        triangles: list[Triangle] = []
        for i in range(ring):
            following = (i + 1) % ring
            triangles.extend(
                (
                    (0, 2 + following, 2 + i),
                    (1, 2 + ring + i, 2 + ring + following),
                    (2 + i, 2 + following, 2 + ring + following),
                    (2 + i, 2 + ring + following, 2 + ring + i),
                )
            )
        return tuple(vertices), tuple(triangles)
    outer_radius = shape.radius * _SPHERE_OUTER_SCALE
    axis = cast(
        Vector3,
        tuple(shape.tip[index] - shape.base[index] for index in range(3)),
    )
    length = math.sqrt(sum(value * value for value in axis))
    direction = cast(Vector3, tuple(value / length for value in axis))
    reference = (
        (1.0, 0.0, 0.0)
        if abs(direction[0]) < 0.9
        else (0.0, 1.0, 0.0)
    )
    tangent = (
        reference[1] * direction[2] - reference[2] * direction[1],
        reference[2] * direction[0] - reference[0] * direction[2],
        reference[0] * direction[1] - reference[1] * direction[0],
    )
    tangent_length = math.sqrt(sum(value * value for value in tangent))
    normalized_tangent = cast(
        Vector3,
        tuple(value / tangent_length for value in tangent),
    )
    bitangent = (
        direction[1] * normalized_tangent[2]
        - direction[2] * normalized_tangent[1],
        direction[2] * normalized_tangent[0]
        - direction[0] * normalized_tangent[2],
        direction[0] * normalized_tangent[1]
        - direction[1] * normalized_tangent[0],
    )

    def point(
        center: Vector3,
        radial: float,
        axial: float,
        longitude: int,
    ) -> Vector3:
        theta = 2.0 * math.pi * longitude / 16
        return cast(
            Vector3,
            tuple(
                center[index]
                + direction[index] * axial
                + normalized_tangent[index] * radial * math.cos(theta)
                + bitangent[index] * radial * math.sin(theta)
                for index in range(3)
            ),
        )

    capsule_vertices: list[Vector3] = [
        cast(
            Vector3,
            tuple(
                shape.tip[index] + direction[index] * outer_radius
                for index in range(3)
            ),
        ),
        cast(
            Vector3,
            tuple(
                shape.base[index] - direction[index] * outer_radius
                for index in range(3)
            ),
        ),
    ]
    half_rings = 4
    for step in range(1, half_rings + 1):
        angle = 0.5 * math.pi * step / half_rings
        capsule_vertices.extend(
            point(
                shape.tip,
                outer_radius * math.sin(angle),
                outer_radius * math.cos(angle),
                longitude,
            )
            for longitude in range(16)
        )
    for step in range(half_rings, 0, -1):
        angle = 0.5 * math.pi * step / half_rings
        capsule_vertices.extend(
            point(
                shape.base,
                outer_radius * math.sin(angle),
                -outer_radius * math.cos(angle),
                longitude,
            )
            for longitude in range(16)
        )
    capsule_triangles: list[Triangle] = []
    first_ring = 2
    for longitude in range(16):
        following = (longitude + 1) % 16
        capsule_triangles.append(
            (0, first_ring + longitude, first_ring + following)
        )
    for ring_index in range(2 * half_rings - 1):
        upper = first_ring + ring_index * 16
        lower = upper + 16
        for longitude in range(16):
            following = (longitude + 1) % 16
            capsule_triangles.extend(
                (
                    (upper + longitude, lower + longitude, lower + following),
                    (upper + longitude, lower + following, upper + following),
                )
            )
    last_ring = first_ring + (2 * half_rings - 1) * 16
    for longitude in range(16):
        following = (longitude + 1) % 16
        capsule_triangles.append(
            (1, last_ring + following, last_ring + longitude)
        )
    return tuple(capsule_vertices), tuple(capsule_triangles)


def _triangle_mesh(
    shape: TriangleMesh,
) -> tuple[tuple[Vector3, ...], tuple[Triangle, ...], str]:
    vertices: list[Vector3] = []
    triangles: list[Triangle] = []
    try:
        for line in Path(shape.file_path).read_text(encoding="ascii").splitlines():
            fields = line.split()
            if not fields:
                continue
            if fields[0] == "v" and len(fields) == 4:
                vertices.append(
                    (
                        float(fields[1]) * shape.scale[0],
                        float(fields[2]) * shape.scale[1],
                        float(fields[3]) * shape.scale[2],
                    )
                )
            elif fields[0] == "f" and len(fields) == 4:
                triangles.append(
                    (
                        int(fields[1].split("/", 1)[0]) - 1,
                        int(fields[2].split("/", 1)[0]) - 1,
                        int(fields[3].split("/", 1)[0]) - 1,
                    )
                )
    except (OSError, UnicodeError, ValueError) as error:
        raise UnsupportedCapabilityError(
            f"cannot reconstruct admitted mesh {shape.file_path!r}"
        ) from error
    if not vertices or not triangles:
        raise UnsupportedCapabilityError(
            f"admitted mesh {shape.file_path!r} is not a bounded triangle OBJ"
        )
    source_digest = Path(shape.file_path).stem
    if len(source_digest) != 64 or any(
        character not in "0123456789abcdef" for character in source_digest
    ):
        raise UnsupportedCapabilityError(
            "admitted triangle mesh path does not preserve its source digest"
        )
    return tuple(vertices), tuple(triangles), source_digest


def _mesh_digest(
    vertices: tuple[Vector3, ...],
    triangles: tuple[Triangle, ...],
) -> str:
    digest = sha256()
    for vertex in vertices:
        digest.update(struct.pack("<3d", *vertex))
    for triangle in triangles:
        digest.update(struct.pack("<3Q", *triangle))
    return digest.hexdigest()


def _native_mesh_signature(
    source_sha256: str,
    vertices: tuple[Vector3, ...],
    triangles: tuple[Triangle, ...],
) -> str:
    """Identify mesh data whose Warp cache is keyed only by obstacle name.

    The source digest deliberately participates even when two assets decode to
    the same vertices.  A content-addressed asset replacement is a new native
    mesh snapshot, while pose-only changes leave this signature unchanged.
    """

    digest = sha256(b"fastsim-curobo-native-mesh-v1\0")
    digest.update(bytes.fromhex(source_sha256))
    digest.update(bytes.fromhex(_mesh_digest(vertices, triangles)))
    return digest.hexdigest()


def _triangle_mesh_native_signature(shape: TriangleMesh) -> str:
    """Identify a content-addressed OBJ and its native CuRobo scale cheaply."""

    source_id = Path(shape.file_path).stem
    if len(source_id) != 64 or any(
        character not in "0123456789abcdef" for character in source_id
    ):
        # Non-capture callers are still supported.  Their path is the only
        # stable source identity available without decoding the full asset.
        source_id = str(shape.file_path)
    encoded_source = source_id.encode("utf-8")
    digest = sha256(b"fastsim-curobo-native-obj-v1\0")
    digest.update(struct.pack("<Q", len(encoded_source)))
    digest.update(encoded_source)
    digest.update(struct.pack("<3d", *shape.scale))
    return digest.hexdigest()


def _native_mesh_scene_signature(
    signatures: tuple[tuple[str, str], ...],
) -> str:
    digest = sha256(b"fastsim-curobo-native-mesh-scene-v1\0")
    for collision_id, signature in signatures:
        encoded_id = collision_id.encode("utf-8")
        digest.update(struct.pack("<Q", len(encoded_id)))
        digest.update(encoded_id)
        digest.update(bytes.fromhex(signature))
    return digest.hexdigest()


def _materialized_mesh(
    shape: Cuboid | Sphere | Cylinder | Capsule | TriangleMesh,
) -> tuple[tuple[Vector3, ...], tuple[Triangle, ...], str]:
    if isinstance(shape, TriangleMesh):
        return _triangle_mesh(shape)
    vertices, triangles = _primitive_mesh(shape)
    return vertices, triangles, _mesh_digest(vertices, triangles)


@dataclass(frozen=True, slots=True)
class CuroboMaterializedGeometry:
    """One geometry actually admitted to the robot-root cuRobo scene."""

    collision_id: str
    robot_root_from_geometry: Transform
    geometry: Cuboid | Sphere | Cylinder | Capsule | TriangleMesh
    vertices_geometry_m: tuple[Vector3, ...]
    triangles: tuple[Triangle, ...]
    mesh_sha256: str


@dataclass(frozen=True, slots=True)
class CuroboWorldMaterialization:
    native_world: Any
    geometries: tuple[CuroboMaterializedGeometry, ...]
    obstacle_ids: tuple[str, ...]
    cuboid_count: int
    mesh_count: int
    native_mesh_signatures: tuple[tuple[str, str], ...]
    native_mesh_scene_sha256: str

    @property
    def collision_cache_requirements(self) -> dict[str, int]:
        """Return the exact native scene capacity required by this snapshot."""

        return {"cuboid": self.cuboid_count, "mesh": self.mesh_count}


class CuroboWorldMaterializer:
    """Create a solver-root cuRobo world from environment-only collision data.

    ``moving_object_ids`` is the caller's explicit robot/payload exclusion fact.
    When omitted, a world that visibly contains ``robot_root.robot_id`` is
    rejected instead of treating the robot as its own environment obstacle.
    ``floor_filter_root`` affects only the fixed support-floor maximum-Z test.
    ``radius_filter_root`` affects only radius admission. Solver geometry poses
    always remain relative to ``robot_root``.
    """

    def __init__(self, world_config_cls: Any) -> None:
        self._world_config_cls = world_config_cls
        self._mesh_cache: OrderedDict[tuple[object, ...], tuple[
            tuple[tuple[Vector3, ...], tuple[Triangle, ...], str], str, int,
        ]] = OrderedDict()
        self._mesh_cache_bytes = 0

    def _local_mesh(self, shape: Cuboid | Sphere | Cylinder | Capsule | TriangleMesh) -> tuple[
        tuple[tuple[Vector3, ...], tuple[Triangle, ...], str], str, int,
    ]:
        key = (shape, _mesh_file_identity(shape.file_path) if isinstance(shape, TriangleMesh) else None)
        cached = self._mesh_cache.get(key)
        if cached is not None:
            self._mesh_cache.move_to_end(key)
            return cached
        mesh = _materialized_mesh(shape)
        signature = (
            _triangle_mesh_native_signature(shape) if isinstance(shape, TriangleMesh)
            else _native_mesh_signature(mesh[2], mesh[0], mesh[1])
        )
        size = 1024 + 256 * (len(mesh[0]) + len(mesh[1]))
        value = (mesh, signature, size)
        budget = 256 * 1024 * 1024
        if size <= budget:
            while self._mesh_cache and (len(self._mesh_cache) >= 4096 or self._mesh_cache_bytes + size > budget):
                _, removed = self._mesh_cache.popitem(last=False)
                self._mesh_cache_bytes -= removed[2]
            self._mesh_cache[key] = value
            self._mesh_cache_bytes += size
        return value

    def materialize(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy | None = None,
        *,
        floor_filter_root: RobotRootState | None = None,
        radius_filter_root: RobotRootState | None = None,
        filter_radius: float | None = None,
        moving_object_ids: frozenset[str] | None = None,
    ) -> Any:
        return self._materialize(
            world,
            robot_root,
            policy,
            floor_filter_root=floor_filter_root,
            radius_filter_root=radius_filter_root,
            filter_radius=filter_radius,
            moving_object_ids=moving_object_ids,
            include_geometry_facts=False,
        ).native_world

    def materialize_with_facts(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy | None = None,
        *,
        floor_filter_root: RobotRootState | None = None,
        radius_filter_root: RobotRootState | None = None,
        filter_radius: float | None = None,
        moving_object_ids: frozenset[str] | None = None,
    ) -> CuroboWorldMaterialization:
        return self._materialize(
            world,
            robot_root,
            policy,
            floor_filter_root=floor_filter_root,
            radius_filter_root=radius_filter_root,
            filter_radius=filter_radius,
            moving_object_ids=moving_object_ids,
            include_geometry_facts=True,
        )

    def materialize_snapshot(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy | None = None,
        *,
        floor_filter_root: RobotRootState | None = None,
        radius_filter_root: RobotRootState | None = None,
        filter_radius: float | None = None,
        moving_object_ids: frozenset[str] | None = None,
    ) -> CuroboWorldMaterialization:
        """Materialize native input plus load-attestation metadata."""

        return self._materialize(
            world,
            robot_root,
            policy,
            floor_filter_root=floor_filter_root,
            radius_filter_root=radius_filter_root,
            filter_radius=filter_radius,
            moving_object_ids=moving_object_ids,
            include_geometry_facts=False,
        )

    def _materialize(
        self,
        world: CollisionWorld | None,
        robot_root: RobotRootState,
        policy: CollisionPolicy | None,
        *,
        floor_filter_root: RobotRootState | None,
        radius_filter_root: RobotRootState | None,
        filter_radius: float | None,
        moving_object_ids: frozenset[str] | None,
        include_geometry_facts: bool,
    ) -> CuroboWorldMaterialization:
        policy = CollisionPolicy() if policy is None else policy
        if floor_filter_root is None:
            floor_filter_root = robot_root
        elif type(floor_filter_root) is not RobotRootState:
            raise TypeError("floor_filter_root must be an exact RobotRootState or None")
        if floor_filter_root.robot_id != robot_root.robot_id:
            raise ValueError("floor filter root and solver root must belong to one robot")
        if floor_filter_root.frame_id != robot_root.frame_id:
            raise FrameMismatchError(
                "floor filter root and solver root must use the same frame"
            )
        if radius_filter_root is None:
            radius_filter_root = robot_root
        elif type(radius_filter_root) is not RobotRootState:
            raise TypeError("radius_filter_root must be an exact RobotRootState or None")
        if radius_filter_root.robot_id != robot_root.robot_id:
            raise ValueError("radius filter root and solver root must belong to one robot")
        if radius_filter_root.frame_id != robot_root.frame_id:
            raise FrameMismatchError(
                "radius filter root and solver root must use the same frame"
            )
        buckets: dict[str, dict[str, dict[str, Any]]] = {}
        if world is None:
            signatures: tuple[tuple[str, str], ...] = ()
            return CuroboWorldMaterialization(
                self._world_config_cls.from_dict({}),
                (),
                (),
                0,
                0,
                signatures,
                _native_mesh_scene_signature(signatures),
            )
        if moving_object_ids is None:
            if any(item.object_id == robot_root.robot_id for item in world.objects):
                raise UnsupportedCapabilityError(
                    "a collision world containing the cuRobo robot requires an "
                    "explicit moving-object exclusion set"
                )
            moving_object_ids = frozenset()
        if not isinstance(moving_object_ids, frozenset) or any(
            not isinstance(object_id, str)
            or not object_id.strip()
            or object_id != object_id.strip()
            for object_id in moving_object_ids
        ):
            raise TypeError(
                "moving_object_ids must be a frozenset of non-empty canonical strings"
            )
        if robot_root.frame_id != world.frame_id:
            raise FrameMismatchError(
                "robot root and collision world must use the same frame"
            )
        admitted: list[CuroboMaterializedGeometry] = []
        obstacle_ids: list[str] = []
        seen_collision_ids: set[str] = set()
        cuboid_count = 0
        mesh_count = 0
        native_mesh_signatures: list[tuple[str, str]] = []
        for collision in flatten_collision_world(world):
            if collision.collision_id in seen_collision_ids:
                raise UnsupportedCapabilityError(
                    f"duplicate collision id {collision.collision_id!r} cannot be "
                    "materialized into a cuRobo scene"
                )
            seen_collision_ids.add(collision.collision_id)
            if collision.object_id in moving_object_ids:
                continue
            if collision.collision_id in policy.disabled_collision_ids:
                continue
            pose = _robot_relative_pose(collision.pose, robot_root)
            floor_filter_pose = _robot_relative_pose(collision.pose, floor_filter_root)
            radius_filter_pose = _robot_relative_pose(collision.pose, radius_filter_root)
            shape = collision.geometry
            if not _inside_filter(radius_filter_pose, shape, filter_radius):
                continue
            cached_mesh = None
            if isinstance(shape, TriangleMesh) and _is_content_addressed_obj(shape):
                # Preserve the existing conservative floor-filter policy.
                with suppress(UnsupportedCapabilityError):
                    cached_mesh = self._local_mesh(shape)
            materialized_mesh = None if cached_mesh is None else cached_mesh[0]
            highest_z = _conservative_highest_z(
                floor_filter_pose,
                shape,
                materialized_mesh,
            )
            if (
                highest_z is not None
                and highest_z
                <= _NATIVE_ROOT_FLOOR_CUTOFF_M
                + _NATIVE_ROOT_FLOOR_CUTOFF_ROUNDING_GUARD_M
            ):
                continue
            spec: dict[str, Any] = {"pose": _pose_values(pose)}
            if isinstance(shape, Cuboid):
                kind = "cuboid"
                spec["dims"] = list(shape.size)
                cuboid_count += 1
            elif isinstance(shape, (Sphere, Cylinder, Capsule)):
                # CuRobo v2 SceneData only stores cuboids, meshes and voxels.
                # SceneCfg accepts analytic primitives but silently omits them
                # while loading, so submit the deterministic triangle surface
                # that is also used for alignment evidence.
                kind = "mesh"
                cached_mesh = self._local_mesh(shape)
                materialized_mesh = cached_mesh[0]
                vertices, triangles, _ = materialized_mesh
                spec.update(
                    vertices=[list(vertex) for vertex in vertices],
                    faces=[index for triangle in triangles for index in triangle],
                )
                mesh_count += 1
            elif isinstance(shape, TriangleMesh):
                kind = "mesh"
                spec.update(
                    file_path=str(shape.file_path),
                    scale=list(shape.scale),
                )
                mesh_count += 1
            else:
                raise UnsupportedCapabilityError(
                    f"cuRobo does not support geometry {type(shape).__name__}"
                )
            buckets.setdefault(kind, {})[collision.collision_id] = spec
            obstacle_ids.append(collision.collision_id)
            if kind == "mesh":
                if isinstance(shape, TriangleMesh):
                    native_signature = _triangle_mesh_native_signature(shape)
                else:
                    if cached_mesh is None:
                        cached_mesh = self._local_mesh(shape)
                        materialized_mesh = cached_mesh[0]
                    native_signature = cached_mesh[1]
                native_mesh_signatures.append(
                    (
                        collision.collision_id,
                        native_signature,
                    )
                )
            if include_geometry_facts:
                if materialized_mesh is None:
                    materialized_mesh = self._local_mesh(shape)[0]
                admitted.append(
                    CuroboMaterializedGeometry(
                        collision.collision_id,
                        pose,
                        shape,
                        *materialized_mesh,
                    )
                )
        signatures = tuple(sorted(native_mesh_signatures))
        return CuroboWorldMaterialization(
            self._world_config_cls.from_dict(buckets),
            tuple(admitted),
            tuple(sorted(obstacle_ids)),
            cuboid_count,
            mesh_count,
            signatures,
            _native_mesh_scene_signature(signatures),
        )


__all__ = [
    "CuroboMaterializedGeometry",
    "CuroboWorldMaterialization",
    "CuroboWorldMaterializer",
]
