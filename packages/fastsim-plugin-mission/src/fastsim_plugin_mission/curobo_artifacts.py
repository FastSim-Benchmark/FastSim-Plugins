"""Complete, deterministic collision-checker surface artifacts for CuRobo."""

from __future__ import annotations

import base64
import json
import math
import os
import struct
import tempfile
import zlib
from array import array
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path
from typing import BinaryIO, TypeAlias, cast

from .task.unisolver.backends.curobo.alignment import (
    CUROBO_LOADED_COLLISION_SOURCE,
    AlignmentSample,
    WorldMeshProjection,
)

CUROBO_COLLISION_ARTIFACT_SOURCE = CUROBO_LOADED_COLLISION_SOURCE
_ARTIFACT_SCHEMA = "fastsim-mission-curobo-collision-artifact/1"
_PLY_SCHEMA = "fastsim-curobo-world-surface-ply/1"
_PREVIEW_SCHEMA = "fastsim-curobo-filled-surface-preview/1"
_PLY_NAME = "loaded-collision-surface.ply"
_PREVIEW_NAME = "loaded-collision-surface.png"
_MANIFEST_NAME = "artifact.json"
_PREVIEW_WIDTH_PX = 1_280
_PREVIEW_HEIGHT_PX = 800
_PREVIEW_MARGIN_PX = 30
_MAX_PREVIEW_TRIANGLES = 2_000_000
_MAX_PREVIEW_PIXEL_TESTS = 12_000_000
_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
_CHUNK_BYTES = 1 << 20
_UINT32_MAX = (1 << 32) - 1

_Vector3: TypeAlias = tuple[float, float, float]
_Color: TypeAlias = tuple[int, int, int]

_BACKGROUND: _Color = (246, 248, 250)
_LIGHT_DIRECTION: _Vector3 = (0.3215206485, -0.2296576061, 0.9186304243)
_PALETTE: tuple[_Color, ...] = (
    (57, 106, 177),
    (218, 124, 48),
    (62, 150, 81),
    (204, 37, 41),
    (107, 76, 154),
    (146, 36, 40),
    (83, 81, 84),
    (148, 139, 61),
    (0, 148, 163),
    (202, 79, 142),
    (89, 161, 79),
    (225, 87, 89),
)


@dataclass(frozen=True, slots=True)
class CuroboCollisionArtifactEvidence:
    """Content evidence for one atomically published full-checker artifact set."""

    source: str
    sample_id: str
    world_frame_id: str
    artifact_directory: str
    surface_path: str
    surface_sha256: str
    surface_byte_size: int
    preview_path: str
    preview_sha256: str
    preview_byte_size: int
    preview_width_px: int
    preview_height_px: int
    manifest_path: str
    manifest_sha256: str
    manifest_byte_size: int
    obstacle_content_sha256: str
    object_count: int
    vertex_count: int
    triangle_count: int


@dataclass(frozen=True, slots=True)
class _ObjectRecord:
    object_index: int
    geometry_id: str
    mesh_sha256: str
    content_sha256: str
    vertex_offset: int
    vertex_count: int
    triangle_offset: int
    triangle_count: int
    minimum_world_m: _Vector3
    maximum_world_m: _Vector3


@dataclass(frozen=True, slots=True)
class _Projection:
    right: _Vector3
    up: _Vector3
    toward_camera: _Vector3
    minimum_x: float
    minimum_y: float
    scale: float
    margin_px: int
    width_px: int
    height_px: int

    def point(self, value: _Vector3) -> tuple[float, float, float]:
        projected_x = _dot(value, self.right)
        projected_y = _dot(value, self.up)
        depth = _dot(value, self.toward_camera)
        return (
            self.margin_px + (projected_x - self.minimum_x) * self.scale,
            self.height_px
            - self.margin_px
            - (projected_y - self.minimum_y) * self.scale,
            depth,
        )


class _RasterCanvas:
    def __init__(self, width: int, height: int, *, max_pixel_tests: int) -> None:
        self.width = width
        self.height = height
        self.pixels = bytearray(_BACKGROUND) * (width * height)
        self.depth = array("d", (-math.inf,)) * (width * height)
        self.max_pixel_tests = max_pixel_tests
        self.pixel_tests = 0

    def triangle(
        self,
        first: tuple[float, float, float],
        second: tuple[float, float, float],
        third: tuple[float, float, float],
        color: _Color,
    ) -> None:
        area = _edge(first, second, third[0], third[1])
        if abs(area) <= 1.0e-12:
            return
        minimum_x = max(0, math.floor(min(first[0], second[0], third[0])))
        maximum_x = min(self.width - 1, math.ceil(max(first[0], second[0], third[0])))
        minimum_y = max(0, math.floor(min(first[1], second[1], third[1])))
        maximum_y = min(self.height - 1, math.ceil(max(first[1], second[1], third[1])))
        if minimum_x > maximum_x or minimum_y > maximum_y:
            return
        pixel_tests = (maximum_x - minimum_x + 1) * (maximum_y - minimum_y + 1)
        if self.pixel_tests + pixel_tests > self.max_pixel_tests:
            raise ValueError("CuRobo collision preview exceeded its fixed pixel-work envelope")
        self.pixel_tests += pixel_tests
        positive = area > 0.0
        for pixel_y in range(minimum_y, maximum_y + 1):
            y = pixel_y + 0.5
            row_offset = pixel_y * self.width
            for pixel_x in range(minimum_x, maximum_x + 1):
                x = pixel_x + 0.5
                weight_first = _edge(second, third, x, y)
                weight_second = _edge(third, first, x, y)
                weight_third = _edge(first, second, x, y)
                if positive:
                    if weight_first < 0.0 or weight_second < 0.0 or weight_third < 0.0:
                        continue
                elif weight_first > 0.0 or weight_second > 0.0 or weight_third > 0.0:
                    continue
                depth = (
                    weight_first * first[2]
                    + weight_second * second[2]
                    + weight_third * third[2]
                ) / area
                index = row_offset + pixel_x
                if depth <= self.depth[index]:
                    continue
                self.depth[index] = depth
                offset = index * 3
                self.pixels[offset] = color[0]
                self.pixels[offset + 1] = color[1]
                self.pixels[offset + 2] = color[2]


@dataclass(frozen=True, slots=True)
class _RgbCanvas:
    width: int
    height: int
    pixels: bytearray


class _DigestingWriter:
    def __init__(self, stream: BinaryIO) -> None:
        self._stream = stream
        self._digest = sha256()
        self.byte_size = 0

    def write(self, payload: bytes | bytearray) -> None:
        self._stream.write(payload)
        self._digest.update(payload)
        self.byte_size += len(payload)

    @property
    def hexdigest(self) -> str:
        return self._digest.hexdigest()


def _dot(left: _Vector3, right: _Vector3) -> float:
    return sum(a * b for a, b in zip(left, right, strict=True))


def _cross(left: _Vector3, right: _Vector3) -> _Vector3:
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def _normalize(value: _Vector3) -> _Vector3:
    length = math.sqrt(_dot(value, value))
    if length <= 0.0:
        raise ValueError("preview camera basis must be non-zero")
    return cast(_Vector3, tuple(component / length for component in value))


def _edge(
    first: tuple[float, float, float],
    second: tuple[float, float, float],
    x: float,
    y: float,
) -> float:
    return (second[0] - first[0]) * (y - first[1]) - (second[1] - first[1]) * (x - first[0])


def _bounds(vertices: tuple[_Vector3, ...]) -> tuple[_Vector3, _Vector3]:
    return (
        cast(_Vector3, tuple(min(vertex[axis] for vertex in vertices) for axis in range(3))),
        cast(_Vector3, tuple(max(vertex[axis] for vertex in vertices) for axis in range(3))),
    )


def _records(
    meshes: tuple[WorldMeshProjection, ...],
) -> tuple[tuple[_ObjectRecord, ...], int, int, _Vector3 | None, _Vector3 | None]:
    records: list[_ObjectRecord] = []
    vertex_offset = 0
    triangle_offset = 0
    overall_minimum: list[float] | None = None
    overall_maximum: list[float] | None = None
    for object_index, mesh in enumerate(meshes):
        minimum, maximum = _bounds(mesh.vertices_world_m)
        if overall_minimum is None:
            overall_minimum = list(minimum)
            overall_maximum = list(maximum)
        else:
            assert overall_maximum is not None
            for axis in range(3):
                overall_minimum[axis] = min(overall_minimum[axis], minimum[axis])
                overall_maximum[axis] = max(overall_maximum[axis], maximum[axis])
        records.append(
            _ObjectRecord(
                object_index=object_index,
                geometry_id=mesh.geometry_id,
                mesh_sha256=mesh.mesh_sha256,
                content_sha256=mesh.content_sha256,
                vertex_offset=vertex_offset,
                vertex_count=len(mesh.vertices_world_m),
                triangle_offset=triangle_offset,
                triangle_count=len(mesh.triangles),
                minimum_world_m=minimum,
                maximum_world_m=maximum,
            )
        )
        vertex_offset += len(mesh.vertices_world_m)
        triangle_offset += len(mesh.triangles)
    if vertex_offset > _UINT32_MAX or triangle_offset > _UINT32_MAX or len(meshes) > _UINT32_MAX:
        raise ValueError("CuRobo collision artifact exceeds the binary PLY uint32 envelope")
    return (
        tuple(records),
        vertex_offset,
        triangle_offset,
        None if overall_minimum is None else cast(_Vector3, tuple(overall_minimum)),
        None if overall_maximum is None else cast(_Vector3, tuple(overall_maximum)),
    )


def _write_ply(
    path: Path,
    meshes: tuple[WorldMeshProjection, ...],
    *,
    sample_id: str,
    world_frame_id: str,
    vertex_count: int,
    triangle_count: int,
) -> tuple[str, int]:
    encoded_frame = base64.urlsafe_b64encode(world_frame_id.encode("utf-8")).decode("ascii")
    encoded_sample = base64.urlsafe_b64encode(sample_id.encode("utf-8")).decode("ascii")
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"comment schema {_PLY_SCHEMA}\n"
        f"comment source {CUROBO_COLLISION_ARTIFACT_SOURCE}\n"
        f"comment world_frame_id_base64url {encoded_frame}\n"
        f"comment sample_id_base64url {encoded_sample}\n"
        f"comment object_manifest {_MANIFEST_NAME}\n"
        f"element vertex {vertex_count}\n"
        "property double x\n"
        "property double y\n"
        "property double z\n"
        f"element face {triangle_count}\n"
        "property list uchar uint vertex_indices\n"
        "property uint object_index\n"
        "end_header\n"
    ).encode("ascii")
    vertex_struct = struct.Struct("<ddd")
    face_struct = struct.Struct("<BIIII")
    with path.open("wb") as stream:
        writer = _DigestingWriter(stream)
        writer.write(header)
        chunk = bytearray()
        for mesh in meshes:
            for vertex in mesh.vertices_world_m:
                chunk.extend(vertex_struct.pack(*vertex))
                if len(chunk) >= _CHUNK_BYTES:
                    writer.write(chunk)
                    chunk.clear()
        if chunk:
            writer.write(chunk)
            chunk.clear()
        vertex_offset = 0
        for object_index, mesh in enumerate(meshes):
            for triangle in mesh.triangles:
                chunk.extend(
                    face_struct.pack(
                        3,
                        vertex_offset + triangle[0],
                        vertex_offset + triangle[1],
                        vertex_offset + triangle[2],
                        object_index,
                    )
                )
                if len(chunk) >= _CHUNK_BYTES:
                    writer.write(chunk)
                    chunk.clear()
            vertex_offset += len(mesh.vertices_world_m)
        if chunk:
            writer.write(chunk)
        stream.flush()
        os.fsync(stream.fileno())
        return writer.hexdigest, writer.byte_size


def _projection(
    minimum: _Vector3 | None,
    maximum: _Vector3 | None,
    fallback_center: _Vector3,
    *,
    width_px: int,
    height_px: int,
) -> _Projection:
    toward_camera = _normalize((1.0, -1.35, 0.82))
    right = _normalize(_cross((0.0, 0.0, 1.0), toward_camera))
    up = _normalize(_cross(toward_camera, right))
    if minimum is None or maximum is None:
        minimum = cast(_Vector3, tuple(value - 1.0 for value in fallback_center))
        maximum = cast(_Vector3, tuple(value + 1.0 for value in fallback_center))
    corners = tuple(
        (x, y, z)
        for x in (minimum[0], maximum[0])
        for y in (minimum[1], maximum[1])
        for z in (minimum[2], maximum[2])
    )
    projected_x = tuple(_dot(corner, right) for corner in corners)
    projected_y = tuple(_dot(corner, up) for corner in corners)
    minimum_x = min(projected_x)
    maximum_x = max(projected_x)
    minimum_y = min(projected_y)
    maximum_y = max(projected_y)
    span_x = max(maximum_x - minimum_x, 1.0e-9)
    span_y = max(maximum_y - minimum_y, 1.0e-9)
    margin_px = max(4, round(_PREVIEW_MARGIN_PX * width_px / _PREVIEW_WIDTH_PX))
    scale = min((width_px - 2 * margin_px) / span_x, (height_px - 2 * margin_px) / span_y)
    used_width = span_x * scale
    used_height = span_y * scale
    minimum_x -= ((width_px - 2 * margin_px) - used_width) / (2.0 * scale)
    minimum_y -= ((height_px - 2 * margin_px) - used_height) / (2.0 * scale)
    return _Projection(
        right,
        up,
        toward_camera,
        minimum_x,
        minimum_y,
        scale,
        margin_px,
        width_px,
        height_px,
    )


def _object_color(geometry_id: str) -> _Color:
    digest = sha256(geometry_id.encode("utf-8")).digest()
    return _PALETTE[int.from_bytes(digest[:2], "big") % len(_PALETTE)]


def _lit_color(
    base: _Color,
    first: _Vector3,
    second: _Vector3,
    third: _Vector3,
) -> _Color:
    normal = _cross(
        cast(_Vector3, tuple(b - a for a, b in zip(first, second, strict=True))),
        cast(_Vector3, tuple(c - a for a, c in zip(first, third, strict=True))),
    )
    magnitude = math.sqrt(_dot(normal, normal))
    brightness = (
        0.65
        if magnitude <= 1.0e-15
        else 0.48 + 0.52 * abs(_dot(normal, _LIGHT_DIRECTION)) / magnitude
    )
    return cast(_Color, tuple(max(0, min(255, round(channel * brightness))) for channel in base))


def _png_chunk(kind: bytes, payload: bytes) -> bytes:
    checksum = zlib.crc32(kind)
    checksum = zlib.crc32(payload, checksum)
    return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", checksum & 0xFFFFFFFF)


def _encode_png(canvas: _RasterCanvas | _RgbCanvas, metadata: bytes) -> bytes:
    scanlines = bytearray()
    row_bytes = canvas.width * 3
    for row_index in range(canvas.height):
        scanlines.append(0)
        offset = row_index * row_bytes
        scanlines.extend(canvas.pixels[offset : offset + row_bytes])
    return b"".join(
        (
            _PNG_SIGNATURE,
            _png_chunk(
                b"IHDR",
                struct.pack(">IIBBBBB", canvas.width, canvas.height, 8, 2, 0, 0, 0),
            ),
            _png_chunk(b"tEXt", b"curobo_collision_preview\x00" + metadata),
            _png_chunk(b"IDAT", zlib.compress(bytes(scanlines), level=6)),
            _png_chunk(b"IEND", b""),
        )
    )


def _preview_raster_scale(
    meshes: tuple[WorldMeshProjection, ...],
    projection: _Projection,
    triangle_count: int,
) -> float:
    if triangle_count > _MAX_PREVIEW_TRIANGLES:
        raise ValueError("CuRobo collision preview exceeds its fixed triangle envelope")
    area_sum = 0
    span_sum = 0
    for mesh in meshes:
        projected = tuple(projection.point(vertex) for vertex in mesh.vertices_world_m)
        for first_index, second_index, third_index in mesh.triangles:
            points = (projected[first_index], projected[second_index], projected[third_index])
            span_x = max(
                1,
                math.ceil(max(point[0] for point in points))
                - math.floor(min(point[0] for point in points))
                + 1,
            )
            span_y = max(
                1,
                math.ceil(max(point[1] for point in points))
                - math.floor(min(point[1] for point in points))
                + 1,
            )
            area_sum += span_x * span_y
            span_sum += span_x + span_y

    def upper_bound(scale: float) -> float:
        return scale * scale * area_sum + 2.0 * scale * span_sum + 4.0 * triangle_count

    if upper_bound(1.0) <= _MAX_PREVIEW_PIXEL_TESTS:
        return 1.0
    minimum_scale = 0.25
    if upper_bound(minimum_scale) > _MAX_PREVIEW_PIXEL_TESTS:
        raise ValueError("CuRobo collision preview cannot fit its fixed pixel-work envelope")
    lower = minimum_scale
    upper = 1.0
    for _ in range(24):
        midpoint = (lower + upper) * 0.5
        if upper_bound(midpoint) <= _MAX_PREVIEW_PIXEL_TESTS:
            lower = midpoint
        else:
            upper = midpoint
    return lower


def _upscale_canvas(canvas: _RasterCanvas) -> _RgbCanvas:
    if (canvas.width, canvas.height) == (_PREVIEW_WIDTH_PX, _PREVIEW_HEIGHT_PX):
        return _RgbCanvas(canvas.width, canvas.height, canvas.pixels)
    pixels = bytearray(_PREVIEW_WIDTH_PX * _PREVIEW_HEIGHT_PX * 3)
    cached_rows: dict[int, bytes] = {}
    for target_y in range(_PREVIEW_HEIGHT_PX):
        source_y = min(canvas.height - 1, target_y * canvas.height // _PREVIEW_HEIGHT_PX)
        row = cached_rows.get(source_y)
        if row is None:
            expanded = bytearray(_PREVIEW_WIDTH_PX * 3)
            source_offset = source_y * canvas.width * 3
            for target_x in range(_PREVIEW_WIDTH_PX):
                source_x = min(canvas.width - 1, target_x * canvas.width // _PREVIEW_WIDTH_PX)
                source_pixel = source_offset + source_x * 3
                target_pixel = target_x * 3
                expanded[target_pixel : target_pixel + 3] = canvas.pixels[source_pixel : source_pixel + 3]
            row = bytes(expanded)
            cached_rows[source_y] = row
        target_offset = target_y * _PREVIEW_WIDTH_PX * 3
        pixels[target_offset : target_offset + len(row)] = row
    return _RgbCanvas(_PREVIEW_WIDTH_PX, _PREVIEW_HEIGHT_PX, pixels)


def _render_preview(
    meshes: tuple[WorldMeshProjection, ...],
    *,
    sample: AlignmentSample,
    minimum: _Vector3 | None,
    maximum: _Vector3 | None,
    surface_sha256: str,
    object_count: int,
    vertex_count: int,
    triangle_count: int,
) -> bytes:
    full_projection = _projection(
        minimum,
        maximum,
        sample.curobo.solver_root_world_pose.position_m,
        width_px=_PREVIEW_WIDTH_PX,
        height_px=_PREVIEW_HEIGHT_PX,
    )
    raster_scale = _preview_raster_scale(meshes, full_projection, triangle_count)
    raster_width = max(1, math.floor(_PREVIEW_WIDTH_PX * raster_scale))
    raster_height = max(1, math.floor(_PREVIEW_HEIGHT_PX * raster_scale))
    projection = _projection(
        minimum,
        maximum,
        sample.curobo.solver_root_world_pose.position_m,
        width_px=raster_width,
        height_px=raster_height,
    )
    canvas = _RasterCanvas(
        raster_width,
        raster_height,
        max_pixel_tests=_MAX_PREVIEW_PIXEL_TESTS,
    )
    for mesh in meshes:
        projected = tuple(projection.point(vertex) for vertex in mesh.vertices_world_m)
        base = _object_color(mesh.geometry_id)
        for first_index, second_index, third_index in mesh.triangles:
            first = mesh.vertices_world_m[first_index]
            second = mesh.vertices_world_m[second_index]
            third = mesh.vertices_world_m[third_index]
            canvas.triangle(
                projected[first_index],
                projected[second_index],
                projected[third_index],
                _lit_color(base, first, second, third),
            )
    metadata = json.dumps(
        {
            "camera": {
                "projection": "orthographic_oblique",
                "toward_camera_world": projection.toward_camera,
                "up_world": projection.up,
            },
            "geometry_scope": "all_loaded_checker_objects_vertices_and_triangles",
            "object_count": object_count,
            "preview_scope": "full_triangle_screen_space_zbuffer_view",
            "raster_height_px": raster_height,
            "raster_pixel_test_limit": _MAX_PREVIEW_PIXEL_TESTS,
            "raster_pixel_tests": canvas.pixel_tests,
            "raster_width_px": raster_width,
            "sample_id": sample.sample_id,
            "schema_version": _PREVIEW_SCHEMA,
            "source": CUROBO_COLLISION_ARTIFACT_SOURCE,
            "surface_sha256": surface_sha256,
            "triangle_count": triangle_count,
            "vertex_count": vertex_count,
            "world_bounds_m": {"maximum": maximum, "minimum": minimum},
            "world_frame_id": sample.curobo.identity.world_frame_id,
        },
        allow_nan=False,
        ensure_ascii=True,
        separators=(",", ":"),
        sort_keys=True,
    ).encode("ascii")
    return _encode_png(_upscale_canvas(canvas), metadata)


def _write_bytes(path: Path, payload: bytes) -> tuple[str, int]:
    with path.open("wb") as stream:
        stream.write(payload)
        stream.flush()
        os.fsync(stream.fileno())
    return sha256(payload).hexdigest(), len(payload)


def _canonical_json(payload: object) -> bytes:
    return (
        json.dumps(
            payload,
            allow_nan=False,
            ensure_ascii=True,
            separators=(",", ":"),
            sort_keys=True,
        )
        + "\n"
    ).encode("ascii")


def _obstacle_content_sha256(
    sample: AlignmentSample,
    meshes: tuple[WorldMeshProjection, ...],
) -> str:
    digest = sha256(b"fastsim-curobo-loaded-obstacle-content-v1\0")
    digest.update((1).to_bytes(8, "big"))
    encoded_sample_id = sample.sample_id.encode("utf-8")
    digest.update(len(encoded_sample_id).to_bytes(8, "big"))
    digest.update(encoded_sample_id)
    digest.update(len(meshes).to_bytes(8, "big"))
    for mesh in meshes:
        encoded_geometry_id = mesh.geometry_id.encode("utf-8")
        digest.update(len(encoded_geometry_id).to_bytes(8, "big"))
        digest.update(encoded_geometry_id)
        digest.update(bytes.fromhex(mesh.content_sha256))
    return digest.hexdigest()


def _cleanup_staging(path: Path) -> None:
    if not path.exists():
        return
    for child in path.iterdir():
        child.unlink()
    path.rmdir()


def write_curobo_collision_artifact(
    sample: AlignmentSample,
    output_root: str | Path,
) -> CuroboCollisionArtifactEvidence:
    """Write one complete checker surface set and publish it by atomic rename.

    The binary PLY stores every world-coordinate vertex and exact triangle, plus
    a per-face ``object_index``.  The manifest maps those indexes and contiguous
    vertex/face ranges back to checker obstacle IDs.  The PNG is a deterministic
    filled-surface view; it is a human preview, while PLY is the full authority.
    """

    if not isinstance(sample, AlignmentSample):
        raise TypeError("CuRobo collision artifact requires an AlignmentSample")
    if sample.curobo.source != CUROBO_LOADED_COLLISION_SOURCE or sample.curobo.scale_baked is not True:
        raise ValueError("CuRobo collision artifact requires scale-baked loaded-checker facts")
    root = Path(output_root)
    if not root.is_absolute():
        raise ValueError("CuRobo collision artifact output_root must be absolute")
    root.mkdir(parents=True, exist_ok=True)
    meshes = tuple(sorted(sample.curobo.obstacle_meshes, key=lambda mesh: mesh.geometry_id))
    records, vertex_count, triangle_count, minimum, maximum = _records(meshes)
    obstacle_content_sha256 = _obstacle_content_sha256(sample, meshes)
    token = sha256(sample.sample_id.encode("utf-8")).hexdigest()[:24]
    final_directory = root / f"sample-{token}"
    if final_directory.exists():
        raise FileExistsError(f"CuRobo collision artifact already exists for sample {sample.sample_id!r}")
    staging = Path(tempfile.mkdtemp(dir=root, prefix=f".sample-{token}."))
    try:
        surface_staging = staging / _PLY_NAME
        preview_staging = staging / _PREVIEW_NAME
        manifest_staging = staging / _MANIFEST_NAME
        surface_sha256, surface_byte_size = _write_ply(
            surface_staging,
            meshes,
            sample_id=sample.sample_id,
            world_frame_id=sample.curobo.identity.world_frame_id,
            vertex_count=vertex_count,
            triangle_count=triangle_count,
        )
        preview = _render_preview(
            meshes,
            sample=sample,
            minimum=minimum,
            maximum=maximum,
            surface_sha256=surface_sha256,
            object_count=len(records),
            vertex_count=vertex_count,
            triangle_count=triangle_count,
        )
        preview_sha256, preview_byte_size = _write_bytes(preview_staging, preview)
        manifest = {
            "complete": True,
            "counts": {
                "object_count": len(records),
                "triangle_count": triangle_count,
                "vertex_count": vertex_count,
            },
            "facts_source": sample.curobo.source,
            "objects": [
                {
                    "bounds_world_m": {
                        "maximum": record.maximum_world_m,
                        "minimum": record.minimum_world_m,
                    },
                    "geometry_id": record.geometry_id,
                    "mesh_sha256": record.mesh_sha256,
                    "content_sha256": record.content_sha256,
                    "object_index": record.object_index,
                    "triangle_count": record.triangle_count,
                    "triangle_offset": record.triangle_offset,
                    "vertex_count": record.vertex_count,
                    "vertex_offset": record.vertex_offset,
                }
                for record in records
            ],
            "preview": {
                "byte_size": preview_byte_size,
                "filename": _PREVIEW_NAME,
                "height_px": _PREVIEW_HEIGHT_PX,
                "role": "human_readable_filled_surface_view",
                "sha256": preview_sha256,
                "width_px": _PREVIEW_WIDTH_PX,
            },
            "sample_id": sample.sample_id,
            "scale_baked": True,
            "schema_version": _ARTIFACT_SCHEMA,
            "source": CUROBO_COLLISION_ARTIFACT_SOURCE,
            "obstacle_content_sha256": obstacle_content_sha256,
            "surface": {
                "byte_size": surface_byte_size,
                "coordinate_encoding": "float64_little_endian",
                "face_encoding": "triangle_uint32_indices_with_uint32_object_index",
                "filename": _PLY_NAME,
                "format": "binary_little_endian_ply",
                "role": "complete_numeric_authority",
                "sha256": surface_sha256,
            },
            "world_bounds_m": {"maximum": maximum, "minimum": minimum},
            "world_frame_id": sample.curobo.identity.world_frame_id,
        }
        manifest_sha256, manifest_byte_size = _write_bytes(
            manifest_staging,
            _canonical_json(manifest),
        )
        directory_descriptor = os.open(staging, os.O_RDONLY)
        try:
            os.fsync(directory_descriptor)
        finally:
            os.close(directory_descriptor)
        os.replace(staging, final_directory)
        root_descriptor = os.open(root, os.O_RDONLY)
        try:
            os.fsync(root_descriptor)
        finally:
            os.close(root_descriptor)
    except BaseException:
        _cleanup_staging(staging)
        raise
    return CuroboCollisionArtifactEvidence(
        source=CUROBO_COLLISION_ARTIFACT_SOURCE,
        sample_id=sample.sample_id,
        world_frame_id=sample.curobo.identity.world_frame_id,
        artifact_directory=str(final_directory),
        surface_path=str(final_directory / _PLY_NAME),
        surface_sha256=surface_sha256,
        surface_byte_size=surface_byte_size,
        preview_path=str(final_directory / _PREVIEW_NAME),
        preview_sha256=preview_sha256,
        preview_byte_size=preview_byte_size,
        preview_width_px=_PREVIEW_WIDTH_PX,
        preview_height_px=_PREVIEW_HEIGHT_PX,
        manifest_path=str(final_directory / _MANIFEST_NAME),
        manifest_sha256=manifest_sha256,
        manifest_byte_size=manifest_byte_size,
        obstacle_content_sha256=obstacle_content_sha256,
        object_count=len(records),
        vertex_count=vertex_count,
        triangle_count=triangle_count,
    )


__all__ = [
    "CUROBO_COLLISION_ARTIFACT_SOURCE",
    "CuroboCollisionArtifactEvidence",
    "write_curobo_collision_artifact",
]
