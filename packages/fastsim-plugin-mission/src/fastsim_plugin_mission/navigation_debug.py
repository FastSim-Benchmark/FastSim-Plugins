"""Deterministic, dependency-free PNG evidence for navigation planning."""

from __future__ import annotations

import base64
import json
import math
import os
import struct
import tempfile
import zlib
from collections.abc import Mapping
from dataclasses import dataclass
from hashlib import sha256
from itertools import pairwise
from pathlib import Path
from typing import TypeAlias

from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    MultiPolygonFootprint,
    NavigationCostmap,
    NavigationDirection,
    NavigationPath,
    NavigationPose2D,
    PolygonFootprint,
)
from fastsim_plugin_mission.task.unisolver.navigation.types import NavigationFootprint

_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
_MAX_IMAGE_PIXELS = 100_000_000
_Color: TypeAlias = tuple[int, int, int]

_UNKNOWN_COLOR: _Color = (128, 128, 128)
_OCCUPIED_COLOR: _Color = (0, 0, 0)
_FORWARD_COLOR: _Color = (32, 96, 224)
_REVERSE_COLOR: _Color = (240, 112, 24)
_ROTATION_COLOR: _Color = (144, 48, 176)
_START_COLOR: _Color = (0, 160, 48)
_GOAL_COLOR: _Color = (216, 32, 32)
_FOOTPRINT_COLOR: _Color = (0, 176, 176)


@dataclass(frozen=True, slots=True)
class NavigationDebugEvidence:
    """Content-addressed evidence returned after an atomic PNG write."""

    output_path: str
    sha256: str
    byte_size: int
    width_px: int
    height_px: int
    costmap_revision: int
    path_map_revision: int
    metadata_sha256: str


@dataclass(frozen=True, slots=True)
class _RenderedNavigationDebug:
    png: bytes
    width_px: int
    height_px: int
    metadata_sha256: str


class _Canvas:
    def __init__(self, width: int, height: int) -> None:
        self.width = width
        self.height = height
        self.pixels = bytearray(width * height * 3)

    def set_pixel(self, x: int, y: int, color: _Color) -> None:
        if not (0 <= x < self.width and 0 <= y < self.height):
            return
        offset = (y * self.width + x) * 3
        self.pixels[offset : offset + 3] = bytes(color)

    def fill_cell(
        self,
        map_x: int,
        map_y: int,
        pixels_per_cell: int,
        color: _Color,
    ) -> None:
        left = map_x * pixels_per_cell
        top = self.height - (map_y + 1) * pixels_per_cell
        row = bytes(color) * pixels_per_cell
        for pixel_y in range(top, top + pixels_per_cell):
            offset = (pixel_y * self.width + left) * 3
            self.pixels[offset : offset + len(row)] = row


def _cost_color(cost: int) -> _Color:
    if cost == 0:
        return (255, 255, 255)
    if cost == 254:
        return _OCCUPIED_COLOR
    if cost == 255:
        return _UNKNOWN_COLOR
    # FastSim treats 1..253 as traversable costs. Keep the darkest soft value
    # visibly distinct from lethal black and unknown gray.
    intensity = 255 - round(191 * cost / 253)
    return (intensity, intensity, intensity)


def _validate_inputs(
    costmap: NavigationCostmap,
    path: NavigationPath,
    start: NavigationPose2D,
    goal: NavigationPose2D,
    pixels_per_cell: int,
) -> tuple[int, int]:
    if not isinstance(costmap, NavigationCostmap):
        raise TypeError("costmap must be a NavigationCostmap")
    rows = costmap.cells
    if (
        not isinstance(rows, tuple)
        or not rows
        or any(not isinstance(row, tuple) for row in rows)
        or not rows[0]
        or any(len(row) != len(rows[0]) for row in rows)
        or any(
            not isinstance(value, int) or isinstance(value, bool) or not 0 <= value <= 255
            for row in rows
            for value in row
        )
    ):
        raise ValueError("costmap cells must be a non-empty rectangular uint8 grid")
    if (
        not math.isfinite(costmap.resolution)
        or costmap.resolution <= 0.0
        or not math.isfinite(costmap.origin_x)
        or not math.isfinite(costmap.origin_y)
    ):
        raise ValueError("costmap geometry must be finite with positive resolution")
    if not isinstance(path, NavigationPath):
        raise TypeError("path must be a NavigationPath")
    if not isinstance(start, NavigationPose2D) or not isinstance(goal, NavigationPose2D):
        raise TypeError("start and goal must be NavigationPose2D values")
    if len(path.poses) != len(path.directions) or any(
        not isinstance(direction, NavigationDirection) for direction in path.directions
    ):
        raise ValueError("navigation path poses and directions must be aligned")
    if (
        start.frame_id != costmap.frame_id
        or goal.frame_id != costmap.frame_id
        or any(pose.frame_id != costmap.frame_id for pose in path.poses)
    ):
        raise ValueError("costmap, path, start, and goal must use the same frame")
    pose_values = (
        start.x,
        start.y,
        start.yaw,
        goal.x,
        goal.y,
        goal.yaw,
        *(value for pose in path.poses for value in (pose.x, pose.y, pose.yaw)),
    )
    if any(not math.isfinite(value) for value in pose_values):
        raise ValueError("navigation poses must contain only finite values")
    if not isinstance(pixels_per_cell, int) or isinstance(pixels_per_cell, bool) or not 1 <= pixels_per_cell <= 64:
        raise ValueError("pixels_per_cell must be an integer in [1, 64]")
    width = len(rows[0]) * pixels_per_cell
    height = len(rows) * pixels_per_cell
    if width * height > _MAX_IMAGE_PIXELS:
        raise ValueError("navigation debug image exceeds the pixel safety limit")
    return width, height


def _world_to_pixel(
    pose: NavigationPose2D,
    costmap: NavigationCostmap,
    pixels_per_cell: int,
    height_px: int,
) -> tuple[int, int]:
    scaled_x = (pose.x - costmap.origin_x) / costmap.resolution * pixels_per_cell
    scaled_y = (pose.y - costmap.origin_y) / costmap.resolution * pixels_per_cell
    return round(scaled_x - 0.5), height_px - 1 - round(scaled_y - 0.5)


def _world_point_to_pixel(
    point: tuple[float, float],
    costmap: NavigationCostmap,
    pixels_per_cell: int,
    height_px: int,
) -> tuple[int, int]:
    scaled_x = (point[0] - costmap.origin_x) / costmap.resolution * pixels_per_cell
    scaled_y = (point[1] - costmap.origin_y) / costmap.resolution * pixels_per_cell
    return round(scaled_x - 0.5), height_px - 1 - round(scaled_y - 0.5)


def _draw_disk(canvas: _Canvas, center: tuple[int, int], radius: int, color: _Color) -> None:
    center_x, center_y = center
    for offset_y in range(-radius, radius + 1):
        for offset_x in range(-radius, radius + 1):
            if offset_x * offset_x + offset_y * offset_y <= radius * radius:
                canvas.set_pixel(center_x + offset_x, center_y + offset_y, color)


def _draw_line(
    canvas: _Canvas,
    start: tuple[int, int],
    end: tuple[int, int],
    color: _Color,
    *,
    thickness: int,
) -> None:
    x0, y0 = start
    x1, y1 = end
    delta_x = abs(x1 - x0)
    step_x = 1 if x0 < x1 else -1
    delta_y = -abs(y1 - y0)
    step_y = 1 if y0 < y1 else -1
    error = delta_x + delta_y
    radius = max(0, (thickness - 1) // 2)
    while True:
        _draw_disk(canvas, (x0, y0), radius, color)
        if x0 == x1 and y0 == y1:
            return
        doubled = 2 * error
        if doubled >= delta_y:
            error += delta_y
            x0 += step_x
        if doubled <= delta_x:
            error += delta_x
            y0 += step_y


def _draw_marker(
    canvas: _Canvas,
    center: tuple[int, int],
    color: _Color,
    radius: int,
    *,
    diagonal: bool,
) -> None:
    x, y = center
    for offset in range(-radius, radius + 1):
        if diagonal:
            canvas.set_pixel(x + offset, y + offset, color)
            canvas.set_pixel(x + offset, y - offset, color)
        else:
            canvas.set_pixel(x + offset, y, color)
            canvas.set_pixel(x, y + offset, color)


def _transform_local_point(
    pose: NavigationPose2D,
    point: tuple[float, float],
) -> tuple[float, float]:
    cosine = math.cos(pose.yaw)
    sine = math.sin(pose.yaw)
    return (
        pose.x + cosine * point[0] - sine * point[1],
        pose.y + sine * point[0] + cosine * point[1],
    )


def _footprint_polygons(
    footprint: NavigationFootprint,
) -> tuple[tuple[tuple[float, float], ...], ...]:
    if isinstance(footprint, CircleFootprint):
        if not math.isfinite(footprint.radius) or footprint.radius <= 0.0:
            raise ValueError("circle footprint radius must be finite and positive")
        return (
            tuple(
                (
                    footprint.radius * math.cos(2.0 * math.pi * index / 48),
                    footprint.radius * math.sin(2.0 * math.pi * index / 48),
                )
                for index in range(48)
            ),
        )
    polygons: tuple[tuple[tuple[float, float], ...], ...]
    if isinstance(footprint, PolygonFootprint):
        polygons = (footprint.points,)
    elif isinstance(footprint, MultiPolygonFootprint):
        polygons = footprint.polygons
    else:
        raise TypeError("footprint must be a supported navigation footprint")
    if not polygons or any(
        len(polygon) < 3
        or any(len(point) != 2 or any(not math.isfinite(value) for value in point) for point in polygon)
        for polygon in polygons
    ):
        raise ValueError("polygon footprint geometry is invalid")
    return polygons


def _draw_footprint(
    canvas: _Canvas,
    footprint: NavigationFootprint,
    pose: NavigationPose2D,
    costmap: NavigationCostmap,
    pixels_per_cell: int,
) -> None:
    for polygon in _footprint_polygons(footprint):
        pixels = tuple(
            _world_point_to_pixel(
                _transform_local_point(pose, point),
                costmap,
                pixels_per_cell,
                canvas.height,
            )
            for point in polygon
        )
        for first, second in zip(pixels, pixels[1:] + pixels[:1], strict=True):
            _draw_line(canvas, first, second, _FOOTPRINT_COLOR, thickness=1)


def _direction_color(direction: NavigationDirection) -> _Color:
    if direction is NavigationDirection.REVERSE:
        return _REVERSE_COLOR
    if direction is NavigationDirection.ROTATION:
        return _ROTATION_COLOR
    return _FORWARD_COLOR


def _png_chunk(kind: bytes, payload: bytes) -> bytes:
    checksum = zlib.crc32(kind)
    checksum = zlib.crc32(payload, checksum) & 0xFFFFFFFF
    return struct.pack(">I", len(payload)) + kind + payload + struct.pack(">I", checksum)


def _encode_png(canvas: _Canvas, metadata_json: bytes) -> bytes:
    scanlines = bytearray()
    row_size = canvas.width * 3
    for row_index in range(canvas.height):
        scanlines.append(0)
        start = row_index * row_size
        scanlines.extend(canvas.pixels[start : start + row_size])
    header = struct.pack(">IIBBBBB", canvas.width, canvas.height, 8, 2, 0, 0, 0)
    text = b"navigation_debug\x00" + metadata_json
    return b"".join(
        (
            _PNG_SIGNATURE,
            _png_chunk(b"IHDR", header),
            _png_chunk(b"tEXt", text),
            _png_chunk(b"IDAT", zlib.compress(bytes(scanlines), level=9)),
            _png_chunk(b"IEND", b""),
        )
    )


def _canonical_metadata(
    metadata: Mapping[str, object] | None,
    *,
    costmap: NavigationCostmap,
    path: NavigationPath,
    start: NavigationPose2D,
    goal: NavigationPose2D,
    width_px: int,
    height_px: int,
    footprint: NavigationFootprint | None,
) -> tuple[bytes, str]:
    supplied = {} if metadata is None else dict(metadata)
    try:
        supplied_json = json.dumps(
            supplied,
            allow_nan=False,
            ensure_ascii=True,
            separators=(",", ":"),
            sort_keys=True,
        ).encode("ascii")
    except (TypeError, ValueError) as error:
        raise ValueError("metadata must be deterministically JSON serializable") from error
    document = {
        "replay_costmap_zlib_base64": base64.b64encode(
            zlib.compress(bytes(value for row in costmap.cells for value in row))
        ).decode("ascii"),
        "replay_footprint": (
            {"kind": "circle", "radius": footprint.radius}
            if isinstance(footprint, CircleFootprint)
            else {"kind": "multipolygon", "polygons": _footprint_polygons(footprint)}
            if footprint is not None
            else None
        ),
        "costmap_height_cells": len(costmap.cells),
        "costmap_origin_xy_m": [costmap.origin_x, costmap.origin_y],
        "costmap_resolution_m": costmap.resolution,
        "costmap_revision": costmap.revision,
        "costmap_width_cells": len(costmap.cells[0]),
        "frame_id": costmap.frame_id.value,
        "goal": [goal.x, goal.y, goal.yaw],
        "height_px": height_px,
        "metadata": supplied,
        "path_goal_revision": path.goal_revision,
        "path_map_revision": path.map_revision,
        "path_robot_revision": path.robot_revision,
        "start": [start.x, start.y, start.yaw],
        "width_px": width_px,
    }
    document_json = json.dumps(
        document,
        allow_nan=False,
        ensure_ascii=True,
        separators=(",", ":"),
        sort_keys=True,
    ).encode("ascii")
    return document_json, sha256(supplied_json).hexdigest()


def _atomic_write(output_path: Path, payload: bytes) -> None:
    parent = output_path.parent
    if not parent.is_dir():
        raise ValueError("navigation debug output parent directory does not exist")
    descriptor, temporary_name = tempfile.mkstemp(
        dir=parent,
        prefix=f".{output_path.name}.",
        suffix=".tmp",
    )
    temporary_path = Path(temporary_name)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(payload)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_path, output_path)
    except BaseException:
        temporary_path.unlink(missing_ok=True)
        raise


def render_navigation_debug_png(
    *,
    costmap: NavigationCostmap,
    path: NavigationPath,
    start: NavigationPose2D,
    goal: NavigationPose2D,
    metadata: Mapping[str, object] | None = None,
    footprint: NavigationFootprint | None = None,
    pixels_per_cell: int = 8,
) -> bytes:
    """Return deterministic navigation-debug PNG bytes without filesystem I/O.

    The PNG uses the costmap's world frame and renders map ``y=0`` at the
    bottom. Optional footprint outlines are sampled along the planned path. No
    timestamps, filesystem paths, or random identifiers are embedded.
    """

    return _render_navigation_debug(
        costmap=costmap,
        path=path,
        start=start,
        goal=goal,
        metadata=metadata,
        footprint=footprint,
        pixels_per_cell=pixels_per_cell,
    ).png


def _render_navigation_debug(
    *,
    costmap: NavigationCostmap,
    path: NavigationPath,
    start: NavigationPose2D,
    goal: NavigationPose2D,
    metadata: Mapping[str, object] | None,
    footprint: NavigationFootprint | None,
    pixels_per_cell: int,
) -> _RenderedNavigationDebug:
    width, height = _validate_inputs(costmap, path, start, goal, pixels_per_cell)
    canvas = _Canvas(width, height)
    for map_y, row in enumerate(costmap.cells):
        for map_x, cost in enumerate(row):
            canvas.fill_cell(map_x, map_y, pixels_per_cell, _cost_color(cost))

    if footprint is not None:
        sample_limit = 32
        sample_step = max(1, math.ceil(len(path.poses) / sample_limit))
        sampled = path.poses[::sample_step]
        if sampled and sampled[-1] != path.poses[-1]:
            sampled += (path.poses[-1],)
        for pose in (start, *sampled, goal):
            _draw_footprint(canvas, footprint, pose, costmap, pixels_per_cell)

    path_pixels = tuple(_world_to_pixel(pose, costmap, pixels_per_cell, height) for pose in path.poses)
    thickness = max(1, pixels_per_cell // 4)
    if len(path_pixels) == 1:
        _draw_disk(
            canvas,
            path_pixels[0],
            max(1, thickness // 2),
            _direction_color(path.directions[0]),
        )
    else:
        for index, (first, second) in enumerate(pairwise(path_pixels)):
            _draw_line(
                canvas,
                first,
                second,
                _direction_color(path.directions[index + 1]),
                thickness=thickness,
            )

    marker_radius = max(2, pixels_per_cell // 3)
    _draw_marker(
        canvas,
        _world_to_pixel(start, costmap, pixels_per_cell, height),
        _START_COLOR,
        marker_radius,
        diagonal=False,
    )
    _draw_marker(
        canvas,
        _world_to_pixel(goal, costmap, pixels_per_cell, height),
        _GOAL_COLOR,
        marker_radius,
        diagonal=True,
    )

    metadata_json, metadata_digest = _canonical_metadata(
        metadata,
        costmap=costmap,
        path=path,
        start=start,
        goal=goal,
        width_px=width,
        height_px=height,
        footprint=footprint,
    )
    png = _encode_png(canvas, metadata_json)
    return _RenderedNavigationDebug(
        png=png,
        width_px=width,
        height_px=height,
        metadata_sha256=metadata_digest,
    )


def write_navigation_debug_png(
    *,
    costmap: NavigationCostmap,
    path: NavigationPath,
    start: NavigationPose2D,
    goal: NavigationPose2D,
    output_path: str | Path,
    metadata: Mapping[str, object] | None = None,
    footprint: NavigationFootprint | None = None,
    pixels_per_cell: int = 8,
) -> NavigationDebugEvidence:
    """Render and atomically write a PNG to a caller-selected absolute path."""

    destination = Path(output_path)
    if not destination.is_absolute():
        raise ValueError("navigation debug output_path must be absolute")
    if destination.suffix.lower() != ".png":
        raise ValueError("navigation debug output_path must end in .png")
    rendered = _render_navigation_debug(
        costmap=costmap,
        path=path,
        start=start,
        goal=goal,
        metadata=metadata,
        footprint=footprint,
        pixels_per_cell=pixels_per_cell,
    )
    png = rendered.png
    digest = sha256(png).hexdigest()
    _atomic_write(destination, png)
    return NavigationDebugEvidence(
        output_path=str(destination),
        sha256=digest,
        byte_size=len(png),
        width_px=rendered.width_px,
        height_px=rendered.height_px,
        costmap_revision=costmap.revision,
        path_map_revision=path.map_revision,
        metadata_sha256=rendered.metadata_sha256,
    )


__all__ = [
    "NavigationDebugEvidence",
    "render_navigation_debug_png",
    "write_navigation_debug_png",
]
