from __future__ import annotations

import base64
import json
import struct
import zlib
from pathlib import Path

from fastsim_plugin_mission.navigation_debug import (
    render_navigation_debug_png,
    write_navigation_debug_png,
)
from fastsim_plugin_mission.task.unisolver.core import FrameId
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationDirection,
    NavigationPath,
    NavigationPose2D,
    PolygonFootprint,
)

PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
FORWARD_COLOR = (32, 96, 224)
REVERSE_COLOR = (240, 112, 24)
ROTATION_COLOR = (144, 48, 176)
FOOTPRINT_COLOR = (0, 176, 176)


def _pose(frame: FrameId, x: float, y: float) -> NavigationPose2D:
    return NavigationPose2D(frame, x, y, 0.0)


def _path(frame: FrameId, points: tuple[tuple[float, float], ...]) -> NavigationPath:
    return NavigationPath(
        poses=tuple(_pose(frame, x, y) for x, y in points),
        directions=tuple(NavigationDirection.FORWARD for _ in points),
        map_revision=7,
        robot_revision=11,
        goal_revision=13,
    )


def _decode_rgb_png(payload: bytes) -> tuple[int, int, bytes]:
    assert payload.startswith(PNG_SIGNATURE)
    offset = len(PNG_SIGNATURE)
    width = height = 0
    compressed = bytearray()
    while offset < len(payload):
        size = struct.unpack(">I", payload[offset : offset + 4])[0]
        kind = payload[offset + 4 : offset + 8]
        chunk = payload[offset + 8 : offset + 8 + size]
        offset += 12 + size
        if kind == b"IHDR":
            width, height, depth, color_type, compression, filtering, interlace = struct.unpack(">IIBBBBB", chunk)
            assert (depth, color_type, compression, filtering, interlace) == (8, 2, 0, 0, 0)
        elif kind == b"IDAT":
            compressed.extend(chunk)
        elif kind == b"IEND":
            break
    raw = zlib.decompress(bytes(compressed))
    rows = bytearray()
    row_size = width * 3
    for row_index in range(height):
        offset = row_index * (row_size + 1)
        assert raw[offset] == 0
        rows.extend(raw[offset + 1 : offset + 1 + row_size])
    return width, height, bytes(rows)


def _decode_navigation_metadata(payload: bytes) -> dict[str, object]:
    offset = len(PNG_SIGNATURE)
    while offset < len(payload):
        size = struct.unpack(">I", payload[offset : offset + 4])[0]
        kind = payload[offset + 4 : offset + 8]
        chunk = payload[offset + 8 : offset + 8 + size]
        offset += 12 + size
        if kind == b"tEXt" and chunk.startswith(b"navigation_debug\x00"):
            decoded = json.loads(chunk.split(b"\x00", 1)[1])
            assert type(decoded) is dict
            return decoded
    raise AssertionError("navigation debug PNG omitted its metadata")


def _pixel(pixels: bytes, width: int, x: int, y: int) -> tuple[int, int, int]:
    offset = (y * width + x) * 3
    return tuple(pixels[offset : offset + 3])  # type: ignore[return-value]


def test_replay_preserves_obstacles_unknown_cells_and_exact_polygon() -> None:
    frame = FrameId.world()
    costmap = NavigationCostmap(frame_id=frame, cells=((0, 254, 255), (1, 253, 0)), resolution=0.1)
    path = _path(frame, ((0.05, 0.05), (0.25, 0.15)))
    points = ((-0.013, -0.027), (0.039, -0.027), (0.007, 0.051))
    payload = render_navigation_debug_png(
        costmap=costmap, path=path, start=path.poses[0], goal=path.poses[-1],
        footprint=PolygonFootprint(points),
    )
    document = _decode_navigation_metadata(payload)
    assert zlib.decompress(base64.b64decode(document["replay_costmap_zlib_base64"])) == bytes((0, 254, 255, 1, 253, 0))
    assert document["replay_footprint"] == {"kind": "multipolygon", "polygons": [[list(p) for p in points]]}


def test_png_is_deterministic_and_returns_content_evidence(tmp_path: Path) -> None:
    frame = FrameId.world()
    costmap = NavigationCostmap(
        frame_id=frame,
        cells=((0, 0, 0), (0, 0, 0)),
        resolution=1.0,
        revision=7,
    )
    path = _path(frame, ((0.5, 0.5), (2.5, 1.5)))
    first_output = tmp_path / "first.png"
    second_output = tmp_path / "second.png"

    first_bytes = render_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=path.poses[0],
        goal=path.poses[-1],
        metadata={"z": 2, "a": "scene"},
        footprint=CircleFootprint(0.2),
        pixels_per_cell=6,
    )
    second_bytes = render_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=path.poses[0],
        goal=path.poses[-1],
        metadata={"a": "scene", "z": 2},
        footprint=CircleFootprint(0.2),
        pixels_per_cell=6,
    )
    first = write_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=path.poses[0],
        goal=path.poses[-1],
        output_path=first_output,
        metadata={"z": 2, "a": "scene"},
        footprint=CircleFootprint(0.2),
        pixels_per_cell=6,
    )
    second = write_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=path.poses[0],
        goal=path.poses[-1],
        output_path=second_output,
        metadata={"a": "scene", "z": 2},
        footprint=CircleFootprint(0.2),
        pixels_per_cell=6,
    )

    assert first_bytes.startswith(PNG_SIGNATURE)
    assert first_bytes == second_bytes
    replay = _decode_navigation_metadata(first_bytes)
    assert zlib.decompress(base64.b64decode(replay["replay_costmap_zlib_base64"])) == bytes(6)
    assert replay["replay_footprint"] == {"kind": "circle", "radius": 0.2}
    assert first_output.read_bytes() == first_bytes
    assert first_output.read_bytes() == second_output.read_bytes()
    assert first.sha256 == second.sha256
    assert first.metadata_sha256 == second.metadata_sha256
    assert first.byte_size == len(first_output.read_bytes())
    assert (first.width_px, first.height_px) == (18, 12)
    assert first.costmap_revision == first.path_map_revision == 7
    assert first.output_path == str(first_output)
    assert not tuple(tmp_path.glob(".*.tmp"))
    document = _decode_navigation_metadata(first_bytes)
    assert document["costmap_origin_xy_m"] == [0.0, 0.0]
    assert document["costmap_resolution_m"] == 1.0
    assert document["costmap_width_cells"] == 3
    assert document["costmap_height_cells"] == 2


def test_costmap_y_zero_is_bottom_and_cost_classes_have_distinct_colors(
    tmp_path: Path,
) -> None:
    frame = FrameId.world()
    costmap = NavigationCostmap(
        frame_id=frame,
        cells=(
            (0, 0, 0, 0),
            (254, 255, 126, 0),
        ),
        resolution=1.0,
        revision=7,
    )
    path = _path(frame, ((3.5, 0.5),))
    output = tmp_path / "orientation.png"

    payload = render_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=path.poses[0],
        goal=path.poses[0],
        pixels_per_cell=4,
    )
    output.write_bytes(payload)

    width, height, pixels = _decode_rgb_png(output.read_bytes())
    assert (width, height) == (16, 8)
    assert _pixel(pixels, width, 1, 1) == (0, 0, 0)
    assert _pixel(pixels, width, 5, 1) == (128, 128, 128)
    soft = _pixel(pixels, width, 9, 1)
    assert 0 < soft[0] == soft[1] == soft[2] < 255
    assert _pixel(pixels, width, 1, height - 2) == (255, 255, 255)


def test_planned_path_is_rasterized_over_the_costmap(tmp_path: Path) -> None:
    frame = FrameId.world()
    costmap = NavigationCostmap(
        frame_id=frame,
        cells=tuple(tuple(0 for _ in range(5)) for _ in range(3)),
        resolution=1.0,
        revision=7,
    )
    path = _path(frame, ((0.5, 1.5), (2.5, 1.5), (4.5, 1.5)))
    output = tmp_path / "path.png"

    payload = render_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=path.poses[0],
        goal=path.poses[-1],
        footprint=CircleFootprint(0.5),
        pixels_per_cell=8,
    )
    output.write_bytes(payload)

    width, height, pixels = _decode_rgb_png(output.read_bytes())
    assert (width, height) == (40, 24)
    assert _pixel(pixels, width, 20, 11) == FORWARD_COLOR
    assert _pixel(pixels, width, 20, 7) == FOOTPRINT_COLOR
    assert _pixel(pixels, width, 20, 3) == (255, 255, 255)


def test_failed_empty_path_still_rasterizes_start_goal_and_footprint() -> None:
    frame = FrameId.world()
    costmap = NavigationCostmap(
        frame_id=frame,
        cells=tuple(tuple(0 for _ in range(5)) for _ in range(3)),
        resolution=1.0,
        revision=7,
    )
    path = _path(frame, ())
    start = _pose(frame, 0.5, 1.5)
    goal = _pose(frame, 4.5, 1.5)

    payload = render_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=start,
        goal=goal,
        footprint=CircleFootprint(0.5),
        pixels_per_cell=8,
    )

    width, height, pixels = _decode_rgb_png(payload)
    assert (width, height) == (40, 24)
    assert FOOTPRINT_COLOR in {
        _pixel(pixels, width, x, y)
        for y in range(height)
        for x in range(width)
    }
    assert _decode_navigation_metadata(payload)["path_map_revision"] == 7


def test_each_segment_uses_its_arrival_pose_direction() -> None:
    frame = FrameId.world()
    costmap = NavigationCostmap(
        frame_id=frame,
        cells=tuple(tuple(0 for _ in range(5)) for _ in range(3)),
        resolution=1.0,
        revision=7,
    )
    poses = tuple(_pose(frame, x, 1.5) for x in (0.5, 2.5, 4.5))
    path = NavigationPath(
        poses=poses,
        directions=(
            NavigationDirection.FORWARD,
            NavigationDirection.REVERSE,
            NavigationDirection.ROTATION,
        ),
        map_revision=7,
        robot_revision=11,
        goal_revision=13,
    )

    payload = render_navigation_debug_png(
        costmap=costmap,
        path=path,
        start=poses[0],
        goal=poses[-1],
        pixels_per_cell=8,
    )

    width, _, pixels = _decode_rgb_png(payload)
    assert _pixel(pixels, width, 12, 11) == REVERSE_COLOR
    assert _pixel(pixels, width, 28, 11) == ROTATION_COLOR
