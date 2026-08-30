from __future__ import annotations

import json
import struct
import zlib
from pathlib import Path

import pytest

from fastsim_plugin_mission.curobo_artifacts import (
    CUROBO_COLLISION_ARTIFACT_SOURCE,
    write_curobo_collision_artifact,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentIdentity,
    AlignmentSample,
    CuroboAlignmentFacts,
    SimulationAlignmentFacts,
    WorldMeshProjection,
    WorldPose,
)

_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def _mesh(
    geometry_id: str,
    digest_character: str,
    vertices: tuple[tuple[float, float, float], ...],
    triangles: tuple[tuple[int, int, int], ...],
) -> WorldMeshProjection:
    return WorldMeshProjection(geometry_id, digest_character * 64, vertices, triangles)


def _sample() -> AlignmentSample:
    identity = AlignmentIdentity("frame.world", "a" * 64, "b" * 64)
    floor = _mesh(
        "geometry.floor",
        "c",
        ((4.0, 2.0, 0.04), (8.0, 2.0, 0.04), (8.0, 6.0, 0.04), (4.0, 6.0, 0.04)),
        ((0, 1, 2), (0, 2, 3)),
    )
    table = _mesh(
        "geometry.table",
        "d",
        ((5.0, 3.0, 0.5), (6.0, 3.0, 0.5), (5.5, 4.0, 1.0)),
        ((0, 1, 2),),
    )
    simulation = SimulationAlignmentFacts(
        identity=identity,
        joint_state_sha256="e" * 64,
        solver_root_world_pose=WorldPose((5.0, 3.0, 0.04)),
        link_world_poses=(),
        sphere_templates=(),
        expected_obstacle_ids=("geometry.floor", "geometry.table"),
        obstacle_meshes=(floor, table),
    )
    curobo = CuroboAlignmentFacts(
        identity=identity,
        joint_state_sha256="e" * 64,
        solver_root_world_pose=WorldPose((5.0, 3.0, 0.04)),
        link_world_poses=(),
        collision_spheres=(),
        obstacle_meshes=(table, floor),
        admitted_obstacle_ids=("geometry.floor", "geometry.table"),
        excluded_obstacle_ids=(),
    )
    return AlignmentSample("capture:whole_body_left:00000001", simulation, curobo)


def _png_chunks(payload: bytes) -> tuple[tuple[bytes, bytes], ...]:
    assert payload.startswith(_PNG_SIGNATURE)
    chunks: list[tuple[bytes, bytes]] = []
    offset = len(_PNG_SIGNATURE)
    while offset < len(payload):
        size = struct.unpack(">I", payload[offset : offset + 4])[0]
        kind = payload[offset + 4 : offset + 8]
        chunk = payload[offset + 8 : offset + 8 + size]
        chunks.append((kind, chunk))
        offset += size + 12
        if kind == b"IEND":
            break
    return tuple(chunks)


def test_writer_preserves_full_objects_world_vertices_and_faces_atomically(
    tmp_path: Path,
) -> None:
    sample = _sample()

    evidence = write_curobo_collision_artifact(sample, tmp_path.resolve())

    assert evidence.source == CUROBO_COLLISION_ARTIFACT_SOURCE
    assert (evidence.object_count, evidence.vertex_count, evidence.triangle_count) == (2, 7, 3)
    assert Path(evidence.artifact_directory).parent == tmp_path.resolve()
    assert not tuple(tmp_path.glob(".sample-*"))
    surface = Path(evidence.surface_path).read_bytes()
    header_end = surface.index(b"end_header\n") + len(b"end_header\n")
    header = surface[:header_end].decode("ascii")
    assert "format binary_little_endian 1.0" in header
    assert "element vertex 7" in header
    assert "element face 3" in header
    assert "property uint object_index" in header
    offset = header_end
    vertices = tuple(
        struct.unpack_from("<ddd", surface, offset + index * 24)
        for index in range(7)
    )
    assert vertices == (
        (4.0, 2.0, 0.04),
        (8.0, 2.0, 0.04),
        (8.0, 6.0, 0.04),
        (4.0, 6.0, 0.04),
        (5.0, 3.0, 0.5),
        (6.0, 3.0, 0.5),
        (5.5, 4.0, 1.0),
    )
    face_offset = offset + 7 * 24
    faces = tuple(
        struct.unpack_from("<BIIII", surface, face_offset + index * 17)
        for index in range(3)
    )
    assert faces == (
        (3, 0, 1, 2, 0),
        (3, 0, 2, 3, 0),
        (3, 4, 5, 6, 1),
    )
    manifest = json.loads(Path(evidence.manifest_path).read_text(encoding="ascii"))
    assert manifest["complete"] is True
    assert manifest["source"] == CUROBO_COLLISION_ARTIFACT_SOURCE
    assert manifest["surface"]["role"] == "complete_numeric_authority"
    assert manifest["obstacle_content_sha256"] == evidence.obstacle_content_sha256
    assert [item["geometry_id"] for item in manifest["objects"]] == [
        "geometry.floor",
        "geometry.table",
    ]
    assert [item["object_index"] for item in manifest["objects"]] == [0, 1]
    assert [item["content_sha256"] for item in manifest["objects"]] == [
        sample.curobo.obstacle_meshes[1].content_sha256,
        sample.curobo.obstacle_meshes[0].content_sha256,
    ]
    assert [item["vertex_offset"] for item in manifest["objects"]] == [0, 4]
    assert [item["triangle_offset"] for item in manifest["objects"]] == [0, 2]


def test_preview_is_deterministic_filled_surface_view_of_complete_asset(
    tmp_path: Path,
) -> None:
    sample = _sample()
    first = write_curobo_collision_artifact(sample, (tmp_path / "first").resolve())
    second = write_curobo_collision_artifact(sample, (tmp_path / "second").resolve())

    assert first.surface_sha256 == second.surface_sha256
    assert first.preview_sha256 == second.preview_sha256
    assert first.manifest_sha256 == second.manifest_sha256
    payload = Path(first.preview_path).read_bytes()
    chunks = _png_chunks(payload)
    header = next(chunk for kind, chunk in chunks if kind == b"IHDR")
    width, height, depth, color_type, *_ = struct.unpack(">IIBBBBB", header)
    assert (width, height, depth, color_type) == (1_280, 800, 8, 2)
    metadata_chunk = next(
        chunk for kind, chunk in chunks if kind == b"tEXt" and chunk.startswith(b"curobo_collision_preview\x00")
    )
    metadata = json.loads(metadata_chunk.split(b"\x00", 1)[1])
    assert metadata["source"] == CUROBO_COLLISION_ARTIFACT_SOURCE
    assert metadata["geometry_scope"] == "all_loaded_checker_objects_vertices_and_triangles"
    assert metadata["preview_scope"] == "full_triangle_screen_space_zbuffer_view"
    assert metadata["surface_sha256"] == first.surface_sha256
    assert metadata["raster_pixel_test_limit"] == 12_000_000
    assert 0 < metadata["raster_pixel_tests"] <= metadata["raster_pixel_test_limit"]
    compressed = b"".join(chunk for kind, chunk in chunks if kind == b"IDAT")
    scanlines = zlib.decompress(compressed)
    assert any(value != 246 for value in scanlines[1:])


def test_writer_rejects_relative_root_and_duplicate_sample_directory(tmp_path: Path) -> None:
    sample = _sample()
    with pytest.raises(ValueError, match="absolute"):
        write_curobo_collision_artifact(sample, Path("relative"))
    write_curobo_collision_artifact(sample, tmp_path.resolve())
    with pytest.raises(FileExistsError, match="already exists"):
        write_curobo_collision_artifact(sample, tmp_path.resolve())
