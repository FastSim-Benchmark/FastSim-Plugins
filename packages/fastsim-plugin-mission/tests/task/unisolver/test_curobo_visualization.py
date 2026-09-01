from __future__ import annotations

import hashlib
import struct
from collections.abc import Mapping, Sequence
from dataclasses import replace
from typing import Protocol

import pytest
from fastsim.api.visualization import (
    VisualizationEventRecord,
    VisualizationMeshResource,
    VisualizationMetricRecord,
    VisualizationPrimitive,
    VisualizationPublishResult,
    VisualizationSeverity,
)
from unirobosim.api.frozen import FrozenMap

from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentAlarm,
    AlignmentBatch,
    AlignmentIdentity,
    AlignmentSample,
    CollisionSphereTemplate,
    CuroboAlignmentFacts,
    LineSegment,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldMeshProjection,
    WorldPose,
    alignment_render_data,
    evaluate_alignment,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.visualization import (
    publish_alignment_snapshot,
    publish_alignment_visualization,
)

_DIGEST_A = "a" * 64
_DIGEST_B = "b" * 64
_DIGEST_C = "c" * 64
_DIGEST_D = "d" * 64


class _Digest(Protocol):
    def update(self, data: bytes, /) -> None: ...


class _Sink:
    def __init__(self) -> None:
        self.primitives: tuple[VisualizationPrimitive, ...] = ()
        self.mesh_resources: tuple[VisualizationMeshResource, ...] = ()
        self.metrics: list[tuple[str, Mapping[str, float], Mapping[str, object]]] = []
        self.events: list[tuple[str, str, str, str, Mapping[str, object]]] = []

    def publish(
        self,
        primitives: Sequence[VisualizationPrimitive],
        *,
        mesh_resources: Sequence[VisualizationMeshResource] = (),
        event_id: str | None = None,
        expected_generation: int | None = None,
        deadline_s: float | None = None,
    ) -> VisualizationPublishResult:
        self.primitives = tuple(primitives)
        self.mesh_resources = tuple(mesh_resources)
        return VisualizationPublishResult(
            "run",
            1,
            0,
            0.0,
            len(self.primitives),
            0,
            len(self.primitives),
        )

    def metric(
        self,
        series_id: str,
        value: float | Mapping[str, float],
        *,
        unit: str = "1",
        units: Mapping[str, str] | None = None,
        metadata: Mapping[str, object] | None = None,
    ) -> VisualizationMetricRecord:
        assert isinstance(value, Mapping)
        self.metrics.append((series_id, value, dict(metadata or {})))
        return VisualizationMetricRecord(
            1,
            "run",
            1,
            0,
            0.0,
            series_id,
            FrozenMap(value),
            FrozenMap(dict(units or {})),
            FrozenMap(dict(metadata or {})),
        )

    def event(
        self,
        event_id: str,
        message: str,
        *,
        category: str = "application",
        severity: str = "info",
        metadata: Mapping[str, object] | None = None,
    ) -> VisualizationEventRecord:
        self.events.append((event_id, message, category, severity, dict(metadata or {})))
        return VisualizationEventRecord(
            2,
            "run",
            1,
            0,
            0.0,
            event_id,
            category,
            VisualizationSeverity(severity),
            message,
            FrozenMap(dict(metadata or {})),
        )


class _DroppingSink(_Sink):
    def publish(
        self,
        primitives: Sequence[VisualizationPrimitive],
        *,
        mesh_resources: Sequence[VisualizationMeshResource] = (),
        event_id: str | None = None,
        expected_generation: int | None = None,
        deadline_s: float | None = None,
    ) -> VisualizationPublishResult:
        self.primitives = tuple(primitives)
        self.mesh_resources = tuple(mesh_resources)
        return VisualizationPublishResult(
            "run",
            1,
            0,
            0.0,
            len(self.primitives) - 1,
            1,
            len(self.primitives) - 1,
            budget_exceeded=True,
        )


def _sample(*, shifted: bool = False) -> AlignmentSample:
    identity = AlignmentIdentity("world", _DIGEST_A, _DIGEST_B)
    root = WorldPose((4.7, 2.3, 0.04))
    link = LinkPoseFact("arm_link", WorldPose((4.8, 2.3, 0.6)))
    mesh = WorldMeshProjection(
        "counter",
        _DIGEST_D,
        ((5.0, 2.0, 0.0), (5.1, 2.0, 0.0), (5.0, 2.1, 0.0)),
        ((0, 1, 2),),
    )
    far_mesh = WorldMeshProjection(
        "far-counter",
        "e" * 64,
        ((50.0, 2.0, 0.0), (50.1, 2.0, 0.0), (50.0, 2.1, 0.0)),
        ((0, 1, 2),),
    )
    sphere_center = link.world_pose.transform_point((0.1, 0.0, 0.0))
    simulation = SimulationAlignmentFacts(
        identity,
        _DIGEST_C,
        root,
        (link,),
        (CollisionSphereTemplate("sphere", "arm_link", (0.1, 0.0, 0.0), 0.05),),
        ("counter", "far-counter"),
        (mesh, far_mesh),
    )
    curobo = CuroboAlignmentFacts(
        identity,
        _DIGEST_C,
        root,
        (link,),
        (
            WorldCollisionSphere(
                "sphere",
                "arm_link",
                (
                    sphere_center[0] + (0.003 if shifted else 0.0),
                    sphere_center[1],
                    sphere_center[2],
                ),
                0.05,
            ),
        ),
        (mesh,),
        ("counter",),
        ("far-counter",),
    )
    return AlignmentSample("left/current", simulation, curobo)


def _published_line_segments(
    sink: _Sink,
    layer: str,
) -> tuple[LineSegment, ...]:
    return tuple(
        segment
        for primitive in sink.primitives
        if primitive.layer == layer
        for environment in primitive.geometry_m.nested()
        for segment in environment
    )


def _many_triangle_sample(count: int) -> AlignmentSample:
    sample = _sample()
    vertices = tuple(
        point
        for index in range(count)
        for point in (
            (float(index), 0.0, 0.0),
            (float(index), 1.0, 0.0),
            (float(index), 0.0, 1.0),
        )
    )
    triangles = tuple((3 * index, 3 * index + 1, 3 * index + 2) for index in range(count))
    mesh = WorldMeshProjection("counter", _DIGEST_D, vertices, triangles)
    return replace(
        sample,
        simulation=replace(
            sample.simulation,
            obstacle_meshes=(mesh, sample.simulation.obstacle_meshes[1]),
        ),
        curobo=replace(sample.curobo, obstacle_meshes=(mesh,)),
    )


def _closed_triangles(
    segments: Sequence[LineSegment],
) -> tuple[
    tuple[
        tuple[float, float, float],
        tuple[float, float, float],
        tuple[float, float, float],
    ],
    ...,
]:
    assert len(segments) % 3 == 0
    result: list[
        tuple[
            tuple[float, float, float],
            tuple[float, float, float],
            tuple[float, float, float],
        ]
    ] = []
    for offset in range(0, len(segments), 3):
        first, second, third = segments[offset : offset + 3]
        assert first[1] == second[0]
        assert second[1] == third[0]
        assert third[1] == first[0]
        result.append((first[0], first[1], second[1]))
    return tuple(result)


def _update_digest_text(digest: _Digest, value: str) -> None:
    encoded = value.encode("utf-8")
    digest.update(len(encoded).to_bytes(8, "big"))
    digest.update(encoded)


def _payload_digest(
    world_frame_id: str,
    layer: str,
    triangles: Sequence[Sequence[Sequence[float]]],
) -> str:
    digest = hashlib.sha256(b"fastsim-curobo-triangle-payload-v1\0")
    _update_digest_text(digest, world_frame_id)
    _update_digest_text(digest, layer)
    digest.update(len(triangles).to_bytes(8, "big"))
    for triangle in triangles:
        for vertex in triangle:
            digest.update(struct.pack(">ddd", *vertex))
    return digest.hexdigest()


def _paired_payload_digest(
    world_frame_id: str,
    triangle_count: int,
    sample_sha256: str,
    simulation_sha256: str,
    curobo_sha256: str,
) -> str:
    digest = hashlib.sha256(b"fastsim-curobo-paired-triangle-payload-v1\0")
    _update_digest_text(digest, world_frame_id)
    digest.update(triangle_count.to_bytes(8, "big"))
    digest.update(bytes.fromhex(sample_sha256))
    digest.update(bytes.fromhex(simulation_sha256))
    digest.update(bytes.fromhex(curobo_sha256))
    return digest.hexdigest()


def test_publish_alignment_visualization_uses_world_layers_metrics_and_alarm() -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))
    sink = _Sink()

    result = publish_alignment_visualization(sink, sample, report, AlignmentAlarm())

    layers = {primitive.layer for primitive in sink.primitives}
    assert layers == {
        "curobo_alignment.frames",
        "curobo_alignment.sim_obstacles",
        "curobo_alignment.curobo_obstacles",
        "curobo_alignment.curobo_spheres",
        "curobo_alignment.link_errors",
        "curobo_world.obstacles",
        "curobo_world.robot_spheres",
    }
    assert {resource.resource_id for resource in sink.mesh_resources} == {
        next(
            primitive.mesh_resource_id
            for primitive in sink.primitives
            if primitive.layer == "curobo_world.obstacles"
        ),
        "curobo_world.unit_sphere.v1",
    }
    assert result.publish.accepted_count == len(sink.primitives)
    assert sink.metrics[0][0] == "mission.curobo.alignment"
    assert sink.metrics[0][1]["sphere_count"] == 1.0
    assert sink.metrics[0][2]["admitted_obstacle_ids"] == ("counter",)
    assert sink.metrics[0][2]["excluded_obstacle_ids"] == ("far-counter",)
    assert sink.metrics[0][2]["sampled"] is False
    assert sink.metrics[0][2]["source_segment_counts"] == sink.metrics[0][2]["published_segment_counts"]
    assert {event[0] for event in sink.events} == {
        "curobo.alignment.accepted",
        f"curobo.alignment.render_sampling.{sink.primitives[0].group.removeprefix('sample_')}",
    }


def test_alignment_render_only_draws_materializer_admitted_simulation_meshes() -> None:
    render = alignment_render_data(_sample())
    layers = {layer.layer: layer for layer in render.layers}

    assert render.admitted_obstacle_ids == ("counter",)
    assert render.excluded_obstacle_ids == ("far-counter",)
    assert len(layers["curobo_alignment.sim_obstacles"].segments_world_m) == 3
    assert len(layers["curobo_alignment.curobo_obstacles"].segments_world_m) == 3


def test_publish_alignment_snapshot_reuses_precomputed_render(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))
    render = alignment_render_data(sample)
    sink = _Sink()

    def unexpected_recompute(_sample: AlignmentSample) -> None:
        raise AssertionError("precomputed render must not be recomputed")

    monkeypatch.setattr(
        "fastsim_plugin_mission.task.unisolver.backends.curobo.visualization.alignment_render_data",
        unexpected_recompute,
    )

    result = publish_alignment_snapshot(sink, sample, report, render)

    assert result.publish.accepted_count == len(sink.primitives)


def test_publish_alignment_visualization_emits_rejection_immediately() -> None:
    sample = _sample(shifted=True)
    report = evaluate_alignment(AlignmentBatch((sample,)))
    sink = _Sink()

    result = publish_alignment_visualization(sink, sample, report, AlignmentAlarm())

    assert not report.accepted
    assert result.transition is not None
    rejection = next(event for event in sink.events if event[0] == "curobo.alignment.rejected")
    issue_codes = rejection[4]["issue_codes"]
    assert isinstance(issue_codes, tuple)
    assert "sphere_mismatch" in issue_codes


def test_large_alignment_publish_is_bounded_and_retains_complete_diagnostics() -> None:
    sample = _many_triangle_sample(5_000)
    report = evaluate_alignment(AlignmentBatch((sample,)))
    render = alignment_render_data(sample)
    source_layers = {layer.layer: layer for layer in render.layers}
    sink = _Sink()

    publish_alignment_snapshot(sink, sample, report, render)

    published_counts = {layer: len(_published_line_segments(sink, layer)) for layer in source_layers}
    frame_segment_count = len(render.frames) * 3
    assert sum(published_counts.values()) + frame_segment_count <= 24_000
    assert 24_000 - sum(published_counts.values()) - frame_segment_count < 6
    assert 2 * sum(published_counts.values()) + 2 * frame_segment_count <= 48_000
    assert published_counts["curobo_alignment.curobo_spheres"] == len(
        source_layers["curobo_alignment.curobo_spheres"].segments_world_m
    )
    assert published_counts["curobo_alignment.link_errors"] == len(
        source_layers["curobo_alignment.link_errors"].segments_world_m
    )
    frame = next(primitive for primitive in sink.primitives if primitive.layer == "curobo_alignment.frames")
    assert frame.geometry_m.shape[1] == len(render.frames)
    metadata = sink.metrics[0][2]
    assert metadata["source_segment_count"] == 30_073
    assert metadata["published_segment_count"] == 23_989
    assert metadata["frame_segment_count"] == 6
    assert metadata["published_debug_segment_cost"] == 23_995
    assert metadata["sampled"] is True
    sampling_event = next(event for event in sink.events if event[0].startswith("curobo.alignment.render_sampling."))
    assert sampling_event[4]["source_segment_counts"] == metadata["source_segment_counts"]
    assert sampling_event[4]["published_segment_counts"] == metadata["published_segment_counts"]
    assert sampling_event[4]["sampling_strategy"] == ("diagnostics-complete-paired-triangle-midpoint-strata-v2")
    assert sampling_event[4]["triangle_encoding"] == "paired-triangle-three-edge-loop"
    assert sampling_event[4]["triangle_encoding_version"] == 1
    assert sampling_event[4]["source_triangle_count"] == 5_000
    assert sampling_event[4]["published_triangle_count"] == 3_986
    assert len(sampling_event[4]["triangle_source_sha256"]) == 64
    assert len(sampling_event[4]["triangle_sample_sha256"]) == 64
    sampled_primitive = next(
        primitive for primitive in sink.primitives if primitive.layer == "curobo_alignment.sim_obstacles"
    )
    assert sampled_primitive.metadata["source_segment_count"] == 15_000
    assert sampled_primitive.metadata["sampled"] is True
    assert sampled_primitive.metadata["sampling_formula"] == (
        "floor((2*i+1)*T/(2*q)); each triangle expands to 3 ordered edges"
    )
    for layer in (
        "curobo_alignment.sim_obstacles",
        "curobo_alignment.curobo_obstacles",
    ):
        offset = 0
        for primitive in (item for item in sink.primitives if item.layer == layer):
            assert primitive.metadata["segment_offset"] == offset
            assert primitive.metadata["triangle_offset"] == offset // 3
            chunk_count = sum(len(environment) for environment in primitive.geometry_m.nested())
            assert chunk_count % 3 == 0
            offset += chunk_count
        assert offset == published_counts[layer]


def test_obstacle_sampling_is_deterministic_and_fair_between_world_layers() -> None:
    sample = _many_triangle_sample(5_000)
    report = evaluate_alignment(AlignmentBatch((sample,)))
    render = alignment_render_data(sample)
    first = _Sink()
    second = _Sink()

    publish_alignment_snapshot(first, sample, report, render)
    publish_alignment_snapshot(second, sample, report, render)

    first_sim = _published_line_segments(first, "curobo_alignment.sim_obstacles")
    first_curobo = _published_line_segments(first, "curobo_alignment.curobo_obstacles")
    assert first.primitives == second.primitives
    assert first_sim == first_curobo
    triangles = _closed_triangles(first_sim)
    assert len(triangles) == 3_986
    assert tuple(int(triangle[0][0]) for triangle in triangles) == tuple(
        (2 * index + 1) * 5_000 // (2 * len(triangles)) for index in range(len(triangles))
    )
    obstacle_metadata = {
        (
            primitive.metadata["triangle_source_sha256"],
            primitive.metadata["triangle_sample_sha256"],
            primitive.metadata["published_triangle_count"],
        )
        for primitive in first.primitives
        if primitive.layer
        in {
            "curobo_alignment.sim_obstacles",
            "curobo_alignment.curobo_obstacles",
        }
    }
    assert len(obstacle_metadata) == 1
    assert first.metrics[0][2]["published_segment_counts"] == second.metrics[0][2]["published_segment_counts"]


def test_public_surface_payload_digests_and_frame_roles_close_actual_geometry() -> None:
    sample = _many_triangle_sample(5_000)
    report = evaluate_alignment(AlignmentBatch((sample,)))
    sink = _Sink()

    publish_alignment_snapshot(sink, sample, report)

    metadata = sink.metrics[0][2]
    simulation = _closed_triangles(_published_line_segments(sink, "curobo_alignment.sim_obstacles"))
    curobo = _closed_triangles(_published_line_segments(sink, "curobo_alignment.curobo_obstacles"))
    simulation_sha256 = _payload_digest(
        "world",
        "curobo_alignment.sim_obstacles",
        simulation,
    )
    curobo_sha256 = _payload_digest(
        "world",
        "curobo_alignment.curobo_obstacles",
        curobo,
    )
    sample_sha256 = metadata["triangle_sample_sha256"]
    assert isinstance(sample_sha256, str)
    assert metadata["simulation_triangle_payload_sha256"] == simulation_sha256
    assert metadata["curobo_triangle_payload_sha256"] == curobo_sha256
    assert metadata["paired_triangle_payload_sha256"] == _paired_payload_digest(
        "world",
        len(simulation),
        sample_sha256,
        simulation_sha256,
        curobo_sha256,
    )
    assert metadata["triangle_payload_float_encoding"] == "ieee754-binary64-big-endian"
    assert metadata["triangle_source_digest_scope"] == "full-world-space-meshes-and-topology"
    assert metadata["world_frame_id"] == "world"
    assert metadata["root_frame_roles"] == (
        "simulation_solver_root",
        "curobo_solver_root",
    )
    frame = next(primitive for primitive in sink.primitives if primitive.layer == "curobo_alignment.frames")
    assert frame.metadata["frame_roles"] == metadata["root_frame_roles"]
    obstacle_primitives = tuple(
        primitive
        for primitive in sink.primitives
        if primitive.layer
        in {
            "curobo_alignment.sim_obstacles",
            "curobo_alignment.curobo_obstacles",
        }
    )
    assert obstacle_primitives
    assert all(
        primitive.metadata["root_frame_roles"] == metadata["root_frame_roles"]
        for primitive in obstacle_primitives
    )
    assert all(
        primitive.metadata["fastsim.frame_id"] == "world" and primitive.metadata["world_frame_id"] == "world"
        for primitive in sink.primitives
    )
    assert all(
        primitive.metadata["chunk_segment_count"]
        == sum(len(environment) for environment in primitive.geometry_m.nested())
        for primitive in sink.primitives
        if primitive.layer.startswith("curobo_alignment.")
        and primitive.layer != "curobo_alignment.frames"
    )


def test_small_alignment_publish_is_not_sampled() -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))
    render = alignment_render_data(sample)
    source_counts = {layer.layer: len(layer.segments_world_m) for layer in render.layers}
    sink = _Sink()

    publish_alignment_snapshot(sink, sample, report, render)

    metadata = sink.metrics[0][2]
    assert metadata["sampled"] is False
    assert metadata["source_segment_counts"] == source_counts
    assert metadata["published_segment_counts"] == source_counts
    assert {layer: len(_published_line_segments(sink, layer)) for layer in source_counts} == source_counts


def test_alignment_publish_still_rejects_any_public_sink_loss() -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))

    with pytest.raises(
        RuntimeError,
        match="CuRobo alignment visualization was not accepted without loss",
    ):
        publish_alignment_snapshot(_DroppingSink(), sample, report)


def test_surface_witness_topology_mismatch_is_diagnostics_only() -> None:
    sample = _sample()
    source = sample.curobo.obstacle_meshes[0]
    mismatched = WorldMeshProjection(
        source.geometry_id,
        source.mesh_sha256,
        (*source.vertices_world_m, (5.1, 2.1, 0.0)),
        (*source.triangles, (1, 3, 2)),
    )
    mismatched_sample = replace(
        sample,
        curobo=replace(sample.curobo, obstacle_meshes=(mismatched,)),
    )
    report = evaluate_alignment(AlignmentBatch((mismatched_sample,)))
    render = alignment_render_data(mismatched_sample)

    assert not report.accepted
    assert render.triangle_witness is None
    assert render.triangle_witness_error is not None
    sink = _Sink()

    publish_alignment_snapshot(sink, mismatched_sample, report, render)

    metadata = sink.metrics[0][2]
    assert metadata["paired_witness_role"] == "diagnostics_only"
    assert metadata["paired_witness_diagnostic"] == render.triangle_witness_error


def test_surface_source_digest_binds_both_mesh_digests_and_topology() -> None:
    first = _sample()
    source = first.simulation.obstacle_meshes[0]
    curobo = first.curobo.obstacle_meshes[0]
    changed_digest = "f" * 64
    second = replace(
        first,
        simulation=replace(
            first.simulation,
            obstacle_meshes=(replace(source, mesh_sha256=changed_digest), first.simulation.obstacle_meshes[1]),
        ),
        curobo=replace(
            first.curobo,
            obstacle_meshes=(replace(curobo, mesh_sha256=changed_digest),),
        ),
    )
    changed_topology = ((0, 2, 1),)
    third = replace(
        first,
        simulation=replace(
            first.simulation,
            obstacle_meshes=(replace(source, triangles=changed_topology), first.simulation.obstacle_meshes[1]),
        ),
        curobo=replace(
            first.curobo,
            obstacle_meshes=(replace(curobo, triangles=changed_topology),),
        ),
    )
    shifted_source = replace(
        source,
        vertices_world_m=tuple((vertex[0] + 0.01, vertex[1], vertex[2]) for vertex in source.vertices_world_m),
    )
    shifted_curobo = replace(
        curobo,
        vertices_world_m=tuple((vertex[0] + 0.01, vertex[1], vertex[2]) for vertex in curobo.vertices_world_m),
    )
    fourth = replace(
        first,
        simulation=replace(
            first.simulation,
            obstacle_meshes=(shifted_source, first.simulation.obstacle_meshes[1]),
        ),
        curobo=replace(first.curobo, obstacle_meshes=(shifted_curobo,)),
    )
    map_identity = replace(first.simulation.identity, world_frame_id="map")
    fifth = replace(
        first,
        simulation=replace(first.simulation, identity=map_identity),
        curobo=replace(first.curobo, identity=map_identity),
    )

    first_witness = alignment_render_data(first).triangle_witness
    second_witness = alignment_render_data(second).triangle_witness
    third_witness = alignment_render_data(third).triangle_witness
    fourth_witness = alignment_render_data(fourth).triangle_witness
    fifth_witness = alignment_render_data(fifth).triangle_witness

    assert first_witness is not None
    assert second_witness is not None
    assert third_witness is not None
    assert fourth_witness is not None
    assert fifth_witness is not None
    assert first_witness.triangle_count == second_witness.triangle_count
    assert first_witness.source_sha256 != second_witness.source_sha256
    assert first_witness.source_sha256 != third_witness.source_sha256
    assert first_witness.source_sha256 != fourth_witness.source_sha256
    assert first_witness.source_sha256 != fifth_witness.source_sha256
