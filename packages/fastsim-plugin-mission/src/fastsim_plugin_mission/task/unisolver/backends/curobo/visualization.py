"""Publish CuRobo alignment evidence through FastSim's public visualization API."""

from __future__ import annotations

import hashlib
import math
import struct
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from functools import lru_cache
from typing import Protocol, TypeVar

from fastsim_plugin_mission.curobo_fastsim import (
    VisualizationEventRecord,
    VisualizationMeshResource,
    VisualizationMeshStyle,
    VisualizationMetricRecord,
    VisualizationPrimitive,
    VisualizationPublishResult,
    lines,
    mesh_instances,
    mesh_resource,
    poses,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentAlarm,
    AlignmentEventPayload,
    AlignmentRenderData,
    AlignmentReport,
    AlignmentSample,
    PairedTriangleWitness,
    RenderLayer,
    WorldCollisionSphere,
    WorldMeshProjection,
    alignment_render_data,
)

_MAX_SEGMENTS_PER_PRIMITIVE = 8_192
# One LINE_LIST segment consumes two public debug vertices.  This fixed cap keeps
# Mission below half of UniRoboSim's default 100,000-vertex publish envelope,
# leaving headroom for complete coordinate axes and authority-side lowering.
_PUBLIC_SEGMENT_BUDGET = 24_000
_OBSTACLE_LAYERS = frozenset(
    {
        "curobo_alignment.sim_obstacles",
        "curobo_alignment.curobo_obstacles",
    }
)
_TRIANGLE_ENCODING = "paired-triangle-three-edge-loop"
_TRIANGLE_ENCODING_VERSION = 1
_SAMPLING_STRATEGY = "diagnostics-complete-paired-triangle-midpoint-strata-v2"
_SAMPLING_FORMULA = "floor((2*i+1)*T/(2*q)); each triangle expands to 3 ordered edges"
_ValueT = TypeVar("_ValueT")
_IDENTITY_XYZW = (0.0, 0.0, 0.0, 1.0)
_UNIT_SCALE = (1.0, 1.0, 1.0)
_MESH_PALETTE = (
    (0.18, 0.58, 0.96, 0.52),
    (0.20, 0.82, 0.48, 0.52),
    (0.96, 0.58, 0.16, 0.52),
    (0.70, 0.35, 0.94, 0.52),
    (0.12, 0.78, 0.82, 0.52),
    (0.94, 0.30, 0.38, 0.52),
)


class _Digest(Protocol):
    def update(self, data: bytes, /) -> None: ...


class AlignmentVisualizationSink(Protocol):
    """The public subset of ``VisualizationService`` used by Mission."""

    def publish(
        self,
        primitives: Sequence[VisualizationPrimitive],
        *,
        mesh_resources: Sequence[VisualizationMeshResource] = (),
        event_id: str | None = None,
        expected_generation: int | None = None,
        deadline_s: float | None = None,
    ) -> VisualizationPublishResult: ...

    def metric(
        self,
        series_id: str,
        value: float | Mapping[str, float],
        *,
        unit: str = "1",
        units: Mapping[str, str] | None = None,
        metadata: Mapping[str, object] | None = None,
    ) -> VisualizationMetricRecord: ...

    def event(
        self,
        event_id: str,
        message: str,
        *,
        category: str = "application",
        severity: str = "info",
        metadata: Mapping[str, object] | None = None,
    ) -> VisualizationEventRecord: ...


@dataclass(frozen=True, slots=True)
class AlignmentVisualizationResult:
    publish: VisualizationPublishResult
    metric: VisualizationMetricRecord
    transition: VisualizationEventRecord | None


@dataclass(frozen=True, slots=True)
class _RenderSelection:
    layers: tuple[RenderLayer, ...]
    source_segment_counts: tuple[tuple[str, int], ...]
    published_segment_counts: tuple[tuple[str, int], ...]
    source_triangle_count: int | None = None
    published_triangle_count: int | None = None
    triangle_source_sha256: str | None = None
    triangle_sample_sha256: str | None = None
    simulation_triangle_payload_sha256: str | None = None
    curobo_triangle_payload_sha256: str | None = None
    paired_triangle_payload_sha256: str | None = None
    frame_segment_count: int = 0
    paired_witness_role: str = "sampled_visual_witness"
    paired_witness_diagnostic: str | None = None

    @property
    def sampled(self) -> bool:
        return self.source_segment_counts != self.published_segment_counts


@dataclass(frozen=True, slots=True)
class _FilledCuroboWorld:
    primitives: tuple[VisualizationPrimitive, ...]
    resources: tuple[VisualizationMeshResource, ...]


def publish_alignment_visualization(
    sink: AlignmentVisualizationSink,
    sample: AlignmentSample,
    report: AlignmentReport,
    alarm: AlignmentAlarm,
    *,
    expected_generation: int | None = None,
    deadline_s: float | None = None,
) -> AlignmentVisualizationResult:
    """Publish one world-coordinate overlay, metrics, and transition-only alarm."""

    if not isinstance(sample, AlignmentSample):
        raise TypeError("alignment visualization requires an AlignmentSample")
    if not isinstance(report, AlignmentReport):
        raise TypeError("alignment visualization requires an AlignmentReport")
    if not isinstance(alarm, AlignmentAlarm):
        raise TypeError("alignment visualization requires an AlignmentAlarm")
    snapshot = publish_alignment_snapshot(
        sink,
        sample,
        report,
        expected_generation=expected_generation,
        deadline_s=deadline_s,
    )
    transition_payload = alarm.observe(report)
    transition = None if transition_payload is None else publish_alignment_transition(sink, transition_payload)
    return AlignmentVisualizationResult(snapshot.publish, snapshot.metric, transition)


def publish_alignment_snapshot(
    sink: AlignmentVisualizationSink,
    sample: AlignmentSample,
    report: AlignmentReport,
    render: AlignmentRenderData | None = None,
    *,
    expected_generation: int | None = None,
    deadline_s: float | None = None,
) -> AlignmentVisualizationResult:
    """Publish one overlay and metric without mutating an alarm state machine."""

    if not isinstance(sample, AlignmentSample):
        raise TypeError("alignment visualization requires an AlignmentSample")
    if not isinstance(report, AlignmentReport):
        raise TypeError("alignment visualization requires an AlignmentReport")
    if render is None:
        render = alignment_render_data(sample)
    elif not isinstance(render, AlignmentRenderData):
        raise TypeError("alignment visualization render must be AlignmentRenderData")
    selection = _select_render_layers(render)
    frame_roles = tuple(frame.frame_id for frame in render.frames)
    if frame_roles != ("simulation_solver_root", "curobo_solver_root"):
        raise RuntimeError("CuRobo alignment evidence requires the declared paired root-frame roles")
    if selection.triangle_source_sha256 is not None and (
        render.triangle_witness is None or render.triangle_witness.world_frame_id != render.world_frame_id
    ):
        raise RuntimeError("CuRobo alignment surface witness world frame is inconsistent")
    sampling_metadata = {
        **_sampling_metadata(selection),
        "world_frame_id": render.world_frame_id,
        "root_frame_roles": frame_roles,
    }
    token = hashlib.sha256(sample.sample_id.encode("utf-8")).hexdigest()[:16]
    group = f"sample_{token}"
    primitives: list[VisualizationPrimitive] = []
    frame_values = tuple(
        (
            frame.world_pose.position_m,
            _xyzw(frame.world_pose.quaternion_wxyz),
        )
        for frame in render.frames
    )
    if frame_values:
        primitives.append(
            poses(
                f"roots_{token}",
                frame_values,
                layer="curobo_alignment.frames",
                group=group,
                frame_id=render.world_frame_id,
                size=0.12,
                source="mission",
                metadata={
                    "sample_id": sample.sample_id,
                    "frame_roles": frame_roles,
                    "source_frame_count": len(frame_values),
                    "published_frame_count": len(frame_values),
                    **sampling_metadata,
                },
            )
        )
    source_counts = dict(selection.source_segment_counts)
    published_counts = dict(selection.published_segment_counts)
    for layer in selection.layers:
        chunk_size = (
            _MAX_SEGMENTS_PER_PRIMITIVE - _MAX_SEGMENTS_PER_PRIMITIVE % 3
            if layer.layer in _OBSTACLE_LAYERS
            else _MAX_SEGMENTS_PER_PRIMITIVE
        )
        for chunk_index, chunk in enumerate(_chunks(layer.segments_world_m, chunk_size)):
            segment_offset = chunk_index * chunk_size
            triangle_payload_sha256 = (
                selection.simulation_triangle_payload_sha256
                if layer.layer == "curobo_alignment.sim_obstacles"
                else selection.curobo_triangle_payload_sha256
            )
            primitives.append(
                lines(
                    f"segments_{token}_{chunk_index}",
                    chunk,
                    layer=layer.layer,
                    group=group,
                    frame_id=render.world_frame_id,
                    color_rgba=layer.color_rgba,
                    size=1.5,
                    source="mission",
                    metadata={
                        "sample_id": sample.sample_id,
                        "world_frame_id": render.world_frame_id,
                        "segment_offset": segment_offset,
                        "chunk_segment_count": len(chunk),
                        "source_segment_count": source_counts[layer.layer],
                        "published_segment_count": published_counts[layer.layer],
                        "sampled": published_counts[layer.layer] < source_counts[layer.layer],
                        "sampling_strategy": _SAMPLING_STRATEGY,
                        "sampling_formula": _SAMPLING_FORMULA,
                        "public_segment_budget": _PUBLIC_SEGMENT_BUDGET,
                        **(
                            {
                                "triangle_offset": segment_offset // 3,
                                "triangle_payload_sha256": triangle_payload_sha256,
                                "root_frame_roles": frame_roles,
                                **_triangle_sampling_metadata(selection),
                            }
                            if layer.layer in _OBSTACLE_LAYERS
                            else {}
                        ),
                    },
                )
            )
    filled_world = _filled_curobo_world(
        sample.curobo.obstacle_meshes,
        sample.curobo.collision_spheres,
        () if sample.curobo.attached_spheres is None else sample.curobo.attached_spheres.world_spheres,
        token=token,
        group=group,
        world_frame_id=render.world_frame_id,
    )
    primitives.extend(filled_world.primitives)
    if not primitives:
        raise ValueError("alignment visualization produced no public primitives")
    published = sink.publish(
        tuple(primitives),
        mesh_resources=filled_world.resources,
        event_id=f"curobo.alignment.render.{token}",
        expected_generation=expected_generation,
        deadline_s=deadline_s,
    )
    if (
        published.accepted_count != len(primitives)
        or published.dropped_count != 0
        or published.budget_exceeded
        or published.sink_failures
    ):
        raise RuntimeError("CuRobo alignment visualization was not accepted without loss")
    metric_values = _metric_values(report)
    metric = sink.metric(
        "mission.curobo.alignment",
        metric_values,
        units={
            "root_position_error": "m",
            "root_angle_error": "rad",
            "link_position_error": "m",
            "link_angle_error": "rad",
            "sphere_center_error": "m",
            "sphere_radius_error": "m",
            "obstacle_vertex_error": "m",
            "sample_count": "1",
            "link_count": "1",
            "sphere_count": "1",
            "obstacle_count": "1",
        },
        metadata={
            "sample_id": sample.sample_id,
            "disposition": report.disposition.value,
            "model_sha256": report.model_sha256,
            "joint_layout_sha256": report.joint_layout_sha256,
            "admitted_obstacle_count": len(render.admitted_obstacle_ids),
            "excluded_obstacle_count": len(render.excluded_obstacle_ids),
            "admitted_obstacle_ids": render.admitted_obstacle_ids,
            "excluded_obstacle_ids": render.excluded_obstacle_ids,
            **sampling_metadata,
        },
    )
    sink.event(
        f"curobo.alignment.render_sampling.{token}",
        (
            "CuRobo alignment public overlay sampled within its fixed budget"
            if selection.sampled
            else "CuRobo alignment public overlay published without sampling"
        ),
        category="mission",
        severity="info",
        metadata={
            "sample_id": sample.sample_id,
            "disposition": report.disposition.value,
            "model_sha256": report.model_sha256,
            "joint_layout_sha256": report.joint_layout_sha256,
            **sampling_metadata,
        },
    )
    return AlignmentVisualizationResult(published, metric, None)


def publish_alignment_transition(
    sink: AlignmentVisualizationSink,
    payload: AlignmentEventPayload,
) -> VisualizationEventRecord:
    return sink.event(
        payload.event_id,
        payload.message,
        category=payload.category,
        severity=payload.severity,
        metadata=dict(payload.fields),
    )


def _filled_curobo_world(
    obstacle_meshes: tuple[WorldMeshProjection, ...],
    collision_spheres: tuple[WorldCollisionSphere, ...],
    attached_spheres: tuple[WorldCollisionSphere, ...],
    *,
    token: str,
    group: str,
    world_frame_id: str,
) -> _FilledCuroboWorld:
    """Build the old cuRobo-world visual language from loaded-checker facts."""

    primitives: list[VisualizationPrimitive] = []
    resources: list[VisualizationMeshResource] = []
    mesh_groups: list[list[WorldMeshProjection]] = [[] for _ in _MESH_PALETTE]
    for mesh in obstacle_meshes:
        palette_index = hashlib.sha256(mesh.geometry_id.encode("utf-8")).digest()[0] % len(_MESH_PALETTE)
        mesh_groups[palette_index].append(mesh)
    for palette_index, meshes in enumerate(mesh_groups):
        if not meshes:
            continue
        resource = _merged_world_mesh_resource(tuple(meshes), palette_index)
        resources.append(resource)
        primitives.append(
            mesh_instances(
                f"world_mesh_{token}_{palette_index}",
                resource.resource_id,
                (((0.0, 0.0, 0.0), _IDENTITY_XYZW, _UNIT_SCALE),),
                style=VisualizationMeshStyle.SOLID,
                layer="curobo_world.obstacles",
                group=group,
                frame_id=world_frame_id,
                color_rgba=_MESH_PALETTE[palette_index],
                source="mission",
                metadata={
                    "source": "curobo_loaded_collision_checker",
                    "world_frame_id": world_frame_id,
                    "geometry_ids": tuple(mesh.geometry_id for mesh in meshes),
                    "mesh_count": len(meshes),
                },
            )
        )
    sphere_resource = None
    for name, spheres, color in (
        ("robot_spheres", collision_spheres, (0.20, 1.0, 0.30, 0.42)),
        ("attached_spheres", attached_spheres, (1.0, 0.62, 0.12, 0.48)),
    ):
        if not spheres:
            continue
        if sphere_resource is None:
            sphere_resource = _unit_sphere_resource()
            resources.append(sphere_resource)
        primitives.append(
            mesh_instances(
                f"{name}_{token}",
                sphere_resource.resource_id,
                tuple(
                    (
                        sphere.center_world_m,
                        _IDENTITY_XYZW,
                        (sphere.radius_m, sphere.radius_m, sphere.radius_m),
                    )
                    for sphere in spheres
                ),
                style=VisualizationMeshStyle.SOLID,
                layer=f"curobo_world.{name}",
                group=group,
                frame_id=world_frame_id,
                color_rgba=color,
                source="mission",
                metadata={
                    "source": "curobo_loaded_collision_checker",
                    "world_frame_id": world_frame_id,
                    "sphere_count": len(spheres),
                },
            )
        )
    return _FilledCuroboWorld(tuple(primitives), tuple(resources))


def _merged_world_mesh_resource(
    meshes: tuple[WorldMeshProjection, ...],
    palette_index: int,
) -> VisualizationMeshResource:
    digest = hashlib.sha256(b"fastsim-curobo-world-visual-mesh-v1\0")
    vertices: list[tuple[float, float, float]] = []
    triangles: list[tuple[int, int, int]] = []
    for mesh in meshes:
        digest.update(mesh.geometry_id.encode("utf-8"))
        digest.update(b"\0")
        digest.update(mesh.content_sha256.encode("ascii"))
        offset = len(vertices)
        vertices.extend(mesh.vertices_world_m)
        triangles.extend(
            (triangle[0] + offset, triangle[1] + offset, triangle[2] + offset)
            for triangle in mesh.triangles
        )
    resource_id = f"curobo_world.palette_{palette_index}.{digest.hexdigest()[:24]}"
    return mesh_resource(resource_id, vertices, triangles)


@lru_cache(maxsize=1)
def _unit_sphere_resource() -> VisualizationMeshResource:
    latitude_segments = 12
    longitude_segments = 24
    vertices: list[tuple[float, float, float]] = [(0.0, 0.0, 1.0)]
    for latitude in range(1, latitude_segments):
        theta = math.pi * latitude / latitude_segments
        sin_theta = math.sin(theta)
        cos_theta = math.cos(theta)
        vertices.extend(
            (
                sin_theta * math.cos(2.0 * math.pi * longitude / longitude_segments),
                sin_theta * math.sin(2.0 * math.pi * longitude / longitude_segments),
                cos_theta,
            )
            for longitude in range(longitude_segments)
        )
    bottom = len(vertices)
    vertices.append((0.0, 0.0, -1.0))
    triangles: list[tuple[int, int, int]] = []
    for longitude in range(longitude_segments):
        following = (longitude + 1) % longitude_segments
        triangles.append((0, 1 + longitude, 1 + following))
    for latitude in range(latitude_segments - 2):
        first = 1 + latitude * longitude_segments
        following_ring = first + longitude_segments
        for longitude in range(longitude_segments):
            following = (longitude + 1) % longitude_segments
            triangles.append((first + longitude, following_ring + longitude, following_ring + following))
            triangles.append((first + longitude, following_ring + following, first + following))
    final_ring = 1 + (latitude_segments - 2) * longitude_segments
    for longitude in range(longitude_segments):
        following = (longitude + 1) % longitude_segments
        triangles.append((final_ring + longitude, bottom, final_ring + following))
    return mesh_resource("curobo_world.unit_sphere.v1", vertices, triangles)


def _select_render_layers(render: AlignmentRenderData) -> _RenderSelection:
    values = tuple(render.layers)
    names = tuple(layer.layer for layer in values)
    if len(set(names)) != len(names):
        raise ValueError("alignment visualization render layers must be unique")
    source_counts = tuple(len(layer.segments_world_m) for layer in values)
    diagnostic_count = sum(
        count for layer, count in zip(values, source_counts, strict=True) if layer.layer not in _OBSTACLE_LAYERS
    )
    frame_segment_count = len(render.frames) * 3
    if diagnostic_count + frame_segment_count > _PUBLIC_SEGMENT_BUDGET:
        raise RuntimeError("CuRobo alignment diagnostic layers exceed the fixed public segment budget")
    if render.triangle_witness is not None:
        return _select_paired_triangle_layers(
            values,
            source_counts,
            diagnostic_count,
            frame_segment_count,
            render.triangle_witness,
        )
    obstacle_indexes = tuple(index for index, layer in enumerate(values) if layer.layer in _OBSTACLE_LAYERS)
    obstacle_capacities = tuple(source_counts[index] for index in obstacle_indexes)
    obstacle_budget = min(
        sum(obstacle_capacities),
        _PUBLIC_SEGMENT_BUDGET - diagnostic_count - frame_segment_count,
    )
    obstacle_quotas = _proportional_quotas(obstacle_capacities, obstacle_budget)
    published_counts = list(source_counts)
    for index, quota in zip(obstacle_indexes, obstacle_quotas, strict=True):
        published_counts[index] = quota
    selected_layers = tuple(
        RenderLayer(
            layer.layer,
            layer.color_rgba,
            _midpoint_sample(layer.segments_world_m, published_counts[index]),
        )
        for index, layer in enumerate(values)
    )
    return _RenderSelection(
        selected_layers,
        tuple(zip(names, source_counts, strict=True)),
        tuple(zip(names, published_counts, strict=True)),
        frame_segment_count=frame_segment_count,
        paired_witness_role=(
            "diagnostics_only"
            if render.triangle_witness_error is not None
            else "not_applicable"
        ),
        paired_witness_diagnostic=render.triangle_witness_error,
    )


def _select_paired_triangle_layers(
    layers: tuple[RenderLayer, ...],
    source_counts: tuple[int, ...],
    diagnostic_count: int,
    frame_segment_count: int,
    witness: PairedTriangleWitness,
) -> _RenderSelection:
    names = tuple(layer.layer for layer in layers)
    obstacle_indexes = tuple(index for index, layer in enumerate(layers) if layer.layer in _OBSTACLE_LAYERS)
    if len(obstacle_indexes) != 2 or {names[index] for index in obstacle_indexes} != _OBSTACLE_LAYERS:
        raise RuntimeError("paired triangle evidence requires both public obstacle layers")
    expected_obstacle_segments = witness.triangle_count * 3
    if any(source_counts[index] != expected_obstacle_segments for index in obstacle_indexes):
        raise RuntimeError("paired triangle evidence does not close its three-edge source layers")
    available_segment_budget = _PUBLIC_SEGMENT_BUDGET - diagnostic_count - frame_segment_count
    triangle_quota = min(witness.triangle_count, available_segment_budget // 6)
    if witness.triangle_count and triangle_quota == 0:
        raise RuntimeError("fixed public segment budget cannot retain a paired obstacle triangle")
    sampled_indices = _midpoint_indices(witness.triangle_count, triangle_quota)
    selected_by_layer = {
        "curobo_alignment.sim_obstacles": _sampled_triangle_edges(
            witness,
            "simulation",
            sampled_indices,
        ),
        "curobo_alignment.curobo_obstacles": _sampled_triangle_edges(
            witness,
            "curobo",
            sampled_indices,
        ),
    }
    selected_layers = tuple(
        RenderLayer(
            layer.layer,
            layer.color_rgba,
            (selected_by_layer[layer.layer] if layer.layer in selected_by_layer else tuple(layer.segments_world_m)),
        )
        for layer in layers
    )
    published_counts = tuple(
        triangle_quota * 3 if layer.layer in _OBSTACLE_LAYERS else source_counts[index]
        for index, layer in enumerate(layers)
    )
    return _RenderSelection(
        selected_layers,
        tuple(zip(names, source_counts, strict=True)),
        tuple(zip(names, published_counts, strict=True)),
        witness.triangle_count,
        triangle_quota,
        witness.source_sha256,
        witness.sample_sha256(sampled_indices),
        _triangle_payload_sha256(
            witness,
            "simulation",
            "curobo_alignment.sim_obstacles",
            sampled_indices,
        ),
        _triangle_payload_sha256(
            witness,
            "curobo",
            "curobo_alignment.curobo_obstacles",
            sampled_indices,
        ),
        _paired_triangle_payload_sha256(
            witness,
            sampled_indices,
        ),
        frame_segment_count,
    )


def _midpoint_indices(total: int, quota: int) -> tuple[int, ...]:
    if not 0 <= quota <= total:
        raise ValueError("alignment visualization triangle quota exceeds its source")
    if quota == total:
        return tuple(range(total))
    if quota == 0:
        return ()
    return tuple((2 * index + 1) * total // (2 * quota) for index in range(quota))


def _sampled_triangle_edges(
    witness: PairedTriangleWitness,
    side: str,
    indices: Sequence[int],
) -> tuple[tuple[tuple[float, float, float], tuple[float, float, float]], ...]:
    result: list[tuple[tuple[float, float, float], tuple[float, float, float]]] = []
    for index in indices:
        first, second, third = witness.vertices(side, index)
        result.extend(((first, second), (second, third), (third, first)))
    return tuple(result)


def _proportional_quotas(
    capacities: tuple[int, ...],
    budget: int,
) -> tuple[int, ...]:
    if budget < 0 or any(capacity < 0 for capacity in capacities):
        raise ValueError("alignment visualization segment budgets must be non-negative")
    total = sum(capacities)
    if budget >= total:
        return capacities
    nonempty = tuple(index for index, capacity in enumerate(capacities) if capacity)
    if budget < len(nonempty):
        raise RuntimeError("fixed public segment budget cannot retain every non-empty obstacle layer")
    quotas = [1 if capacity else 0 for capacity in capacities]
    remaining = budget - sum(quotas)
    residual = tuple(capacity - quotas[index] for index, capacity in enumerate(capacities))
    residual_total = sum(residual)
    if residual_total == 0:
        return tuple(quotas)
    for index, capacity in enumerate(residual):
        quotas[index] += remaining * capacity // residual_total
    leftover = budget - sum(quotas)
    remainder_order = sorted(
        range(len(capacities)),
        key=lambda index: (
            -(remaining * residual[index] % residual_total),
            index,
        ),
    )
    for index in remainder_order:
        if not leftover:
            break
        if quotas[index] < capacities[index]:
            quotas[index] += 1
            leftover -= 1
    if leftover:
        raise RuntimeError("alignment visualization segment allocation is incomplete")
    return tuple(quotas)


def _midpoint_sample(
    values: Sequence[_ValueT],
    quota: int,
) -> tuple[_ValueT, ...]:
    total = len(values)
    if not 0 <= quota <= total:
        raise ValueError("alignment visualization sample quota exceeds its source")
    if quota == total:
        return tuple(values)
    if quota == 0:
        return ()
    return tuple(values[(2 * index + 1) * total // (2 * quota)] for index in range(quota))


def _sampling_metadata(selection: _RenderSelection) -> dict[str, object]:
    source_counts = dict(selection.source_segment_counts)
    published_counts = dict(selection.published_segment_counts)
    return {
        "source_segment_count": sum(source_counts.values()),
        "published_segment_count": sum(published_counts.values()),
        "source_segment_counts": source_counts,
        "published_segment_counts": published_counts,
        "public_segment_budget": _PUBLIC_SEGMENT_BUDGET,
        "sampling_strategy": _SAMPLING_STRATEGY,
        "sampling_formula": _SAMPLING_FORMULA,
        "sampled": selection.sampled,
        "frame_segment_count": selection.frame_segment_count,
        "paired_witness_role": selection.paired_witness_role,
        "paired_witness_diagnostic": selection.paired_witness_diagnostic,
        "published_debug_segment_cost": sum(published_counts.values()) + selection.frame_segment_count,
        **_triangle_sampling_metadata(selection),
    }


def _triangle_sampling_metadata(selection: _RenderSelection) -> dict[str, object]:
    if selection.source_triangle_count is None:
        return {}
    return {
        "triangle_encoding": _TRIANGLE_ENCODING,
        "triangle_encoding_version": _TRIANGLE_ENCODING_VERSION,
        "source_triangle_count": selection.source_triangle_count,
        "published_triangle_count": selection.published_triangle_count,
        "triangle_source_sha256": selection.triangle_source_sha256,
        "triangle_sample_sha256": selection.triangle_sample_sha256,
        "simulation_triangle_payload_sha256": selection.simulation_triangle_payload_sha256,
        "curobo_triangle_payload_sha256": selection.curobo_triangle_payload_sha256,
        "paired_triangle_payload_sha256": selection.paired_triangle_payload_sha256,
        "triangle_payload_float_encoding": "ieee754-binary64-big-endian",
        "triangle_digest_world_frame_bound": True,
        "triangle_source_digest_scope": "full-world-space-meshes-and-topology",
        "triangle_witness": "sampled_visual_witness",
        "numeric_gate_scope": "full_alignment_facts",
    }


def _triangle_payload_sha256(
    witness: PairedTriangleWitness,
    side: str,
    layer: str,
    indices: Sequence[int],
) -> str:
    digest = hashlib.sha256(b"fastsim-curobo-triangle-payload-v1\0")
    _update_digest_text(digest, witness.world_frame_id)
    _update_digest_text(digest, layer)
    digest.update(len(indices).to_bytes(8, "big"))
    for index in indices:
        for vertex in witness.vertices(side, index):
            digest.update(struct.pack(">ddd", *vertex))
    return digest.hexdigest()


def _paired_triangle_payload_sha256(
    witness: PairedTriangleWitness,
    indices: Sequence[int],
) -> str:
    simulation_sha256 = _triangle_payload_sha256(
        witness,
        "simulation",
        "curobo_alignment.sim_obstacles",
        indices,
    )
    curobo_sha256 = _triangle_payload_sha256(
        witness,
        "curobo",
        "curobo_alignment.curobo_obstacles",
        indices,
    )
    digest = hashlib.sha256(b"fastsim-curobo-paired-triangle-payload-v1\0")
    _update_digest_text(digest, witness.world_frame_id)
    digest.update(len(indices).to_bytes(8, "big"))
    digest.update(bytes.fromhex(witness.sample_sha256(indices)))
    digest.update(bytes.fromhex(simulation_sha256))
    digest.update(bytes.fromhex(curobo_sha256))
    return digest.hexdigest()


def _update_digest_text(digest: _Digest, value: str) -> None:
    encoded = value.encode("utf-8")
    digest.update(len(encoded).to_bytes(8, "big"))
    digest.update(encoded)


def _metric_values(report: AlignmentReport) -> dict[str, float]:
    metrics = report.metrics
    return {
        "root_position_error": metrics.max_root_position_error_m,
        "root_angle_error": metrics.max_root_angle_error_rad,
        "link_position_error": metrics.max_link_position_error_m,
        "link_angle_error": metrics.max_link_angle_error_rad,
        "sphere_center_error": metrics.max_sphere_center_error_m,
        "sphere_radius_error": metrics.max_sphere_radius_error_m,
        "obstacle_vertex_error": metrics.max_obstacle_vertex_error_m,
        "sample_count": float(metrics.sample_count),
        "link_count": float(metrics.link_count),
        "sphere_count": float(metrics.sphere_count),
        "obstacle_count": float(metrics.obstacle_count),
    }


def _xyzw(
    quaternion_wxyz: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    w, x, y, z = quaternion_wxyz
    return x, y, z, w


def _chunks(
    values: Sequence[_ValueT],
    size: int,
) -> tuple[tuple[_ValueT, ...], ...]:
    if size < 1:
        raise ValueError("alignment visualization chunk size must be positive")
    return tuple(tuple(values[offset : offset + size]) for offset in range(0, len(values), size))


__all__ = [
    "AlignmentVisualizationResult",
    "AlignmentVisualizationSink",
    "publish_alignment_snapshot",
    "publish_alignment_transition",
    "publish_alignment_visualization",
]
