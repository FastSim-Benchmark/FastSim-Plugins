"""Publish CuRobo alignment evidence through FastSim's public visualization API."""

from __future__ import annotations

import hashlib
import math
import struct
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from functools import lru_cache
from typing import Protocol

from fastsim_plugin_mission.curobo_fastsim import (
    VisualizationClearResult,
    VisualizationEventRecord,
    VisualizationMeshResource,
    VisualizationMeshStyle,
    VisualizationMetricRecord,
    VisualizationPrimitive,
    VisualizationPublishResult,
    mesh_instances,
    mesh_resource,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentAlarm,
    AlignmentEventPayload,
    AlignmentRenderData,
    AlignmentReport,
    AlignmentSample,
    WorldCollisionSphere,
    WorldMeshProjection,
    alignment_render_data,
)

_IDENTITY_XYZW = (0.0, 0.0, 0.0, 1.0)
_UNIT_SCALE = (1.0, 1.0, 1.0)
_ENTITY_RENDER_MODE = "loaded_collision_checker_entities"
_MESH_PALETTE = (
    (0.18, 0.58, 0.96, 0.52),
    (0.20, 0.82, 0.48, 0.52),
    (0.96, 0.58, 0.16, 0.52),
    (0.70, 0.35, 0.94, 0.52),
    (0.12, 0.78, 0.82, 0.52),
    (0.94, 0.30, 0.38, 0.52),
)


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

    def clear(
        self,
        *,
        layer: str | None = None,
        group: str | None = None,
        primitive_id: str | None = None,
        expected_generation: int | None = None,
        deadline_s: float | None = None,
    ) -> VisualizationClearResult: ...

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
    obstacle_meshes = tuple(sorted(sample.curobo.obstacle_meshes, key=lambda mesh: mesh.geometry_id))
    collision_spheres = tuple(sorted(sample.curobo.collision_spheres, key=lambda sphere: sphere.sphere_id))
    attached_spheres = tuple(
        sorted(
            () if sample.curobo.attached_spheres is None else sample.curobo.attached_spheres.world_spheres,
            key=lambda sphere: sphere.sphere_id,
        )
    )
    admitted_ids = tuple(mesh.geometry_id for mesh in obstacle_meshes)
    if admitted_ids != render.admitted_obstacle_ids:
        raise RuntimeError("CuRobo entity visualization must exactly match the admitted loaded collision world")
    entity_metadata = {
        "render_mode": _ENTITY_RENDER_MODE,
        "world_frame_id": render.world_frame_id,
        "admitted_obstacle_count": len(admitted_ids),
        "excluded_obstacle_count": len(render.excluded_obstacle_ids),
        "admitted_obstacle_ids": admitted_ids,
        "excluded_obstacle_ids": render.excluded_obstacle_ids,
    }
    group = alignment_visualization_group(sample.sample_id)
    token = group.removeprefix("sample_")
    filled_world = _filled_curobo_world(
        obstacle_meshes,
        collision_spheres,
        attached_spheres,
        token=token,
        group=group,
        world_frame_id=render.world_frame_id,
    )
    primitives = list(filled_world.primitives)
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
            **entity_metadata,
        },
    )
    sink.event(
        f"curobo.alignment.render_entities.{token}",
        "CuRobo loaded collision world published as solid entities",
        category="mission",
        severity="info",
        metadata={
            "sample_id": sample.sample_id,
            "disposition": report.disposition.value,
            "model_sha256": report.model_sha256,
            "joint_layout_sha256": report.joint_layout_sha256,
            **entity_metadata,
        },
    )
    return AlignmentVisualizationResult(published, metric, None)


def alignment_visualization_group(sample_id: str) -> str:
    """Return the stable visualization group owned by one alignment sample."""

    if type(sample_id) is not str or not sample_id or "\x00" in sample_id:
        raise TypeError("alignment visualization sample_id must be non-empty text")
    token = hashlib.sha256(sample_id.encode("utf-8")).hexdigest()[:16]
    return f"sample_{token}"


def clear_alignment_snapshot(
    sink: AlignmentVisualizationSink,
    sample_id: str,
    *,
    expected_generation: int | None = None,
    deadline_s: float | None = None,
) -> VisualizationClearResult:
    """Remove the persistent overlay owned by one completed solver sample."""

    return sink.clear(
        group=alignment_visualization_group(sample_id),
        expected_generation=expected_generation,
        deadline_s=deadline_s,
    )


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
    """Build solid collision-world entities from loaded-checker facts only."""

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
                layer="curobo_world.collision_bodies",
                group=group,
                frame_id=world_frame_id,
                color_rgba=_MESH_PALETTE[palette_index],
                source="mission",
                metadata={
                    "source": "curobo_loaded_collision_checker",
                    "world_frame_id": world_frame_id,
                    "geometry_ids": tuple(mesh.geometry_id for mesh in meshes),
                    "mesh_count": len(meshes),
                    "render_mode": _ENTITY_RENDER_MODE,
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
                    "render_mode": _ENTITY_RENDER_MODE,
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
    for vertex in vertices:
        digest.update(struct.pack("<fff", *vertex))
    for triangle in triangles:
        digest.update(struct.pack("<iii", *triangle))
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


__all__ = [
    "AlignmentVisualizationResult",
    "AlignmentVisualizationSink",
    "alignment_visualization_group",
    "clear_alignment_snapshot",
    "publish_alignment_snapshot",
    "publish_alignment_transition",
    "publish_alignment_visualization",
]
