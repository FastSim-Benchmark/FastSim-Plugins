from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import replace

import pytest
from fastsim.api.visualization import (
    VisualizationClearResult,
    VisualizationEventRecord,
    VisualizationMeshResource,
    VisualizationMetricRecord,
    VisualizationPrimitive,
    VisualizationPrimitiveKind,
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
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldMeshProjection,
    WorldPose,
    alignment_render_data,
    evaluate_alignment,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.visualization import (
    alignment_visualization_group,
    clear_alignment_snapshot,
    publish_alignment_snapshot,
    publish_alignment_visualization,
)

_DIGEST_A = "a" * 64
_DIGEST_B = "b" * 64
_DIGEST_C = "c" * 64
_DIGEST_D = "d" * 64


class _Sink:
    def __init__(self) -> None:
        self.primitives: tuple[VisualizationPrimitive, ...] = ()
        self.mesh_resources: tuple[VisualizationMeshResource, ...] = ()
        self.metrics: list[tuple[str, Mapping[str, float], Mapping[str, object]]] = []
        self.events: list[tuple[str, str, str, str, Mapping[str, object]]] = []
        self.cleared_groups: list[str] = []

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
        return VisualizationPublishResult("run", 1, 0, 0.0, len(self.primitives), 0, len(self.primitives))

    def clear(
        self,
        *,
        layer: str | None = None,
        group: str | None = None,
        primitive_id: str | None = None,
        expected_generation: int | None = None,
        deadline_s: float | None = None,
    ) -> VisualizationClearResult:
        assert layer is None
        assert group is not None
        assert primitive_id is None
        self.cleared_groups.append(group)
        return VisualizationClearResult("run", 1, 0, 0.0, len(self.primitives))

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
    admitted_mesh = WorldMeshProjection(
        "counter",
        _DIGEST_D,
        ((5.0, 2.0, 0.0), (5.1, 2.0, 0.0), (5.0, 2.1, 0.0)),
        ((0, 1, 2),),
    )
    filtered_mesh = WorldMeshProjection(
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
        (admitted_mesh, filtered_mesh),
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
        (admitted_mesh,),
        ("counter",),
        ("far-counter",),
    )
    return AlignmentSample("left/current", simulation, curobo)


def test_publish_alignment_visualization_uses_only_solid_loaded_checker_entities() -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))
    sink = _Sink()

    result = publish_alignment_visualization(sink, sample, report, AlignmentAlarm())

    assert {primitive.layer for primitive in sink.primitives} == {
        "curobo_world.collision_bodies",
        "curobo_world.robot_spheres",
    }
    assert all(primitive.kind is VisualizationPrimitiveKind.MESH_INSTANCE for primitive in sink.primitives)
    collision_body = next(
        primitive for primitive in sink.primitives if primitive.layer == "curobo_world.collision_bodies"
    )
    assert collision_body.metadata["geometry_ids"] == ("counter",)
    assert collision_body.metadata["render_mode"] == "loaded_collision_checker_entities"
    assert {resource.resource_id for resource in sink.mesh_resources} == {
        collision_body.mesh_resource_id,
        "curobo_world.unit_sphere.v1",
    }
    assert result.publish.accepted_count == len(sink.primitives)
    assert sink.metrics[0][0] == "mission.curobo.alignment"
    assert sink.metrics[0][2]["admitted_obstacle_ids"] == ("counter",)
    assert sink.metrics[0][2]["excluded_obstacle_ids"] == ("far-counter",)
    assert sink.metrics[0][2]["render_mode"] == "loaded_collision_checker_entities"
    assert {event[0] for event in sink.events} == {
        "curobo.alignment.accepted",
        f"curobo.alignment.render_entities.{sink.primitives[0].group.removeprefix('sample_')}",
    }


def test_clear_alignment_snapshot_removes_only_its_sample_group() -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))
    sink = _Sink()
    publish_alignment_snapshot(sink, sample, report)

    result = clear_alignment_snapshot(sink, sample.sample_id)

    assert result.cleared_count == len(sink.primitives)
    assert sink.cleared_groups == [alignment_visualization_group(sample.sample_id)]
    assert {primitive.group for primitive in sink.primitives} == set(sink.cleared_groups)


def test_world_mesh_resource_identity_changes_with_world_vertices() -> None:
    first = _sample()
    second = _sample()
    shifted_mesh = replace(
        second.curobo.obstacle_meshes[0],
        vertices_world_m=((5.001, 2.0, 0.0), (5.1, 2.0, 0.0), (5.0, 2.1, 0.0)),
    )
    second = replace(second, curobo=replace(second.curobo, obstacle_meshes=(shifted_mesh,)))
    first_sink = _Sink()
    second_sink = _Sink()

    publish_alignment_snapshot(first_sink, first, evaluate_alignment(AlignmentBatch((first,))))
    publish_alignment_snapshot(second_sink, second, evaluate_alignment(AlignmentBatch((second,))))

    first_resource = next(
        resource for resource in first_sink.mesh_resources if resource.resource_id != "curobo_world.unit_sphere.v1"
    )
    second_resource = next(
        resource for resource in second_sink.mesh_resources if resource.resource_id != "curobo_world.unit_sphere.v1"
    )
    assert first_resource.resource_id != second_resource.resource_id


def test_filter_excluded_geometry_is_neither_validated_numerically_nor_rendered() -> None:
    sample = _sample()
    far = sample.simulation.obstacle_meshes[1]
    changed_far = replace(
        far,
        vertices_world_m=((500.0, 20.0, 0.0), (501.0, 20.0, 0.0), (500.0, 21.0, 0.0)),
    )
    sample = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(sample.simulation.obstacle_meshes[0], changed_far)),
    )
    report = evaluate_alignment(AlignmentBatch((sample,)))
    sink = _Sink()

    publish_alignment_snapshot(sink, sample, report)

    assert report.accepted
    assert report.metrics.obstacle_count == 1
    rendered_ids = {
        geometry_id
        for primitive in sink.primitives
        for geometry_id in primitive.metadata.get("geometry_ids", ())
    }
    assert rendered_ids == {"counter"}
    assert "far-counter" not in rendered_ids


def test_alignment_render_data_carries_partition_without_line_geometry() -> None:
    render = alignment_render_data(_sample())

    assert render.admitted_obstacle_ids == ("counter",)
    assert render.excluded_obstacle_ids == ("far-counter",)
    assert set(render.__dataclass_fields__) == {
        "sample_id",
        "world_frame_id",
        "admitted_obstacle_ids",
        "excluded_obstacle_ids",
    }


def test_publish_alignment_snapshot_reuses_precomputed_partition(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))
    render = alignment_render_data(sample)
    sink = _Sink()

    def unexpected_recompute(_sample: AlignmentSample) -> None:
        raise AssertionError("precomputed render partition must not be recomputed")

    monkeypatch.setattr(
        "fastsim_plugin_mission.task.unisolver.backends.curobo.visualization.alignment_render_data",
        unexpected_recompute,
    )

    result = publish_alignment_snapshot(sink, sample, report, render)

    assert result.publish.accepted_count == len(sink.primitives)


def test_entity_visualization_rejects_partition_drift() -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))
    render = replace(alignment_render_data(sample), admitted_obstacle_ids=())

    with pytest.raises(RuntimeError, match="exactly match the admitted loaded collision world"):
        publish_alignment_snapshot(_Sink(), sample, report, render)


def test_publish_alignment_visualization_emits_rejection_immediately() -> None:
    sample = _sample(shifted=True)
    report = evaluate_alignment(AlignmentBatch((sample,)))
    sink = _Sink()

    result = publish_alignment_visualization(sink, sample, report, AlignmentAlarm())

    assert not report.accepted
    assert result.transition is not None
    rejection = next(event for event in sink.events if event[0] == "curobo.alignment.rejected")
    assert "sphere_mismatch" in rejection[4]["issue_codes"]


def test_alignment_publish_rejects_any_public_sink_loss() -> None:
    sample = _sample()
    report = evaluate_alignment(AlignmentBatch((sample,)))

    with pytest.raises(RuntimeError, match="CuRobo alignment visualization was not accepted without loss"):
        publish_alignment_snapshot(_DroppingSink(), sample, report)
