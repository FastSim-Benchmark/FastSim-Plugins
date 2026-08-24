from __future__ import annotations

from dataclasses import replace

import pytest

from fastsim_plugin_mission.runtime import (
    GeometryAttachment,
    GeometryEntityModel,
    GeometryEntityState,
    GeometryLinkModel,
    GeometryLinkState,
    GeometryModelCache,
    GeometryServiceSnapshot,
    GeometrySnapshotErrorCode,
    build_geometry_snapshot_request,
    materialize_geometry_snapshot,
)
from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.unisolver.core import (
    CollisionElement,
    Cuboid,
    FrameId,
    Pose,
)

WORLD = FrameId.world()


def geometry_model(
    entity_id: str,
    *,
    revision: int | str = 1,
    digest_character: str = "a",
    collision_id: str | None = None,
) -> GeometryEntityModel:
    return GeometryEntityModel(
        entity_id=entity_id,
        geometry_revision=revision,
        sha256=digest_character * 64,
        links=(
            GeometryLinkModel(
                link_id="root",
                collisions=(
                    CollisionElement(
                        collision_id or f"{entity_id}/root/collision/0",
                        Cuboid((0.2, 0.3, 0.4)),
                    ),
                ),
            ),
        ),
    )


def geometry_state(
    entity_id: str,
    *,
    x: float = 0.0,
    frame: FrameId = WORLD,
    link_id: str = "root",
) -> GeometryEntityState:
    root = Pose(frame, (x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
    link = Pose(frame, (x, 0.1, 0.0), (1.0, 0.0, 0.0, 0.0))
    return GeometryEntityState(
        entity_id=entity_id,
        world_pose=root,
        links=(GeometryLinkState(link_id, link),),
    )


def request_for(
    cache: GeometryModelCache | None = None,
    *,
    revision: int | str = "world:7",
    entity_ids: tuple[str, ...] = ("entity:a", "entity:b"),
    generation: int = 2,
):
    cache = GeometryModelCache() if cache is None else cache
    result = build_geometry_snapshot_request(
        observation_id="observation:7",
        generation=generation,
        source_revision=revision,
        entity_ids=entity_ids,
        cache=cache,
    )
    assert isinstance(result, Ok)
    return result.value


def service_snapshot(
    *,
    revision: int | str = "world:7",
    sequence: int = 1,
    models: tuple[GeometryEntityModel, ...] | None = None,
    states: tuple[GeometryEntityState, ...] | None = None,
    generation: int = 2,
) -> GeometryServiceSnapshot:
    return GeometryServiceSnapshot(
        observation_id="observation:7",
        generation=generation,
        source_revision=revision,
        sequence=sequence,
        models=(
            models
            if models is not None
            else (geometry_model("entity:a"), geometry_model("entity:b", digest_character="b"))
        ),
        states=(
            states
            if states is not None
            else (geometry_state("entity:a"), geometry_state("entity:b", x=1.0))
        ),
    )


def test_geometry_snapshot_materializes_exact_world_and_reuses_static_models() -> None:
    request = request_for()

    first = materialize_geometry_snapshot(
        request,
        service_snapshot(),
        GeometryModelCache(),
        robot_entity_id="entity:a",
    )

    assert isinstance(first, Ok)
    assert first.value.snapshot.source_revision == "world:7"
    assert first.value.snapshot.world.revision == 1
    assert tuple(
        item.object_id for item in first.value.snapshot.world.objects
    ) == ("entity:a", "entity:b")
    assert first.value.snapshot.world.objects[0].links[0].object_from_link.position == (
        0.0,
        0.1,
        0.0,
    )

    second_request = request_for(first.value.cache, revision="world:8")
    second = materialize_geometry_snapshot(
        second_request,
        GeometryServiceSnapshot(
            observation_id="observation:7",
            generation=2,
            source_revision="world:8",
            sequence=2,
            models=(),
            states=(geometry_state("entity:a", x=2.0), geometry_state("entity:b", x=3.0)),
        ),
        first.value.cache,
        robot_entity_id="entity:a",
    )

    assert isinstance(second, Ok)
    assert second_request.known_models == first.value.snapshot.model_tokens
    assert second.value.snapshot.world.objects[0].pose.position[0] == 2.0
    assert second.value.cache.models == first.value.cache.models


def test_geometry_request_rejects_invalid_identity_and_duplicate_entities() -> None:
    invalid_identity = build_geometry_snapshot_request(
        observation_id="",
        generation=0,
        source_revision=1,
        entity_ids=("entity:a",),
        cache=GeometryModelCache(),
    )
    duplicates = build_geometry_snapshot_request(
        observation_id=1,
        generation=0,
        source_revision=1,
        entity_ids=("entity:a", "entity:a"),
        cache=GeometryModelCache(),
    )

    assert isinstance(invalid_identity, Err)
    assert invalid_identity.error.code is GeometrySnapshotErrorCode.INVALID_REQUEST
    assert isinstance(duplicates, Err)
    assert duplicates.error.code is GeometrySnapshotErrorCode.INVALID_REQUEST


def test_geometry_request_rejects_invalid_model_cache() -> None:
    invalid_value = build_geometry_snapshot_request(
        observation_id=1,
        generation=0,
        source_revision=1,
        entity_ids=("entity:a",),
        cache=GeometryModelCache(models=(object(),)),  # type: ignore[arg-type]
    )
    invalid_sequence = build_geometry_snapshot_request(
        observation_id=1,
        generation=0,
        source_revision=1,
        entity_ids=("entity:a",),
        cache=GeometryModelCache(last_sequence=-1),
    )

    assert isinstance(invalid_value, Err)
    assert invalid_value.error.code is GeometrySnapshotErrorCode.INVALID_REQUEST
    assert isinstance(invalid_sequence, Err)
    assert invalid_sequence.error.code is GeometrySnapshotErrorCode.INVALID_REQUEST


@pytest.mark.parametrize(
    ("response", "cache", "code"),
    [
        (
            replace(service_snapshot(), observation_id="other"),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.OBSERVATION_MISMATCH,
        ),
        (
            replace(service_snapshot(), source_revision="world:other"),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.REVISION_MISMATCH,
        ),
        (
            replace(service_snapshot(), sequence=-1),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.STATE_INVALID,
        ),
        (
            service_snapshot(sequence=1),
            GeometryModelCache(last_sequence=2, generation=2),
            GeometrySnapshotErrorCode.SEQUENCE_REGRESSION,
        ),
        (
            service_snapshot(models=(geometry_model("entity:a"),)),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.MODEL_MISSING,
        ),
        (
            service_snapshot(
                models=(
                    geometry_model("entity:a"),
                    geometry_model("entity:a"),
                )
            ),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.MODEL_INVALID,
        ),
        (
            service_snapshot(
                models=(
                    replace(geometry_model("entity:a"), sha256="bad"),
                    geometry_model("entity:b", digest_character="b"),
                )
            ),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.MODEL_INVALID,
        ),
        (
            service_snapshot(states=(geometry_state("entity:a"),)),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.STATE_MISSING,
        ),
        (
            service_snapshot(
                states=(
                    geometry_state("entity:a"),
                    geometry_state("entity:a"),
                )
            ),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.STATE_INVALID,
        ),
        (
            service_snapshot(
                states=(
                    geometry_state("entity:a", link_id="other"),
                    geometry_state("entity:b"),
                )
            ),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.LINK_MISMATCH,
        ),
        (
            service_snapshot(
                states=(
                    GeometryEntityState(
                        "entity:a",
                        geometry_state("entity:a").world_pose,
                        (
                            GeometryLinkState(
                                "root",
                                Pose(
                                    FrameId("map"),
                                    (0.0, 0.0, 0.0),
                                    (1.0, 0.0, 0.0, 0.0),
                                ),
                            ),
                        ),
                    ),
                    geometry_state("entity:b"),
                )
            ),
            GeometryModelCache(),
            GeometrySnapshotErrorCode.FRAME_MISMATCH,
        ),
    ],
)
def test_geometry_snapshot_rejects_incomplete_or_stale_service_values(
    response: GeometryServiceSnapshot,
    cache: GeometryModelCache,
    code: GeometrySnapshotErrorCode,
) -> None:
    result = materialize_geometry_snapshot(
        request_for(),
        response,
        cache,
        robot_entity_id="entity:a",
    )

    assert isinstance(result, Err)
    assert result.error.code is code


def test_geometry_snapshot_rejects_same_revision_model_conflict() -> None:
    existing = GeometryModelCache(
        models=(geometry_model("entity:a"), geometry_model("entity:b", digest_character="b")),
        last_sequence=1,
        generation=2,
    )
    conflicting = replace(
        geometry_model("entity:a"),
        links=(
            GeometryLinkModel(
                "root",
                (
                    CollisionElement(
                        "entity:a/root/collision/0",
                        Cuboid((1.0, 1.0, 1.0)),
                    ),
                ),
            ),
        ),
    )
    response = service_snapshot(
        sequence=2,
        models=(conflicting,),
    )

    result = materialize_geometry_snapshot(
        request_for(existing),
        response,
        existing,
        robot_entity_id="entity:a",
    )

    assert isinstance(result, Err)
    assert result.error.code is GeometrySnapshotErrorCode.MODEL_CONFLICT


def test_geometry_snapshot_rejects_collision_id_conflicts_across_entities() -> None:
    response = service_snapshot(
        models=(
            geometry_model("entity:a", collision_id="shared"),
            geometry_model("entity:b", digest_character="b", collision_id="shared"),
        )
    )

    result = materialize_geometry_snapshot(
        request_for(),
        response,
        GeometryModelCache(),
        robot_entity_id="entity:a",
    )

    assert isinstance(result, Err)
    assert result.error.code is GeometrySnapshotErrorCode.MODEL_CONFLICT


def test_geometry_snapshot_selects_robot_and_validates_attachments() -> None:
    valid = materialize_geometry_snapshot(
        request_for(),
        service_snapshot(),
        GeometryModelCache(),
        robot_entity_id="entity:a",
        attachments=(
            GeometryAttachment("entity:b", "entity:a", "gripper"),
        ),
    )
    missing_robot = materialize_geometry_snapshot(
        request_for(),
        service_snapshot(),
        GeometryModelCache(),
        robot_entity_id="entity:missing",
    )
    wrong_robot = materialize_geometry_snapshot(
        request_for(),
        service_snapshot(),
        GeometryModelCache(),
        robot_entity_id="entity:a",
        attachments=(
            GeometryAttachment("entity:b", "entity:b", "gripper"),
        ),
    )

    assert isinstance(valid, Ok)
    assert valid.value.snapshot.robot_entity_id == "entity:a"
    assert valid.value.snapshot.attachments[0].object_entity_id == "entity:b"
    assert isinstance(missing_robot, Err)
    assert missing_robot.error.code is GeometrySnapshotErrorCode.ROBOT_MISSING
    assert isinstance(wrong_robot, Err)
    assert wrong_robot.error.code is GeometrySnapshotErrorCode.ATTACHMENT_INVALID


def test_geometry_cache_never_crosses_reset_generation() -> None:
    first_request = request_for()
    first = materialize_geometry_snapshot(
        first_request,
        service_snapshot(sequence=10),
        GeometryModelCache(),
        robot_entity_id="entity:a",
    )
    assert isinstance(first, Ok)

    reset_request = request_for(
        first.value.cache,
        generation=3,
        revision="world:reset",
    )
    missing_after_reset = materialize_geometry_snapshot(
        reset_request,
        service_snapshot(
            generation=3,
            sequence=0,
            revision="world:reset",
            models=(),
        ),
        first.value.cache,
        robot_entity_id="entity:a",
    )
    reset = materialize_geometry_snapshot(
        reset_request,
        service_snapshot(
            generation=3,
            sequence=0,
            revision="world:reset",
        ),
        first.value.cache,
        robot_entity_id="entity:a",
    )

    assert reset_request.known_models == ()
    assert isinstance(missing_after_reset, Err)
    assert missing_after_reset.error.code is GeometrySnapshotErrorCode.MODEL_MISSING
    assert isinstance(reset, Ok)
    assert reset.value.cache.generation == 3
    assert reset.value.cache.last_sequence == 0


def test_nonempty_geometry_cache_requires_explicit_generation() -> None:
    cache = GeometryModelCache(models=(geometry_model("entity:a"),))

    result = build_geometry_snapshot_request(
        observation_id="observation:7",
        generation=2,
        source_revision="world:7",
        entity_ids=("entity:a",),
        cache=cache,
    )

    assert isinstance(result, Err)
    assert result.error.code is GeometrySnapshotErrorCode.INVALID_REQUEST
