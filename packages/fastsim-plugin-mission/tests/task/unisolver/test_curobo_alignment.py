from __future__ import annotations

import math
from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentAlarm,
    AlignmentAlarmState,
    AlignmentBatch,
    AlignmentDisposition,
    AlignmentFactsProvider,
    AlignmentIdentity,
    AlignmentIssueCode,
    AlignmentSample,
    CollisionSphereTemplate,
    CuroboAlignmentFacts,
    LinkPoseFact,
    LoadedObstaclePoseAttestation,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldMeshProjection,
    WorldPose,
    _quaternion_angle,
    alignment_event_payload,
    alignment_render_data,
    canonical_triangle_surface_sha256,
    evaluate_alignment,
    oriented_triangle_surfaces_within_tolerance,
)

MODEL_DIGEST = "a" * 64
LAYOUT_DIGEST = "b" * 64
STATE_DIGEST = "c" * 64
MESH_DIGEST = "d" * 64


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_quaternion_angle_is_zero_for_identical_or_sign_equivalent_rotations(sign: float) -> None:
    quaternion = WorldPose((0.0, 0.0, 0.0), (1.0, 2.0, 3.0, 4.0)).quaternion_wxyz
    # The norm rounds below one; acos(dot(q, q)) reported a false 42 nrad mismatch.
    assert sum(value * value for value in quaternion) < 1.0
    equivalent = tuple(sign * value for value in quaternion)
    assert _quaternion_angle(quaternion, equivalent) == 0.0


@pytest.mark.parametrize("angle", [5.0e-10, 2.0e-9, 1.0e-7, math.pi - 1.0e-9, math.pi])
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_quaternion_angle_preserves_small_and_near_pi_rotation_errors(angle: float, sign: float) -> None:
    quaternion = (sign * math.cos(angle / 2.0), 0.0, 0.0, sign * math.sin(angle / 2.0))
    assert _quaternion_angle((1.0, 0.0, 0.0, 0.0), quaternion) == pytest.approx(angle, abs=1.0e-15)


def _identity() -> AlignmentIdentity:
    return AlignmentIdentity("world", MODEL_DIGEST, LAYOUT_DIGEST)


def _mesh(*, shift: float = 0.0, digest: str = MESH_DIGEST) -> WorldMeshProjection:
    return WorldMeshProjection(
        "counter/collision/0",
        digest,
        (
            (2.0 + shift, 0.0, 0.0),
            (2.1 + shift, 0.0, 0.0),
            (2.0 + shift, 0.1, 0.0),
        ),
        ((0, 1, 2),),
    )


def _pose_attestation() -> LoadedObstaclePoseAttestation:
    return LoadedObstaclePoseAttestation(
        obstacle_count=1,
        position_float32_ulp_multiplier=32,
        position_linf_error_p50_m=0.1e-6,
        position_linf_error_p95_m=0.2e-6,
        position_linf_error_p99_m=0.3e-6,
        position_linf_error_max_m=0.4e-6,
        position_axis_abs_max_m=(0.1e-6, 0.2e-6, 0.4e-6),
        position_euclidean_error_max_m=0.45e-6,
        angle_error_max_rad=0.01e-6,
        position_limit_min_m=32 * 2.0**-23,
        position_limit_max_m=32 * 2.0**-22,
        worst_geometry_id="counter/collision/0",
        worst_position_delta_m=(0.1e-6, -0.2e-6, 0.4e-6),
        worst_position_scale_m=2.06,
        worst_position_float32_ulp_m=2.0**-22,
        worst_position_limit_m=32 * 2.0**-22,
    )


def _sample(
    sample_id: str = "pose-current",
    *,
    link_shift: float = 0.0,
    sphere_shift: float = 0.0,
    mesh_shift: float = 0.0,
    state_digest: str = STATE_DIGEST,
    yaw_quaternion: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
) -> AlignmentSample:
    root = WorldPose((4.7, 2.3, 0.04), yaw_quaternion)
    sim_link = LinkPoseFact("arm_link", WorldPose((5.0, 2.3, 0.5), yaw_quaternion))
    curobo_link = LinkPoseFact(
        "arm_link",
        WorldPose((5.0 + link_shift, 2.3, 0.5), yaw_quaternion),
    )
    sphere_center = sim_link.world_pose.transform_point((0.1, 0.0, 0.0))
    simulation = SimulationAlignmentFacts(
        identity=_identity(),
        joint_state_sha256=state_digest,
        solver_root_world_pose=root,
        link_world_poses=(sim_link,),
        sphere_templates=(CollisionSphereTemplate("sphere-0", "arm_link", (0.1, 0.0, 0.0), 0.05),),
        expected_obstacle_ids=("counter/collision/0",),
        obstacle_meshes=(_mesh(),),
    )
    curobo = CuroboAlignmentFacts(
        identity=_identity(),
        joint_state_sha256=state_digest,
        solver_root_world_pose=root,
        link_world_poses=(curobo_link,),
        collision_spheres=(
            WorldCollisionSphere(
                "sphere-0",
                "arm_link",
                (sphere_center[0] + sphere_shift, sphere_center[1], sphere_center[2]),
                0.05,
            ),
        ),
        obstacle_meshes=(_mesh(shift=mesh_shift),),
        admitted_obstacle_ids=("counter/collision/0",),
        excluded_obstacle_ids=(),
    )
    return AlignmentSample(sample_id, simulation, curobo)


def test_multi_pose_alignment_accepts_world_facts_and_quaternion_sign_equivalence() -> None:
    first = _sample()
    second = _sample(
        "pose-rotated",
        state_digest="e" * 64,
        yaw_quaternion=(-0.7071067811865476, 0.0, 0.0, -0.7071067811865476),
    )

    report = evaluate_alignment(AlignmentBatch((first, second)))

    assert report.disposition is AlignmentDisposition.ACCEPT
    assert report.accepted
    assert report.metrics.sample_count == 2
    assert report.metrics.link_count == 2
    assert report.metrics.sphere_count == 2
    assert report.metrics.obstacle_count == 2
    assert report.issues == ()


def test_numeric_mismatches_reject_with_world_error_metrics() -> None:
    sample = _sample(link_shift=0.003, sphere_shift=0.003, mesh_shift=0.002)

    report = evaluate_alignment(AlignmentBatch((sample,)))

    assert report.disposition is AlignmentDisposition.REJECT
    assert {issue.code for issue in report.issues} == {
        AlignmentIssueCode.LINK_POSE_MISMATCH,
        AlignmentIssueCode.SPHERE_MISMATCH,
        AlignmentIssueCode.OBSTACLE_VERTEX_MISMATCH,
    }
    assert {item.code for item in report.diagnostics} == {
        AlignmentIssueCode.OBSTACLE_CONTENT_DIGEST_MISMATCH,
    }
    assert report.metrics.max_link_position_error_m == pytest.approx(0.003)
    assert report.metrics.max_sphere_center_error_m == pytest.approx(0.003)
    assert report.metrics.max_obstacle_vertex_error_m == pytest.approx(0.001001)


def test_canonical_surface_digest_ignores_process_merge_and_raw_topology() -> None:
    duplicated_vertices = (
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.5, 0.0, 0.0),
    )
    processed_vertices = (
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
    )

    source = canonical_triangle_surface_sha256(
        duplicated_vertices,
        (
            (0, 1, 2),
            (3, 4, 5),
            (0, 6, 1),
            (0, 0, 1),
        ),
    )
    processed = canonical_triangle_surface_sha256(
        processed_vertices,
        ((2, 0, 1), (1, 1, 2)),
    )

    assert source == processed
    assert source == "90c2d59eae4077f9439385aee223f8a12093527c1c35e530c88e3b5e12d8df73"


def test_canonical_surface_bounds_apply_to_referenced_vertices_only() -> None:
    vertices = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (1.0e100, 0.0, 0.0))
    assert canonical_triangle_surface_sha256(vertices, ((0, 1, 2),) * 20) == (
        "90c2d59eae4077f9439385aee223f8a12093527c1c35e530c88e3b5e12d8df73"
    )
    with pytest.raises(ValueError, match="canonical surface bounds"):
        canonical_triangle_surface_sha256(vertices, ((0, 1, 3),))
    with pytest.raises(ValueError, match="no canonical collision surface"):
        canonical_triangle_surface_sha256(vertices, ((0, 0, 1),))


def test_oriented_surface_keeps_winding_and_matches_one_micrometre_welds() -> None:
    vertices = (
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
    )
    cyclic = canonical_triangle_surface_sha256(vertices, ((1, 2, 0),))
    reversed_winding = canonical_triangle_surface_sha256(vertices, ((0, 2, 1),))

    assert cyclic == canonical_triangle_surface_sha256(vertices, ((0, 1, 2),))
    assert reversed_winding != cyclic
    assert oriented_triangle_surfaces_within_tolerance(
        vertices,
        ((0, 1, 2),),
        ((0.0000009, 0.0, 0.0), vertices[1], vertices[2]),
        ((0, 1, 2),),
        tolerance_m=1.0e-6,
    )
    assert not oriented_triangle_surfaces_within_tolerance(
        vertices,
        ((0, 1, 2),),
        ((0.0000016, 0.0, 0.0), vertices[1], vertices[2]),
        ((0, 1, 2),),
        tolerance_m=1.0e-6,
    )
    assert not oriented_triangle_surfaces_within_tolerance(
        vertices,
        ((0, 1, 2),),
        vertices,
        ((0, 2, 1),),
        tolerance_m=1.0e-6,
    )


def test_alignment_accepts_collision_equivalent_processed_mesh_topology() -> None:
    sample = _sample()
    source = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        (
            (2.0, 0.0, 0.0),
            (2.1, 0.0, 0.0),
            (2.0, 0.1, 0.0),
            (2.0, 0.0, 0.0),
            (2.1, 0.0, 0.0),
            (2.0, 0.1, 0.0),
        ),
        ((0, 1, 2), (3, 4, 5)),
    )
    loaded = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        (
            (2.0, 0.1, 0.0),
            (2.0, 0.0, 0.0),
            (2.1, 0.0, 0.0),
        ),
        ((2, 0, 1),),
    )
    processed = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(source,)),
        curobo=replace(sample.curobo, obstacle_meshes=(loaded,)),
    )

    report = evaluate_alignment(AlignmentBatch((processed,)))

    assert report.accepted
    assert report.issues == ()
    assert report.metrics.max_obstacle_vertex_error_m == 0.0
    assert tuple(item.code for item in report.diagnostics) == (
        AlignmentIssueCode.OBSTACLE_TOPOLOGY_MISMATCH,
    )


def test_symmetric_surface_metric_avoids_sorted_box_pairing_false_error() -> None:
    sample = _sample()
    vertices = (
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.0, 1.0, 0.0),
        (0.0, 1.0, 1.0),
        (1.0, 0.0, 0.0),
        (1.0, 0.0, 1.0),
        (1.0, 1.0, 0.0),
        (1.0, 1.0, 1.0),
    )
    triangles = (
        (0, 2, 1),
        (1, 2, 3),
        (4, 5, 6),
        (5, 7, 6),
        (0, 1, 4),
        (1, 5, 4),
        (2, 6, 3),
        (3, 6, 7),
        (0, 4, 2),
        (2, 4, 6),
        (1, 3, 5),
        (3, 7, 5),
    )
    observed_vertices = ((0.0000006, 0.0, 0.0), *vertices[1:])
    source = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        vertices,
        triangles,
    )
    observed = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        observed_vertices,
        triangles,
    )
    changed = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(source,)),
        curobo=replace(sample.curobo, obstacle_meshes=(observed,)),
    )

    report = evaluate_alignment(AlignmentBatch((changed,)))

    assert report.accepted
    assert report.metrics.max_obstacle_vertex_error_m == pytest.approx(1.0e-6)
    assert {item.code for item in report.diagnostics} == {
        AlignmentIssueCode.OBSTACLE_CONTENT_DIGEST_MISMATCH,
    }


def test_symmetric_surface_metric_matches_across_neighboring_hash_cells() -> None:
    sample = _sample()
    source = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        ((2.000999, 0.0, 0.0), (2.100999, 0.0, 0.0), (2.000999, 0.1, 0.0)),
        ((0, 1, 2),),
    )
    observed = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        ((2.001001, 0.0, 0.0), (2.101001, 0.0, 0.0), (2.001001, 0.1, 0.0)),
        ((0, 1, 2),),
    )
    changed = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(source,)),
        curobo=replace(sample.curobo, obstacle_meshes=(observed,)),
    )

    report = evaluate_alignment(AlignmentBatch((changed,)))

    assert report.accepted
    assert report.metrics.max_obstacle_vertex_error_m == pytest.approx(2.0e-6)


@pytest.mark.parametrize("origin_m", (-0.010001, 0.009999))
@pytest.mark.parametrize("offset_um", ((0, 0, 0), (300, 400, 0), (-300, 400, 0), (600, 600, 500), (600, 600, 600)))
def test_surface_vertex_metric_crosses_signed_cells_with_euclidean_threshold(origin_m, offset_um) -> None:
    sample = _sample()
    vertices = (
        (origin_m, origin_m, origin_m),
        (origin_m + 0.01, origin_m, origin_m),
        (origin_m, origin_m + 0.01, origin_m),
    )
    moved = tuple(tuple(value + delta * 1.0e-6 for value, delta in zip(point, offset_um, strict=True))
                  for point in vertices)
    source = WorldMeshProjection("counter/collision/0", MESH_DIGEST, vertices, ((0, 1, 2),))
    loaded = WorldMeshProjection("counter/collision/0", MESH_DIGEST, moved, ((0, 1, 2),))
    changed = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(source,)),
        curobo=replace(sample.curobo, obstacle_meshes=(loaded,)),
    )

    report = evaluate_alignment(AlignmentBatch((changed,)))

    distance = sum(value * value for value in offset_um) ** 0.5 * 1.0e-6
    assert report.accepted is (distance <= 0.001)
    assert report.metrics.max_obstacle_vertex_error_m == pytest.approx(
        distance if distance <= 0.001 else 0.001001,
    )


def test_surface_vertex_metric_keeps_referenced_points_from_quantized_degenerate_triangle() -> None:
    sample = _sample()
    shared_vertices = ((2.0, 0.0, 0.0), (2.1, 0.0, 0.0), (2.0, 0.1, 0.0))
    source_vertices = (
        *shared_vertices,
        (3.0, 0.0, 0.0),
        (3.001, 0.0, 0.0),
        (3.002, 0.0, 0.49e-6),
    )
    loaded_vertices = (
        *shared_vertices,
        (3.0, 0.0, 0.0),
        (3.001, 0.0, 0.0),
        (3.002, 0.0, 1.42e-6),
    )
    triangles = ((0, 1, 2), (3, 4, 5))
    source = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        source_vertices,
        triangles,
    )
    loaded = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        loaded_vertices,
        triangles,
    )
    changed = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(source,)),
        curobo=replace(sample.curobo, obstacle_meshes=(loaded,)),
    )

    report = evaluate_alignment(AlignmentBatch((changed,)))

    assert loaded_vertices[5][2] - source_vertices[5][2] == pytest.approx(0.93e-6)
    assert report.accepted
    assert report.metrics.max_obstacle_vertex_error_m == pytest.approx(1.0e-6)
    assert tuple(item.code for item in report.diagnostics) == (AlignmentIssueCode.OBSTACLE_CONTENT_DIGEST_MISMATCH,)


@pytest.mark.parametrize("extra_on_loaded", (False, True))
def test_symmetric_surface_metric_rejects_missing_or_extra_surface_points(
    extra_on_loaded: bool,
) -> None:
    sample = _sample()
    base_vertices = ((2.0, 0.0, 0.0), (2.1, 0.0, 0.0), (2.0, 0.1, 0.0))
    extended_vertices = (
        *base_vertices,
        (3.0, 0.0, 0.0),
        (3.1, 0.0, 0.0),
        (3.0, 0.1, 0.0),
    )
    base = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        base_vertices,
        ((0, 1, 2),),
    )
    extended = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        extended_vertices,
        ((0, 1, 2), (3, 4, 5)),
    )
    source, observed = (base, extended) if extra_on_loaded else (extended, base)
    changed = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(source,)),
        curobo=replace(sample.curobo, obstacle_meshes=(observed,)),
    )

    report = evaluate_alignment(AlignmentBatch((changed,)))

    assert not report.accepted
    assert report.metrics.max_obstacle_vertex_error_m == pytest.approx(0.001001)
    assert AlignmentIssueCode.OBSTACLE_VERTEX_MISMATCH in {
        item.code for item in report.issues
    }


def test_dense_surface_candidate_work_is_bounded_and_fails_closed() -> None:
    sample = _sample()
    side = 65
    vertices = tuple(
        (x * 1.0e-6, y * 1.0e-6, 0.0)
        for y in range(side)
        for x in range(side)
    )
    triangles = tuple(
        triangle
        for y in range(side - 1)
        for x in range(side - 1)
        for triangle in (
            (y * side + x, y * side + x + 1, (y + 1) * side + x),
            (
                y * side + x + 1,
                (y + 1) * side + x + 1,
                (y + 1) * side + x,
            ),
        )
    )
    observed_vertices = ((0.0, 0.0, 1.0e-6), *vertices[1:])
    source = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        vertices,
        triangles,
    )
    observed = WorldMeshProjection(
        "counter/collision/0",
        MESH_DIGEST,
        observed_vertices,
        triangles,
    )
    changed = replace(
        sample,
        simulation=replace(sample.simulation, obstacle_meshes=(source,)),
        curobo=replace(sample.curobo, obstacle_meshes=(observed,)),
    )

    report = evaluate_alignment(AlignmentBatch((changed,)))

    assert not report.accepted
    assert report.metrics.max_obstacle_vertex_error_m == pytest.approx(0.001001)


def test_materializer_admitted_and_excluded_ids_form_an_exact_partition() -> None:
    sample = _sample()
    far_mesh = WorldMeshProjection(
        "far/collision/0",
        "f" * 64,
        ((20.0, 0.0, 0.0), (20.1, 0.0, 0.0), (20.0, 0.1, 0.0)),
        ((0, 1, 2),),
    )
    partitioned = replace(
        sample,
        simulation=replace(
            sample.simulation,
            expected_obstacle_ids=("counter/collision/0", "far/collision/0"),
            obstacle_meshes=(*sample.simulation.obstacle_meshes, far_mesh),
        ),
        curobo=replace(
            sample.curobo,
            excluded_obstacle_ids=("far/collision/0",),
        ),
    )

    accepted = evaluate_alignment(AlignmentBatch((partitioned,)))
    missing_exclusion = evaluate_alignment(
        AlignmentBatch(
            (
                replace(
                    partitioned,
                    curobo=replace(
                        partitioned.curobo,
                        excluded_obstacle_ids=(),
                    ),
                ),
            )
        )
    )

    assert accepted.accepted
    assert not missing_exclusion.accepted
    assert AlignmentIssueCode.OBSTACLE_SET_MISMATCH in {issue.code for issue in missing_exclusion.issues}


@pytest.mark.parametrize("count", [4_361, 8_340, 16_384])
def test_alignment_contract_accepts_full_scene_collision_element_count(count) -> None:
    sample = _sample()
    obstacle_meshes = tuple(
        WorldMeshProjection(
            f"scene.obstacle.{index:05d}",
            MESH_DIGEST,
            ((10.0, 0.0, 0.0), (10.1, 0.0, 0.0), (10.0, 0.1, 0.0)),
            ((0, 1, 2),),
        )
        for index in range(count)
    )
    expected_ids = tuple(mesh.geometry_id for mesh in obstacle_meshes)
    partitioned = replace(
        sample,
        simulation=replace(
            sample.simulation,
            expected_obstacle_ids=expected_ids,
            obstacle_meshes=obstacle_meshes,
        ),
        curobo=replace(
            sample.curobo,
            obstacle_meshes=(),
            admitted_obstacle_ids=(),
            excluded_obstacle_ids=expected_ids,
        ),
    )

    report = evaluate_alignment(AlignmentBatch((partitioned,)))

    assert report.accepted
    assert report.metrics.obstacle_count == 0


def test_alignment_catalog_remains_bounded_without_truncation() -> None:
    sample = _sample()
    with pytest.raises(ValueError, match="limit=16384"):
        replace(
            sample.simulation,
            expected_obstacle_ids=tuple(f"obstacle.{index:05d}" for index in range(16_385)),
        )


@pytest.mark.parametrize("count", [16_384, 24_576, 32_768])
def test_alignment_sphere_catalog_accepts_native_index_capacity(count: int) -> None:
    sample = _sample()
    spheres = tuple(
        replace(sample.curobo.collision_spheres[0], sphere_id=f"sphere-{index}")
        for index in range(count)
    )
    facts = replace(sample.curobo, collision_spheres=spheres)
    assert len(facts.collision_spheres) == count


def test_alignment_sphere_catalog_rejects_native_index_overflow() -> None:
    sample = _sample()
    spheres = tuple(
        replace(sample.curobo.collision_spheres[0], sphere_id=f"sphere-{index}")
        for index in range(32_769)
    )
    with pytest.raises(TypeError, match="CuRobo spheres must be a bounded tuple"):
        replace(sample.curobo, collision_spheres=spheres)


@pytest.mark.parametrize(
    ("change", "expected"),
    (
        (
            lambda sample: replace(
                sample,
                curobo=replace(
                    sample.curobo,
                    identity=replace(sample.curobo.identity, model_sha256="e" * 64),
                ),
            ),
            AlignmentIssueCode.IDENTITY_MISMATCH,
        ),
        (
            lambda sample: replace(
                sample,
                curobo=replace(sample.curobo, joint_state_sha256="e" * 64),
            ),
            AlignmentIssueCode.JOINT_STATE_MISMATCH,
        ),
        (
            lambda sample: replace(
                sample,
                curobo=replace(sample.curobo, link_world_poses=()),
            ),
            AlignmentIssueCode.LINK_FACTS_MISSING,
        ),
        (
            lambda sample: replace(
                sample,
                curobo=replace(sample.curobo, collision_spheres=()),
            ),
            AlignmentIssueCode.SPHERE_FACTS_MISSING,
        ),
        (
            lambda sample: replace(
                sample,
                curobo=replace(
                    sample.curobo,
                    obstacle_meshes=(),
                    admitted_obstacle_ids=(),
                    excluded_obstacle_ids=(),
                ),
            ),
            AlignmentIssueCode.OBSTACLE_SET_MISMATCH,
        ),
        (
            lambda sample: replace(
                sample,
                curobo=replace(
                    sample.curobo,
                    obstacle_meshes=(_mesh(digest="e" * 64),),
                ),
            ),
            AlignmentIssueCode.OBSTACLE_DIGEST_MISMATCH,
        ),
    ),
)
def test_missing_stale_or_wrong_basis_facts_fail_closed(change, expected) -> None:
    report = evaluate_alignment(AlignmentBatch((change(_sample()),)))

    assert not report.accepted
    assert expected in {issue.code for issue in report.issues}


def test_root_transform_mismatch_is_a_hard_rejection() -> None:
    sample = _sample()
    changed = replace(
        sample,
        curobo=replace(
            sample.curobo,
            solver_root_world_pose=WorldPose((4.70001, 2.3, 0.04)),
        ),
    )

    report = evaluate_alignment(AlignmentBatch((changed,)))

    assert not report.accepted
    assert AlignmentIssueCode.ROOT_POSE_MISMATCH in {issue.code for issue in report.issues}


def test_event_payload_is_structured_and_carries_digest_and_metrics() -> None:
    sample = _sample(mesh_shift=0.002)
    sample = replace(
        sample,
        curobo=replace(
            sample.curobo,
            loaded_pose_attestation=_pose_attestation(),
        ),
    )
    report = evaluate_alignment(AlignmentBatch((sample,)))

    event = alignment_event_payload(report).to_dict()

    assert event["event_id"] == "curobo.alignment.rejected"
    assert event["category"] == "mission.curobo.alignment"
    assert event["severity"] == "error"
    fields = event["fields"]
    assert isinstance(fields, dict)
    assert fields["model_sha256"] == MODEL_DIGEST
    assert fields["joint_layout_sha256"] == LAYOUT_DIGEST
    assert fields["curobo_obstacle_content_sha256"] == (
        report.curobo_obstacle_content_sha256
    )
    assert fields["loaded_obstacle_pose_attestations"] == (
        {"sample_id": sample.sample_id, **_pose_attestation().to_dict()},
    )
    assert fields["max_obstacle_vertex_error_m"] == pytest.approx(0.001001)
    assert fields["issue_codes"] == ("obstacle_vertex_mismatch",)
    assert fields["diagnostic_codes"] == ("obstacle_content_digest_mismatch",)


def test_alarm_emits_transitions_immediately_on_failure_and_after_fixed_recovery() -> None:
    alarm = AlignmentAlarm()
    rejected = evaluate_alignment(AlignmentBatch((_sample(mesh_shift=0.002),)))
    accepted = evaluate_alignment(AlignmentBatch((_sample(),)))

    first_failure = alarm.observe(rejected)

    assert first_failure is not None
    assert first_failure.event_id == "curobo.alignment.rejected"
    assert alarm.state is AlignmentAlarmState.FAILED
    assert alarm.observe(rejected) is None
    assert alarm.observe(accepted) is None
    assert alarm.observe(accepted) is None
    recovered = alarm.observe(accepted)
    assert recovered is not None
    assert recovered.event_id == "curobo.alignment.recovered"
    assert alarm.state is AlignmentAlarmState.HEALTHY
    assert alarm.observe(accepted) is None


def test_render_data_selects_loaded_world_partition_without_line_geometry() -> None:
    rendered = alignment_render_data(_sample())

    assert rendered.world_frame_id == "world"
    assert rendered.admitted_obstacle_ids == ("counter/collision/0",)
    assert rendered.excluded_obstacle_ids == ()


def test_invalid_mesh_and_nonfinite_fact_are_rejected_at_the_boundary() -> None:
    with pytest.raises(ValueError, match="invalid vertex indices"):
        WorldMeshProjection(
            "mesh",
            MESH_DIGEST,
            ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
            ((0, 1, 2),),
        )
    with pytest.raises(ValueError, match="finite"):
        WorldPose((float("nan"), 0.0, 0.0))
    with pytest.raises(ValueError, match="loaded collision checker"):
        replace(_sample().curobo, source="materializer-input")
    with pytest.raises(ValueError, match="scale baked"):
        replace(_sample().curobo, scale_baked=False)


def test_real_adapter_seam_is_runtime_checkable_without_importing_curobo() -> None:
    class Provider:
        def capture_alignment_batch(self, sample_ids: tuple[str, ...]) -> AlignmentBatch:
            return AlignmentBatch(tuple(_sample(sample_id) for sample_id in sample_ids))

    provider = Provider()

    assert isinstance(provider, AlignmentFactsProvider)
    assert provider.capture_alignment_batch(("start", "mid", "end")).samples[2].sample_id == "end"
