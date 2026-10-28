"""Synthetic same-cut surface facts for scoring tests, not simulator readback."""

from fastsim_plugin_mission.evaluation.place_surface import PlaceSurfaceEvidence, SurfaceStamp


def surface_fact(stamp, atomic_task_id, object_entity_id, support_entity_id, *, gap_m=.003):
    return PlaceSurfaceEvidence(
        atomic_task_id, object_entity_id, support_entity_id,
        surface_id="d"*64, gap_m=gap_m, passed=gap_m <= .005,
        validity="valid", reason=None if gap_m <= .005 else "surface_gap_exceeds_threshold",
        object_point_m=(0., 0., gap_m), support_point_m=(0., 0., 0.),
        geometry_id_sha256=((object_entity_id+".shape", "e"*64), (support_entity_id+".shape", "f"*64)),
        binding_source="explicit_evaluation_binding",
        stamp=SurfaceStamp(stamp.run_id, "b"*64, stamp.generation, stamp.sim_tick, stamp.sim_time_s,
                           stamp.sequence, stamp.world_revision, stamp.catalog_revision,
                           1, 1, stamp.attachment_revision, "c"*64),
    )
