"""Measure a derived release goal after settling on its fixed receiving patch.

The surface reader selects the upward collision patch under the source goal,
not whichever surface happens to be closest to the observed object. Its
same-cut gap supplies vertical admission. Explicit resting XYZ goals and old
frozen policies retain their original Euclidean root-distance measurement.
"""
from dataclasses import replace
import math

from .placement_policy import SETTLED_POSITION_POLICY


def measure(atom, program, snapshot, values, surface):
    if atom.get("placement_policy") != SETTLED_POSITION_POLICY:
        return values, None
    if (atom.get("goal_provenance") or {}).get("derived") is not True:
        raise ValueError("Settled placement requires derived release-goal provenance")
    position = values.get("position")
    if (position is None or position.validity != "valid"
            or surface.get("validity") != "valid"):
        return values, None
    actual = next((p for p in snapshot.poses if p.entity_id == atom["object_entity_id"]
                   and p.link_id is None and p.frame_id in {"world", "frame.world"}), None)
    if actual is None:
        return values, None
    goal = program.metrics["position"].target
    horizontal = math.dist(actual.xyz_m[:2], goal[:2])
    distance = math.hypot(horizontal, surface["gap_m"])
    result = dict(values)
    for key in ("position", "place_region"):
        metric = result.get(key)
        if metric is not None and metric.validity == "valid":
            threshold = (atom["position_tolerance_m"] if key == "position"
                         else atom["place_tiers_m"][-1][0])
            result[key] = replace(metric, value=distance, passed=distance <= threshold)
    evidence = dict(policy=SETTLED_POSITION_POLICY,
                    distance_m=distance, horizontal_root_error_m=horizontal,
                    fixed_support_gap_m=surface["gap_m"],
                    release_waypoint_root_distance_m=position.value,
                    release_waypoint_xyz_m=list(goal), actual_root_xyz_m=list(actual.xyz_m),
                    surface_id=surface["surface_id"],
                    vertical_admission="source_bound_upward_collision_patch",
                    orientation_is_a_gate=False)
    return result, evidence
