"""Versioned placement semantics and deterministic source-attempt bindings.

Frozen specifications without the new policy keep their original release rule.
Bindings are compiled from source order and identities, never inferred from a
successful object name alone at evaluation time.
"""

ROOT_DISTANCE_POLICY = "root_distance_and_surface_gap/3"
SETTLED_POSITION_POLICY = "support_settled_position/4"
LEGACY_ROOT_DISTANCE_POLICY = "root_distance_only/2"
POSITION_ONLY_POLICY = "position_only/2"
CONTAINER_POLICY = "container_released_stable/1"
CONTROLLED_CONTAINER_POLICY = "controlled_container_distance/2"
LEVEL_CONTAINER_POLICY = "controlled_container_level_distance/3"
LEVEL_WEIGHTED_CONTAINER_POLICY = "controlled_container_level_distance/4"
BINDING_POLICY = "same_source_attempt/1"


def distance_only(atom):
    # This selects the position-tier/source-cycle component. Surface admission
    # is a separate policy decision; historical policies retain that gate.
    return atom.get("kind") == "place" and atom.get("placement_policy") in {
        ROOT_DISTANCE_POLICY, SETTLED_POSITION_POLICY, LEGACY_ROOT_DISTANCE_POLICY, POSITION_ONLY_POLICY, CONTAINER_POLICY, CONTROLLED_CONTAINER_POLICY, LEVEL_CONTAINER_POLICY, LEVEL_WEIGHTED_CONTAINER_POLICY,
    }


def requires_surface(atom):
    """Only the explicit new policy opts out; old frozen specs remain strict."""
    return atom.get("kind") == "place" and atom.get("placement_policy") not in {POSITION_ONLY_POLICY, CONTAINER_POLICY, CONTROLLED_CONTAINER_POLICY, LEVEL_CONTAINER_POLICY, LEVEL_WEIGHTED_CONTAINER_POLICY}


def same_manipulator(left, right):
    if any(left.get(k) != right.get(k) for k in ("object_entity_id", "robot_entity_id", "gripper_owner_link")):
        return False
    return not (left.get("ee_frame") and right.get("ee_frame")) or left["ee_frame"] == right["ee_frame"]


def compile_bindings(atoms):
    """Bind each new placement to its unique preceding source grasp attempt."""
    for index, place in enumerate(atoms):
        if not distance_only(place):
            continue
        attempt = place.get("gripper_attempt")
        previous = max((i for i, a in enumerate(atoms[:index])
                        if a.get("kind") == "place" and same_manipulator(a, place)), default=-1)
        candidates = []
        for order, grasp in enumerate(atoms[:index]):
            if order <= previous or grasp.get("kind") != "grasp" or not same_manipulator(grasp, place):
                continue
            grasp_attempt = grasp.get("gripper_attempt")
            if (attempt is None) != (grasp_attempt is None):
                continue
            if attempt is not None and any(attempt[k] != grasp_attempt[k] for k in ("joint", "ordinal")):
                continue
            candidates.append((order, grasp))
        if len(candidates) > 1:
            raise ValueError("Ambiguous source grasp attempt for placement: " + place["id"])
        binding = dict(policy=BINDING_POLICY, status="unbound", reason="no_unique_preceding_grasp",
                       object_entity_id=place["object_entity_id"], robot_entity_id=place["robot_entity_id"],
                       gripper_owner_link=place.get("gripper_owner_link"), ee_frame=place.get("ee_frame"),
                       place_source_order=index, place_source_motion_ordinal=place.get("source_motion_ordinal"),
                       attempt_ordinal=attempt["ordinal"] if attempt else None,
                       joint=attempt["joint"] if attempt else None)
        if candidates:
            order, grasp = candidates[0]
            binding.update(status="bound", reason=None, grasp_atomic_id=grasp["id"],
                           grasp_source_order=order,
                           grasp_source_motion_ordinal=grasp.get("source_motion_ordinal"))
        place["placement_grasp_binding"] = binding
