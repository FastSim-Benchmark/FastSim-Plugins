"""Declared physical completion policies; older specifications retain all-atoms semantics."""

ANY_FLIP_SUCCESS = "any_flip_atom_passes_within_simulation_deadline_and_no_controller_failure"
FRUIT_CURRENT_SUCCESS = "all_fruit_currently_inside_plate_stable_within_deadline_and_no_controller_failure"


def any_flip_success(spec):
    return spec.get("aggregation", {}).get("success") == ANY_FLIP_SUCCESS


def current_fruit_scoring(spec):
    return spec.get("aggregation", {}).get("success") == FRUIT_CURRENT_SUCCESS


def physical_completion(spec, actions, *, require_lifecycle_ready=False):
    """Use observed completion predicates, never a score threshold, to end a Run."""
    if not actions or any(a.get("validity", "valid") != "valid" for a in actions.values()):
        return False
    if require_lifecycle_ready and any(a.get("kind") == "coffee" and a.get("completion_ready") is not True
                                       for a in actions.values()):
        return False
    completed = [a.get("status") == "completed" for a in actions.values()]
    return any(completed) if any_flip_success(spec) else all(completed)
