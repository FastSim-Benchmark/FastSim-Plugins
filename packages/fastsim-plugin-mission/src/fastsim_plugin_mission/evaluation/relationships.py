"""Explicit evaluation activation, separate from authored control serialization.

Unversioned frozen specifications retain their existing behavior. New relations
must be declared; task names, topological list order and successful-looking
images never imply a stage, alternative branch or a completed physical action.
"""
from copy import deepcopy
import heapq
import math

SCHEMA = "mission-evaluation-relations/1"
PAYLOAD_MINIMUM_CLEARANCE_M = .01
_TOP = {"schema", "activations", "unordered_object_groups"}
_GATE = {"all_of", "any_of", "payload_grasp", "require_reentry", "require_xy_departure", "payload_minimum_clearance_m", "require_departure_from"}


def _ids(value, field, atoms, *, allow_empty=True):
    if (not isinstance(value, list) or not allow_empty and not value
            or any(type(x) is not str or x not in atoms for x in value)
            or len(set(value)) != len(value)):
        raise ValueError("Invalid evaluation relationship " + field)
    return list(value)


def _normalize(spec, config):
    if not isinstance(config, dict) or set(config) - _TOP or config.get("schema") != SCHEMA:
        raise ValueError("Unsupported evaluation relationships contract")
    atoms = {a["id"]: a for a in spec["atoms"]}
    if len(atoms) != len(spec["atoms"]):
        raise ValueError("Duplicate evaluation relationship atom")
    authored = config.get("activations", {})
    if not isinstance(authored, dict) or set(authored) - set(atoms):
        raise ValueError("Evaluation activation references an unknown atom")
    gates = {}
    for key, atom in atoms.items():
        gate = authored.get(key, {"all_of": atom.get("after", [])})
        if not isinstance(gate, dict) or set(gate) - _GATE:
            raise ValueError("Unknown evaluation activation field: " + key)
        normalized = {"all_of": _ids(gate.get("all_of", []), key, atoms)}
        if "any_of" in gate:
            normalized["any_of"] = _ids(gate["any_of"], key, atoms, allow_empty=False)
        if "payload_grasp" in gate:
            payload = gate["payload_grasp"]
            if (atom["kind"] != "navigation" or type(payload) is not str or payload not in atoms
                    or atoms[payload]["kind"] != "grasp"
                    or atom.get("robot_entity_id") != atoms[payload].get("robot_entity_id")):
                raise ValueError("Navigation payload must bind a grasp of the same robot: " + key)
            normalized["payload_grasp"] = payload
        if "payload_minimum_clearance_m" in gate:
            clearance = gate["payload_minimum_clearance_m"]
            grasp = atoms.get(normalized.get("payload_grasp"))
            if (grasp is None or type(clearance) not in (float, int)
                    or not math.isfinite(clearance) or clearance <= 0):
                raise ValueError("Independent carry clearance requires a bound grasp and positive SI threshold: " + key)
            normalized["payload_minimum_clearance_m"] = float(clearance)
        if "require_reentry" in gate:
            if atom["kind"] != "navigation" or type(gate["require_reentry"]) is not bool:
                raise ValueError("Navigation reentry policy requires a boolean: " + key)
            normalized["require_reentry"] = gate["require_reentry"]
        if "require_xy_departure" in gate:
            if gate.get("require_reentry") is not True or type(gate["require_xy_departure"]) is not bool:
                raise ValueError("XY departure requires an enabled reentry gate: " + key)
            normalized["require_xy_departure"] = gate["require_xy_departure"]
        if "require_departure_from" in gate:
            prior = gate["require_departure_from"]
            if (atom["kind"] != "navigation" or gate.get("require_xy_departure") is not True
                    or type(prior) is not str or prior not in normalized["all_of"]
                    or atoms[prior]["kind"] != "navigation"
                    or atom.get("robot_entity_id") != atoms[prior].get("robot_entity_id")):
                raise ValueError("Departure requires a same-robot predecessor navigation: " + key)
            normalized["require_departure_from"] = prior
        gates[key] = normalized
    groups = config.get("unordered_object_groups", [])
    if not isinstance(groups, list):
        raise ValueError("unordered_object_groups must be a list")
    admitted, members = [], set()
    for group in groups:
        group = _ids(group, "unordered_object_groups", atoms, allow_empty=False)
        objects = [atoms[k].get("object_entity_id") for k in group]
        if (len(group) < 2 or members.intersection(group)
                or any(atoms[k]["kind"] != "grasp" for k in group)
                or None in objects or len(set(objects)) != len(objects)):
            raise ValueError("Unordered groups require distinct object grasps")
        # Repeated use of one object needs its own activation epochs. Do not
        # silently erase that protection when relaxing different-object order.
        if any(sum(a["kind"] == "grasp" and a.get("object_entity_id") == obj
                   for a in atoms.values()) != 1 for obj in objects):
            raise ValueError("Repeated object grasps need explicit activation epochs")
        members.update(group)
        admitted.append(group)
    dependencies = {}
    for key, gate in gates.items():
        dependencies[key] = set(gate["all_of"]) | set(gate.get("any_of", []))
        if gate.get("payload_grasp"):
            dependencies[key].add(gate["payload_grasp"])
        if key in dependencies[key]:
            raise ValueError("Evaluation relationship self-dependency: " + key)
    following = {k: [] for k in atoms}
    degree = {k: len(v) for k, v in dependencies.items()}
    for key, deps in dependencies.items():
        for dep in deps:
            following[dep].append(key)
    rank = {k: i for i, k in enumerate(atoms)}
    ready = [(rank[k], k) for k in atoms if degree[k] == 0]
    heapq.heapify(ready)
    order = []
    while ready:
        _, key = heapq.heappop(ready)
        order.append(key)
        for target in following[key]:
            degree[target] -= 1
            if not degree[target]:
                heapq.heappush(ready, (rank[target], target))
    if len(order) != len(atoms):
        raise ValueError("Cyclic evaluation activation requires explicit bounded epochs")
    return dict(schema=SCHEMA, activations=gates, unordered_object_groups=admitted), order


def _lower_parallel_pick_place(spec, config):
    """Lower independent object branches from the authored evaluation blueprint."""
    if not isinstance(config, dict) or 'parallel_pick_place' not in config:
        return config
    config = deepcopy(config)
    branches = config.pop('parallel_pick_place')
    if not isinstance(branches, list) or len(branches) < 2:
        raise ValueError('Parallel pick/place requires at least two object branches')
    atoms = {atom['id']: atom for atom in spec['atoms']}
    activations = config.setdefault('activations', {})
    if not isinstance(activations, dict):
        raise ValueError('Evaluation activations must map atom IDs to gates')
    assigned = set(activations)
    grasps = []
    stages = ('approach', 'grasp', 'carry', 'place')
    kinds = ('navigation', 'grasp', 'navigation', 'place')
    for branch in branches:
        if (not isinstance(branch, dict)
                or set(branch) - {*stages, 'approach_require_reentry'}
                or not {'grasp', 'place'} <= set(branch)):
            raise ValueError('Each parallel branch requires grasp and place atom IDs')
        robot = None
        previous = None
        object_id = None
        for stage, kind in zip(stages, kinds, strict=True):
            if stage not in branch:
                continue
            key = branch[stage]
            if type(key) is not str or key not in atoms or key in assigned:
                raise ValueError('Parallel branch atom must be known and assigned once')
            atom = atoms[key]
            if atom['kind'] != kind:
                raise ValueError('Parallel branch atom has wrong kind: ' + key)
            owner = atom.get('robot_entity_id')
            if not owner or robot is not None and robot != owner:
                raise ValueError('One robot must own all stages in a parallel branch')
            robot = owner
            gate = {'all_of': [previous] if previous else []}
            if stage == 'approach' and 'approach_require_reentry' in branch:
                gate['require_reentry'] = branch['approach_require_reentry']
            elif stage == 'grasp':
                object_id = atom.get('object_entity_id')
                grasps.append(key)
            elif stage == 'carry':
                gate.update(payload_grasp=branch['grasp'], require_reentry=True)
            elif stage == 'place' and (not object_id or atom.get('object_entity_id') != object_id):
                raise ValueError('Parallel branch grasp and placement must refer to the same object')
            activations[key] = gate
            assigned.add(key)
            previous = key
        if 'approach_require_reentry' in branch and 'approach' not in branch:
            raise ValueError('Approach reentry policy requires an approach atom')
    config.setdefault('unordered_object_groups', []).append(grasps)
    return config


def bind_relationships(spec, config):
    """Compile an explicitly authored relation graph without mutating its input."""
    result = deepcopy(spec)
    config = _lower_parallel_pick_place(result, config)
    contract, order = _normalize(result, config)
    for gate in contract["activations"].values():
        if "payload_grasp" in gate:
            gate["payload_minimum_clearance_m"] = PAYLOAD_MINIMUM_CLEARANCE_M
    atoms = {a["id"]: a for a in result["atoms"]}
    source_bindings = []
    for key in config.get("activations", {}):
        if "after" in atoms[key]:
            source_bindings.append(dict(atomic_id=key, source_after=atoms[key].pop("after"),
                                        activation=deepcopy(contract["activations"][key])))
    for group in contract["unordered_object_groups"]:
        for key in group:
            grasp = atoms[key]
            attempt = grasp.pop("gripper_attempt", None)
            if attempt:
                source_bindings.append(dict(atomic_id=key, source_gripper_attempt=deepcopy(attempt)))
                grasp["gripper_calibration"] = deepcopy(attempt)
                grasp["gripper_calibration"].pop("ordinal", None)
            # Object identity and source manipulator ownership determine the
            # placement association, never the global nth jaw closure.
            for place in atoms.values():
                if (place["kind"] == "place"
                        and all(place.get(k) == grasp.get(k) for k in
                                ("object_entity_id", "robot_entity_id", "gripper_owner_link", "ee_frame"))):
                    calibration = place.pop("gripper_attempt", None)
                    if calibration and "close_position_m" in calibration:
                        place["release_close_position_m"] = calibration["close_position_m"]
    from .placement_policy import compile_bindings
    compile_bindings(result["atoms"])
    result["relationships"] = contract
    result["evaluation_order"] = order
    result["relationship_source_bindings"] = source_bindings
    return result


def validate_relationships(spec):
    """Admit a frozen versioned graph; never silently accept an ignored field."""
    if "relationships" not in spec:
        if any("after_any" in atom for atom in spec["atoms"]):
            raise ValueError("after_any is not an admitted unversioned relationship")
        _normalize(spec, {"schema": SCHEMA})  # Validate references without changing legacy behavior.
        return None
    contract, order = _normalize(spec, spec["relationships"])
    if contract != spec["relationships"] or order != spec.get("evaluation_order"):
        raise ValueError("Frozen evaluation relationship graph/order is inconsistent")
    atoms = {a["id"]: a for a in spec["atoms"]}
    for group in contract["unordered_object_groups"]:
        if any("gripper_attempt" in atoms[key] for key in group):
            raise ValueError("Unordered object group retains a global close ordinal")
    return contract


class RelationshipGate:
    """Activation admission from same-run evidence, not a robot scheduler."""
    def __init__(self, spec):
        self.contract = validate_relationships(spec)
        self.order = spec.get("evaluation_order") if self.contract else None
        self.arrivals = {}

    def inactive_action(self, state, final, complete):
        """Not yet activated is not missing physical evidence or success."""
        if self.contract is None or state.get("relationship_activated") or state["completion"] is not None:
            return None
        atom = state["atom"]
        valid = not state["errors"] and (not final or complete)
        rule = {"activation": deepcopy(self.contract["activations"][atom["id"]])}
        if atom["kind"] == "navigation":
            rule.update({k: atom[k] for k in ("position_tolerance_m", "hold_s")})
            rule["heading_required"] = atom.get("heading_required", True)
        return dict(id=atom["id"], kind=atom["kind"], label=atom.get("label", atom["id"]),
                    source_nodes=atom.get("source_nodes", []), source_pointer=atom.get("source_pointer"),
                    object_entity_id=atom.get("object_entity_id"),
                    status=("unknown" if not valid else "failed" if final else "pending"),
                    score=(0.0 if final and valid else None),
                    success=(False if final and valid else None), success_indicator=(0 if final and valid else None),
                    validity="valid" if valid else "invalid", rule=rule,
                    metrics=dict(passed=False, state="waiting_for_activation"),
                    evidence_errors=sorted(state["errors"]),
                    reason=state.get("relationship_block_reason", "awaiting_evaluation_stage"))

    def ready(self, evaluator, state, snapshot):
        if self.contract is None:
            return True
        atom = state["atom"]
        gate = self.contract["activations"][atom["id"]]
        states = evaluator.states
        complete = lambda k: states[k]["completion"] is not None
        ready = all(complete(k) for k in gate["all_of"])
        ready = ready and (not gate.get("any_of") or any(complete(k) for k in gate["any_of"]))
        reason = "awaiting_evaluation_stage"
        payload = gate.get("payload_grasp")
        if ready and payload:
            from .grasp_motion import _relative, _rotation_distance
            grasp = states[payload]
            detector = grasp["detector"]
            config = detector.config
            obj = detector._pose(snapshot, config.object_entity_id, None)
            hand = detector._pose(snapshot, config.gripper_entity_id, config.gripper_link_id)
            relative = _relative(hand, obj) if obj is not None and hand is not None else None
            initial, reference = detector.initial_object_position, detector.reference
            clearance = gate.get("payload_minimum_clearance_m", config.minimum_lift_m)
            grip_ok = True
            if "payload_minimum_clearance_m" in gate and grasp.get("attempt_identity"):
                watch = evaluator.gripper_attempts[grasp["attempt_identity"]]
                attempt = grasp.get("observed_grasp_attempt", grasp["atom"]["gripper_attempt"]["ordinal"])
                grip_ok = (watch["available"] and watch["closed"] and watch["opening_since_s"] is None
                           and watch["ordinal"] == attempt)
                if complete(payload) and not watch["available"]:
                    state["errors"].add("navigation_payload_gripper_unavailable")
            ready = bool(grip_ok and complete(payload) and initial is not None and reference is not None
                         and relative is not None
                         and detector.lift_m(obj) >= clearance
                         and math.dist(relative[0], reference[0]) <= config.position_tolerance_m
                         and _rotation_distance(relative[1], reference[1]) <= config.rotation_tolerance_rad)
            reason = "awaiting_corresponding_payload"
            if complete(payload) and (obj is None or hand is None):
                state["errors"].add("navigation_payload_pose_unavailable")
        if ready and gate.get("require_departure_from"):
            predecessor = states[gate["require_departure_from"]]
            arrival = predecessor["completion"]["metrics"]
            state["required_departure_goal"] = (tuple(arrival["goal_xy_yaw"][:2]),
                                                 arrival["position_tolerance_m"])
        if ready:
            state["relationship_activated"] = True
        else:
            state["relationship_block_reason"] = reason
            if atom["kind"] == "navigation":
                state["navigation"].stable_since = None
                state["navigation"].last_result = dict(passed=False, state="waiting_for_semantic_stage", reason=reason)
        return ready

    def navigation_reading(self, state, reading):
        """A new stage cannot reuse occupancy inherited from an earlier visit."""
        if self.contract is None:
            return reading
        key = state["atom"]["id"]
        gate = self.contract["activations"][key]
        if not gate.get("require_reentry"):
            return reading
        if reading.get("state") not in {"at_goal", "navigating"}:
            return reading
        at_goal = reading.get("state") == "at_goal"
        departed = (reading["distance_m"] > reading["position_tolerance_m"]
                    if gate.get("require_xy_departure") else not at_goal)
        prior_goal = state.get("required_departure_goal")
        if prior_goal is not None:
            # Require a physical sample outside both circles after the stage
            # gates activate. An overlap is one visit, not two arrivals.
            departed = departed and math.dist(reading["actual_xy_yaw"][:2], prior_goal[0]) > prior_goal[1]
        if key not in self.arrivals:
            self.arrivals[key] = departed
        if departed:
            self.arrivals[key] = True
        if not self.arrivals[key]:
            state["navigation"].stable_since = None
            reading = dict(reading, passed=False, state="waiting_for_departure",
                           stable_s=0.0, reason=("awaiting_departure_from_both_navigation_zones"
                                               if prior_goal is not None else "new_stage_requires_distinct_goal_entry"))
            if prior_goal is not None:
                reading["departure_from_xy"] = prior_goal[0]
                reading["departure_radius_m"] = prior_goal[1]
            state["navigation"].last_result = reading
        return reading
