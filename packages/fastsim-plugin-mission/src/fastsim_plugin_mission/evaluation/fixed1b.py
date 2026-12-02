"""Compile the fixed1b production dish sequence with per-sample recorded docking XY."""

import copy
import math
import yaml
from .atomic_spec import compile_spec
from .cross_room import _bind_dishes, _DISHES
from .grasp_motion import BOTTOM_LIFT_POLICY
from .native_binding import semantic_inputs
from .relationships import SCHEMA, bind_relationships


def compile_fixed1b(raw, source, assets, scene_root, sample, uri, duration, proof):
    if proof["sample"] != sample or proof["node"] != "place_plate_rack_slot" or proof["motion"] != "preplace":
        raise ValueError("Wrong reference trajectory or completion event")
    if len(proof["world_xy_yaw"]) != 3 or not all(math.isfinite(x) for x in proof["world_xy_yaw"]):
        raise ValueError("Nonfinite reference docking pose")
    if abs(proof["event_time_s"] - proof["observation_time_s"]) >= 0.035:
        raise ValueError("Reference event lacks a contemporaneous base observation")
    evaluation = copy.deepcopy(raw)
    evaluation["plugins"]["mission"]["config"]["robots"]["g2"]["model"] = str(source / "robot-model.yaml")
    evaluation.setdefault("evaluation", {})["auxiliary_nodes"] = ["navigate-1-align", "navigate-2-align"]
    for nav in ["navigate-1", "navigate-2"]:
        evaluation["scenario"]["behavior"]["task"][nav]["action"]["goalset"] = copy.deepcopy(
            raw["scenario"]["behavior"]["task"][nav + "-align"]["action"]["goalset"]
        )
    sp = scene_root / "scoring-source.yaml"
    sp.write_text(yaml.safe_dump(evaluation))
    robots, read_goal, receipts = semantic_inputs(
        evaluation,
        str(assets / "project.yaml"),
        {},
        source_path=sp,
        asset_library=source / "assets-original",
        source_resource_base=source,
    )
    options = dict(sample_id=sample, duration_s=duration, robot_manifests=robots, read_goal=read_goal, source_uri=uri)
    source_spec = compile_spec(evaluation, **options)
    mapping = {a["id"]: a for a in source_spec["atoms"]}
    if set(mapping) != set(_DISHES) | {"navigate-1-align", "navigate-2-align"}:
        raise ValueError(f"Unexpected fixed1b task nodes: {sorted(mapping)}")
    atoms = [mapping[k] for k in _DISHES]
    original_gates = _bind_dishes(atoms, evaluation, sp, str(assets / "project.yaml"))
    scored = copy.deepcopy(evaluation)
    scored["evaluation"] = dict(atomic_tasks=atoms, relationships=dict(schema=SCHEMA, activations=original_gates))
    spec = compile_spec(scored, **options)
    for atom in spec["atoms"]:
        if atom["id"] in ("navigate-1", "navigate-2"):
            atom.setdefault("source_nodes", []).append(atom["id"] + "-align")
    # Use the user's current plate-bottom lift and distinct physical navigation visits.
    table = {a["id"]: a for a in spec["atoms"]}
    plate = table["pick_dirty_plate_rim"]
    receiver = table["place_plate_rack_slot"]["container_region"]
    plate.update(grasp_policy=BOTTOM_LIFT_POLICY, bottom_lift_collision_points_m=receiver["object_hull_points_m"])
    plate["grasp_rule"].update(minimum_lift_m=0.01, tau_s=0.0, stability_duration_s=0.0)
    table["pick_dirty_cup_handle"]["grasp_rule"]["minimum_lift_m"] = 0.01
    gates = {}
    prior = None
    for key in ["navigate-0", "navigate-1", "navigate-2"]:
        gate = {"all_of": [prior] if prior else []}
        if prior:
            gate.update(require_reentry=True, require_xy_departure=True, require_departure_from=prior)
        gates[key] = gate
        prior = key
    gates.update(
        pick_dirty_cup_handle=dict(all_of=["navigate-1"]),
        place_plate_rack_slot=dict(all_of=["pick_dirty_plate_rim", "navigate-0"]),
        place_cup_filter_basket=dict(all_of=["pick_dirty_cup_handle", "navigate-2"]),
    )
    spec = bind_relationships(
        spec,
        dict(
            schema=SCHEMA,
            activations=gates,
            unordered_object_groups=[["pick_dirty_plate_rim", "pick_dirty_cup_handle"]],
        ),
    )
    navigation = next(atom for atom in spec["atoms"] if atom["id"] == "navigate-0")
    if navigation["heading_required"] or len(navigation["goal_candidates_xy_yaw"]) != 1:
        raise ValueError("Unexpected first navigation contract")
    navigation["goal_candidates_xy_yaw"][0][:2] = proof["world_xy_yaw"][:2]
    spec["provenance"].update(scoring_revision="3b-preplace-xy-only/1", first_navigation_target=proof)
    return spec, receipts
