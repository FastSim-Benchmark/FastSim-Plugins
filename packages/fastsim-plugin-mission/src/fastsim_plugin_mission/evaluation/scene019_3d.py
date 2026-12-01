"""Source-bound Mission evaluation overlay for the Scene019 milk task."""

import argparse
import math
from pathlib import Path

import yaml

from .place_completion import default_rule

_PREFIXES = {
    2: "open_fridge_1", 4: "pick_milk", 6: "place_milk", 8: "close_fridge_1",
    10: "open_microwave_1", 12: "pick_milk", 13: "place_milk",
    14: "close_microwave_1", 15: "press_microwave",
}
LEGACY_PROFILE = "scene019-milk-through99/1"
PROFILE = "scene019-milk-through99/2"
LAST_ACTION_NODE = "step_15_press_microwave_15"
MAX_SIM_DURATION_S = 1200.0

_NAV_LABELS = {
    6: "到临时台放奶", 8: "返回冰箱关门位", 10: "到微波炉开门位",
    12: "返回临时台取奶", 13: "到微波炉装入位", 14: "到微波炉关门位",
    15: "到微波炉按键位",
}


def build_overlay(source, robot_manifest, microwave_manifest):
    """Bind authored actions and their measured results without reference timing."""
    scene = source["scenario"]["scene"]
    if scene["environment"]["use"].split("@")[0] != "scene://milk22/scene019":
        raise ValueError("3d overlay requires the Scene019 production scene")
    nodes = source["scenario"]["behavior"]["task"]
    robot = "robots.g2"
    semantics = robot_manifest["semantics"]
    base = list(semantics["groups"][semantics["embedded_base_joints"]["group"]])
    if [semantics["joint_units"][name] for name in base] != ["m", "m", "rad"]:
        raise ValueError("Scene019 robot has no ordered SI planar-base binding")

    def key(step):
        return f"step_{step:02d}_{_PREFIXES[step]}_{step}"

    def motion(step, name):
        found, = [m for m in nodes[key(step)]["action"]["motions"] if m["name"] == name]
        return found

    def goal(step):
        action = nodes[key(step) + "-navigate"]["action"]
        if action["type"] != "navigate" or action["robot"] != "g2":
            raise ValueError("Expected an authored G2 navigation")
        return [[p["x"], p["y"], p["yaw"]] for p in action["goalset"]["poses"]]

    missing = [key(step) for step in _PREFIXES if key(step) not in nodes]
    if missing:
        raise ValueError(f"Incomplete Scene019 3d source graph: {missing}")
    atoms, activations = [], {}
    prev_nav = None

    def add(step, kind, label, dependencies=(), **fields):
        atom_id = f"{step:02d}_{kind}"
        atoms.append(dict(id=atom_id, kind=kind, label=label,
                          source_pointer="scenario.behavior.task." + fields["source_nodes"][0], **fields))
        activations[atom_id] = dict(all_of=list(dependencies))
        return atom_id

    def manip(step, kind, label, dependencies=(), **fields):
        names = [name for name in nodes if name == key(step) or name.startswith(key(step) + "-")]
        action_nodes = [name for name in names if nodes[name]["kind"] == "action" and not name.endswith("-navigate")]
        if step == 15:
            action_nodes = [name for name in action_nodes if name in {
                key(step), key(step) + "-prepare-hand", key(step) + "-approach",
            }]
        return add(step, kind, label, dependencies, source_nodes=[key(step), *[n for n in action_nodes
                   if n != key(step)]], **fields)

    def navigation(step):
        nonlocal prev_nav
        if step not in _NAV_LABELS:
            return None
        prior = prev_nav
        prev_nav = add(step, "navigation", _NAV_LABELS[step], [prior] if prior else [],
                       source_nodes=[key(step) + "-navigate"], robot_entity_id=robot,
                       base_joints=base, goal_candidates_xy_yaw=goal(step))
        if prior:
            activations[prev_nav].update(require_reentry=True, require_xy_departure=True)
        return prev_nav

    def door(step, label, target, closed, deps):
        joint = target["joint"]
        alias = target["object"]
        if joint not in scene["articulations"][alias]["initial_state"]["joints"]:
            raise ValueError("Door joint not declared in source initial state")
        reference = target["target_angle_rad"]
        if closed and reference != 0:
            raise ValueError("Nonzero authored closed reference requires explicit admission")
        tolerance = math.radians(5 if closed else 20)
        if not closed:
            tolerance = abs(reference) - tolerance
            if tolerance <= 0:
                raise ValueError("Authored opening must exceed 20 degrees")
        return manip(step, "metrics", label, deps, hold_s=.5 if closed else .1, transition=True,
                     metrics={"door": dict(kind="joint_error", entity_id=f"articulations.{alias}",
                                           joint_id=joint, target=reference, unit="rad", tolerance=tolerance)})

    opened_fridge = motion(2, "open-measured-door")["door"]
    fridge_open = door(2, "打开冰箱门", opened_fridge, False, [])
    grasp = previous_place = None
    attempt = None
    last_door = {}
    support = {6: "environment", 13: "articulations.task_microwave_003"}
    labels = {4: "从冰箱取奶", 6: "临时台放奶", 12: "从临时台重新取奶", 13: "放入微波炉"}
    for step in sorted(_PREFIXES.keys() - {2}):
        nav = navigation(step)
        deps = [nav] if nav else []
        if step in (4, 12):
            target = motion(step, "grasp")
            obj = target["target"]["pose"]["object"]
            if obj not in scene["objects"] or target["robot"] != "g2":
                raise ValueError("Cannot bind the grasp to a source object and robot")
            joint, close = next(iter(motion(step, "close")["joints"].items()))
            place_step = {4: 6, 12: 13}[step]
            opening = motion(place_step, "open")["joints"][joint]
            release_marker = 0.0
            # The source uses 0 or -0.5 mm for the same physically open G2 hand.
            # Keep one shared attempt watcher while retaining each measured release target.
            if abs(opening - release_marker) > .001:
                raise ValueError("Scene019 gripper open references no longer share one calibrated opening")
            ee = target["ee"]
            if semantics["joint_units"][joint] != "m" or ee not in semantics["planning_frames"]["entries"]:
                raise ValueError("Unbound grasp axis or end effector")
            attempt = dict(joint=joint, open_position_m=release_marker, close_position_m=close,
                           ordinal=1, tolerance_m=.005)
            dependencies = deps + ([previous_place] if previous_place else [fridge_open])
            grasp = manip(step, "grasp", labels[step], dependencies,
                          object_entity_id=f"objects.{obj}", robot_entity_id=robot, ee_frame=ee,
                          grasp_policy="lifted_relative_stability/1", grasp_rule={"minimum_lift_m": .01},
                          gripper_attempt=attempt)
        elif step in support:
            place = motion(step, "place")
            target = place["target"]
            pose = target["pose"]
            if pose["frame"] != "world" or pose["source"] != "inline":
                raise ValueError("Scene019 placement must have an explicit world-space object destination")
            picked = next(a for a in atoms if a["id"] == grasp)
            obj = picked["object_entity_id"]
            if target["trans"][0]["from_object"] != obj.removeprefix("objects."):
                raise ValueError("Scene019 placement target does not match the corresponding grasp")
            destination, = pose["data"]
            q = destination["quaternion"]
            previous_place = manip(
                step, "place", labels[step], [grasp, *deps],
                object_entity_id=obj, robot_entity_id=robot, ee_frame=place["ee"],
                goal_xyz_m=destination["position"], goal_quat_xyzw=[q[1], q[2], q[3], q[0]],
                goal_provenance=dict(derived=False, source_node=key(step), source_motion="place"),
                position_only=True, completion_rule=default_rule(), gripper_attempt=dict(attempt),
                support_surface=dict(support_entity_id=support[step], binding_source="scene019_source_station"),
                release_joint=attempt["joint"], release_close_position_m=attempt["close_position_m"],
                release_position_m=motion(step, "open")["joints"][attempt["joint"]],
            )
        elif step == 8:
            door(step, "关闭冰箱门", {**opened_fridge, "target_angle_rad": 0.0}, True, deps + [fridge_open])
        elif step == 10:
            last_door["open"] = door(step, "打开微波炉门", motion(step, "open-measured-door")["door"],
                                     False, deps)
        elif step == 14:
            last_door["close"] = door(step, "关闭微波炉门", motion(step, "close-measured-door")["door"],
                                      True, deps + [last_door["open"], previous_place])
        elif step == 15:
            target = nodes[key(step)]["action"]["pose"]["pose"]
            joint = target["link"] + "_PrismaticJoint"
            if target["frame"] != "object_link" or joint not in microwave_manifest["semantics"]["joints"]:
                raise ValueError("Source button has no unique authored prismatic joint")
            manip(step, "button", "按下微波炉启动键", deps + [last_door["close"]],
                  entity_id="articulations." + target["object"], joint_id=joint, require_rebound=False)

    # Later microwave waypoints overlap; don't credit closing/pressing visits
    # during the original approach or reuse an already occupied station.
    activations["14_navigation"]["all_of"].append("13_place")
    activations["14_navigation"]["require_departure_from"] = "13_navigation"
    activations["15_navigation"]["all_of"].append("14_metrics")
    activations["15_navigation"]["require_departure_from"] = "14_navigation"

    rules = dict(atomic_tasks=atoms, scene019_profile=PROFILE, grasp_retry_policy="until_source_place/1",
                 relationships=dict(schema="mission-evaluation-relations/1", activations=activations))
    return dict(evaluation=rules)


def expected_atom_ids():
    kinds = {2: "metrics", 4: "grasp", 6: "place", 8: "metrics", 10: "metrics",
             12: "grasp", 13: "place", 14: "metrics", 15: "button"}
    return {f"{step:02d}_{kind}" for step, kind in kinds.items()} | {
        f"{step:02d}_navigation" for step in _NAV_LABELS
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("robot_manifest", type=Path)
    parser.add_argument("microwave_manifest", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    inputs = [yaml.safe_load(p.read_text()) for p in (args.source, args.robot_manifest, args.microwave_manifest)]
    args.output.write_text(yaml.safe_dump(build_overlay(*inputs), sort_keys=False, allow_unicode=True))


if __name__ == "__main__":
    main()
