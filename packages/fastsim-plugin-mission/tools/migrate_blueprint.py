"""Explicit offline conversion to the sole Mission Blueprint authoring format.

The runtime never calls this utility. Review the converted document and rebuild
its Plan and checkpoints before execution.
"""

from __future__ import annotations

import argparse
from copy import deepcopy
from pathlib import Path

import yaml

RESERVED = {"schema", "name", "entry", "inputs", "outputs", "limits", "subgraphs", "nodes", "edges", "actors"}


def convert_task(document, *, name="mission"):
    document = deepcopy(document)
    if isinstance(document, list):
        actions = document
        if not actions or any(
            not isinstance(action, dict) or not isinstance(action.get("name"), str) for action in actions
        ):
            raise ValueError("Action list must contain named Action mappings")
        if len({action["name"] for action in actions}) != len(actions):
            raise ValueError("Action names must be unique before conversion")
        document = {
            "name": name,
            "entry": actions[0]["name"],
            "nodes": {
                action["name"]: {
                    "kind": "action",
                    "action": action,
                    **({"next": {"success": [actions[index + 1]["name"]]}} if index + 1 < len(actions) else {}),
                }
                for index, action in enumerate(actions)
            },
        }
    if not isinstance(document, dict):
        raise ValueError("Task must be a mapping or an Action list")
    if document.get("schema") not in {None, "mission-blueprint/1", "mission-blueprint/2", "mission-blueprint/3"}:
        raise ValueError("unknown Blueprint schema")
    if document.get("schema") == "mission-blueprint/3":
        return document
    if "nodes" not in document:
        return {"schema": "mission-blueprint/3", "name": name, **document}
    nodes = document.pop("nodes")
    aliases = {key: f"node_{key}" for key in nodes if key in RESERVED}
    if set(aliases.values()) & set(nodes):
        raise ValueError("reserved node ID conversion would collide with an existing node")

    def ref(value):
        return aliases.get(value, value)

    def references(value):
        if isinstance(value, dict):
            for key, item in value.items():
                if key == "node" and isinstance(item, str):
                    value[key] = ref(item)
                else:
                    references(item)
        elif isinstance(value, list):
            for item in value:
                references(item)

    nodes = {ref(key): node for key, node in nodes.items()}
    document["entry"] = ref(document["entry"])
    for node in nodes.values():
        references(node)
        for key in ("body", "recover", "if_true", "if_false", "on_success", "on_failure"):
            if key in node:
                node[key] = ref(node[key])
        for key in ("children", "branches", "ready_after"):
            if key in node:
                node[key] = [ref(value) for value in node[key]]
        if "next" in node:
            node["next"] = {
                port: [ref(target) if isinstance(target, str) else target for target in targets]
                for port, targets in node["next"].items()
            }
        for field, port in (("on_success", "success"), ("on_failure", "failure")):
            if field in node:
                node.setdefault("next", {})[port] = [node.pop(field)]
        if node["kind"] in {"evaluate", "wait"}:
            node["mode"] = "measure" if node["kind"] == "evaluate" else "await"
            node["kind"] = "evaluation"
    for edge in document.pop("edges", []):
        source, target = edge["from"], edge["to"]
        destination = (
            {"node": ref(target["node"]), "input": target["input"]} if "input" in target else ref(target["node"])
        )
        nodes[ref(source["node"])].setdefault("next", {}).setdefault(source["port"], []).append(destination)

    def finish(entry, port, targets, seen=None):
        seen = set() if seen is None else seen
        if entry in seen:
            return
        seen.add(entry)
        node = nodes[entry]
        routes = node.setdefault("next", {})
        if not routes:
            if (node["kind"], port) not in {("success", "failure"), ("fail", "success")}:
                routes[port] = deepcopy(targets)
            return
        if port not in routes and node["kind"] not in {"success", "fail", "switch"}:
            routes[port] = deepcopy(targets)
        for outgoing in list(routes.values()):
            for target in outgoing:
                target_id = target if isinstance(target, str) else target["node"]
                if target not in targets:
                    finish(target_id, port, targets, seen)

    for key, node in list(nodes.items()):
        if node["kind"] == "branch":
            continuation = node.pop("next", {})
            left, right = node.pop("if_true"), node.pop("if_false")
            node.update(
                kind="switch",
                match="first",
                cases=[{"port": "matched", "when": node.pop("condition")}],
                default="unmatched",
                next={"matched": [left], "unmatched": [right]},
            )
            for port, targets in continuation.items():
                finish(left, port, targets)
                finish(right, port, targets)
        elif node["kind"] == "parallel":
            branches = node.pop("branches")
            mode = {"all": "and", "any_success": "or", "all_settled": "all_settled"}[node.pop("join")]
            join_id = key + "_join"
            if join_id in nodes:
                raise ValueError(f"generated join ID {join_id!r} already exists")
            inputs = [f"branch_{index}" for index in range(len(branches))]
            nodes[join_id] = {
                "kind": "join",
                "mode": mode,
                "fork": {"node": key, "port": "success"},
                "inputs": inputs,
                "next": node.pop("next", {}),
            }
            node.update(kind="success", next={"success": branches})
            for branch, slot in zip(branches, inputs, strict=True):
                for port in ("success", "failure"):
                    finish(branch, port, [{"node": join_id, "input": slot}])
    definitions = document.pop("subgraphs", {})
    result = {
        "schema": "mission-blueprint/3",
        "name": document.pop("name", name),
        **{key: value for key, value in document.items() if key != "schema"},
        **nodes,
    }
    references(result.get("outputs", {}))
    if definitions:
        result["subgraphs"] = {
            key: {k: v for k, v in convert_task(value, name=key).items() if k not in {"schema", "name"}}
            for key, value in definitions.items()
        }
    return result


def convert_document(document):
    if isinstance(document, list):
        return convert_task(document)
    if not isinstance(document, dict):
        raise ValueError("document must be a Run, Blueprint, or Action list")
    result = deepcopy(document)
    if isinstance(result, dict) and str(result.get("schema", "")).startswith("mission-blueprint/"):
        return convert_task(result)
    scenario = result.get("scenario", result)
    if isinstance(scenario, dict) and isinstance(scenario.get("behavior"), dict):
        scenario["behavior"]["task"] = convert_task(scenario["behavior"]["task"], name=result.get("name", "mission"))
    checkpoint = result.get("plugins", {}).get("mission", {}).get("config", {}).get("checkpoint", {})
    for boundary in [checkpoint, *checkpoint.get("additional", [])]:
        if "before_action" in boundary:
            name = boundary.pop("before_action")
            task = scenario.get("behavior", {}).get("task", {})
            matches = [
                key
                for key, node in task.items()
                if isinstance(node, dict)
                and node.get("kind") == "action"
                and node.get("action", {}).get("name") == name
            ]
            if len(matches) != 1:
                raise ValueError(f"checkpoint Action {name!r} does not identify one migrated node")
            boundary["before_node"] = matches[0]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("destination", type=Path)
    arguments = parser.parse_args()
    from fastsim_plugin_mission.blueprint.codec import _StrictLoader

    source = arguments.source.read_text(encoding="utf-8")
    if len(source.encode("utf-8")) > 8 * 1_048_576:
        raise ValueError("source exceeds eight MiB")
    converted = convert_document(yaml.load(source, Loader=_StrictLoader))
    with arguments.destination.open("x") as stream:
        yaml.safe_dump(converted, stream, sort_keys=False, allow_unicode=True)


if __name__ == "__main__":
    main()
