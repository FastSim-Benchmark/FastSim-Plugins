"""Replay native 1e physics facts through the online ActionGraphTracker."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import yaml

from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.evaluation.action_graph import ActionGraphTracker, render_action_report
from fastsim_plugin_mission.evaluation.legacy_blueprint import expand_actors
from fastsim_plugin_mission.evaluation.models import (
    AttachmentFact,
    EvaluationSnapshot,
    EvidenceStamp,
    JointFact,
    PoseFact,
)
from fastsim_plugin_mission.evaluation.snapshot_log import decode_catalog, decode_snapshot


def _entity_id(path):
    return path.strip("/").replace("/", ".")


def evaluate_action_recording(folder: Path, yaml_path: Path, output: Path):
    folder, yaml_path, output = Path(folder), Path(yaml_path), Path(output)
    authored = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    scene = authored["scenario"]["scene"]
    blueprint = compile_blueprint(expand_actors(authored["scenario"]["behavior"]["task"]))
    raw_catalog = json.loads((folder / "scene_catalog.json").read_text(encoding="utf-8"))
    catalog = SimpleNamespace(
        links=tuple(SimpleNamespace(**link) for link in raw_catalog["links"]),
        articulations=tuple(
            SimpleNamespace(
                entity_id=art["entity_id"], joints=tuple(SimpleNamespace(**joint) for joint in art["joints"])
            )
            for art in raw_catalog["articulations"]
        ),
    )
    settings = authored.get("plugins", {}).get("mission_evaluation", {}).get("config", {}).get("action_evaluation", {})
    settings = {key: value for key, value in settings.items() if key != "poll_s"}
    tracker = ActionGraphTracker(blueprint, scene, catalog, **settings)
    entity_ids = tuple(entity["entity_id"] for entity in raw_catalog["entities"])
    link_owners = tuple((link["link_id"], link["entity_id"]) for link in raw_catalog["links"])
    owners = dict(link_owners)
    joints = {
        (art["entity_id"], joint["authored_name"]): joint
        for art in raw_catalog["articulations"]
        for joint in art["joints"]
    }
    links = {(link["entity_id"], link["authored_name"]): link["link_id"] for link in raw_catalog["links"]}
    public = {
        state["sim_tick"]: state
        for state in (json.loads(line) for line in (folder / "native_states.jsonl").open(encoding="utf-8"))
    }
    previous_tick = -1
    attachment_revision = 0
    attachment_key = None
    with (folder / "physics_steps.jsonl").open(encoding="utf-8") as stream:
        for line in stream:
            raw = json.loads(line)
            tick = raw["step"]
            if tick <= previous_tick:
                raise ValueError("physics step regression inside recording")
            previous_tick = tick
            key = json.dumps(raw["attachments"], sort_keys=True)
            if key != attachment_key:
                attachment_revision += 1
                attachment_key = key
            poses = tuple(
                PoseFact(
                    _entity_id(item["path"]),
                    None,
                    "frame.world",
                    tuple(item["state"]["pose"]["position"]),
                    tuple(item["state"]["pose"]["orientation_xyzw"]),
                    tuple(item["state"]["linear_velocity_m_s"]),
                )
                for item in raw["entities"]
                if _entity_id(item["path"]) in entity_ids
            )
            published = public.get(tick)
            if published is not None:
                poses += tuple(
                    PoseFact(
                        owners[item["link_id"]],
                        item["link_id"],
                        item["pose"]["frame_id"],
                        tuple(item["pose"]["xyz_m"]),
                        tuple(item["pose"]["quat_xyzw"]),
                        tuple(item["twist"]["linear_m_s"]),
                    )
                    for item in published["link_states"]
                    if item["link_id"] in owners
                )
            observations = tuple(
                JointFact(
                    _entity_id(art["path"]),
                    joints[(_entity_id(art["path"]), name)]["joint_id"],
                    value,
                    joints[(_entity_id(art["path"]), name)]["position_unit"],
                )
                for art in raw["articulations"]
                for name, value in zip(art["joint_names"], art["positions"], strict=True)
                if (_entity_id(art["path"]), name) in joints
            )
            attachments = tuple(
                AttachmentFact(
                    _entity_id(item["parent"]),
                    _entity_id(item["child"]),
                    links.get((_entity_id(item["parent"]), item["parent_link"])),
                    links.get((_entity_id(item["child"]), item["child_link"])),
                )
                for item in raw["attachments"]
            )
            snapshot = EvaluationSnapshot(
                EvidenceStamp(
                    "native-trace:" + folder.name,
                    1,
                    tick,
                    tick * raw["dt"],
                    tick,
                    tick,
                    1,
                    raw_catalog["content_sha256"],
                    attachment_revision,
                    raw["captured_monotonic_ns"],
                ),
                entity_ids,
                link_owners,
                poses,
                observations,
                attachments,
            )
            tracker.update(snapshot)
    terminal_path = folder / "result.json"
    terminal = json.loads(terminal_path.read_text(encoding="utf-8")) if terminal_path.is_file() else {}
    complete = terminal.get("status") == "mission.completed"
    failure = (
        None
        if complete
        else {
            "code": "RECORDED_RUN_INCOMPLETE",
            "message": "recorded terminal status is not mission.completed",
            "source": "native_recording",
        }
    )
    report = tracker.finish(failure=failure)
    report.update(
        {
            "mode": "offline_native_physics",
            "source": str(folder),
            "source_sha256": hashlib.sha256((folder / "physics_steps.jsonl").read_bytes()).hexdigest(),
            "config": str(yaml_path),
        }
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    output.with_name(output.stem + "-report.md").write_text(render_action_report(report), encoding="utf-8")
    return report


def evaluate_action_snapshot_log(folder: Path, yaml_path: Path, output: Path):
    """Recompute scores from the exact public snapshots captured online."""
    folder, yaml_path, output = Path(folder), Path(yaml_path), Path(output)
    authored = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    scene = authored["scenario"]["scene"]
    blueprint = compile_blueprint(expand_actors(authored["scenario"]["behavior"]["task"]))
    catalog = decode_catalog((folder / "action-scene-catalog.json").read_text(encoding="utf-8"))
    settings = authored.get("plugins", {}).get("mission_evaluation", {}).get("config", {}).get("action_evaluation", {})
    settings = {key: value for key, value in settings.items() if key != "poll_s"}
    tracker = ActionGraphTracker(blueprint, scene, catalog, **settings)
    source = folder / "action-state-snapshots.jsonl"
    with source.open(encoding="utf-8") as stream:
        for line in stream:
            tracker.update(decode_snapshot(line))
    online_report_path = folder / "action-evaluation.json"
    online_report = json.loads(online_report_path.read_text(encoding="utf-8")) if online_report_path.is_file() else {}
    report = tracker.finish(failure=online_report.get("failure"))
    report.update(
        {
            "mode": "offline_public_snapshots",
            "source": str(source),
            "source_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
            "config": str(yaml_path),
        }
    )
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    output.with_name(output.stem + "-report.md").write_text(render_action_report(report), encoding="utf-8")
    return report


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("--format", choices=("native", "snapshots"), default="native")
    parser.add_argument("--yaml", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    evaluator = evaluate_action_snapshot_log if args.format == "snapshots" else evaluate_action_recording
    report = evaluator(args.folder, args.yaml, args.output)
    print(
        json.dumps({key: report[key] for key in ("run_id", "coverage", "total_score", "failure")}, ensure_ascii=False)
    )


if __name__ == "__main__":
    main()
