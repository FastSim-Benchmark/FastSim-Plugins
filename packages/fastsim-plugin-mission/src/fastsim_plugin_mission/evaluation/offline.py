"""Replay a continuous native step recording through the saved Mission evaluator.
Native trace evidence uses its own sequence/revision domain, not SceneQuery stamps.
"""

import argparse
import hashlib
import json
from importlib.resources import files
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import yaml

from .config import EvaluationProgram
from .engine import evaluate_metric
from .models import AttachmentFact, EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact
from .stages import StageTracker, bind_stage_joints, bind_stage_links
from .task_scores import TaskScoreTracker, render_score_report

DEFAULT_CONFIG_RESOURCE = "package://fastsim_plugin_mission.evaluation/1e-progress.yaml"


def _read_config(config: Path | str | None) -> tuple[dict[str, Any], str]:
    if config is not None:
        path = Path(config)
        return yaml.safe_load(path.read_text(encoding="utf-8")), str(path)
    text = files("fastsim_plugin_mission.evaluation").joinpath("1e-progress.yaml").read_text(encoding="utf-8")
    return yaml.safe_load(text), DEFAULT_CONFIG_RESOURCE


def evaluate_recording(folder, output, config=None):
    folder = Path(folder)
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    cfg, config_ref = _read_config(config)
    cat = json.loads((folder / "scene_catalog.json").read_text())
    pub = json.loads((folder / "native_states.jsonl").open().readline())
    arts = [
        SimpleNamespace(entity_id=a["entity_id"], joints=[SimpleNamespace(**j) for j in a["joints"]])
        for a in cat["articulations"]
    ]
    program = bind_stage_joints(EvaluationProgram.from_document(cfg["evaluation"]), arts)
    program = bind_stage_links(program, [SimpleNamespace(**link) for link in cat["links"]])
    catalog_links = [SimpleNamespace(**link) for link in cat["links"]]
    tracker = StageTracker(program, cfg["stage_recognition"], links=catalog_links)
    isolated = {}
    scorer = (
        TaskScoreTracker(tracker, cfg["stage_recognition"]["task_scoring"])
        if "task_scoring" in cfg["stage_recognition"]
        else None
    )
    for k, v in cfg["stage_recognition"]["stages"].items():
        v = dict(v)
        v.pop("after", None)
        isolated[k] = StageTracker(
            program, {**cfg["stage_recognition"], "stages": {k: v}}, links=catalog_links
        )
    joints = {(a["entity_id"], j["authored_name"]): j for a in cat["articulations"] for j in a["joints"]}
    links = {(link["entity_id"], link["authored_name"]): link["link_id"] for link in cat["links"]}

    def eid(path):
        return path.strip("/").replace("/", ".")

    owners = tuple((link["link_id"], link["entity_id"]) for link in cat["links"])
    events = []
    ievents = {k: [] for k in isolated}
    series = []
    counts = {m: {"true": 0, "false": 0, "unknown": 0} for m in program.metrics}
    previous = 0
    attachment_revision = 0
    attachment_key = None
    gaps = []
    public = {x["sim_tick"]: x for x in (json.loads(line) for line in (folder / "native_states.jsonl").open())}
    for line in (folder / "physics_steps.jsonl").open():
        raw = json.loads(line)
        tick = raw["step"]
        dt = raw["dt"]
        if tick <= previous:
            raise ValueError("step regression or reset inside recording")
        if previous:
            gaps.append((tick - previous) * dt)
        previous = tick
        key = json.dumps(raw["attachments"], sort_keys=True)
        if key != attachment_key:
            attachment_revision += 1
            attachment_key = key
        entity_ids = {e["entity_id"] for e in cat["entities"]}
        poses = tuple(
            PoseFact(
                eid(x["path"]),
                None,
                "frame.world",
                tuple(x["state"]["pose"]["position"]),
                tuple(x["state"]["pose"]["orientation_xyzw"]),
                tuple(x["state"]["linear_velocity_m_s"]),
            )
            for x in raw["entities"]
            if eid(x["path"]) in entity_ids
        )
        js = tuple(
            JointFact(
                eid(a["path"]), joints[(eid(a["path"]), n)]["joint_id"], q, joints[(eid(a["path"]), n)]["position_unit"]
            )
            for a in raw["articulations"]
            for n, q in zip(a["joint_names"], a["positions"], strict=True)
        )
        at = tuple(
            AttachmentFact(
                eid(a["parent"]),
                eid(a["child"]),
                links.get((eid(a["parent"]), a["parent_link"])),
                links.get((eid(a["child"]), a["child_link"])),
            )
            for a in raw["attachments"]
        )
        stamp = EvidenceStamp(
            "native-trace:" + pub["run_id"],
            1,
            tick,
            tick * dt,
            tick,
            tick,
            1,
            cat["content_sha256"],
            attachment_revision,
            raw["captured_monotonic_ns"],
        )
        if tick in public:
            poses += tuple(
                PoseFact(
                    dict(owners)[x["link_id"]],
                    x["link_id"],
                    x["pose"]["frame_id"],
                    tuple(x["pose"]["xyz_m"]),
                    tuple(x["pose"]["quat_xyzw"]),
                    tuple(x["twist"]["linear_m_s"]),
                )
                for x in public[tick]["link_states"]
            )
        snap = EvaluationSnapshot(stamp, tuple(e["entity_id"] for e in cat["entities"]), owners, poses, js, at)
        new_events = tracker.update(snap)
        events.extend(new_events)
        if scorer is not None:
            scorer.update(snap, new_events)
        for k, t in isolated.items():
            ievents[k].extend(t.update(snap))
        vals = {m: evaluate_metric(program, m, snap).passed for m in program.metrics}
        vals.update(tracker.latest)
        for m in vals:
            counts.setdefault(m, {"true": 0, "false": 0, "unknown": 0})
        for m, v in vals.items():
            counts[m]["unknown" if v is None else ("true" if v else "false")] += 1
        mug = next((x for x in poses if x.entity_id == "objects.mug"), None)
        button = next(
            (
                x.position
                for x in js
                if x.joint_id
                == joints[("articulations.coffee_machine", "CoffeeMachine003_Button03_PrismaticJoint")]["joint_id"]
            ),
            None,
        )
        series.append(
            {
                "t": tick * dt,
                "tick": tick,
                "mug": None if mug is None else list(mug.xyz_m),
                "speed": None if mug is None else sum(x * x for x in mug.linear_m_s) ** 0.5,
                "button_mm": None if button is None else button * 1000,
                "attached": any(a.child_entity_id == "objects.mug" for a in at),
                "hand_y": next(
                    (
                        x.xyz_m[1]
                        for x in poses
                        if x.entity_id == "robots.g2" and x.link_id == links.get(("robots.g2", "right_gripper_center"))
                    ),
                    None,
                ),
                "metrics": vals,
                "state_observations": dict(tracker.observations.details),
            }
        )
    terminal = (
        json.loads((folder / "result.json").read_text())["status"] if (folder / "result.json").exists() else "running"
    )
    try:
        execution = int(folder.name.split("-")[-1])
    except ValueError:
        execution = 0
    if scorer is not None:
        scorer.finish()
    report = {
        "evaluator_source": str(Path(__file__).resolve().parents[3]),
        "config": config_ref,
        "mode": "continuous_native_physics_steps",
        "continuous_rollout": True,
        "recording_complete": terminal == "mission.completed",
        "evidence_domain": (
            "native step sequence; world revision is native step; catalog revision 1; "
            "attachment revision is recorder-local; TCP poses only at matching public capture ticks"
        ),
        "runs": [
            {
                "execution": execution,
                "source": str(folder.resolve()),
                "source_sha256": hashlib.sha256((folder / "physics_steps.jsonl").read_bytes()).hexdigest(),
                "mission_status": terminal,
                "samples": len(series),
                "duration_s": series[-1]["t"] - series[0]["t"],
                "max_gap_s": max(gaps),
                "gaps_over_limit": sum(x > cfg["stage_recognition"]["max_gap_s"] for x in gaps),
                "full_chain": tracker.state,
                "events": events,
                "isolated_states": {k: t.state[k] for k, t in isolated.items()},
                "isolated_events": ievents,
                "metric_counts": counts,
                "series": series,
            }
        ],
    }
    if scorer is not None:
        report["runs"][0]["task_scores"] = scorer.report()
        output.with_name(output.stem + "-report.md").write_text(
            render_score_report(
                scorer.report(), source=str(folder.resolve()), config=config_ref, mission_status=terminal
            ),
            encoding="utf-8",
        )
    output.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(
        json.dumps(
            {k: v for k, v in report["runs"][0].items() if k not in ["series", "events", "isolated_events"]},
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("folder", type=Path)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--config", type=Path)
    a = p.parse_args()
    evaluate_recording(a.folder, a.output, a.config)
