"""Real v2 dispatcher/evaluator/control/history fixture with fixed atomic facts.

No robot, physical driver, or simulation service is created. A pending evaluator
subscribes to an event that never receives a new fact; OR must cancel and drain it.
"""

from __future__ import annotations

import asyncio
import json
import sys
from contextlib import suppress
from pathlib import Path

import yaml

from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity, MissionControlServer
from fastsim_plugin_mission.blueprint.editor_server import EditorServer
from fastsim_plugin_mission.blueprint.model import thaw_value
from fastsim_plugin_mission.blueprint.runtime import BlueprintRuntime
from fastsim_plugin_mission.evaluation import EvaluationProgram, EvaluationSnapshot, EvidenceStamp, PoseFact
from fastsim_plugin_mission.evaluation.service import EvaluationService


class NoLeaves:
    def resources(self, node, config):
        raise AssertionError("pure evaluation has no physical leaves")

    async def execute(self, node, config, invocation_id):
        raise AssertionError("pure evaluation has no physical leaves")


class Facts:
    async def snapshot(self):
        return EvaluationSnapshot(
            EvidenceStamp("unified-run", 1, 10, 0.1, 10, 1, 1, "a" * 64, 1, 100),
            ("cup",),
            (),
            (PoseFact("cup", None, "world", (0.3, 0.4, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),),
            (),
            (),
        )


class Evaluator(EvaluationService):
    async def next_evidence(self, after, timeout_s, *, on_ready=None):
        if on_ready is not None:
            on_ready()
        async with asyncio.timeout(timeout_s):
            await asyncio.Event().wait()


async def main() -> None:
    root = Path(sys.argv[1])
    workspace, runs = root / "workspace", root / "runs"
    workspace.mkdir()
    runs.mkdir()
    metric = {"kind": "position_error", "entity_id": "cup", "target": [0.0, 0.0, 0.0]}
    evaluation = EvaluationProgram.from_document(
        {
            "schema": "mission-evaluation/2",
            "metrics": {
                "near": {**metric, "tolerance": 0.1},
                "acceptable": {**metric, "tolerance": 1.0},
            },
        }
    )
    definition = {
        "schema": "mission-blueprint/2",
        "name": "unified-runtime",
        "entry": "start",
        "nodes": {
            "start": {"kind": "success"},
            "pending": {"kind": "evaluation", "metric_id": "near", "mode": "await", "timeout_s": 20},
            "winner": {"kind": "evaluation", "metric_id": "acceptable", "mode": "check", "ready_after": ["pending"]},
            "join": {
                "kind": "join",
                "mode": "or",
                "fork": {"node": "start", "port": "success"},
                "inputs": ["pending", "winner"],
            },
            "done": {"kind": "success"},
        },
        "edges": [
            {"id": "start_pending", "from": {"node": "start", "port": "success"}, "to": {"node": "pending"}},
            {"id": "start_winner", "from": {"node": "start", "port": "success"}, "to": {"node": "winner"}},
            {
                "id": "pending_join",
                "from": {"node": "pending", "port": "success"},
                "to": {"node": "join", "input": "pending"},
            },
            {
                "id": "winner_join",
                "from": {"node": "winner", "port": "success"},
                "to": {"node": "join", "input": "winner"},
            },
            {"id": "join_done", "from": {"node": "join", "port": "success"}, "to": {"node": "done"}},
        ],
    }
    graph = compile_blueprint(
        definition,
        metric_descriptors={
            metric_id: {"value_type": "number", "has_score": False, "has_pass": True}
            for metric_id in evaluation.metrics
        },
    )
    (workspace / "v2.yaml").write_text(
        yaml.safe_dump(
            {
                "evaluation": evaluation.to_document(),
                "behavior": {"task": definition},
            },
            sort_keys=False,
        ),
        encoding="utf-8",
    )

    def runtime(execution):
        return BlueprintRuntime(
            graph,
            NoLeaves(),
            ControlIdentity("unified-run", "mission", "a" * 64, graph.digest, execution),
            evaluation=Evaluator(evaluation, Facts()),
        )

    historical = runtime("unified-history")
    assert (await historical.run()).status == "succeeded"
    artifact = historical.export_execution()
    artifact.update(
        blueprint_definition=thaw_value(graph.document),
        evaluation_definition=evaluation.to_document(),
        authored_inputs={},
        mission_outcome="succeeded",
        terminal_error=None,
    )
    (root / "execution.json").write_text(
        json.dumps(artifact, ensure_ascii=False, allow_nan=False, separators=(",", ":")), encoding="utf-8"
    )
    live = runtime("unified-live")
    await live.command("pause-before-first", live.revision, "pause_dispatch", {})
    control = MissionControlServer(live, runs / "unified-live" / "control.sock")
    bridge = EditorServer(workspace, runs, assets=Path(__file__).resolve().parents[2] / "dist")
    task = None
    try:
        await control.start()
        task = asyncio.create_task(live.run())
        url = await bridge.start()
        print(
            json.dumps(
                {
                    "url": url,
                    "control": {"identity": live.identity.to_dict(), "socket_path": "unified-live/control.sock"},
                }
            ),
            flush=True,
        )
        await asyncio.Event().wait()
    finally:
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        await control.close()
        await bridge.close()


if __name__ == "__main__":
    with suppress(KeyboardInterrupt):
        asyncio.run(main())
