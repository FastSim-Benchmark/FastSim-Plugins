# ruff: noqa: RUF001  # The asserted report text uses Chinese punctuation.
import asyncio
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError, BlueprintRuntime
from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact
from fastsim_plugin_mission.stage_bridge import StageEvaluationPort


class Source:
    def __init__(self):
        self.tick = 0
        self.x = 2.0

    async def snapshot(self):
        return EvaluationSnapshot(
            EvidenceStamp("run", 1, self.tick, self.tick * 0.02, self.tick + 1, 1, 1, "a" * 64, 1, self.tick),
            ("cup",),
            (),
            (PoseFact("cup", None, "world", (self.x, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.0)),),
            (),
            (),
        )


def port():
    program = EvaluationProgram.from_document(
        {
            "schema": "mission-evaluation/2",
            "metrics": {
                "at_goal": {"kind": "position_error", "entity_id": "cup", "target": [0, 0, 0], "tolerance": 0.1}
            },
        }
    )
    scene = SimpleNamespace(catalog=lambda: SimpleNamespace(articulations=(), links=()))
    events = []
    p = StageEvaluationPort(
        program,
        scene,
        document={
            "stages": {"place": {"finish": ["at_goal"], "hold_s": 0}},
            "required_stages": ["place"],
            "final_metrics": ["at_goal"],
        },
        publish=lambda topic, data: events.append((topic, data)),
    )
    source = Source()
    p.source = source
    return p, source, events


def test_read_only_graph_waits_for_physical_stage_completion():
    async def run():
        p, s, events = port()
        await p.start()

        async def next_evidence(after, timeout_s, *, on_ready=None):
            if on_ready:
                on_ready()
            async with asyncio.timeout(timeout_s):
                while s.tick <= after.sim_tick:
                    await asyncio.sleep(0.001)

        p.next_evidence = next_evidence
        doc = {
            "schema": "mission-blueprint/3",
            "name": "read-only-bridge",
            "entry": "begin",
            "begin": {"kind": "success", "next": {"success": ["confirm"]}},
            "confirm": {
                "kind": "evaluation",
                "metric_id": "stage_place_completed",
                "mode": "await",
                "timeout_s": 1,
                "next": {"success": ["done"]},
            },
            "done": {"kind": "success"},
        }
        c = compile_blueprint(
            doc,
            metric_descriptors={
                "stage_place_completed": {"value_type": "boolean", "has_pass": True, "has_score": False}
            },
        )

        class Driver:
            def resources(self, node, config):
                return ()

            async def execute(self, node, config, invocation):
                raise AssertionError("read-only observer must not issue a physical action")

        runtime = BlueprintRuntime(
            c,
            Driver(),
            ControlIdentity("run", "mission-evaluation", "b" * 64, c.digest, "test"),
            evaluation=p,
        )
        task = asyncio.create_task(runtime.run())
        await asyncio.sleep(0.03)
        assert not task.done()
        s.tick = 1
        await asyncio.sleep(0.03)
        assert not task.done()
        s.tick = 2
        s.x = 0.0
        outcome = await asyncio.wait_for(task, 1)
        assert outcome.status == "succeeded"
        assert any(topic == "mission.stage.completed" for topic, _ in events)
        await p.close()
        assert p.worker is None

    asyncio.run(run())


def test_terminal_rechecks_physical_state_after_historical_completion():
    async def run():
        p, s, _ = port()
        await p.sample()
        s.tick = 1
        s.x = 0
        await p.sample()
        assert p.tracker.state["place"] == "completed"
        s.tick = 2
        s.x = 2
        with pytest.raises(BlueprintExecutionError, match="failed final metrics"):
            await p.report()

    asyncio.run(run())


def test_missing_physical_stage_blocks_terminal_success():
    async def run():
        p, _, _ = port()
        with pytest.raises(BlueprintExecutionError, match="incomplete stages"):
            await p.report()

    asyncio.run(run())


def test_restore_cannot_reuse_stage_history():
    p, _, _ = port()
    with pytest.raises(BlueprintExecutionError):
        p.after_restore(2)


def test_start_waits_for_fresh_evidence_and_close_is_idempotent():
    from fastsim_plugin_mission.evaluation.models import EvaluationError, EvaluationReadError

    async def run():
        p, s, events = port()
        original = s.snapshot
        calls = 0

        async def snapshot():
            nonlocal calls
            calls += 1
            if calls == 1:
                raise EvaluationReadError(EvaluationError("EVIDENCE_STALE", "initialization"))
            return await original()

        s.snapshot = snapshot
        await p.start()
        assert calls >= 2
        await p.close()
        await p.close()
        assert sum(t == "mission.stage.report" for t, _ in events) == 1

    asyncio.run(run())


def test_scored_stage_port_publishes_results_and_writes_report(tmp_path):
    import json
    from pathlib import Path

    import yaml
    from test_task_scores import sample

    async def run():
        cfg = yaml.safe_load((Path(__file__).parents[2] / "examples/stages/1e-progress.yaml").read_text())
        program = EvaluationProgram.from_document(cfg["evaluation"])
        scene = SimpleNamespace(
            catalog=lambda: SimpleNamespace(
                articulations=(
                    SimpleNamespace(
                        entity_id="articulations.coffee_machine",
                        joints=(
                            SimpleNamespace(
                                authored_name="CoffeeMachine003_Button03_PrismaticJoint", joint_id="button"
                            ),
                        ),
                    ),
                ),
                links=(),
            )
        )
        events = []
        p = StageEvaluationPort(
            program, scene, document=cfg["stage_recognition"], publish=lambda topic, data: events.append((topic, data))
        )
        p.score_report_directory = tmp_path
        targets = [(2, 0, 0), (2, 0, 0.03), (0.7, -0.3, 0), (0.227991, -0.245471, 0.023151)]
        frames = [
            sample(0, xyz=targets[0]),
            sample(1, xyz=targets[1]),
            sample(2, xyz=targets[2]),
            sample(3, xyz=targets[3], attached=True),
            sample(4, xyz=targets[3]),
            sample(5, xyz=targets[3], button=0.0003),
            sample(6, xyz=targets[3], button=0.001),
            sample(7, xyz=targets[3], button=0.0009),
        ]

        class SequenceSource:
            async def snapshot(self):
                return frames.pop(0)

        p.source = SequenceSource()
        for _ in range(8):
            await p.sample()
        p.set_execution_result("succeeded")
        await p.close()
        assert any(topic == "mission.evaluation.task_score" for topic, _ in events)
        final = next(data for topic, data in events if topic == "mission.evaluation.score_report")
        assert final["scores"] == {"pick": 100, "navigation": 100, "placement": 100, "button": 100}
        assert final["total_score"] == 100
        assert "总分：100.0 / 100" in (tmp_path / "evaluation-score-report.md").read_text()
        replay = json.loads((tmp_path / "evaluation-score-report.json").read_text())
        assert replay["mode"] == "online_scene_query"
        assert len(replay["runs"][0]["series"]) == 8
        assert replay["runs"][0]["task_scores"]["total_score"] == 100
        assert [e["stage"] for e in replay["runs"][0]["events"] if e["event"] == "completed"] == [
            "pick_mug",
            "carry_to_machine",
            "place_on_tray",
            "approach_button",
            "press_button",
        ]

    asyncio.run(run())


def test_runtime_timeout_is_reported_separately_from_stage_state():
    p, _, _ = port()
    p.set_execution_result("failed", "NODE_TIMEOUT", "wait_pick exceeded its budget")
    outcome = p._outcome(p.tracker.report())
    assert outcome["status"] == "failed"
    assert outcome["failure"]["code"] == "TASK_TIMEOUT"
    assert outcome["failure"]["metadata"]["runtime_code"] == "NODE_TIMEOUT"
    assert outcome["failure"]["metadata"]["missing_stages"] == ["place"]


def test_all_stage_evidence_without_runtime_success_is_incomplete():
    async def run():
        p, s, _ = port()
        await p.sample()
        s.tick = 1
        s.x = 0
        await p.sample()
        assert p.tracker.report()["complete"] is True
        assert p._outcome(p.tracker.report())["status"] == "incomplete"
        p.set_execution_result("succeeded")
        assert p._outcome(p.tracker.report()) == {"status": "success"}

    asyncio.run(run())
