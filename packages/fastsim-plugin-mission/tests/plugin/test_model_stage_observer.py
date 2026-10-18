"""A read-only Mission observer stays alive while another plugin controls the robot."""

from __future__ import annotations

import asyncio
import json
from pathlib import Path
from types import SimpleNamespace

import yaml
from fastsim.api.scenario import ScenarioSection
from fastsim.plan import freeze
from fastsim.plugins import PluginRuntimeContext, PluginServiceRevokedError, PluginServices

from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.models import (
    AttachmentFact,
    EvaluationSnapshot,
    EvidenceStamp,
    JointFact,
    PoseFact,
)
from fastsim_plugin_mission.factory import evaluation_plugin_factory
from fastsim_plugin_mission.plugin import MissionExecutionState
from fastsim_plugin_mission.stage_bridge import StageEvaluationPort

from .test_blueprint_plugin import _EvaluationScene
from .test_evaluation_entry import _evaluation_binding
from .test_fastsim_contract import _Events, _Lifecycle, _Scenario

ROOT = Path(__file__).parents[2]


def _frame(tick: int, *, mug=(2.0, 0.0, 0.0), button=0.0, attached=False):
    return EvaluationSnapshot(
        EvidenceStamp("run-mission", 1, tick, tick * 0.02, tick + 1, 1, 1, "a" * 64, 1, tick),
        ("objects.mug", "robots.g2", "articulations.coffee_machine"),
        (),
        (
            PoseFact("objects.mug", None, "frame.world", mug, (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("articulations.coffee_machine", None, "frame.world", (0, 0, 0), (0, 0, 0, 1), (0, 0, 0)),
        ),
        (JointFact("articulations.coffee_machine", "button", button, "m"),),
        (AttachmentFact("robots.g2", "objects.mug"),) if attached else (),
    )


class _StageScene(_EvaluationScene):
    def catalog(self, query=None):
        return SimpleNamespace(
            articulations=(
                SimpleNamespace(
                    entity_id="articulations.coffee_machine",
                    joints=(
                        SimpleNamespace(
                            authored_name="CoffeeMachine003_Button03_PrismaticJoint",
                            joint_id="button",
                        ),
                    ),
                ),
            ),
            links=(),
        )


class _Frames:
    def __init__(self, first):
        self.current = first

    async def snapshot(self):
        return self.current


def test_model_stage_observer_waits_then_writes_scores(tmp_path):
    rules = yaml.safe_load((ROOT / "examples/stages/1e-progress.yaml").read_text())
    graph = yaml.safe_load((ROOT / "examples/stages/1e-model-observer.yaml").read_text())["scenario"]["behavior"][
        "task"
    ]

    async def run():
        binding = _evaluation_binding(
            {
                "blueprint": {"artifact_directory": str(tmp_path), "control_enabled": False},
                "stage_recognition": rules["stage_recognition"],
            }
        )
        scenario = _Scenario("run-mission", "a" * 64)
        scenario._values[ScenarioSection.SCENE] = freeze({})
        scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": graph})
        scenario._values[ScenarioSection.EVALUATION] = freeze(rules["evaluation"])
        events, lifecycle = _Events(), _Lifecycle()
        scene = _StageScene()
        services = PluginServices(
            {
                "scenario.read": scenario,
                "scene.query": scene,
                "event.publish": events,
                "run.lifecycle": lifecycle,
            }
        )
        context = PluginRuntimeContext("run-mission", "a" * 64, binding, services)
        plugin = evaluation_plugin_factory().create(binding)
        frames = _Frames(_frame(0))
        try:
            await plugin.prepare(context)
            assert plugin._task.units == ()
            assert isinstance(plugin._evaluation, StageEvaluationPort)
            port = plugin._evaluation
            port.source = frames

            async def next_evidence(after, timeout_s, *, on_ready=None):
                if on_ready is not None:
                    on_ready()
                async with asyncio.timeout(timeout_s):
                    while frames.current.evidence.sim_tick <= after.sim_tick:
                        await asyncio.sleep(0.001)

            port.next_evidence = next_evidence
            await plugin.start()
            await asyncio.sleep(0.04)
            assert not plugin._worker.done()
            assert lifecycle.requests == []

            sequence = [
                _frame(1, mug=(2.0, 0.0, 0.03), attached=True),
                _frame(2, mug=(0.7, -0.3, 0.0), attached=True),
                _frame(3, mug=(0.227991, -0.245471, 0.023151), attached=True),
                _frame(4, mug=(0.227991, -0.245471, 0.023151)),
                _frame(5, mug=(0.227991, -0.245471, 0.023151), button=0.0003),
                _frame(6, mug=(0.227991, -0.245471, 0.023151), button=0.001),
            ]
            for frame in sequence:
                frames.current = frame
                await port.sample()
                await asyncio.sleep(0.04)
                assert not plugin._worker.done(), "observer ended before button rebound"

            for tick in (7, 8, 9):
                frames.current = _frame(tick, mug=(0.227991, -0.245471, 0.023151), button=0.0009)
                await port.sample()
                await asyncio.sleep(0.04)
                if plugin._worker.done():
                    break
            await asyncio.wait_for(plugin._worker, 2)
            assert plugin.execution_state is MissionExecutionState.SUCCEEDED
            assert len(lifecycle.requests) == 1
            assert lifecycle.requests[0].outcome.value == "succeeded"
            report = json.loads((plugin._blueprint_directory / "evaluation-score-report.json").read_text())
            assert report["mode"] == "online_scene_query"
            assert report["runs"][0]["task_scores"]["scores"] == {
                "pick": 100,
                "navigation": 100,
                "placement": 100,
                "button": 100,
            }
            assert (plugin._blueprint_directory / "evaluation-score-report.md").is_file()
            assert any(topic == "mission.stage.completed" for topic, _ in events.events)
        finally:
            await plugin.close()

    asyncio.run(run())


def test_controlled_stop_persists_partial_score_before_event_grant_revocation(tmp_path):
    rules = yaml.safe_load((ROOT / "examples/stages/1e-progress.yaml").read_text())
    revoked = False
    events = []

    def publish(topic, payload):
        if revoked:
            raise PluginServiceRevokedError(
                service_id="fastsim.event.publish@1",
                instance="evaluation",
                reason="grant revoked",
            )
        events.append((topic, payload))

    async def run():
        nonlocal revoked
        program = EvaluationProgram.from_document(rules["evaluation"])
        port = StageEvaluationPort(
            program, _StageScene(), document=rules["stage_recognition"],
            publish=publish, expected_run_id="run-mission",
        )
        frames = _Frames(_frame(0))
        port.source = frames
        port.score_report_directory = tmp_path
        await port.sample()
        frames.current = _frame(1, mug=(2.0, 0.0, 0.005))
        await port.sample()
        revoked = True
        await port.close()  # Terminal event publication is already revoked.
        data = json.loads((tmp_path / "evaluation-score-report.json").read_text())
        markdown = (tmp_path / "evaluation-score-report.md").read_text()
        assert data["partial"] is True
        assert data["runs"][0]["full_chain"]["pick_mug"] != "completed"
        assert data["runs"][0]["mission_status"] == "partial_stopped"
        assert "提前停止" in markdown
        assert data["physical_grasp_assist"] == {"enabled": False}
        assert events

    asyncio.run(run())
