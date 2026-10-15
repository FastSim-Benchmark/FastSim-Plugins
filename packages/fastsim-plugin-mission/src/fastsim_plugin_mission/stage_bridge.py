"""Mission-owned stage observation and Blueprint completion predicates.

Physical actions remain in the existing driver. Stage predicates consume only
SceneQuery snapshots; controller completion never creates a stage completion.
"""

from __future__ import annotations

import asyncio
import json
from contextlib import suppress
from pathlib import Path

from fastsim.plugins import PluginServiceRevokedError

from .blueprint.runtime import BlueprintExecutionError
from .evaluation.engine import evaluate_metric
from .evaluation.models import EvaluationError, EvaluationReadError, MetricResult
from .evaluation.stages import StageTracker, bind_stage_joints, bind_stage_links
from .evaluation.task_scores import TaskScoreTracker, render_score_report
from .evaluation_wait import SceneQueryEvaluationPort


class StageEvaluationPort(SceneQueryEvaluationPort):
    def __init__(self, program, scene_query, *, document, publish, **kwargs):
        catalog = scene_query.catalog()
        program = bind_stage_links(bind_stage_joints(program, catalog.articulations), catalog.links)
        super().__init__(program, scene_query, **kwargs)
        config = dict(document)
        self.required = tuple(config.pop("required_stages", ()))
        self.final_metrics = tuple(config.pop("final_metrics", ()))
        scoring_document = config.pop("task_scoring", None)
        self.tracker = StageTracker(program, config, links=catalog.links)
        self.scorer = None if scoring_document is None else TaskScoreTracker(self.tracker, scoring_document)
        self.score_report_directory: Path | None = None
        self.stage_events: list[dict] = []
        self.score_series: list[dict] = []
        if set(self.required) - self.tracker.state.keys():
            raise ValueError("required_stages contains unknown stage IDs")
        if set(self.final_metrics) - program.metrics.keys():
            raise ValueError("final_metrics contains unknown metric IDs")
        self.stage_metrics = {f"stage_{key}_completed": key for key in self.tracker.state}
        if self.stage_metrics.keys() & program.metrics.keys():
            raise ValueError("stage metric IDs collide with authored metrics")
        self.publish = publish
        self.worker = None
        self.failure = None
        self.execution_result: dict | None = None
        self.closed = False
        self.lock = asyncio.Lock()
        self.assist = None  # Optional scene interaction; scoring remains state-only.

    async def sample(self):
        async with self.lock:
            try:
                snapshot = await self.source.snapshot()
                events = self.tracker.update(snapshot)
            except EvaluationReadError as exc:
                self.publish("mission.stage.evidence_unavailable", self.tracker.unavailable(exc.error.code))
                raise
            for event in events:
                self.publish(f"mission.stage.{event['event']}", event)
            self.stage_events.extend(events)
            if self.scorer is not None and (
                not self.score_series or self.score_series[-1]["tick"] != snapshot.evidence.sim_tick
            ):
                self.score_series.append(
                    {
                        "t": snapshot.evidence.sim_time_s,
                        "tick": snapshot.evidence.sim_tick,
                        "state_observations": dict(self.tracker.observations.details),
                    }
                )
            if self.scorer is not None:
                for event in self.scorer.update(snapshot, events):
                    self.publish("mission.evaluation.task_score", event)
            if self.assist is not None:
                # A scene command can affect only a later publication, not this score.
                await self.assist.observe(snapshot)
            return snapshot

    async def start(self):
        # Establish baselines before dispatching the first physical action.
        if self.closed or self.worker is not None:
            raise RuntimeError("stage observer may start exactly once")
        # Solver initialization can outlive the first published SceneQuery
        # sample. Wait for fresh evidence, never accept a stale baseline.
        async with asyncio.timeout(30):
            while True:
                try:
                    await self.sample()
                    break
                except EvaluationReadError as exc:
                    if exc.error.code not in {"EVIDENCE_STALE", "STATE_UNAVAILABLE"}:
                        raise
                    await asyncio.sleep(0.1)
        self.worker = asyncio.create_task(self._observe(), name="mission-stage-observer")

    async def _observe(self):
        try:
            while True:
                await asyncio.sleep(self.tracker.poll_s)
                try:
                    await self.sample()
                except EvaluationReadError as exc:
                    if exc.error.code in {
                        "RUN_CHANGED",
                        "GENERATION_CHANGED",
                        "EVIDENCE_REGRESSION",
                        "EVIDENCE_CONFLICT",
                    }:
                        raise
        except asyncio.CancelledError:
            raise
        except PluginServiceRevokedError:
            # A controlled Run stop can revoke event.publish before cleanup.
            # close() still writes the last state-derived partial report.
            return
        except Exception as exc:
            # Surface failures through the owning execution, not an orphan task.
            self.failure = exc
            with suppress(PluginServiceRevokedError):
                self.publish("mission.stage.observer_failed", {"error": str(exc)})

    async def evaluate(self, metric_id):
        if self.failure is not None:
            raise BlueprintExecutionError("STAGE_OBSERVER_FAILED", str(self.failure))
        if metric_id not in self.stage_metrics:
            return await super().evaluate(metric_id)
        try:
            snapshot = await self.sample()
        except EvaluationReadError as exc:
            return MetricResult(
                metric_id, None, "boolean", "boolean", None, None, exc.evidence, "unavailable", exc.error
            )
        key = self.stage_metrics[metric_id]
        if self.tracker.state[key] == "skipped":
            return MetricResult(
                metric_id,
                None,
                "boolean",
                "boolean",
                None,
                None,
                snapshot.evidence,
                "unavailable",
                EvaluationError("STAGE_SKIPPED", f"stage {key} was excluded"),
            )
        passed = self.tracker.state[key] == "completed"
        return MetricResult(metric_id, passed, "boolean", "boolean", None, passed, snapshot.evidence, "valid")

    async def verify_terminal(self):
        if self.failure is not None:
            raise BlueprintExecutionError("STAGE_OBSERVER_FAILED", str(self.failure))
        snapshot = await self.sample()
        missing = [key for key in self.required if self.tracker.state[key] != "completed"]
        results = [evaluate_metric(self.program, key, snapshot) for key in self.final_metrics]
        failed = [r.metric_id for r in results if r.validity != "valid" or r.passed is not True]
        self.publish(
            "mission.stage.terminal",
            {
                "passed": not missing and not failed,
                "missing_stages": missing,
                "failed_metrics": failed,
                "metrics": [r.to_document() for r in results],
            },
        )
        if missing or failed:
            raise BlueprintExecutionError(
                "STAGE_TERMINAL_FAILED", f"incomplete stages {missing}; failed final metrics {failed}"
            )

    def set_execution_result(
        self, status: str, code: str | None = None, message: str | None = None,
        *, source: str = "mission_blueprint",
    ) -> None:
        """Receive the actual Blueprint terminal result before observer cleanup."""
        if status not in {"succeeded", "failed", "cancelled"}:
            raise ValueError(f"invalid Blueprint terminal status {status!r}")
        self.execution_result = {"status": status, "code": code, "message": message, "source": source}

    def _outcome(self, stage_report: dict) -> dict:
        missing = [key for key in self.required if stage_report["stages"][key] != "completed"]
        if not self.required:
            missing = [key for key, state in stage_report["stages"].items() if state not in {"completed", "skipped"}]
        result = self.execution_result
        if self.failure is not None:
            return {
                "status": "failed",
                "failure": {
                    "code": "EVALUATION_ERROR",
                    "message": str(self.failure),
                    "source": "mission_stage_observer",
                },
            }
        if result is not None and result["status"] == "failed":
            runtime_code = result["code"] or "EXECUTION_FAILED"
            code = (
                "TASK_TIMEOUT" if runtime_code in {"MISSION_TIMEOUT", "NODE_TIMEOUT"}
                else "MODEL_INFERENCE_ERROR" if runtime_code == "MODEL_INFERENCE_ERROR"
                else "CONTROL_ERROR" if runtime_code.startswith("CONTROL_")
                else "EVALUATION_ERROR" if runtime_code.startswith(("EVALUATION_", "STAGE_"))
                else "MISSION_FAILED"
            )
            return {
                "status": "failed",
                "failure": {
                    "code": code,
                    "message": result["message"] or f"Blueprint failed: {runtime_code}",
                    "source": result["source"],
                    "metadata": {"runtime_code": runtime_code, "missing_stages": missing},
                },
            }
        if missing or not stage_report["complete"]:
            return {
                "status": "incomplete",
                "failure": {
                    "code": "STAGES_INCOMPLETE",
                    "message": "required physical stage boundaries were not all observed",
                    "source": "mission_stage_observer",
                    "metadata": {"missing_stages": missing},
                },
            }
        if result is None or result["status"] == "cancelled":
            return {
                "status": "incomplete",
                "failure": {
                    "code": "MISSION_STATUS_UNKNOWN" if result is None else "MISSION_CANCELLED",
                    "message": "Mission success was not confirmed" if result is None else "Mission was cancelled",
                    "source": "mission_blueprint",
                },
            }
        return {"status": "success"}

    async def close(self):
        if self.closed:
            return
        self.closed = True
        worker, self.worker = self.worker, None
        if worker is not None:
            worker.cancel()
            await asyncio.gather(worker, return_exceptions=True)

        stage_report = self.tracker.report()
        outcome = self._outcome(stage_report)
        partial = outcome["status"] != "success"
        assist_report = {"enabled": False} if self.assist is None else self.assist.report()
        score_events = ()
        score_report = None
        if self.scorer is not None:
            if outcome["status"] == "success":
                score_events = tuple(self.scorer.finish())
            score_report = self.scorer.report()
            score_report["observed_total_score"] = self.scorer.current_average
            score_report["official"] = outcome["status"] == "success" and score_report["total_score"] is not None
            if not score_report["official"]:
                score_report["total_score"] = None
            if self.score_report_directory is not None:
                self.score_report_directory.mkdir(parents=True, exist_ok=True)
                report_md = render_score_report(
                    score_report,
                    source="online Mission run",
                    config="stage_recognition.task_scoring",
                    mission_status=("全部状态点完成" if not partial else "提前停止; 评测未成功完成"),
                    outcome=outcome,
                )
                if self.assist is not None:
                    report_md += (
                        "\n\n## 仿真抓取辅助\n\n"
                        "本次启用了实时状态触发的杯子物理附着/释放辅助。"
                        "这是仿真交互机制, 不是模型输出或评测判据;"
                        "具体触发状态和命令见评分 JSON 的 physical_grasp_assist 字段。\n"
                    )
                (self.score_report_directory / "evaluation-score-report.md").write_text(
                    report_md, encoding="utf-8",
                )
                (self.score_report_directory / "evaluation-score-report.json").write_text(
                    json.dumps(
                        {
                            "mode": "online_scene_query",
                            "run_id": self._expected_run_id or (
                                None if self.tracker.previous is None else self.tracker.previous.run_id
                            ),
                            "partial": partial,
                            "outcome": outcome,
                            "physical_grasp_assist": assist_report,
                            "runs": [
                                {
                                    "mission_status": "partial_stopped" if partial else "observer_closed",
                                    "outcome": outcome,
                                    "full_chain": dict(self.tracker.state),
                                    "events": self.stage_events,
                                    "series": self.score_series,
                                    "task_scores": score_report,
                                }
                            ],
                        },
                        ensure_ascii=False,
                        indent=2,
                    ),
                    encoding="utf-8",
                )

        # Controlled stop may revoke event.publish before plugin cleanup. The
        # on-disk partial report above is authoritative; terminal events are
        # best-effort notifications and cannot prevent it from being written.
        terminal_events = []
        if self.assist is not None:
            terminal_events.append(("mission.physical_grasp_assist.report", assist_report))
        terminal_events.extend(("mission.evaluation.task_score", event) for event in score_events)
        if score_report is not None:
            terminal_events.append(("mission.evaluation.score_report", {**score_report, "outcome": outcome}))
        terminal_events.append(("mission.evaluation.outcome", outcome))
        terminal_events.append(("mission.stage.report", stage_report))
        for topic, payload in terminal_events:
            with suppress(PluginServiceRevokedError):
                self.publish(topic, payload)

    async def report(self):
        await self.verify_terminal()
        return await super().report()

    def after_restore(self, generation):
        raise BlueprintExecutionError(
            "STAGE_RESTORE_UNSUPPORTED", "stage history requires an explicit new attempt after restore"
        )
