"""Read-only online Mission Action evaluator over public SceneQuery facts."""

from __future__ import annotations

import asyncio
import json
from contextlib import suppress
from pathlib import Path

from fastsim.plugins import PluginServiceRevokedError

from .evaluation.action_graph import ActionGraphTracker, render_action_report
from .evaluation.models import EvaluationReadError
from .evaluation.snapshot_log import encode_catalog, encode_snapshot
from .evaluation_wait import SceneQueryEvaluationPort


class ActionEvaluationPort(SceneQueryEvaluationPort):
    def __init__(self, blueprint, scene, scene_query, *, program, document, publish, run_id):
        super().__init__(program, scene_query, expected_run_id=run_id)
        config = dict(document)
        poll_s = config.pop("poll_s", 0.02)
        if type(poll_s) not in (float, int) or not 0.005 <= poll_s <= 1.0:
            raise ValueError("action_evaluation.poll_s must be 0.005..1 second")
        self.poll_s = poll_s
        self.tracker = ActionGraphTracker(blueprint, scene, scene_query.catalog(), **config)
        self.tracker.run_id = run_id
        self.publish = publish
        self.directory: Path | None = None
        self.worker = None
        self.failure = None
        self.external_failure = None
        self.closed = False
        self.assist = None
        self.terminal = asyncio.Event()
        self.lock = asyncio.Lock()
        self.snapshot_file = None
        self.last_logged_tick = -1
        self.catalog_json = encode_catalog(scene_query.catalog())
        self.live_path = None

    async def sample(self):
        async with self.lock:
            snapshot = await self.source.snapshot()
            if self.snapshot_file is not None and snapshot.evidence.sim_tick != self.last_logged_tick:
                self.snapshot_file.write(encode_snapshot(snapshot) + "\n")
                self.last_logged_tick = snapshot.evidence.sim_tick
            events = self.tracker.update(snapshot)
            if events and self.live_path is not None:
                self._write_live(snapshot.evidence.sim_time_s)
            for event in events:
                with suppress(PluginServiceRevokedError):
                    self.publish("mission.action_evaluation." + str(event["event"]), event)
            if self.assist is not None:
                await self.assist.observe(snapshot)
            eligible = [
                state for state in self.tracker.states.values() if not self.tracker.is_auxiliary_node(state.node_id)
            ]
            if eligible and all(state.status == "completed" for state in eligible):
                self.terminal.set()
            return snapshot

    async def start(self):
        if self.closed or self.worker is not None:
            raise RuntimeError("action observer starts once")
        if self.directory is not None:
            self.directory.mkdir(parents=True, exist_ok=True)
            (self.directory / "action-scene-catalog.json").write_text(self.catalog_json, encoding="utf-8")
            self.snapshot_file = (self.directory / "action-state-snapshots.jsonl").open("w", encoding="utf-8")
            self.live_path = self.directory / "action-evaluation-live.json"
            self._write_live(0.0)
        async with asyncio.timeout(30):
            while True:
                try:
                    await self.sample()
                    break
                except EvaluationReadError as exc:
                    if exc.error.code not in {"EVIDENCE_STALE", "STATE_UNAVAILABLE"}:
                        raise
                    await asyncio.sleep(0.1)
        self.worker = asyncio.create_task(self._observe(), name="mission-action-observer")

    def _write_live(self, time_s: float):
        if self.live_path is None:
            return
        states = self.tracker.states
        completed = {key: state.score for key, state in states.items() if state.status == "completed"}
        content = {
            "run_id": self.tracker.run_id,
            "sim_time_s": time_s,
            "active": [key for key, state in states.items() if state.status == "active"],
            "completed": completed,
            "observed_average": sum(completed.values()) / len(completed) if completed else None,
            "eligible": sum(not self.tracker.is_auxiliary_node(key) for key in states),
        }
        temporary = self.live_path.with_suffix(".tmp")
        temporary.write_text(json.dumps(content, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temporary.replace(self.live_path)

    def annotate_run_failure(self, code: str, message: str):
        failure = {"code": code, "message": message, "source": "run_lifecycle"}
        self.external_failure = failure
        if not self.closed or self.directory is None:
            return
        path = self.directory / "action-evaluation.json"
        if not path.is_file():
            return
        report = json.loads(path.read_text(encoding="utf-8"))
        report["failure"] = failure
        report["complete"] = False
        report["total_score"] = None
        path.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        (self.directory / "action-evaluation-report.md").write_text(render_action_report(report), encoding="utf-8")

    async def _observe(self):
        try:
            while True:
                await asyncio.sleep(self.poll_s)
                try:
                    await self.sample()
                except EvaluationReadError as exc:
                    if exc.error.code in {"EVIDENCE_STALE", "STATE_UNAVAILABLE"}:
                        continue
                    raise
        except asyncio.CancelledError:
            raise
        except PluginServiceRevokedError:
            return
        except Exception as exc:
            self.failure = exc
            self.terminal.set()
            with suppress(PluginServiceRevokedError):
                self.publish("mission.action_evaluation.observer_failed", {"error": str(exc)})

    async def close(self):
        if self.closed:
            return
        self.closed = True
        worker, self.worker = self.worker, None
        if worker is not None:
            worker.cancel()
            await asyncio.gather(worker, return_exceptions=True)
        if self.snapshot_file is not None:
            self.snapshot_file.close()
            self.snapshot_file = None
        failure = (
            self.external_failure
            if self.failure is None
            else {
                "code": "EVALUATION_ERROR",
                "message": str(self.failure),
                "source": "mission_action_observer",
            }
        )
        report = self.tracker.finish(failure=failure)
        report["physical_grasp_assist"] = {"enabled": False} if self.assist is None else self.assist.report()
        if self.directory is not None:
            self.directory.mkdir(parents=True, exist_ok=True)
            (self.directory / "action-evaluation.json").write_text(
                json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
            )
            (self.directory / "action-evaluation-report.md").write_text(render_action_report(report), encoding="utf-8")
        summary = {
            "run_id": report["run_id"],
            "complete": report["complete"],
            "total_score": report["total_score"],
            "coverage": report["coverage"],
            "failure": report["failure"],
            "report_path": str(self.directory / "action-evaluation.json") if self.directory is not None else None,
        }
        with suppress(PluginServiceRevokedError):
            self.publish("mission.action_evaluation.report", summary)
