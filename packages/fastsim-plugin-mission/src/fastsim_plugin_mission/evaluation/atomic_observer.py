"""Installed read-only online scoring and RGB capture plugin."""

from __future__ import annotations

import asyncio
import json
import time
from contextlib import suppress
from pathlib import Path

from fastsim_plugin_mission.evaluation.models import EvaluationReadError
from fastsim_plugin_mission.evaluation.snapshot_log import encode_catalog, encode_snapshot
from fastsim_plugin_mission.evaluation_scene import SceneQueryEvaluationSource

from .artifacts import atomic_bytes, plain, write_json
from .atomic import AtomicEvaluator
from .camera_capture import CameraCapture, camera_map
from .completion_policy import physical_completion
from .placement_policy import requires_surface
from .time_budget import evaluation_deadline_s, simulation_terminal_status


class AtomicEvaluationObserver:
    def __init__(self, config):
        self.config = dict(config)
        self.task = None
        self.previous = None
        self.previous_snapshot = None
        self.engine = None
        self.source = None
        self.capture = None
        self.observations = None
        self.stopped = False
        if not isinstance(self.config["output_directory"], str) or not self.config["output_directory"].strip():
            raise ValueError("output_directory must be nonempty")
        self.output = Path(self.config["output_directory"]).resolve()
        self.errors = []
        self.result_events = None
        self.publishing = False
        self.lifecycle = None
        self.lifecycle_document = None
        self.completion_requested = False
        self.complete_run = bool(self.config.get("complete_run_at_deadline", False))
        self.started_wall = time.monotonic()
        self.poll_s = float(self.config.get("poll_s", 0.005))
        if not 0 < self.poll_s <= 0.1:
            raise ValueError("poll_s must be within (0, 0.1]")

    async def prepare(self, context):
        self.output.mkdir(parents=True, exist_ok=True)
        if (self.output / "state-snapshots.jsonl").exists():
            raise ValueError("Refuse to mix a previous evaluation run")
        scene = context.services.require("scene.query")
        catalog = scene.catalog()
        atomic_bytes(self.output / "scene-catalog.json", encode_catalog(catalog).encode())
        self.engine = AtomicEvaluator(dict(self.config["specification"]), catalog)
        self.source = SceneQueryEvaluationSource(scene, expected_run_id=context.run_id)
        from .coffee import BUTTON_ONLY, CoffeeSnapshotSource

        fluid_atoms = [atom for atom in self.config["specification"]["atoms"]
                       if atom.get("kind") == "coffee" and atom.get("coffee_completion_policy") != BUTTON_ONLY]
        if fluid_atoms:
            self.source = CoffeeSnapshotSource(
                self.source, context.services.require("render.state.capture"), fluid_atoms,
                rate_hz=float(self.config.get("capture_hz", 10)),
            )
        if any(requires_surface(a) for a in self.config["specification"]["atoms"]):
            from fastsim.plugins import PluginServiceUnavailableError

            from .place_surface_source import PlaceSurfaceSnapshotSource

            def optional(name):
                try:
                    return context.services.require(name)
                except PluginServiceUnavailableError:
                    return None

            self.source = PlaceSurfaceSnapshotSource(
                self.source, scene, optional("frame.query"), optional("scene.geometry"),
                self.config["specification"]["atoms"], run_id=context.run_id, plan_digest=context.plan_digest,
            )
            await self.source.prepare()
        if self.complete_run:
            self.lifecycle = context.services.require("run.lifecycle")
            identity = self.lifecycle.snapshot
            if identity.run_id != context.run_id or identity.plan_digest != context.plan_digest:
                raise ValueError("Evaluation lifecycle identity disagrees with plugin context")
            self.lifecycle_document = dict(
                schema="mission-evaluation-cli-lifecycle/1",
                run_id=context.run_id,
                plan_digest=context.plan_digest,
                initial_snapshot=plain(identity),
                evaluation_deadline_s=evaluation_deadline_s(self.config["specification"]),
            )
            write_json(self.output / "evaluation-lifecycle.json", self.lifecycle_document)
        from .result_events import EvaluationEvents

        self.result_events = EvaluationEvents(context, self.output)
        self.result_events.publish(
            "started", dict(specification=self.config["specification"], catalog=json.loads(encode_catalog(catalog)))
        )
        self.publishing = True
        cameras = camera_map(dict(self.config.get("cameras", {})))
        if cameras:
            self.observations = context.services.require("observations")
            if set(cameras.values()) - set(self.observations.channels):
                raise ValueError("Camera channel is not granted by observation demand")
        self.capture = CameraCapture(
            self.output,
            cameras,
            physics_hz=float(self.config.get("physics_hz", 60)),
            capture_hz=float(self.config.get("capture_hz", 30)),
        )
        await self._sample(force=True)

    async def start(self):
        self.task = asyncio.create_task(self._loop(), name="fastsim:evaluation")

    async def _sample(self, *, force=False):
        if self.capture is not None and self.observations is not None:
            self.capture.update(self.observations, force=force)
        try:
            snapshot = await self.source.snapshot()
        except EvaluationReadError:
            # A held simulation can keep the same committed physical stamp.
            # Only actual simulation-time gaps invalidate physical evidence.
            return
        stamp = snapshot.evidence
        # A read-only geometry/fluid service may become available while the
        # same physical cut is held during inference. Do not discard that
        # recovered proof merely because physics has not advanced.
        if snapshot == self.previous_snapshot:
            return
        point = self.engine.update(snapshot)
        point["run_id"] = stamp.run_id
        if self.publishing:
            self.result_events.publish("sample", dict(snapshot=json.loads(encode_snapshot(snapshot)), score=point))
        self.previous = (stamp.sim_tick, stamp.generation)
        self.previous_snapshot = snapshot
        with (self.output / "state-snapshots.jsonl").open("a") as stream:
            stream.write(encode_snapshot(snapshot) + "\n")
        with (self.output / "scoring-timeline.jsonl").open("a") as stream:
            stream.write(json.dumps(point, ensure_ascii=False, allow_nan=False) + "\n")
        write_json(self.output / "scoring-live.json", point)
        write_json(self.output / "stage-events.json", self.engine.events)
        if self.complete_run:
            write_json(
                self.output / "run-live.json",
                dict(
                    sample_id=self.config["specification"]["sample_id"],
                    status="running",
                    run_id=stamp.run_id,
                    sim_duration_s=stamp.sim_time_s,
                    wall_duration_s=time.monotonic() - self.started_wall,
                ),
            )
            if not self.stopped:
                self._complete_at_deadline(stamp, point)

    def _complete_at_deadline(self, stamp, point):
        status = simulation_terminal_status(self.config["specification"], stamp.sim_time_s)
        if self.completion_requested:
            return
        from fastsim.api.recording import RunCompletionOutcome, RunCompletionRequest

        completed = point.get("validity", "valid") == "valid" and physical_completion(
            self.config["specification"], point["actions"]
        )
        lifecycle_ready = physical_completion(
            self.config["specification"], point["actions"], require_lifecycle_ready=True
        )
        early_success = (completed and lifecycle_ready
                         and stamp.sim_time_s <= evaluation_deadline_s(self.config["specification"]) + 1e-9)
        if not early_success and status is None:
            return
        if early_success:
            status = "mission.completed"
        request = RunCompletionRequest(
            request_id="mission-evaluation:tasks-completed"
            if early_success
            else "mission-evaluation:simulation-deadline",
            outcome=RunCompletionOutcome.SUCCEEDED if completed else RunCompletionOutcome.FAILED,
            reason_code="EVALUATION_TASKS_COMPLETED"
            if early_success
            else "EVALUATION_BUDGET_COMPLETED"
            if completed
            else "EVALUATION_SIMULATION_BUDGET_EXHAUSTED",
            summary=dict(
                sample_id=self.config["specification"]["sample_id"],
                status=status,
                deadline_s=evaluation_deadline_s(self.config["specification"]),
                observed_sim_time_s=stamp.sim_time_s,
                observed_sim_tick=stamp.sim_tick,
            ),
        )
        self.completion_requested = True
        self.lifecycle_document.update(completion_request=plain(request), request_stamp=plain(stamp))
        write_json(self.output / "evaluation-lifecycle.json", self.lifecycle_document)
        # Publication must precede completion: Core may seal Record as soon as
        # this call is admitted. Subsequent physical samples remain sidecars.
        self.publishing = False
        receipt = self.lifecycle.request_completion(request)
        self.lifecycle_document["completion_receipt"] = plain(receipt)
        write_json(self.output / "evaluation-lifecycle.json", self.lifecycle_document)

    async def _loop(self):
        try:
            while True:
                await self._sample()
                await asyncio.sleep(self.poll_s)
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            write_json(self.output / "plugin-error.json", dict(type=type(exc).__name__, message=str(exc)))
            raise

    async def _cancel_task(self):
        if self.task is not None:
            self.task.cancel()
            with suppress(asyncio.CancelledError):
                await self.task
            self.task = None

    async def stop(self, reason):
        if self.stopped:
            return
        self.stopped = True
        await self._cancel_task()
        # Runtime owns the terminal cut. Post-cut final settlement is a result
        # sidecar; no append or publication to a sealed FSR is attempted.
        self.publishing = False
        try:
            if self.source is not None:
                await self._sample(force=True)
        finally:
            close_source = getattr(self.source, "close", None)
            if callable(close_source):
                close_source()
        if self.lifecycle is not None:
            self.lifecycle_document["terminal_snapshot"] = plain(self.lifecycle.snapshot)
            write_json(self.output / "evaluation-lifecycle.json", self.lifecycle_document)

    async def close(self):
        # Core revokes consumer services after stop. Close may also follow a
        # failed prepare, so it must only release local resources, never sample.
        self.stopped = True
        await self._cancel_task()
        close_source = getattr(self.source, "close", None)
        if callable(close_source):
            close_source()
