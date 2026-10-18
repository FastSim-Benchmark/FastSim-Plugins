"""Installed read-only online scoring and RGB capture plugin."""

from __future__ import annotations

import asyncio
import json
from contextlib import suppress
from pathlib import Path

from fastsim_plugin_mission.evaluation.models import EvaluationReadError
from fastsim_plugin_mission.evaluation.snapshot_log import encode_catalog, encode_snapshot
from fastsim_plugin_mission.evaluation_scene import SceneQueryEvaluationSource

from .artifacts import atomic_bytes, write_json
from .atomic import AtomicEvaluator
from .camera_capture import CameraCapture, camera_map


class AtomicEvaluationObserver:
    def __init__(self, config):
        self.config = dict(config)
        self.task = None
        self.previous = None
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
        from .result_events import EvaluationEvents

        self.result_events = EvaluationEvents(context, self.output)
        self.result_events.publish("started", dict(specification=self.config["specification"],
                                                    catalog=json.loads(encode_catalog(catalog))))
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
        if self.previous is not None and (stamp.sim_tick, stamp.generation) == self.previous:
            return
        point = self.engine.update(snapshot)
        point["run_id"] = stamp.run_id
        if self.publishing:
            self.result_events.publish("sample", dict(snapshot=json.loads(encode_snapshot(snapshot)), score=point))
        self.previous = (stamp.sim_tick, stamp.generation)
        with (self.output / "state-snapshots.jsonl").open("a") as stream:
            stream.write(encode_snapshot(snapshot) + "\n")
        with (self.output / "scoring-timeline.jsonl").open("a") as stream:
            stream.write(json.dumps(point, ensure_ascii=False, allow_nan=False) + "\n")
        write_json(self.output / "scoring-live.json", point)
        write_json(self.output / "stage-events.json", self.engine.events)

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
        if self.source is not None:
            await self._sample(force=True)

    async def close(self):
        # Core revokes consumer services after stop. Close may also follow a
        # failed prepare, so it must only release local resources, never sample.
        self.stopped = True
        await self._cancel_task()
