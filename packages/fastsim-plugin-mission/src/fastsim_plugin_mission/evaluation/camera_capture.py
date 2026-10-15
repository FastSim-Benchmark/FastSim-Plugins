"""Persist exact configured RGB observations; never access backend internals."""

from __future__ import annotations

import io
import json
import re
from pathlib import Path

from fastsim.runtime import ObservationError

from .artifacts import atomic_bytes, write_json


def camera_map(value):
    if not isinstance(value, dict):
        raise ValueError("cameras must map names to observation channels")
    for name, channel in value.items():
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise ValueError("Unsafe camera name")
        if not isinstance(channel, str) or not channel:
            raise ValueError("Empty camera observation channel")
    return dict(value)


class CameraCapture:
    def __init__(self, output, cameras, *, physics_hz, capture_hz=30):
        self.output = Path(output)
        self.cameras = camera_map(cameras)
        self.physics_hz = physics_hz
        if physics_hz <= 0 or capture_hz <= 0 or capture_hz > physics_hz:
            raise ValueError("Require 0 < capture_hz <= physics_hz")
        self.interval = physics_hz / capture_hz
        self.previous = {}
        self.identity = None
        self.counts = {k: 0 for k in cameras}

    def update(self, observations, *, force=False):
        if not self.cameras:
            return
        import numpy as np
        from PIL import Image

        for name, channel in self.cameras.items():
            try:
                sample = observations.latest(channel, allow_stale=True)
            except (ObservationError, KeyError):
                continue
            identity = (sample.run_id, sample.generation)
            if self.identity is not None and identity != self.identity:
                raise ValueError("Camera run/generation changed")
            self.identity = identity
            previous = self.previous.get(name)
            if previous is not None and (
                sample.sim_tick <= previous or (not force and sample.sim_tick - previous + 1e-9 < self.interval)
            ):
                continue
            shape = tuple(sample.shape)
            if len(shape) != 3 or shape[-1] != 3 or sample.dtype != "uint8":
                raise ValueError("Evaluation camera must expose HxWx3 uint8 RGB")
            value = np.asarray(sample.value, dtype=np.uint8).reshape(shape)
            payload = io.BytesIO()
            Image.fromarray(value).save(payload, format="JPEG", quality=90)
            path = self.output / "rgb" / name / f"{sample.sim_tick:08d}.jpg"
            atomic_bytes(path, payload.getvalue())
            record = dict(
                camera=name,
                channel=channel,
                tick=sample.sim_tick,
                sim_time_s=sample.sim_time_s,
                generation=sample.generation,
                run_id=sample.run_id,
                path=str(path.resolve()),
            )
            with (self.output / "rgb-timestamps.jsonl").open("a") as stream:
                stream.write(json.dumps(record) + "\n")
            self.previous[name] = sample.sim_tick
            self.counts[name] += 1
        write_json(
            self.output / "camera-status.json", dict(cameras=self.cameras, counts=self.counts, last_ticks=self.previous)
        )
