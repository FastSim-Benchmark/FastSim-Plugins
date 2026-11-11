"""Finite emission invocations through the public fluid service, never Mission control."""

from __future__ import annotations

import asyncio
import hashlib
from dataclasses import asdict, replace
from dataclasses import fields as dataclass_fields
from typing import Any

from fastsim.runtime import FluidAttachment, FluidEmitterRequest, FluidEmitterState

from .execution import ActionAdapter, TriggerEvent
from .measurements import fields, number, text


def emission_template(document: object) -> FluidEmitterRequest:
    allowed = {f.name for f in dataclass_fields(FluidEmitterRequest)} - {"emitter_id", "enabled", "trigger"}
    config = fields(document, {"fluid_id"}, allowed - {"fluid_id"})
    if not any(config.get(k) is not None for k in ("duration_s", "volume_ml", "particle_count")):
        raise ValueError("fluid emission needs a finite duration/volume/particle limit")
    if config.get("attachment") is not None:
        attachment = fields(config["attachment"], set(), {f.name for f in dataclass_fields(FluidAttachment)})
        config["attachment"] = FluidAttachment(**attachment)
    return FluidEmitterRequest(**config, enabled=True)


class FluidEmissionAction:
    """One invocation stays busy until the native emitter actually completes."""

    def __init__(self, service: Any, template: FluidEmitterRequest, *, scope: str, poll_s: float) -> None:
        self.service, self.template = service, template
        self.scope, self.poll_s = scope, poll_s
        self.emitter_id: str | None = None
        self.generation: int | None = None
        self.owned = False

    async def execute(self, event: TriggerEvent) -> object:
        digest = hashlib.sha256((self.scope + ":" + event.event_id).encode()).hexdigest()[:32]
        self.emitter_id = "reactive-" + digest
        self.generation = event.snapshot.evidence.generation
        self.owned = True  # ambiguous starts are also stopped during cleanup
        receipt = self.service.start(replace(self.template, emitter_id=self.emitter_id))
        while True:
            if receipt.emitter_id != self.emitter_id or receipt.generation != self.generation:
                raise ValueError("fluid receipt belongs to another invocation/generation")
            if receipt.state is FluidEmitterState.COMPLETED:
                if receipt.stop_reason in {"particle_pool_exhausted", "reservoir_empty"}:
                    raise RuntimeError(f"emission ended before its requested limit: {receipt.stop_reason}")
                return {"emitter_id": self.emitter_id, "receipt": asdict(receipt)}
            if receipt.state is FluidEmitterState.STOPPED:
                raise RuntimeError("emission stopped before native completion")
            await asyncio.sleep(self.poll_s)
            receipt = self.service.status(self.emitter_id)

    async def close(self) -> None:
        if self.owned:
            status = self.service.status(self.emitter_id)
            if status.generation != self.generation:
                raise ValueError("cannot stop an emitter belonging to another generation")
            if status.state not in (FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED):
                self.service.stop(self.emitter_id)
            self.owned = False


def fluid_emission_adapter(document: object, context: Any) -> ActionAdapter:
    config = fields(document, {"kind", "resource_id", "request"}, {"poll_s", "delay_simulation_s"})
    if number(config.get("delay_simulation_s", 0.0), minimum=0.0) != 0:
        raise ValueError("this official-Core-compatible variant supports immediate emission only")
    resource = text(config["resource_id"])
    poll_s = number(config.get("poll_s", 0.005), minimum=0.0)
    if not 0 < poll_s <= 0.1:
        raise ValueError("fluid emission poll_s must be in (0, 0.1]")
    template = emission_template(config["request"])
    service = context.services.require("fluid.emitters")
    for method in ("start", "status", "stop"):
        if not callable(getattr(service, method, None)):
            raise ValueError("fluid service does not support finite emission requests")
    return ActionAdapter(
        lambda: FluidEmissionAction(service, template, scope=context.binding.instance, poll_s=poll_s),
        ("fluid-outlet:" + resource,),
    )
