"""Physical button driven environment effect, independent of task scoring.

The source scene owns the emitter and its duration/volume limits. This plugin
only enables that existing emitter once after a measured button displacement.
It never submits robot commands, restores states, or changes evaluation scores.
"""

from __future__ import annotations

import asyncio
import dataclasses
import json
import math
from collections.abc import Mapping
from contextlib import suppress
from enum import Enum
from pathlib import Path

from fastsim.plugins import PluginContractError, PluginFactoryDescriptor, PluginRuntimeContext
from fastsim.runtime import FluidEmitterState

from .._contract import PLUGIN_API_VERSION, PLUGIN_VERSION
from ..evaluation_scene import SceneQueryEvaluationSource
from .artifacts import plain, write_json


PLUGIN_ID = "plugin://fastsim/button-fluid-environment"
EVENT_SCHEMA = "fastsim-button-fluid-environment-event/1"


def _portable_event_value(value):
    """Convert public service receipts to exact portable event primitives.

    Core deliberately rejects Enum subclasses even when JSON accepts their
    string values. Keep this conversion local to environment event evidence;
    the service receipt and its physical state are never changed.
    """
    if isinstance(value, Enum):
        return _portable_event_value(value.value)
    if dataclasses.is_dataclass(value):
        return {field.name: _portable_event_value(getattr(value, field.name))
                for field in dataclasses.fields(value)}
    if isinstance(value, Mapping):
        return {str(key): _portable_event_value(item) for key, item in value.items()}
    if isinstance(value, (tuple, list)):
        return [_portable_event_value(item) for item in value]
    if isinstance(value, Path):
        return str(value)
    return value


class ButtonFluidEnvironmentPlugin:
    def __init__(self, binding):
        self.binding = binding
        config = dict(binding.config)
        required = {"entity_id", "joint_id", "emitter_id", "press_threshold_m", "output_directory"}
        if not required <= set(config) or set(config) - required - {"poll_s", "press_direction"}:
            raise PluginContractError("Button fluid effect needs explicit entity, joint, emitter, threshold and output")
        for field in ("entity_id", "joint_id", "emitter_id", "output_directory"):
            if type(config[field]) is not str or not config[field].strip():
                raise PluginContractError("Button fluid effect requires nonempty " + field)
        for field, value in (("press_threshold_m", config["press_threshold_m"]), ("poll_s", config.get("poll_s", .005))):
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise PluginContractError("Button fluid effect requires finite positive " + field)
        if config.get("poll_s", .005) > .1:
            raise PluginContractError("Button fluid effect poll_s must not exceed 0.1 seconds")
        config.setdefault("press_direction", 1)
        if type(config["press_direction"]) is not int or config["press_direction"] not in (-1, 1):
            raise PluginContractError("Button fluid effect press_direction must be exactly -1 or +1")
        self.config = config
        self.output = Path(config["output_directory"]).resolve()
        self.poll_s = float(config.get("poll_s", .005))
        self.context = self.source = self.fluid = self.publisher = None
        self.joint_id = None
        self.task = None
        self.baseline = None
        self.baseline_evidence = None
        self.previous = None
        self.sequence = 0
        self.prepared = self.started = self.stopped = False
        self.triggered = self.owned = False
        self.fault = None
        self.last_read_error = None

    async def prepare(self, context):
        if self.prepared or self.context is not None:
            raise PluginContractError("Button fluid effect was already prepared")
        if not isinstance(context, PluginRuntimeContext) or context.binding != self.binding:
            raise PluginContractError("Button fluid effect context differs from its factory binding")
        scene = context.services.require("scene.query")
        catalog = scene.catalog()
        if catalog.run_id != context.run_id or catalog.plan_digest != context.plan_digest:
            raise PluginContractError("Button fluid effect catalog belongs to another Run or plan")
        matches = [joint for articulation in catalog.articulations
                   if articulation.entity_id == self.config["entity_id"] for joint in articulation.joints
                   if self.config["joint_id"] in (joint.joint_id, joint.authored_name)]
        if len(matches) != 1 or matches[0].joint_type != "prismatic" or matches[0].position_unit != "m":
            raise PluginContractError("Button fluid effect needs one declared metre prismatic joint")
        fluid = context.services.require("fluid.emitters")
        publisher = context.services.require("event.publish")
        if (any(not callable(getattr(fluid, method, None)) for method in ("set_enabled", "status", "stop"))
                or not callable(getattr(publisher, "publish", None))):
            raise PluginContractError("Button fluid effect service contracts are incompatible")
        self.output.mkdir(parents=True, exist_ok=True)
        if (self.output / "button-fluid-events.jsonl").exists():
            raise PluginContractError("Refuse to mix previous button fluid effect events")
        self.context, self.fluid, self.publisher = context, fluid, publisher
        self.joint_id = matches[0].joint_id
        self.source = SceneQueryEvaluationSource(scene, expected_run_id=context.run_id)
        self._event("prepared", dict(configuration=self.config, resolved_joint_id=self.joint_id,
                                     scoring=False, robot_control=False, emitter_limits="unchanged_source_scene"))
        await self._sample()
        self.prepared = True

    async def start(self):
        if not self.prepared or self.started or self.stopped:
            raise PluginContractError("Button fluid effect start requires one prepared active instance")
        self.started = True
        self.task = asyncio.create_task(self._loop(), name="fastsim:button-fluid-environment:" + self.binding.instance)

    def _event(self, kind, payload, *, publish=True):
        self.sequence += 1
        event = dict(schema=EVENT_SCHEMA, kind=kind, sequence=self.sequence, run_id=self.context.run_id,
                     plan_digest=self.context.plan_digest, plugin_id=PLUGIN_ID,
                     instance=self.binding.instance, payload=_portable_event_value(payload))
        encoded = json.dumps(event, ensure_ascii=False, allow_nan=False)
        with (self.output / "button-fluid-events.jsonl").open("a") as stream:
            stream.write(encoded + "\n")
        write_json(self.output / "button-fluid-status.json", dict(
            run_id=self.context.run_id, plugin_id=PLUGIN_ID, baseline_m=self.baseline,
            triggered=self.triggered, emitter_owned=self.owned, fault=self.fault, last_event=event,
        ))
        if publish:
            self.publisher.publish("environment.button_fluid." + kind, event)

    async def _sample(self):
        if self.stopped or self.triggered or self.fault is not None:
            return
        try:
            snapshot = await self.source.snapshot()
            matches = [fact for fact in snapshot.joints if fact.entity_id == self.config["entity_id"]
                       and fact.joint_id == self.joint_id and fact.unit == "m"]
            if len(matches) != 1 or not math.isfinite(matches[0].position):
                raise ValueError("Button joint physical evidence is unavailable or nonfinite")
        except Exception as error:
            diagnostic = (type(error).__name__, str(error)[:512])
            if diagnostic != self.last_read_error:
                self.last_read_error = diagnostic
                self._event("read_error", dict(type=diagnostic[0], message=diagnostic[1], emitter_started=False))
            return
        stamp = snapshot.evidence
        identity = (stamp.generation, stamp.sim_tick, stamp.sequence)
        if identity == self.previous:
            return
        self.previous = identity
        if self.baseline is None:
            self.baseline = matches[0].position
            self.baseline_evidence = plain(stamp)
            self._event("baseline", dict(position_m=self.baseline, evidence=self.baseline_evidence))
            return
        raw_displacement = matches[0].position - self.baseline
        displacement = raw_displacement * self.config["press_direction"]
        if displacement < self.config["press_threshold_m"]:
            return
        # Latch before calling the service: failed/ambiguous activation is never
        # retried. A defensive disable also covers a call that enabled then raised.
        self.triggered = self.owned = True
        try:
            receipt = self.fluid.set_enabled(self.config["emitter_id"], True)
            self._event("enabled", dict(emitter_id=self.config["emitter_id"], baseline_m=self.baseline,
                position_m=matches[0].position, displacement_m=displacement,
                raw_displacement_m=raw_displacement, press_direction=self.config["press_direction"],
                press_threshold_m=self.config["press_threshold_m"], baseline_evidence=self.baseline_evidence,
                evidence=plain(stamp), receipt=plain(receipt), physical_effect=True, scoring=False))
        except Exception as error:
            self.fault = dict(type=type(error).__name__, message=str(error)[:512])
            try:
                self._disable("activation_error", publish=False)
            finally:
                self._event("effect_error", self.fault, publish=False)

    def _disable(self, reason, *, publish=False):
        if self.owned:
            receipt = self.fluid.status(self.config["emitter_id"])
            terminal = {FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED}
            already_terminal = receipt.state in terminal
            if not already_terminal:
                # Unlike set_enabled(False), stop is idempotent if the native
                # duration limit completes between the status read and call.
                receipt = self.fluid.stop(self.config["emitter_id"])
            self.owned = False
            self._event("disabled", dict(emitter_id=self.config["emitter_id"], reason=reason,
                                         receipt=plain(receipt), physical_effect=True,
                                         already_terminal=already_terminal), publish=publish)

    async def _loop(self):
        try:
            while not self.stopped and not self.triggered:
                await self._sample()
                await asyncio.sleep(self.poll_s)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            self.fault = dict(type=type(error).__name__, message=str(error)[:512])
            try:
                self._disable("worker_error", publish=False)
            finally:
                self._event("effect_error", self.fault, publish=False)

    async def _cancel(self):
        if self.task is not None:
            self.task.cancel()
            with suppress(asyncio.CancelledError):
                await self.task
            self.task = None

    async def stop(self, reason):
        self.stopped = True
        try:
            await self._cancel()
        finally:
            # Core may have sealed Record already. Cleanup remains a local
            # artifact; no post-cut publish or SceneQuery read is attempted.
            self._disable(str(reason), publish=False)

    async def close(self):
        self.stopped = True
        await self._cancel()


class ButtonFluidEnvironmentPluginFactory:
    @property
    def descriptor(self):
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding):
        if binding.plugin_id != PLUGIN_ID:
            raise PluginContractError("Button fluid environment factory binding differs from its identity")
        return ButtonFluidEnvironmentPlugin(binding)


def plugin_factory():
    return ButtonFluidEnvironmentPluginFactory()


__all__ = ("ButtonFluidEnvironmentPlugin", "ButtonFluidEnvironmentPluginFactory", "PLUGIN_ID", "plugin_factory")
