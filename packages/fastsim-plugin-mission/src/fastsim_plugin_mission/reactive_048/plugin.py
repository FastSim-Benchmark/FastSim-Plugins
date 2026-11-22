"""SceneQuery host for reusable conditions, policies and registered action adapters."""

from __future__ import annotations

import asyncio
import dataclasses
import json
from collections.abc import Callable, Mapping
from dataclasses import replace
from enum import Enum
from pathlib import Path
from typing import Any

from fastsim.plugins import PluginContractError, PluginFactoryDescriptor, PluginRuntimeContext
from fastsim.runtime import FluidEmitterState

from .._production048_contract import PLUGIN_API_VERSION, PLUGIN_VERSION
from ..evaluation.artifacts import write_json
from ..evaluation.config import EvaluationProgram
from ..evaluation.models import EvaluationReadError, EvaluationSnapshot
from ..evaluation_scene import SceneQueryEvaluationSource
from .conditions import compile_condition
from .execution import ActionAdapter, ExecutionPolicy, TriggerEvent
from .fluid_action import emission_template, fluid_emission_adapter
from .measurements import fields, number, text
from .runtime import Reaction, ReactiveRuntime, _SnapshotAction
from .timing import SimulationClock, delayed_adapter

PLUGIN_ID = "plugin://fastsim/reactive-environment"
ActionBuilder = Callable[[Mapping[str, Any], PluginRuntimeContext], ActionAdapter]


def portable(value: Any) -> Any:
    if dataclasses.is_dataclass(value):
        return {f.name: portable(getattr(value, f.name)) for f in dataclasses.fields(value)}
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, Enum):
        return portable(value.value)
    if isinstance(value, Mapping):
        return {str(k): portable(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [portable(v) for v in value]
    return value


class EventAction:
    """Generic integration adapter; publishes an event, never simulates a device."""

    def __init__(self, publisher: Any, topic: str, payload: Mapping[str, Any]) -> None:
        self.publisher, self.topic, self.payload = publisher, topic, portable(payload)

    async def execute(self, event: TriggerEvent) -> object:
        self.publisher.publish(self.topic, {"trigger": event.document(), "payload": self.payload})
        return {"topic": self.topic}

    async def close(self) -> None:
        pass


class _FluidAction:
    def __init__(self, service: Any, emitter_id: str) -> None:
        self.service, self.emitter_id = service, emitter_id
        self.owned = False

    async def execute(self, snapshot: EvaluationSnapshot) -> None:
        # Claim before the call so ambiguous activation is also stopped on failure.
        self.owned = True
        self.service.set_enabled(self.emitter_id, True)

    async def close(self) -> None:
        if self.owned:
            status = self.service.status(self.emitter_id)
            if status.state not in {FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED}:
                self.service.stop(self.emitter_id)
            self.owned = False


class ReactiveEnvironmentPlugin:
    def __init__(self, binding: Any, *, action_adapters: Mapping[str, ActionBuilder] | None = None) -> None:
        self.binding = binding
        self.builders = dict(action_adapters or {})
        if set(self.builders) & {"event", "fluid", "fluid_emission"} or any(
            not callable(b) for b in self.builders.values()
        ):
            raise PluginContractError("custom action adapters must have distinct nonreserved kinds and be callable")
        try:
            self.config = fields(
                binding.config,
                {"rules", "output_directory"},
                {"poll_s", "evaluation", "event_limit", "trace_samples", "max_snapshot_age_s", "max_sample_gap_s"},
            )
            self.output = Path(text(self.config["output_directory"])).resolve()
            self.poll_s = number(self.config.get("poll_s", 0.005), minimum=0.0)
            if not 0 < self.poll_s <= 0.1:
                raise ValueError("poll_s must be in (0, 0.1]")
            self.max_snapshot_age_s = number(self.config.get("max_snapshot_age_s", 0.25), minimum=0.0)
            if not 0 < self.max_snapshot_age_s <= 60:
                raise ValueError("max_snapshot_age_s must be in (0, 60]")
            self.max_sample_gap_s = number(self.config.get("max_sample_gap_s", 0.25), minimum=0.0)
            if not 0 < self.max_sample_gap_s <= 60:
                raise ValueError("max_sample_gap_s must be in (0, 60]")
            if type(self.config.get("trace_samples", False)) is not bool:
                raise ValueError("trace_samples must be boolean")
            self.event_limit = self.config.get("event_limit", 100000)
            if type(self.event_limit) is not int or not 1 <= self.event_limit <= 1000000:
                raise ValueError("event_limit must be in [1, 1000000]")
            rules = self.config["rules"]
            if not isinstance(rules, (tuple, list)) or not 1 <= len(rules) <= 128:
                raise ValueError("rules requires 1 to 128 entries")
            self.program = (
                None if "evaluation" not in self.config else EvaluationProgram.from_document(self.config["evaluation"])
            )
            self.specs = []
            self.delays = {}
            names, legacy_emitters = set(), set()
            for raw in rules:
                rule = fields(raw, {"name", "condition", "action"}, {"stable_ticks", "execution", "rearm", "guard"})
                name = text(rule["name"])
                stable = rule.get("stable_ticks", 1)
                if name in names or type(stable) is not int or not 1 <= stable <= 10000:
                    raise ValueError("rules require distinct names and stable_ticks in [1, 10000]")
                names.add(name)
                for key in ("condition", "rearm", "guard"):
                    if key in rule:
                        compile_condition(rule[key], program=self.program)
                policy = ExecutionPolicy.from_document(rule.get("execution", {}))
                action = rule["action"]
                if not isinstance(action, Mapping) or "kind" not in action:
                    raise ValueError("action requires a registered kind")
                action = dict(action)
                delay = number(action.pop("delay_simulation_s", 0.0), minimum=0.0)
                if delay > 3600:
                    raise ValueError("delay_simulation_s must be in [0, 3600]")
                self.delays[name] = delay
                rule["action"] = action
                kind = text(action["kind"])
                if kind == "event":
                    fields(action, {"kind", "topic"}, {"payload"})
                    text(action["topic"])
                    payload = action.get("payload", {})
                    if not isinstance(payload, Mapping):
                        raise ValueError("event payload must be a mapping")
                    json.dumps(portable(payload), allow_nan=False)
                elif kind == "fluid_emission":
                    fields(action, {"kind", "resource_id", "request"}, {"poll_s"})
                    text(action["resource_id"])
                    emission_template(action["request"])
                    poll = number(action.get("poll_s", 0.005), minimum=0.0)
                    if not 0 < poll <= 0.1:
                        raise ValueError("emission poll_s must be in (0, 0.1]")
                elif kind == "fluid":
                    fields(action, {"kind", "emitter_id"})
                    emitter = text(action["emitter_id"])
                    if emitter in legacy_emitters or policy.max_executions != 1 or "guard" in rule:
                        raise ValueError("legacy fluid emitter is one-shot, uniquely owned and has no run guard")
                    legacy_emitters.add(emitter)
                elif kind not in self.builders:
                    raise ValueError("action kind has no registered adapter: " + kind)
                self.specs.append((rule, policy))
        except (ValueError, TypeError, KeyError) as error:
            raise PluginContractError("Reactive configuration: " + str(error)) from error
        self.context = self.source = self.publisher = self.runtime = None
        self.clock: SimulationClock | None = None
        self.task: asyncio.Task[None] | None = None
        self.prepared = self.started = self.stopped = False
        self.sequence = 0
        self.last_read_error = None

    def _action(self, spec: Mapping[str, Any], context: PluginRuntimeContext) -> ActionAdapter:
        if spec["kind"] == "event":
            return ActionAdapter(
                lambda: EventAction(self.publisher, spec["topic"], spec.get("payload", {})), concurrent=True
            )
        if spec["kind"] == "fluid_emission":
            return fluid_emission_adapter(spec, context)
        if spec["kind"] == "fluid":
            fluid = context.services.require("fluid.emitters")
            status = fluid.status(spec["emitter_id"])
            if status.state is not FluidEmitterState.PAUSED:
                raise PluginContractError("legacy fluid action requires a paused manual emitter")
            action = _SnapshotAction(_FluidAction(fluid, spec["emitter_id"]))
            return ActionAdapter(
                lambda: action, ("emitter:" + spec["emitter_id"],), repeatable=False, retain_until_close=True
            )
        adapter = self.builders[spec["kind"]](spec, context)
        if not isinstance(adapter, ActionAdapter):
            raise PluginContractError("registered builder must return an ActionAdapter")
        return adapter

    def _bind_program(self, catalog: Any) -> EvaluationProgram | None:
        if self.program is None:
            return None
        metrics = {}
        for key, spec in self.program.metrics.items():
            if spec.kind == "joint_error":
                matches = [
                    j
                    for a in catalog.articulations
                    if a.entity_id == spec.entity_id
                    for j in a.joints
                    if spec.joint_id in (j.joint_id, j.authored_name)
                ]
                if len(matches) != 1 or matches[0].position_unit != spec.unit:
                    raise PluginContractError("metric joint binding is ambiguous or has the wrong unit")
                spec = replace(spec, joint_id=matches[0].joint_id)
            for field, owner in (("link_id", spec.entity_id), ("parent_link_id", spec.parent_entity_id)):
                value = getattr(spec, field)
                if value is not None:
                    matches = [
                        link
                        for link in catalog.links
                        if link.entity_id == owner and value in (link.link_id, link.authored_name)
                    ]
                    if len(matches) != 1:
                        raise PluginContractError("metric link binding is ambiguous")
                    spec = replace(spec, **{field: matches[0].link_id})
            metrics[key] = spec
        return replace(self.program, metrics=metrics)

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if self.context is not None or self.stopped:
            raise PluginContractError("Reactive environment can prepare exactly once")
        if type(context) is not PluginRuntimeContext or context.binding != self.binding:
            raise PluginContractError("Reactive context differs from its binding")
        scene = context.services.require("scene.query")
        catalog = scene.catalog()
        if (catalog.run_id, catalog.plan_digest) != (context.run_id, context.plan_digest):
            raise PluginContractError("Reactive catalog belongs to a different run or plan")
        self.publisher = context.services.require("event.publish")
        self.source = SceneQueryEvaluationSource(
            scene, expected_run_id=context.run_id, max_age_s=self.max_snapshot_age_s
        )
        initial = await self.source.snapshot()
        if any(self.delays.values()):
            self.clock = SimulationClock(initial.evidence)
        self.context = context
        program = self._bind_program(catalog)
        reactions = []
        for rule, policy in self.specs:

            def compile_part(key, rule=rule):
                return (
                    compile_condition(rule[key], catalog=catalog, initial=initial, program=program)
                    if key in rule
                    else None
                )

            reactions.append(
                Reaction(
                    rule["name"],
                    compile_part("condition"),
                    delayed_adapter(
                        self._action(rule["action"], context),
                        self.clock,
                        self.delays[rule["name"]],
                        notify=self._event,
                    ),
                    rule.get("stable_ticks", 1),
                    policy,
                    compile_part("rearm"),
                    compile_part("guard"),
                )
            )
        self.output.mkdir(parents=True, exist_ok=True)
        self.event_path = self.output / "reactive-events.jsonl"
        self.event_path.touch(exist_ok=False)
        self.runtime = ReactiveRuntime(
            tuple(reactions),
            notify=self._event,
            event_limit=self.event_limit,
            trace_samples=self.config.get("trace_samples", False),
            max_sample_gap_s=self.max_sample_gap_s,
        )
        self._event("prepared", "", {"rule_count": len(reactions), "robot_control": False})
        self.prepared = True

    def _event(self, kind: str, rule: str, details: dict[str, object]) -> None:
        self.sequence += 1
        event = {
            "schema": "fastsim-reactive-environment-event/1",
            "kind": kind,
            "rule": rule,
            "sequence": self.sequence,
            "run_id": self.context.run_id,
            "plan_digest": self.context.plan_digest,
            "details": portable(details),
        }
        with self.event_path.open("a") as stream:
            stream.write(json.dumps(event, allow_nan=False) + "\n")
        write_json(
            self.output / "reactive-status.json",
            {
                "triggered": sorted(self.runtime.triggered),
                "faults": dict(self.runtime.faults),
                "execution": self.runtime.status(),
                "last_event": event,
            },
        )
        if not self.stopped:
            self.publisher.publish("environment.reactive." + kind, event)

    async def start(self) -> None:
        if not self.prepared or self.started or self.stopped:
            raise PluginContractError("Reactive start requires a prepared active instance")
        self.started = True
        self.task = asyncio.create_task(self._loop(), name="fastsim:reactive:" + self.binding.instance)
        self.task.add_done_callback(lambda task: None if task.cancelled() else task.exception())

    async def _sample(self) -> None:
        snapshot = await self.source.snapshot()
        self.runtime.feed(snapshot)
        if self.clock is not None:
            self.clock.observe(snapshot.evidence)
        self.last_read_error = None

    async def _loop(self) -> None:
        try:
            while not self.stopped:
                try:
                    await self._sample()
                except EvaluationReadError as error:
                    if self.clock is not None:
                        self.clock.invalidate()
                    self.runtime.invalidate()
                    if error.error.code not in {"EVIDENCE_STALE", "SCENE_QUERY_UNAVAILABLE", "SCENE_FACTS_INVALID"}:
                        raise
                    if error.error.code != self.last_read_error:
                        self.last_read_error = error.error.code
                        self._event("read_unavailable", "", {"code": error.error.code})
                await asyncio.sleep(self.poll_s)
        except asyncio.CancelledError:
            raise
        except Exception as error:
            for rule, _ in self.specs:
                self.runtime.faults.setdefault(rule["name"], f"monitor failed: {type(error).__name__}: {error}")
            try:
                self._event("monitor_failed", "", {"type": type(error).__name__, "message": str(error)[:512]})
            finally:
                try:
                    await self.runtime.close()
                finally:
                    if self.clock is not None:
                        self.clock.close()
            raise

    async def stop(self, reason: Any) -> None:
        if self.stopped and (self.runtime is None or self.runtime.closed):
            return
        self.stopped = True
        if self.clock is not None:
            self.clock.close()
            if self.runtime is not None:
                # Fence delayed submissions before awaiting monitor shutdown.
                for rule, _ in self.specs:
                    if self.delays[rule["name"]]:
                        self.runtime.dispatcher.cancel_rule(rule["name"], reason="stopped")
        try:
            if self.task is not None:
                self.task.cancel()
                await asyncio.gather(self.task, return_exceptions=True)
        except asyncio.CancelledError:
            if asyncio.current_task().cancelling():
                raise
        finally:
            if self.runtime is not None:
                try:
                    await self.runtime.close()
                finally:
                    if self.clock is not None:
                        self.clock.close()
                self._event("stopped", "", {})
            elif self.clock is not None:
                self.clock.close()

    async def close(self) -> None:
        await self.stop("closed")


class ReactiveEnvironmentPluginFactory:
    @property
    def descriptor(self):
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding):
        if binding.plugin_id != PLUGIN_ID:
            raise PluginContractError("Reactive factory binding differs from its identity")
        return ReactiveEnvironmentPlugin(binding)


def plugin_factory():
    return ReactiveEnvironmentPluginFactory()
