"""Managed FastSim Mission lifecycle over public plugin services only."""

from __future__ import annotations

import asyncio
from dataclasses import dataclass
from enum import StrEnum

from fastsim.api.scenario import (
    SCENARIO_READ_SERVICE_ID,
    SCENARIO_READ_SERVICE_KEY,
    ScenarioReadService,
    ScenarioSection,
)
from fastsim.api.services import (
    CONTROL_TARGET_SERVICE_ID,
    ControlCommandSpaceDescriptor,
    ControlTargetDescriptor,
    ScopedControlTargetService,
)
from fastsim.plan import FrozenDict
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason
from fastsim.plugins.easy import PluginClient, PluginClientError

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .behavior import MissionBehaviorError, admit_behavior_task
from .task.config.admission import AdmittedTask
from .task.motions import JointMotion
from .task.result import Err, Ok


class MissionPluginState(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    STARTED = "started"
    STOPPED = "stopped"
    CLOSED = "closed"


@dataclass(frozen=True, slots=True)
class MissionExecutionSummary:
    action_count: int
    motion_count: int


def _number_config(value: object, name: str, *, maximum: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PluginContractError(f"{name} must be a number")
    converted = float(value)
    if not 0.0 < converted <= maximum:
        raise PluginContractError(f"{name} must be finite and in (0, {maximum:g}]")
    return converted


class MissionPlugin:
    """Execute one admitted ``scenario.behavior.task`` as ordered joint Motions."""

    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("FastSim Mission requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "control_producer",
        ):
            raise PluginContractError("FastSim Mission binding differs from its component contract")
        duration_s = _number_config(binding.config.get("motion_duration_s", 0.1), "motion_duration_s", maximum=60.0)
        timeout_s = _number_config(
            binding.config.get("motion_timeout_s", 30.0),
            "motion_timeout_s",
            maximum=3600.0,
        )
        self._binding = binding
        self._motion_duration_s = duration_s
        self._motion_timeout_s = timeout_s
        self._state = MissionPluginState.CREATED
        self._task: AdmittedTask | None = None
        self._client: PluginClient | None = None
        self._worker: asyncio.Task[MissionExecutionSummary] | None = None
        self._summary: MissionExecutionSummary | None = None

    @property
    def state(self) -> MissionPluginState:
        return self._state

    @property
    def summary(self) -> MissionExecutionSummary | None:
        return self._summary

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if self._state is not MissionPluginState.CREATED:
            raise PluginContractError("FastSim Mission prepare may run exactly once")
        if type(context) is not PluginRuntimeContext or context.binding != self._binding:
            raise PluginContractError("FastSim Mission runtime context differs from the factory binding")
        scenario = context.services.require(SCENARIO_READ_SERVICE_KEY)
        if not isinstance(scenario, ScenarioReadService) or scenario.service_id != SCENARIO_READ_SERVICE_ID:
            raise PluginContractError("scenario.read has an incompatible public contract")
        identity = scenario.identity()
        if (identity.run_id, identity.plan_digest) != (context.run_id, context.plan_digest):
            raise PluginContractError("Scenario identity differs from the Mission runtime context")
        scene = scenario.get(ScenarioSection.SCENE)
        behavior = scenario.get(ScenarioSection.BEHAVIOR)
        if type(scene) is not FrozenDict or type(behavior) is not FrozenDict:
            raise PluginContractError("FastSim Mission requires locked scene and behavior mappings")
        admitted = admit_behavior_task(behavior, task_name=self._binding.instance)
        match admitted:
            case Err(error):
                self._raise_behavior_error(error)
            case Ok(task):
                pass
        targets = context.services.require("control.targets")
        if not isinstance(targets, ScopedControlTargetService) or targets.service_id != CONTROL_TARGET_SERVICE_ID:
            raise PluginContractError("control.targets has an incompatible public contract")
        self._preflight_targets(task, targets)
        self._task = task
        self._client = PluginClient(context)
        self._state = MissionPluginState.PREPARED

    async def start(self) -> None:
        if self._state is not MissionPluginState.PREPARED or self._task is None or self._client is None:
            raise PluginContractError("FastSim Mission start requires successful prepare")
        self._state = MissionPluginState.STARTED
        self._worker = asyncio.create_task(
            self._execute_task(self._task, self._client),
            name=f"fastsim-mission:{self._binding.instance}:task",
        )

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("FastSim Mission stop reason is invalid")
        if self._state in {MissionPluginState.STOPPED, MissionPluginState.CLOSED}:
            return
        await self._cancel_worker()
        if self._client is not None:
            await self._client.close()
        self._state = MissionPluginState.STOPPED

    async def close(self) -> None:
        if self._state is MissionPluginState.CLOSED:
            return
        await self._cancel_worker()
        if self._client is not None:
            await self._client.close()
            self._client = None
        self._state = MissionPluginState.CLOSED

    async def _execute_task(self, task: AdmittedTask, client: PluginClient) -> MissionExecutionSummary:
        motion_count = 0
        for action in task.task.actions:
            for motion in action.motion_list:
                assert isinstance(motion, JointMotion)
                capture = await client.capture(
                    action.robot,
                    motion.arm,
                    geometry=False,
                    timeout=self._motion_timeout_s,
                )
                consumed = False
                try:
                    target = capture.view.single
                    authored = dict(motion.joints)
                    unexpected = tuple(sorted(set(authored) - set(target.joint_ids)))
                    if unexpected:
                        raise PluginContractError(
                            f"Mission Motion {motion.name!r} contains unknown joint {unexpected[0]!r}"
                        )
                    positions = tuple(
                        authored.get(joint_id, current)
                        for joint_id, current in zip(target.joint_ids, target.positions, strict=True)
                    )
                    result = await client.control.joints(
                        (positions,),
                        source=capture,
                        dt=self._motion_duration_s,
                        expected_motion_entities=(target.entity_id,),
                        timeout=self._motion_timeout_s,
                    )
                    consumed = True
                    if not result.ok:
                        raise PluginContractError(
                            f"Mission Motion {motion.name!r} failed with {result.status.value}: {result.message}"
                        )
                    motion_count += 1
                except asyncio.CancelledError:
                    raise
                except (PluginClientError, PluginContractError):
                    raise
                finally:
                    if not consumed and not capture.closed:
                        await capture.close()
        summary = MissionExecutionSummary(len(task.task.actions), motion_count)
        self._summary = summary
        return summary

    async def _cancel_worker(self) -> None:
        worker = self._worker
        if worker is None:
            return
        if not worker.done():
            worker.cancel()
        try:
            await worker
        except asyncio.CancelledError:
            pass
        except Exception:
            pass
        self._worker = None

    @staticmethod
    def _raise_behavior_error(error: MissionBehaviorError) -> None:
        raise PluginContractError(f"{error.code} at {error.path}: {error.message}")

    @staticmethod
    def _preflight_targets(task: AdmittedTask, targets: ScopedControlTargetService) -> None:
        available = {(item.binding_role, item.resource_group): item for item in targets.descriptors}
        for action in task.task.actions:
            for motion in action.motion_list:
                assert isinstance(motion, JointMotion)
                descriptor = available.get((action.robot, motion.arm))
                if descriptor is None:
                    raise PluginContractError(
                        f"Mission target {action.robot!r}/{motion.arm!r} is outside the compiled FastSim grant"
                    )
                space = MissionPlugin._joint_space(descriptor)
                axes = tuple(axis.name for axis in space.axes)
                missing = tuple(sorted(set(motion.joints) - set(axes)))
                if missing:
                    raise PluginContractError(
                        f"Mission Motion {motion.name!r} requests unavailable joint {missing[0]!r}"
                    )

    @staticmethod
    def _joint_space(descriptor: ControlTargetDescriptor) -> ControlCommandSpaceDescriptor:
        matches = tuple(
            item for item in descriptor.command_spaces if item.command_space_id == "joint.position@1"
        )
        if len(matches) != 1:
            raise PluginContractError(
                f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                "must advertise exactly one joint.position@1 command space"
            )
        return matches[0]


__all__ = ("MissionExecutionSummary", "MissionPlugin", "MissionPluginState")
