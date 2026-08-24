"""Compatibility lifecycle around the project-owned Scenario runtime."""

from __future__ import annotations

import asyncio
from enum import StrEnum
from typing import Protocol, TypeAlias

from fastsim_plugin_mission.runtime.adapters import build_legacy_runtime_store
from fastsim_plugin_mission.runtime.async_runtime import AsyncTaskRuntime
from fastsim_plugin_mission.runtime.compiler import compile_plugin_plan
from fastsim_plugin_mission.runtime.context import CompileStorage
from fastsim_plugin_mission.runtime.control import (
    LegacyPluginRuntimeContext,
    PlannerPort,
    PoseResolutionAdapterPort,
)
from fastsim_plugin_mission.runtime.errors import (
    PluginCompileError,
    PluginLifecycleError,
    PluginLifecycleErrorCode,
    RuntimeServiceError,
)
from fastsim_plugin_mission.runtime.launch import ScenarioLaunch, ScenarioMode
from fastsim_plugin_mission.runtime.metadata import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_mission.runtime.plan import FrozenPlanner, FrozenPluginPlan
from fastsim_plugin_mission.runtime.plan_codec import plugin_plan_from_dict, plugin_plan_to_dict
from fastsim_plugin_mission.runtime.runtime_store import ScenarioRuntimeStore
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.runtime.results import ExecutionStatus, TaskExecutionResult


class ScenarioPluginState(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    CANCELLED = "cancelled"
    STOPPED = "stopped"


class ScenarioPrepareStorage(Protocol):
    @property
    def launch(self) -> ScenarioLaunch: ...

    @property
    def command_groups(self) -> frozenset[str]: ...

    @property
    def observation_channels(self) -> frozenset[str]: ...

    @property
    def planner_dependencies(self) -> tuple[FrozenPlanner, ...]: ...

    @property
    def planner(self) -> PlannerPort: ...


class LegacyPluginPrepareContext(ScenarioPrepareStorage, Protocol):
    @property
    def poses(self) -> PoseResolutionAdapterPort: ...


class ScenarioPlugin:
    """Single-use compatibility engine for the FastSim Mission plugin."""

    def __init__(self) -> None:
        self._state = ScenarioPluginState.CREATED
        self._plan: FrozenPluginPlan | None = None
        self._runtime: AsyncTaskRuntime | None = None
        self._poses: PoseResolutionAdapterPort | None = None
        self._stop_result: Result[None, PluginLifecycleError] | None = None
        self._stop_lock = asyncio.Lock()

    @property
    def state(self) -> ScenarioPluginState:
        return self._state

    @property
    def plan(self) -> FrozenPluginPlan | None:
        return self._plan

    def compile(
        self,
        config: object,
        context: CompileStorage,
    ) -> Result[FrozenPluginPlan, PluginCompileError]:
        return compile_plugin_plan(config, context)

    async def prepare(
        self,
        context: LegacyPluginPrepareContext,
        plan: FrozenPluginPlan,
    ) -> Result[None, PluginLifecycleError]:
        prepared = await self.prepare_with_storage(context, plan)
        match prepared:
            case Err():
                return prepared
            case Ok():
                self._poses = context.poses
                return prepared

    async def prepare_with_storage(
        self,
        storage: ScenarioPrepareStorage,
        plan: FrozenPluginPlan,
    ) -> Result[None, PluginLifecycleError]:
        """Prepare the core without retaining a runtime adapter port."""

        if self._state is not ScenarioPluginState.CREATED:
            return self._error(
                PluginLifecycleErrorCode.INVALID_STATE,
                "ScenarioPlugin can be prepared only once",
                "lifecycle",
            )
        encoded = plugin_plan_to_dict(plan)
        match encoded:
            case Err(error):
                return self._error(
                    PluginLifecycleErrorCode.PLAN_INVALID,
                    f"{error.path}: {error.message}",
                    "plan",
                )
            case Ok(document):
                pass
        authenticated = plugin_plan_from_dict(document)
        match authenticated:
            case Err(error):
                return self._error(
                    PluginLifecycleErrorCode.PLAN_INVALID,
                    f"{error.path}: {error.message}",
                    "plan",
                )
            case Ok(locked_plan):
                pass
        launch = storage.launch
        if not isinstance(launch.mode, ScenarioMode):
            return self._error(
                PluginLifecycleErrorCode.LAUNCH_INVALID,
                "FastSim launch mode must be behaviour or evaluation",
                "launch",
            )
        if not isinstance(launch.scene, str) or not launch.scene.strip():
            return self._error(
                PluginLifecycleErrorCode.LAUNCH_INVALID,
                "FastSim launch scene must be a non-empty resource identity",
                "launch",
            )
        if launch.scene != locked_plan.scene:
            return self._error(
                PluginLifecycleErrorCode.SCENE_MISMATCH,
                "FastSim launch scene does not match the locked Scenario scene",
                "launch",
            )
        if launch.mode is ScenarioMode.EVALUATION:
            if locked_plan.evaluation is None:
                return self._error(
                    PluginLifecycleErrorCode.MODE_NOT_CONFIGURED,
                    "evaluation mode is not configured for this Scenario",
                    "launch",
                )
            return self._error(
                PluginLifecycleErrorCode.MODE_NOT_IMPLEMENTED,
                "evaluation mode is reserved but not implemented",
                "evaluation",
            )
        behaviour = locked_plan.behaviour
        if behaviour is None:
            return self._error(
                PluginLifecycleErrorCode.MODE_NOT_CONFIGURED,
                "behaviour mode is not configured for this Scenario",
                "launch",
            )
        missing_groups = tuple(
            sorted(
                set(behaviour.required_command_groups) - storage.command_groups
            )
        )
        if missing_groups:
            return self._error(
                PluginLifecycleErrorCode.PREPARE_FAILED,
                f"session does not grant command group {missing_groups[0]!r}",
                "session",
            )
        missing_channels = tuple(
            sorted(
                set(behaviour.required_observation_channels)
                - storage.observation_channels
            )
        )
        if missing_channels:
            return self._error(
                PluginLifecycleErrorCode.PREPARE_FAILED,
                f"session does not grant observation channel {missing_channels[0]!r}",
                "session",
            )
        if storage.planner_dependencies != behaviour.planners:
            return self._error(
                PluginLifecycleErrorCode.PREPARE_FAILED,
                "prepared Planner dependencies do not match the locked plan",
                "planner",
            )
        self._plan = locked_plan
        self._runtime = AsyncTaskRuntime(
            behaviour,
            storage.planner,
        )
        self._state = ScenarioPluginState.PREPARED
        return Ok(None)

    async def run(
        self,
        context: LegacyPluginRuntimeContext,
    ) -> Result[TaskExecutionResult, PluginLifecycleError]:
        poses = self._poses
        if poses is None:
            return self._error(
                PluginLifecycleErrorCode.INVALID_STATE,
                "ScenarioPlugin legacy adapter was not prepared",
                "lifecycle",
            )
        storage = build_legacy_runtime_store(context, poses)
        return await self.run_with_store(storage)

    async def run_with_store(
        self,
        storage: ScenarioRuntimeStore,
    ) -> Result[TaskExecutionResult, PluginLifecycleError]:
        """Run the prepared core against the project-owned storage boundary."""

        runtime = self._runtime
        if self._state is not ScenarioPluginState.PREPARED or runtime is None:
            return self._error(
                PluginLifecycleErrorCode.INVALID_STATE,
                "ScenarioPlugin must be prepared before run",
                "lifecycle",
            )
        self._state = ScenarioPluginState.RUNNING
        executed = await runtime.run(storage)
        match executed:
            case Err(error):
                self._state = ScenarioPluginState.FAILED
                return self._error(
                    PluginLifecycleErrorCode.RUN_FAILED,
                    error.message,
                    error.origin,
                )
            case Ok(result):
                if self._state is not ScenarioPluginState.STOPPED:
                    self._state = self._state_for_result(result.status)
                return Ok(result)

    async def stop(
        self,
        reason: str,
    ) -> Result[None, PluginLifecycleError]:
        async with self._stop_lock:
            if self._stop_result is not None:
                return self._stop_result
            return await self._stop_once(reason)

    async def _stop_once(
        self,
        reason: str,
    ) -> Result[None, PluginLifecycleError]:
        if self._state is ScenarioPluginState.STOPPED:
            self._stop_result = Ok(None)
            return self._stop_result
        runtime = self._runtime
        if runtime is not None:
            stopped = await runtime.stop(reason)
            match stopped:
                case Err(error):
                    lifecycle_error = self._error(
                        PluginLifecycleErrorCode.STOP_FAILED,
                        error.message,
                        error.origin,
                        cleanup_errors=error.cleanup_errors,
                    )
                    self._state = ScenarioPluginState.STOPPED
                    self._stop_result = lifecycle_error
                    return self._stop_result
                case Ok():
                    pass
        self._state = ScenarioPluginState.STOPPED
        self._stop_result = Ok(None)
        return self._stop_result

    def _error(
        self,
        code: PluginLifecycleErrorCode,
        message: str,
        origin: str,
        *,
        cleanup_errors: tuple[RuntimeServiceError, ...] = (),
    ) -> Err[PluginLifecycleError]:
        return Err(
            PluginLifecycleError(
                code=code,
                message=message,
                state=self._state.value,
                origin=origin,
                cleanup_errors=cleanup_errors,
            )
        )

    @staticmethod
    def _state_for_result(status: ExecutionStatus) -> ScenarioPluginState:
        if status is ExecutionStatus.SUCCEEDED:
            return ScenarioPluginState.SUCCEEDED
        if status is ExecutionStatus.CANCELLED:
            return ScenarioPluginState.CANCELLED
        return ScenarioPluginState.FAILED


PluginPrepareContext: TypeAlias = LegacyPluginPrepareContext


__all__ = [
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "LegacyPluginPrepareContext",
    "PluginPrepareContext",
    "ScenarioPlugin",
    "ScenarioPluginState",
    "ScenarioPrepareStorage",
]
