from __future__ import annotations

import asyncio
from dataclasses import dataclass, field, replace

from fastsim_plugin_mission.runtime import (
    ControlResult,
    ControlResultStatus,
    FrozenPlanner,
    PluginLifecycleErrorCode,
    ScenarioLaunch,
    ScenarioMode,
    ScenarioPlugin,
    ScenarioPluginState,
    compile_plugin_plan,
)
from fastsim_plugin_mission.runtime.adapters import build_legacy_runtime_store
from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.ports import RetryHint
from fastsim_plugin_mission.task.runtime import ExecutionStatus
from tests.plugin.test_async_runtime import (
    FakeControls,
    FakeObservations,
    FakePlanner,
    FakePoses,
    FakeRuntimeContext,
    direct_plan,
    observation,
    terminal,
)
from tests.plugin.test_compiler import (
    DIRECT_JOINT_TASK,
    FakeCompileContext,
    locked_resource,
)


@dataclass(frozen=True)
class FakePrepareContext:
    command_groups: frozenset[str]
    observation_channels: frozenset[str]
    planner_dependencies: tuple[FrozenPlanner, ...] = ()
    planner: FakePlanner = field(default_factory=FakePlanner)
    poses: FakePoses = field(default_factory=FakePoses)
    launch: ScenarioLaunch = field(
        default_factory=lambda: ScenarioLaunch(
            ScenarioMode.BEHAVIOUR,
            "asset://scenes/test",
        )
    )


@dataclass(frozen=True)
class FakePrepareStorage:
    command_groups: frozenset[str]
    observation_channels: frozenset[str]
    planner_dependencies: tuple[FrozenPlanner, ...]
    planner: FakePlanner = field(default_factory=FakePlanner)
    launch: ScenarioLaunch = field(
        default_factory=lambda: ScenarioLaunch(
            ScenarioMode.BEHAVIOUR,
            "asset://scenes/test",
        )
    )


def prepare_context(plan) -> FakePrepareContext:
    assert plan.behaviour is not None
    branch = plan.behaviour
    return FakePrepareContext(
        frozenset(branch.required_command_groups),
        frozenset(branch.required_observation_channels),
        branch.planners,
    )


def prepare_storage(plan) -> FakePrepareStorage:
    assert plan.behaviour is not None
    branch = plan.behaviour
    return FakePrepareStorage(
        frozenset(branch.required_command_groups),
        frozenset(branch.required_observation_channels),
        branch.planners,
    )


def test_scenario_runs_one_authenticated_plan() -> None:
    plan = direct_plan()
    plugin = ScenarioPlugin()
    runtime_context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([terminal(ControlResultStatus.SUCCEEDED)]),
    )

    prepared = asyncio.run(
        plugin.prepare_with_storage(prepare_storage(plan), plan)
    )
    storage = build_legacy_runtime_store(runtime_context, FakePoses())
    result = asyncio.run(plugin.run_with_store(storage))
    second = asyncio.run(plugin.run_with_store(storage))

    assert isinstance(prepared, Ok)
    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.SUCCEEDED
    assert plugin.state is ScenarioPluginState.SUCCEEDED
    assert plugin.plan == plan
    assert isinstance(second, Err)
    assert second.error.code is PluginLifecycleErrorCode.INVALID_STATE


def test_scenario_rejects_tampered_plan_during_prepare() -> None:
    plan = direct_plan()
    plugin = ScenarioPlugin()

    result = asyncio.run(
        plugin.prepare(
            prepare_context(plan),
            replace(plan, digest="0" * 64),
        )
    )

    assert isinstance(result, Err)
    assert result.error.code is PluginLifecycleErrorCode.PLAN_INVALID
    assert result.error.origin == "plan"
    assert plugin.state is ScenarioPluginState.CREATED


def test_scenario_checks_session_grants_before_runtime() -> None:
    plan = direct_plan()
    assert plan.behaviour is not None
    branch = plan.behaviour
    missing_group = FakePrepareContext(
        frozenset({"arm"}),
        frozenset(branch.required_observation_channels),
    )
    missing_channel = FakePrepareContext(
        frozenset(branch.required_command_groups),
        frozenset({"robot.joint_position"}),
    )

    group_result = asyncio.run(ScenarioPlugin().prepare(missing_group, plan))
    channel_result = asyncio.run(
        ScenarioPlugin().prepare(missing_channel, plan)
    )

    assert isinstance(group_result, Err)
    assert group_result.error.code is PluginLifecycleErrorCode.PREPARE_FAILED
    assert group_result.error.origin == "session"
    assert "gripper" in group_result.error.message
    assert isinstance(channel_result, Err)
    assert channel_result.error.code is PluginLifecycleErrorCode.PREPARE_FAILED
    assert channel_result.error.origin == "session"


def test_scenario_checks_prepared_planner_lock() -> None:
    plan = direct_plan()
    assert plan.behaviour is not None
    branch = plan.behaviour
    context = FakePrepareContext(
        frozenset(branch.required_command_groups),
        frozenset(branch.required_observation_channels),
        (
            FrozenPlanner(
                "manipulation",
                "planner://other",
                "1.0.0",
                "a" * 64,
            ),
        ),
    )

    result = asyncio.run(ScenarioPlugin().prepare(context, plan))

    assert isinstance(result, Err)
    assert result.error.code is PluginLifecycleErrorCode.PREPARE_FAILED
    assert result.error.origin == "planner"


def test_scenario_prepare_and_stop_are_single_use_and_idempotent() -> None:
    plan = direct_plan()
    plugin = ScenarioPlugin()

    first = asyncio.run(plugin.prepare(prepare_context(plan), plan))
    second = asyncio.run(plugin.prepare(prepare_context(plan), plan))
    stopped = asyncio.run(plugin.stop("host shutdown"))
    stopped_again = asyncio.run(plugin.stop("host shutdown"))

    assert isinstance(first, Ok)
    assert isinstance(second, Err)
    assert second.error.code is PluginLifecycleErrorCode.INVALID_STATE
    assert isinstance(stopped, Ok)
    assert isinstance(stopped_again, Ok)
    assert plugin.state is ScenarioPluginState.STOPPED


def test_scenario_cannot_run_before_prepare() -> None:
    plugin = ScenarioPlugin()
    context = FakeRuntimeContext(
        observations=FakeObservations([]),
        controls=FakeControls([]),
    )

    result = asyncio.run(plugin.run(context))

    assert isinstance(result, Err)
    assert result.error.code is PluginLifecycleErrorCode.INVALID_STATE
    assert result.error.state == ScenarioPluginState.CREATED.value


def test_scenario_prepare_rejects_fast_sim_scene_mismatch() -> None:
    plan = direct_plan()
    context = replace(
        prepare_context(plan),
        launch=ScenarioLaunch(ScenarioMode.BEHAVIOUR, "asset://other"),
    )

    result = asyncio.run(ScenarioPlugin().prepare(context, plan))

    assert isinstance(result, Err)
    assert result.error.code is PluginLifecycleErrorCode.SCENE_MISMATCH


def test_scenario_prepare_rejects_unknown_launch_mode() -> None:
    plan = direct_plan()
    context = replace(
        prepare_context(plan),
        launch=ScenarioLaunch("unknown", plan.scene),  # type: ignore[arg-type]
    )

    result = asyncio.run(ScenarioPlugin().prepare(context, plan))

    assert isinstance(result, Err)
    assert result.error.code is PluginLifecycleErrorCode.LAUNCH_INVALID


def test_scenario_prepare_rejects_unconfigured_selected_mode() -> None:
    plan = direct_plan()
    context = replace(
        prepare_context(plan),
        launch=ScenarioLaunch(ScenarioMode.EVALUATION, plan.scene),
    )

    result = asyncio.run(ScenarioPlugin().prepare(context, plan))

    assert isinstance(result, Err)
    assert result.error.code is PluginLifecycleErrorCode.MODE_NOT_CONFIGURED


def test_scenario_evaluation_mode_is_explicitly_reserved() -> None:
    compiled = compile_plugin_plan(
        {
            "scenario": {
                "format_version": 1,
                "scene": "asset://scenes/evaluation",
                "evaluation": {
                    "format_version": 1,
                    "spec": "benchmark://pick-v1",
                },
            }
        },
        FakeCompileContext(locked_resource(DIRECT_JOINT_TASK)),
    )
    assert isinstance(compiled, Ok)
    context = FakePrepareContext(
        frozenset(),
        frozenset(),
        launch=ScenarioLaunch(ScenarioMode.EVALUATION, compiled.value.scene),
    )

    result = asyncio.run(ScenarioPlugin().prepare(context, compiled.value))

    assert isinstance(result, Err)
    assert result.error.code is PluginLifecycleErrorCode.MODE_NOT_IMPLEMENTED
    assert result.error.origin == "evaluation"


def test_scenario_stop_cancels_active_ticket_and_remains_stopped() -> None:
    async def scenario():
        class BlockingControls(FakeControls):
            def __init__(self) -> None:
                super().__init__([])
                self.started = asyncio.Event()
                self.released = asyncio.Event()

            async def wait(self, ticket):
                self.started.set()
                await self.released.wait()
                return Ok(
                    ControlResult(
                        ticket_id=ticket.id,
                        status=ControlResultStatus.CANCELLED,
                        state_revision=2,
                        retry_hint=RetryHint.DO_NOT_RETRY,
                        error_code="HOST_STOPPED",
                    )
                )

            async def cancel(self, ticket, behavior):
                self.cancelled.append((ticket.id, behavior))
                self.released.set()
                return Ok(None)

        plan = direct_plan()
        plugin = ScenarioPlugin()
        prepared = await plugin.prepare(prepare_context(plan), plan)
        controls = BlockingControls()
        context = FakeRuntimeContext(
            observations=FakeObservations([observation(1)]),
            controls=controls,
        )
        running = asyncio.create_task(plugin.run(context))
        await controls.started.wait()
        stopped = await plugin.stop("host shutdown")
        stopped_again = await plugin.stop("host shutdown")
        result = await running
        return plugin, controls, prepared, stopped, stopped_again, result

    plugin, controls, prepared, stopped, stopped_again, result = asyncio.run(
        scenario()
    )

    assert isinstance(prepared, Ok)
    assert isinstance(stopped, Err)
    assert stopped.error.code is PluginLifecycleErrorCode.STOP_FAILED
    assert "cannot query a terminal outcome" in stopped.error.message
    assert stopped.error.cleanup_errors[0].reconcile_required
    assert stopped_again == stopped
    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.CANCELLED
    assert controls.cancelled == [("ticket-1", "hold")]
    assert plugin.state is ScenarioPluginState.STOPPED
