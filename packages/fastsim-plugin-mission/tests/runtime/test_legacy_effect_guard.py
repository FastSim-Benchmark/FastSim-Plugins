from __future__ import annotations

import asyncio

from fastsim_plugin_mission.runtime import (
    AnnotationConfig,
    AsyncTaskRuntime,
    AsyncTaskRuntimeState,
    FrozenBehaviourPlan,
    FrozenProgram,
)
from fastsim_plugin_mission.task import Ok
from fastsim_plugin_mission.task.config import admit_task, task_from_dict
from fastsim_plugin_mission.task.runtime import (
    EngineState,
    ExecutionStatus,
    TaskExecutionEngine,
    TraceEventKind,
)

_ERROR_CODE = "EFFECT_ADAPTER_UNAVAILABLE"
_ERROR_MESSAGE = "Action 'fill_cup' declares fluid Motion 'dispense', but this runtime has no fluid Motion adapter"


class _CallTrap:
    def __init__(self) -> None:
        self.calls: list[str] = []

    def __getattr__(self, name: str) -> object:
        self.calls.append(name)
        raise AssertionError(f"unexpected legacy port call: {name}")


def _pose_motion() -> dict[str, object]:
    return {"robot": "robot",
        "kind": "pose",
        "ee": "arm",
        "target": {
            "name": "world_to_ee",
            "pose": {
                "source": "inline",
                "frame": "world",
                "data": [
                    {
                        "name": "candidate",
                        "position": [0.0, 0.0, 0.5],
                        "quaternion": [1.0, 0.0, 0.0, 0.0],
                    }
                ],
            },
            "trans": [],
        },
    }


def _task_document(*, renderer: str = "particle_emitter") -> dict[str, object]:
    dispense: dict[str, object] = {"robot": "robot",
        "kind": "fluid",
        "verification": "visual_only",
        "renderer": renderer,
        "fluid": "water",
    }
    if renderer == "particle_emitter":
        dispense["emitter"] = "fill_cup"
    else:
        dispense.update(
            {
                "source": {
                    "kind": "entity",
                    "entity": "faucet",
                    "position_m": [0.0, 0.0, -0.02],
                    "direction": [0.0, 0.0, -1.0],
                    "inherit_velocity": False,
                },
                "rate_ml_s": 40.0,
                "volume_ml": 20.0,
            }
        )
    return {
        "format_version": 1,
        "name": "legacy_effect_guard",
        "actions": [
            {
                "name": "move_first",
                "type": "move",
                "robot": "robot",
                "motions": {"move": _pose_motion()},
            },
            {
                "name": "fill_cup",
                "type": "fill",
                "robot": "robot",
                "motions": {
                    "pre_fill": None,
                    "fill": _pose_motion(),
                    "dispense": dispense,
                    "retreat": None,
                },
            },
        ],
    }


def _admitted_task(*, renderer: str = "particle_emitter"):
    decoded = task_from_dict(_task_document(renderer=renderer))
    assert isinstance(decoded, Ok)
    admitted = admit_task(decoded.value)
    assert isinstance(admitted, Ok)
    return admitted.value


def _frozen_plan() -> FrozenBehaviourPlan:
    return FrozenBehaviourPlan(
        schema_version=1,
        plugin_id="fastsim.mission",
        plugin_version="test",
        program=FrozenProgram(uri="memory://legacy-effect-guard", sha256="a" * 64),
        task=_admitted_task(),
        bindings=(),
        planners=(),
        annotations=AnnotationConfig(),
        required_command_groups=(),
        required_observation_channels=(),
        digest="b" * 64,
    )


def test_sync_engine_rejects_fluid_motion_before_any_action_or_snapshot() -> None:
    admitted = _admitted_task()
    simulator = _CallTrap()
    engine = TaskExecutionEngine(admitted, None, simulator)  # type: ignore[arg-type]

    result = engine.run()

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.FAILED
    assert result.value.actions == ()
    assert result.value.error_code == _ERROR_CODE
    assert result.value.message == _ERROR_MESSAGE
    assert [event.kind for event in result.value.trace] == [
        TraceEventKind.TASK_STARTED,
        TraceEventKind.TASK_FAILED,
    ]
    assert result.value.trace[-1].error_code == _ERROR_CODE
    assert result.value.trace[-1].message == _ERROR_MESSAGE
    assert engine.state is EngineState.FAILED
    assert simulator.calls == []


def test_sync_engine_also_rejects_visualization_overlay_fluid_motion_without_an_effect_adapter() -> None:
    admitted = _admitted_task(renderer="visualization_overlay")
    simulator = _CallTrap()
    engine = TaskExecutionEngine(admitted, None, simulator)  # type: ignore[arg-type]

    result = engine.run()

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.FAILED
    assert result.value.error_code == _ERROR_CODE
    assert result.value.message == _ERROR_MESSAGE
    assert simulator.calls == []


def test_async_runtime_rejects_fluid_motion_without_touching_planner_or_storage() -> None:
    planner = _CallTrap()
    storage = _CallTrap()
    runtime = AsyncTaskRuntime(_frozen_plan(), planner)  # type: ignore[arg-type]

    result = asyncio.run(runtime.run(storage))  # type: ignore[arg-type]

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.FAILED
    assert result.value.actions == ()
    assert result.value.error_code == _ERROR_CODE
    assert result.value.message == _ERROR_MESSAGE
    assert [event.kind for event in result.value.trace] == [
        TraceEventKind.TASK_STARTED,
        TraceEventKind.TASK_FAILED,
    ]
    assert result.value.trace[-1].error_code == _ERROR_CODE
    assert result.value.trace[-1].message == _ERROR_MESSAGE
    assert runtime.state is AsyncTaskRuntimeState.FAILED
    assert planner.calls == []
    assert storage.calls == []
