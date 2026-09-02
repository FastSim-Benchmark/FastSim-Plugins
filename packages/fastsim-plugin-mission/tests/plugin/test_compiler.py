from __future__ import annotations

import hashlib
from dataclasses import dataclass, field
from pathlib import Path

import pytest

from fastsim_plugin_mission.runtime import (
    CompileServiceError,
    LockedPlannerDependency,
    LockedTextResource,
    PluginCapability,
    PluginCompileErrorCode,
    ResolvedSceneEntity,
    compile_plugin_plan,
)
from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.config import SerializationFormat
from fastsim_plugin_mission.task.errors import ConfigurationError

DIRECT_JOINT_TASK = """\
format_version: 1
name: direct_joint
actions:
  - name: move_arm
    type: move_to_joint_state
    robot: robot
    motions:
      move:
        kind: joints
        arm: arm
        joints:
          j1: 0.5
policy:
  retry:
    max_attempts: 1
  snapshot:
    enabled: false
"""


OBJECT_TASK = """\
format_version: 1
name: object_pose
actions:
  - name: move_to_object
    type: move
    robot: robot
    motions:
      move:
        kind: pose
        arm: arm
        solver_profile: default
        target:
          name: world_to_ee
          pose:
            source: inline
            frame: object
            object: cube
            data:
              - name: target
                position: [0.0, 0.0, 0.0]
                quaternion: [1.0, 0.0, 0.0, 0.0]
          trans: []
policy:
  retry:
    max_attempts: 1
  snapshot:
    enabled: false
"""


LOCAL_POSE_TASK = OBJECT_TASK.replace(
    (
        "source: inline\n            frame: object\n            object: cube\n            data:\n"
        "              - name: target\n                position: [0.0, 0.0, 0.0]\n"
        "                quaternion: [1.0, 0.0, 0.0, 0.0]"
    ),
    "source: local\n            frame: object\n            object: cube\n            data: missing-poses.yaml",
)


DIRECT_POSE_TASK = OBJECT_TASK.replace("        solver_profile: default\n", "")


ATTACHMENT_TASK = """\
format_version: 1
name: release_object
actions:
  - name: detach
    type: physical_attachment
    robot: robot
    motions:
      change:
        kind: physical_attachment
        arm: arm
        operation: detach
        object: cube
policy:
  retry:
    max_attempts: 1
  snapshot:
    enabled: false
"""


NAVIGATION_TASK = """\
format_version: 1
name: navigate
actions:
  - name: navigate
    type: navigate
    robot: robot
    motions:
      navigate:
        kind: navigation
        pose:
          x: 1.0
          y: 2.0
          yaw: 0.0
policy:
  retry:
    max_attempts: 1
  snapshot:
    enabled: false
"""


def locked_resource(
    text: str,
    *,
    uri: str = "task.yaml",
    digest: str | None = None,
    base_path: Path | None = None,
) -> LockedTextResource:
    return LockedTextResource(
        uri=uri,
        text=text,
        sha256=digest or hashlib.sha256(text.encode("utf-8")).hexdigest(),
        format=SerializationFormat.YAML,
        base_path=base_path,
    )


@dataclass
class FakeCompileContext:
    resource: LockedTextResource
    capabilities: frozenset[PluginCapability] = frozenset()
    resource_error: CompileServiceError | None = None
    entity_errors: dict[str, CompileServiceError] = field(default_factory=dict)
    robot_error: CompileServiceError | None = None
    planner_error: CompileServiceError | None = None
    planner_identity_override: str | None = None

    def load_text_resource(self, uri: str):
        if self.resource_error is not None:
            return Err(self.resource_error)
        return Ok(self.resource)

    def resolve_scene_entity(self, reference: str):
        if reference in self.entity_errors:
            return Err(self.entity_errors[reference])
        return Ok(ResolvedSceneEntity(reference, f"entity:{reference}"))

    def resolve_robot(self, logical_name: str):
        if self.robot_error is not None:
            return Err(self.robot_error)
        return Ok(ResolvedSceneEntity(logical_name, f"robot:{logical_name}"))

    def lock_planner(self, identity: str):
        if self.planner_error is not None:
            return Err(self.planner_error)
        return Ok(
            LockedPlannerDependency(
                self.planner_identity_override or identity,
                "1.0.0",
                "a" * 64,
            )
        )


def config(**overrides: object) -> dict[str, object]:
    behaviour: dict[str, object] = {
        "program": "task.yaml",
        "bindings": {"unused": "unused"},
    }
    behaviour.update(overrides)
    return {
        "scenario": {
            "format_version": 1,
            "scene": "asset://scenes/test",
            "behaviour": behaviour,
        }
    }


def behaviour(plan):
    assert plan.behaviour is not None
    return plan.behaviour


def test_compile_plugin_plan_is_deterministic_and_locks_dependencies() -> None:
    context = FakeCompileContext(locked_resource(DIRECT_JOINT_TASK))
    raw = config(planner={"manipulation": "planner://arm"})

    first = compile_plugin_plan(raw, context)
    second = compile_plugin_plan(raw, context)

    assert isinstance(first, Ok)
    assert isinstance(second, Ok)
    assert first.value == second.value
    assert first.value.digest == second.value.digest
    assert len(first.value.digest) == 64
    branch = behaviour(first.value)
    assert branch.task.task.name == "direct_joint"
    assert branch.planners[0].identity == "planner://arm"
    assert {binding.role for binding in branch.bindings} == {"entity", "robot"}
    assert branch.required_command_groups == ("arm", "gripper")


def test_compile_evaluation_only_does_not_load_behaviour_resources() -> None:
    @dataclass
    class EvaluationOnlyContext(FakeCompileContext):
        def load_text_resource(self, uri: str):
            raise AssertionError("evaluation-only compilation loaded a Task")

    result = compile_plugin_plan(
        {
            "scenario": {
                "format_version": 1,
                "scene": "asset://scenes/evaluation",
                "evaluation": {
                    "format_version": 1,
                    "spec": "benchmark://manipulation/pick-v1",
                },
            }
        },
        EvaluationOnlyContext(locked_resource(DIRECT_JOINT_TASK)),
    )

    assert isinstance(result, Ok)
    assert result.value.behaviour is None
    assert result.value.evaluation is not None
    assert result.value.evaluation.spec == "benchmark://manipulation/pick-v1"


def test_compile_both_modes_keeps_independent_frozen_branches() -> None:
    raw = config()
    scenario = raw["scenario"]
    assert isinstance(scenario, dict)
    scenario["evaluation"] = {
        "format_version": 1,
        "spec": "benchmark://manipulation/pick-v1",
    }

    result = compile_plugin_plan(
        raw,
        FakeCompileContext(locked_resource(DIRECT_JOINT_TASK)),
    )

    assert isinstance(result, Ok)
    assert result.value.behaviour is not None
    assert result.value.evaluation is not None


def test_compile_plugin_plan_resolves_task_object_binding() -> None:
    context = FakeCompileContext(locked_resource(OBJECT_TASK))

    result = compile_plugin_plan(
        config(
            bindings={"cube": "scene-cube"},
            planner={"manipulation": "planner://arm"},
        ),
        context,
    )

    assert isinstance(result, Ok)
    branch = behaviour(result.value)
    assert branch.bindings[0].logical_name == "cube"
    assert branch.bindings[0].entity_id == "entity:scene-cube"


@pytest.mark.parametrize(
    ("raw", "context", "code"),
    [
        (
            {"program": "task.yaml"},
            FakeCompileContext(locked_resource(DIRECT_JOINT_TASK)),
            PluginCompileErrorCode.CONFIGURATION_INVALID,
        ),
        (
            config(),
            FakeCompileContext(
                locked_resource(DIRECT_JOINT_TASK),
                resource_error=CompileServiceError("missing", "resource missing"),
            ),
            PluginCompileErrorCode.RESOURCE_UNAVAILABLE,
        ),
        (
            config(),
            FakeCompileContext(locked_resource(DIRECT_JOINT_TASK, uri="other.yaml")),
            PluginCompileErrorCode.RESOURCE_UNAVAILABLE,
        ),
        (
            config(),
            FakeCompileContext(locked_resource(DIRECT_JOINT_TASK, digest="0" * 64)),
            PluginCompileErrorCode.RESOURCE_DIGEST_MISMATCH,
        ),
        (
            config(),
            FakeCompileContext(locked_resource("not: [valid")),
            PluginCompileErrorCode.TASK_INVALID,
        ),
        (
            config(bindings={"unused": "bad"}),
            FakeCompileContext(
                locked_resource(DIRECT_JOINT_TASK),
                entity_errors={"bad": CompileServiceError("missing", "entity missing")},
            ),
            PluginCompileErrorCode.BINDING_INVALID,
        ),
        (
            config(),
            FakeCompileContext(
                locked_resource(DIRECT_JOINT_TASK),
                robot_error=CompileServiceError("missing", "robot missing"),
            ),
            PluginCompileErrorCode.BINDING_INVALID,
        ),
        (
            config(planner={"manipulation": "planner://arm"}),
            FakeCompileContext(
                locked_resource(DIRECT_JOINT_TASK),
                planner_error=CompileServiceError("missing", "planner missing"),
            ),
            PluginCompileErrorCode.DEPENDENCY_UNAVAILABLE,
        ),
        (
            config(planner={"manipulation": "planner://arm"}),
            FakeCompileContext(
                locked_resource(DIRECT_JOINT_TASK),
                planner_identity_override="planner://other",
            ),
            PluginCompileErrorCode.DEPENDENCY_UNAVAILABLE,
        ),
    ],
)
def test_compile_plugin_plan_translates_boundary_failures(
    raw: object,
    context: FakeCompileContext,
    code: PluginCompileErrorCode,
) -> None:
    result = compile_plugin_plan(raw, context)

    assert isinstance(result, Err)
    assert result.error.code is code


def test_compile_plugin_plan_rejects_missing_task_object_binding() -> None:
    result = compile_plugin_plan(
        config(),
        FakeCompileContext(locked_resource(OBJECT_TASK)),
    )

    assert isinstance(result, Err)
    assert result.error.code is PluginCompileErrorCode.BINDING_MISSING
    assert result.error.path == "$.scenario.behaviour.bindings.cube"


@pytest.mark.parametrize(
    ("task", "planner_path"),
    [
        (OBJECT_TASK, "$.scenario.behaviour.planner.manipulation"),
        (
            NAVIGATION_TASK.replace(
                "kind: navigation\n        pose:",
                "kind: navigation\n        solver_profile: default\n        pose:",
            ),
            "$.scenario.behaviour.planner.navigation",
        ),
    ],
)
def test_compile_plugin_plan_requires_locked_planner_for_profiled_motion(
    task: str,
    planner_path: str,
) -> None:
    capabilities = (
        frozenset({PluginCapability.NAVIGATION_PATH_COMMAND})
        if "navigation" in planner_path
        else frozenset()
    )
    bindings = {"cube": "cube"} if task == OBJECT_TASK else {"unused": "unused"}

    result = compile_plugin_plan(
        config(bindings=bindings),
        FakeCompileContext(
            locked_resource(task),
            capabilities=capabilities,
        ),
    )

    assert isinstance(result, Err)
    assert result.error.code is PluginCompileErrorCode.DEPENDENCY_UNAVAILABLE
    assert result.error.path == planner_path


def test_compile_plugin_plan_rejects_unavailable_runtime_capability() -> None:
    task_with_snapshot = DIRECT_JOINT_TASK.replace("enabled: false", "enabled: true")
    result = compile_plugin_plan(
        config(),
        FakeCompileContext(locked_resource(task_with_snapshot)),
    )

    assert isinstance(result, Err)
    assert result.error.code is PluginCompileErrorCode.CAPABILITY_UNAVAILABLE
    assert "snapshot_restore" in result.error.message


def test_compile_plugin_plan_accepts_declared_runtime_capability() -> None:
    task_with_snapshot = DIRECT_JOINT_TASK.replace("enabled: false", "enabled: true")
    result = compile_plugin_plan(
        config(),
        FakeCompileContext(
            locked_resource(task_with_snapshot),
            capabilities=frozenset({PluginCapability.SNAPSHOT_RESTORE}),
        ),
    )

    assert isinstance(result, Ok)


@pytest.mark.parametrize(
    ("task", "bindings", "capability"),
    [
        (
            DIRECT_POSE_TASK,
            {"cube": "cube"},
            PluginCapability.ABSOLUTE_EE_POSE_COMMAND,
        ),
        (
            ATTACHMENT_TASK,
            {"cube": "cube"},
            PluginCapability.ATTACHMENT_COMMAND,
        ),
        (
            NAVIGATION_TASK,
            {"unused": "unused"},
            PluginCapability.NAVIGATION_GOAL_COMMAND,
        ),
        (
            NAVIGATION_TASK.replace(
                "kind: navigation\n        pose:",
                "kind: navigation\n        solver_profile: default\n        pose:",
            ),
            {"unused": "unused"},
            PluginCapability.NAVIGATION_PATH_COMMAND,
        ),
    ],
)
def test_compile_plugin_plan_gates_each_control_capability(
    task: str,
    bindings: dict[str, str],
    capability: PluginCapability,
) -> None:
    planner = (
        {"navigation": "planner://nav"}
        if capability is PluginCapability.NAVIGATION_PATH_COMMAND
        else {}
    )
    missing = compile_plugin_plan(
        config(bindings=bindings, planner=planner),
        FakeCompileContext(locked_resource(task)),
    )
    available = compile_plugin_plan(
        config(bindings=bindings, planner=planner),
        FakeCompileContext(
            locked_resource(task),
            capabilities=frozenset({capability}),
        ),
    )

    assert isinstance(missing, Err)
    assert missing.error.code is PluginCompileErrorCode.CAPABILITY_UNAVAILABLE
    assert capability.value in missing.error.message
    assert isinstance(available, Ok)
    if capability in {
        PluginCapability.NAVIGATION_GOAL_COMMAND,
        PluginCapability.NAVIGATION_PATH_COMMAND,
    }:
        branch = behaviour(available.value)
        assert "base" in branch.required_command_groups
        assert "robot.base_pose" in branch.required_observation_channels


def test_compile_plugin_plan_translates_pose_admission_failure(tmp_path: Path) -> None:
    result = compile_plugin_plan(
        config(bindings={"cube": "cube"}),
        FakeCompileContext(
            locked_resource(LOCAL_POSE_TASK, base_path=tmp_path),
        ),
    )

    assert isinstance(result, Err)
    assert result.error.code is PluginCompileErrorCode.TASK_ADMISSION_FAILED


def test_compile_plugin_plan_translates_unexpected_encoding_failure(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    import fastsim_plugin_mission.runtime.compiler as compiler

    monkeypatch.setattr(
        compiler,
        "task_to_dict",
        lambda _task: Err(ConfigurationError("$", "cannot encode")),
    )

    result = compile_plugin_plan(
        config(),
        FakeCompileContext(locked_resource(DIRECT_JOINT_TASK)),
    )

    assert isinstance(result, Err)
    assert result.error.code is PluginCompileErrorCode.PLAN_ENCODING_FAILED
