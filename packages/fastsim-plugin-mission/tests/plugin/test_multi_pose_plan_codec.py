import asyncio
from copy import deepcopy
from dataclasses import replace

import pytest

from fastsim_plugin_mission.runtime import (
    AsyncTaskRuntime,
    PluginPlanErrorCode,
    compile_plugin_plan,
    plugin_plan_from_dict,
    plugin_plan_to_dict,
)
from fastsim_plugin_mission.task import (
    ActionConfig,
    ActionType,
    Err,
    ExecutionStatus,
    MotionKind,
    MultiPoseMotion,
    Ok,
    PoseConfig,
    PoseFrame,
    PoseSource,
    PoseTarget,
    RetryPolicy,
    SnapshotPolicy,
    TaskConfig,
    TaskPolicy,
    dumps_task,
)
from fastsim_plugin_mission.task.config import SerializationFormat
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints
from tests.plugin.test_async_runtime import (
    FakeControls,
    FakeObservations,
    FakePlanner,
    FakeRuntimeContext,
    observation,
    runtime_store,
)
from tests.plugin.test_compiler import FakeCompileContext, config, locked_resource


def _document(tmp_path, *, planner=True, object_frames=False):
    targets = {}
    for index, ee in enumerate(("left", "right")):
        (tmp_path / f"{ee}.yaml").write_text(
            f"- name: {ee}\n  position: [{index}.0, 0.0, 0.3]\n  quaternion: [1.0, 0.0, 0.0, 0.0]\n",
            encoding="utf-8",
        )
        targets[ee] = PoseTarget(
            f"world_to_{ee}",
            PoseConfig(PoseSource.LOCAL, PoseFrame.OBJECT if object_frames else PoseFrame.WORLD,
                       f"{ee}.yaml", object=f"object_{ee}" if object_frames else None),
        )
    task = TaskConfig(1, "dual", (ActionConfig(
        "move", ActionType.CUSTOM, "robot",
        (MultiPoseMotion("move", MotionKind.MULTI_POSE, "robot", targets, "default",
                         constraints=MotionConstraints({"limits": {"velocity": 0.1}})),),
    ),), policy=TaskPolicy(retry=RetryPolicy(max_attempts=1), snapshot=SnapshotPolicy(enabled=False)))
    encoded = dumps_task(task, SerializationFormat.YAML)
    assert isinstance(encoded, Ok)
    kwargs = {"planner": {"manipulation": "planner://arm"}} if planner else {}
    if object_frames:
        kwargs["bindings"] = {f"object_{ee}": f"object_{ee}" for ee in ("left", "right")}
    return compile_plugin_plan(
        config(**kwargs), FakeCompileContext(locked_resource(encoded.value, base_path=tmp_path)),
    )


def _locked(tmp_path):
    compiled = _document(tmp_path)
    assert isinstance(compiled, Ok), compiled
    encoded = plugin_plan_to_dict(compiled.value)
    assert isinstance(encoded, Ok), encoded
    return encoded.value


def test_plan_restores_each_ee_source_without_reopening_local_files(tmp_path):
    document = _locked(tmp_path)
    branch = document["behaviour"]
    assert {item["ee"] for item in branch["pose_sources"]} == {"left", "right"}
    for ee in ("left", "right"):
        (tmp_path / f"{ee}.yaml").unlink()
    restored = plugin_plan_from_dict(document)
    assert isinstance(restored, Ok), restored
    sets = {item.ee: item for item in restored.value.behaviour.task.pose_sets}
    assert set(sets) == {"left", "right"}
    for ee, pose_set in sets.items():
        assert pose_set.origin == str(tmp_path / f"{ee}.yaml")
        assert pose_set.source is PoseSource.LOCAL
        assert pose_set.entries[0].name == ee
    reencoded = plugin_plan_to_dict(restored.value)
    assert isinstance(reencoded, Ok) and reencoded.value == document


@pytest.mark.parametrize("change", ["missing_ee", "duplicate_ee", "unknown_ee", "null_ee"])
def test_plan_rejects_lost_or_ambiguous_ee_source_identity(tmp_path, change):
    document = _locked(tmp_path)
    sources = document["behaviour"]["pose_sources"]
    if change == "missing_ee":
        del sources[0]["ee"]
    elif change == "duplicate_ee":
        sources[0]["ee"] = sources[1]["ee"]
    elif change == "unknown_ee":
        sources[0]["ee"] = "missing"
    else:
        sources[0]["ee"] = None
    result = plugin_plan_from_dict(document)
    assert isinstance(result, Err) and result.error.code is PluginPlanErrorCode.INVALID_VALUE


def test_materialized_multi_pose_rejects_external_source_before_any_read(tmp_path):
    document = _locked(tmp_path)
    materialized = document["behaviour"]["materialized_task"]
    target = materialized["actions"][0]["motions"]["move"]["targets"]["left"]
    target["pose"] = {"source": "local", "frame": "world", "data": "absent.yaml"}
    result = plugin_plan_from_dict(document)
    assert isinstance(result, Err) and result.error.code is PluginPlanErrorCode.INVALID_VALUE
    assert result.error.path == "$.behaviour.materialized_task"


def test_multi_pose_compile_requires_manipulation_dependency_and_binds_every_object(tmp_path):
    missing = _document(tmp_path, planner=False)
    assert isinstance(missing, Err)
    compiled = _document(tmp_path, object_frames=True)
    assert isinstance(compiled, Ok), compiled
    names = {item.logical_name for item in compiled.value.behaviour.bindings}
    assert {"object_left", "object_right"} <= names


def test_plan_rejects_multi_pose_target_or_source_tampering(tmp_path):
    document = _locked(tmp_path)
    for tamper in ("target", "source"):
        changed = deepcopy(document)
        branch = changed["behaviour"]
        if tamper == "target":
            target = branch["materialized_task"]["actions"][0]["motions"]["move"]["targets"]["right"]
            target["pose"]["data"][0]["position"][0] += 1.0
        else:
            branch["pose_sources"][0]["origin"] = "different.yaml"
        result = plugin_plan_from_dict(changed)
        assert isinstance(result, Err) and result.error.code is PluginPlanErrorCode.DIGEST_MISMATCH


def test_materialization_preserves_motion_constraints(tmp_path):
    compiled = _document(tmp_path)
    assert isinstance(compiled, Ok)
    plan = compiled.value.behaviour
    motion = plan.task.task.actions[0].motion_list[0]
    assert isinstance(motion, MultiPoseMotion)
    # Replacing only pose payloads must retain the complete Motion DTO.
    from fastsim_plugin_mission.runtime.plan_codec import _materialized_task

    lookup = {(item.action_name, item.motion_name, item.ee): item for item in plan.task.pose_sets}
    materialized = _materialized_task(plan.task.task, lookup)
    restored = materialized.actions[0].motion_list[0]
    assert replace(restored, targets=motion.targets) == motion


def test_retained_async_runtime_explicitly_rejects_multi_pose_without_partial_control(tmp_path):
    compiled = _document(tmp_path)
    assert isinstance(compiled, Ok)
    planner = FakePlanner()
    runtime = AsyncTaskRuntime(compiled.value.behaviour, planner)
    context = FakeRuntimeContext(observations=FakeObservations([observation(1)]), controls=FakeControls([]))
    result = asyncio.run(runtime.run(runtime_store(context)))
    assert isinstance(result, Ok) and result.value.status is ExecutionStatus.FAILED
    assert result.value.error_code == "MULTI_EE_CAPTURE_REQUIRED"
    assert not planner.pose_candidates and not context.controls.chunks
