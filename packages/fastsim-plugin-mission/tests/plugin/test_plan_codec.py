from __future__ import annotations

from copy import deepcopy

from fastsim_plugin_mission.runtime import (
    PluginPlanErrorCode,
    compile_plugin_plan,
    plugin_plan_from_dict,
    plugin_plan_to_dict,
)
from fastsim_plugin_mission.task import Err, Ok
from tests.plugin.test_compiler import (
    DIRECT_JOINT_TASK,
    LOCAL_POSE_TASK,
    FakeCompileContext,
    config,
    locked_resource,
)

POSE_DOCUMENT = """\
- name: target
  position: [0.0, 0.0, 0.0]
  quaternion: [1.0, 0.0, 0.0, 0.0]
"""


def _locked_document() -> dict[str, object]:
    compiled = compile_plugin_plan(
        config(planner={"manipulation": "planner://arm"}),
        FakeCompileContext(locked_resource(DIRECT_JOINT_TASK)),
    )
    assert isinstance(compiled, Ok)
    encoded = plugin_plan_to_dict(compiled.value)
    assert isinstance(encoded, Ok)
    return encoded.value


def test_plugin_plan_round_trip_preserves_compiled_value() -> None:
    document = _locked_document()

    decoded = plugin_plan_from_dict(document)

    assert isinstance(decoded, Ok)
    reencoded = plugin_plan_to_dict(decoded.value)
    assert isinstance(reencoded, Ok)
    assert reencoded.value == document


def test_locked_plan_restores_local_pose_without_reading_source(tmp_path) -> None:
    pose_path = tmp_path / "missing-poses.yaml"
    pose_path.write_text(POSE_DOCUMENT, encoding="utf-8")
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"manipulation": "planner://arm"},
        ),
        FakeCompileContext(
            locked_resource(LOCAL_POSE_TASK, base_path=tmp_path),
        ),
    )
    assert isinstance(compiled, Ok)
    encoded = plugin_plan_to_dict(compiled.value)
    assert isinstance(encoded, Ok)
    pose_path.unlink()

    decoded = plugin_plan_from_dict(encoded.value)

    assert isinstance(decoded, Ok)
    assert decoded.value.behaviour is not None
    assert decoded.value.behaviour.task.pose_sets[0].entries[0].name == "target"
    assert decoded.value.behaviour.task.pose_sets[0].origin == str(pose_path)


def test_plugin_plan_rejects_digest_tampering() -> None:
    document = _locked_document()
    document["digest"] = "0" * 64

    result = plugin_plan_from_dict(document)

    assert isinstance(result, Err)
    assert result.error.code is PluginPlanErrorCode.DIGEST_MISMATCH
    assert result.error.path == "$.digest"


def test_plugin_plan_rejects_materialized_task_semantic_tampering() -> None:
    document = deepcopy(_locked_document())
    branch = document["behaviour"]
    assert isinstance(branch, dict)
    materialized = branch["materialized_task"]
    assert isinstance(materialized, dict)
    materialized["name"] = "different"

    result = plugin_plan_from_dict(document)

    assert isinstance(result, Err)
    assert result.error.code is PluginPlanErrorCode.INVALID_VALUE
    assert result.error.path == "$.behaviour.materialized_task"


def test_plugin_plan_rejects_unknown_and_missing_fields() -> None:
    unknown = _locked_document()
    unknown["extra"] = True
    missing = _locked_document()
    branch = missing["behaviour"]
    assert isinstance(branch, dict)
    del branch["program"]

    unknown_result = plugin_plan_from_dict(unknown)
    missing_result = plugin_plan_from_dict(missing)

    assert isinstance(unknown_result, Err)
    assert unknown_result.error.code is PluginPlanErrorCode.UNKNOWN_FIELD
    assert isinstance(missing_result, Err)
    assert missing_result.error.code is PluginPlanErrorCode.MISSING_FIELD


def test_plugin_plan_rejects_noncanonical_requirement_order() -> None:
    document = _locked_document()
    branch = document["behaviour"]
    assert isinstance(branch, dict)
    branch["required_command_groups"] = ["gripper", "arm"]

    result = plugin_plan_from_dict(document)

    assert isinstance(result, Err)
    assert result.error.code is PluginPlanErrorCode.INVALID_VALUE
    assert result.error.path == "$.behaviour.required_command_groups"
