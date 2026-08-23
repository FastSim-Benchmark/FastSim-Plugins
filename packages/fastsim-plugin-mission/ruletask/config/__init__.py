"""Canonical task configuration and serialization helpers."""

from typing import cast

from ruletask.config.document import (
    SerializationFormat,
    dump_document,
    load_document,
    parse_document,
    validate_task_envelope,
)
from ruletask.config.enums import ActionType
from ruletask.config.models import ActionConfig, TaskConfig
from ruletask.config.policy import (
    RetryPolicy,
    SnapshotPolicy,
    TaskPolicy,
    policy_from_dict,
    policy_to_dict,
)

__all__ = [
    "ActionConfig",
    "ActionType",
    "AdmittedPoseBinding",
    "AdmittedPoseSet",
    "AdmittedTask",
    "RetryPolicy",
    "RemotePoseLoader",
    "SerializationFormat",
    "SnapshotPolicy",
    "TaskCodec",
    "TaskConfig",
    "TaskPolicy",
    "dump_document",
    "dumps_task",
    "admit_task",
    "load_document",
    "load_task",
    "load_and_admit_task",
    "loads_task",
    "parse_document",
    "policy_from_dict",
    "policy_to_dict",
    "task_from_dict",
    "task_to_dict",
    "validate_task_envelope",
]


def __getattr__(name: str) -> object:
    if name in {
        "TaskCodec",
        "dumps_task",
        "load_task",
        "loads_task",
        "task_from_dict",
        "task_to_dict",
        "AdmittedPoseBinding",
        "AdmittedPoseSet",
        "AdmittedTask",
        "RemotePoseLoader",
        "admit_task",
        "load_and_admit_task",
    }:
        if name in {
            "AdmittedPoseBinding",
            "AdmittedPoseSet",
            "AdmittedTask",
            "RemotePoseLoader",
            "admit_task",
            "load_and_admit_task",
        }:
            from ruletask.config import admission

            return cast(object, getattr(admission, name))
        from ruletask.config import codec

        return cast(object, getattr(codec, name))
    raise AttributeError(name)
