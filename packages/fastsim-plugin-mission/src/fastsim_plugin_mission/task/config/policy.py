"""Task-scoped retry and snapshot configuration."""

from __future__ import annotations

from dataclasses import dataclass, field

from fastsim_plugin_mission.task.config._validation import (
    as_bool,
    as_int,
    as_mapping,
    child_path,
    reject_unknown_fields,
)
from fastsim_plugin_mission.task.errors import ConfigurationError


@dataclass(frozen=True, slots=True)
class RetryPolicy:
    """Retry budget where `max_attempts` includes the first attempt."""

    max_attempts: int = 1

    def __post_init__(self) -> None:
        if isinstance(self.max_attempts, bool) or not isinstance(self.max_attempts, int):
            raise TypeError("max_attempts must be an integer")
        if self.max_attempts < 1:
            raise ValueError("max_attempts must be >= 1")


@dataclass(frozen=True, slots=True)
class SnapshotPolicy:
    """Controls the default snapshot taken before every Action."""

    enabled: bool = True

    def __post_init__(self) -> None:
        if not isinstance(self.enabled, bool):
            raise TypeError("enabled must be a boolean")


@dataclass(frozen=True, slots=True)
class TaskPolicy:
    """Recovery policy owned by a Task, never by an Action."""

    retry: RetryPolicy = field(default_factory=RetryPolicy)
    snapshot: SnapshotPolicy = field(default_factory=SnapshotPolicy)

    def __post_init__(self) -> None:
        if self.retry.max_attempts > 1 and not self.snapshot.enabled:
            raise ValueError(
                "snapshot.enabled must be true when max_attempts is greater than 1"
            )


def policy_from_dict(value: object, path: str = "$.policy") -> TaskPolicy:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"retry", "snapshot"}, path)

    retry = RetryPolicy()
    if "retry" in mapping:
        retry_path = child_path(path, "retry")
        retry_mapping = as_mapping(mapping["retry"], retry_path)
        reject_unknown_fields(retry_mapping, {"max_attempts"}, retry_path)
        retry = RetryPolicy(
            max_attempts=as_int(
                retry_mapping.get("max_attempts", 1),
                child_path(retry_path, "max_attempts"),
                minimum=1,
            )
        )

    snapshot = SnapshotPolicy()
    if "snapshot" in mapping:
        snapshot_path = child_path(path, "snapshot")
        snapshot_mapping = as_mapping(mapping["snapshot"], snapshot_path)
        reject_unknown_fields(snapshot_mapping, {"enabled"}, snapshot_path)
        snapshot = SnapshotPolicy(
            enabled=as_bool(
                snapshot_mapping.get("enabled", True),
                child_path(snapshot_path, "enabled"),
            )
        )

    try:
        return TaskPolicy(retry=retry, snapshot=snapshot)
    except ValueError as error:
        raise ConfigurationError(path, str(error)) from error


def policy_to_dict(policy: TaskPolicy) -> dict[str, object]:
    return {
        "retry": {"max_attempts": policy.retry.max_attempts},
        "snapshot": {"enabled": policy.snapshot.enabled},
    }

