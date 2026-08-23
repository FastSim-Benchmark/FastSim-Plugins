"""Typed configuration and compilation failures for the FastSim Plugin."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


class PluginConfigurationErrorCode(StrEnum):
    INVALID_TYPE = "invalid_type"
    MISSING_FIELD = "missing_field"
    UNKNOWN_FIELD = "unknown_field"
    INVALID_VALUE = "invalid_value"


@dataclass(frozen=True, slots=True)
class PluginConfigurationError:
    code: PluginConfigurationErrorCode
    path: str
    message: str


class PluginCompileErrorCode(StrEnum):
    CONFIGURATION_INVALID = "configuration_invalid"
    RESOURCE_UNAVAILABLE = "resource_unavailable"
    RESOURCE_DIGEST_MISMATCH = "resource_digest_mismatch"
    TASK_INVALID = "task_invalid"
    TASK_ADMISSION_FAILED = "task_admission_failed"
    BINDING_MISSING = "binding_missing"
    BINDING_INVALID = "binding_invalid"
    DEPENDENCY_UNAVAILABLE = "dependency_unavailable"
    CAPABILITY_UNAVAILABLE = "capability_unavailable"
    PLAN_ENCODING_FAILED = "plan_encoding_failed"


@dataclass(frozen=True, slots=True)
class PluginCompileError:
    code: PluginCompileErrorCode
    path: str
    message: str
    origin: str


@dataclass(frozen=True, slots=True)
class CompileServiceError:
    code: str
    message: str


class PluginPlanErrorCode(StrEnum):
    INVALID_TYPE = "invalid_type"
    MISSING_FIELD = "missing_field"
    UNKNOWN_FIELD = "unknown_field"
    INVALID_VALUE = "invalid_value"
    TASK_INVALID = "task_invalid"
    TASK_ADMISSION_FAILED = "task_admission_failed"
    ENCODING_FAILED = "encoding_failed"
    DIGEST_MISMATCH = "digest_mismatch"


@dataclass(frozen=True, slots=True)
class PluginPlanError:
    code: PluginPlanErrorCode
    path: str
    message: str


class ControlEncodingErrorCode(StrEnum):
    SEQUENCE_INVALID = "sequence_invalid"
    OBSERVATION_BASIS_INVALID = "observation_basis_invalid"
    STATE_REVISION_MISMATCH = "state_revision_mismatch"
    ROBOT_BINDING_MISSING = "robot_binding_missing"
    OBJECT_BINDING_MISSING = "object_binding_missing"
    MOTION_MISMATCH = "motion_mismatch"
    TRAJECTORY_REQUIRED = "trajectory_required"
    TRAJECTORY_UNEXPECTED = "trajectory_unexpected"
    PHYSICAL_PROVENANCE_UNSUPPORTED = "physical_provenance_unsupported"
    RESOLVED_TARGET_REQUIRED = "resolved_target_required"
    NAVIGATION_PATH_INVALID = "navigation_path_invalid"


@dataclass(frozen=True, slots=True)
class ControlEncodingError:
    code: ControlEncodingErrorCode
    path: str
    message: str


@dataclass(frozen=True, slots=True)
class RuntimeServiceError:
    code: str
    message: str
    origin: str
    retryable: bool = False
    observation_id: int | str | None = None
    generation: int | None = None
    world_revision: int | str | None = None
    ticket_id: str | None = None
    operation: str | None = None
    reconcile_required: bool = False


class PluginRuntimeErrorCode(StrEnum):
    ALREADY_RUN = "already_run"
    NOT_PREPARED = "not_prepared"
    INVALID_PLAN = "invalid_plan"
    CONTROL_CANCEL_FAILED = "control_cancel_failed"
    RUNTIME_STORE_STOP_FAILED = "runtime_store_stop_failed"
    PLANNER_CANCEL_FAILED = "planner_cancel_failed"
    CLEANUP_FAILED = "cleanup_failed"


@dataclass(frozen=True, slots=True)
class PluginRuntimeError:
    code: PluginRuntimeErrorCode
    message: str
    origin: str
    ticket_id: str | None = None
    cleanup_errors: tuple[RuntimeServiceError, ...] = ()


class PluginLifecycleErrorCode(StrEnum):
    INVALID_STATE = "invalid_state"
    PLAN_INVALID = "plan_invalid"
    PREPARE_FAILED = "prepare_failed"
    RUN_FAILED = "run_failed"
    STOP_FAILED = "stop_failed"
    MODE_NOT_CONFIGURED = "mode_not_configured"
    MODE_NOT_IMPLEMENTED = "mode_not_implemented"
    SCENE_MISMATCH = "scene_mismatch"
    LAUNCH_INVALID = "launch_invalid"


@dataclass(frozen=True, slots=True)
class PluginLifecycleError:
    code: PluginLifecycleErrorCode
    message: str
    state: str
    origin: str
    cleanup_errors: tuple[RuntimeServiceError, ...] = ()


__all__ = [
    "CompileServiceError",
    "ControlEncodingError",
    "ControlEncodingErrorCode",
    "PluginCompileError",
    "PluginCompileErrorCode",
    "PluginConfigurationError",
    "PluginConfigurationErrorCode",
    "PluginPlanError",
    "PluginPlanErrorCode",
    "PluginLifecycleError",
    "PluginLifecycleErrorCode",
    "PluginRuntimeError",
    "PluginRuntimeErrorCode",
    "RuntimeServiceError",
]
