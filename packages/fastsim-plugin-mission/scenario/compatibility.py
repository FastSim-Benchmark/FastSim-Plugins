"""Centralized, testable status for temporary FastSim compatibility seams."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


class CompatibilityMarker(StrEnum):
    FASTSIM_SDK_BINDING_PENDING = "fastsim_sdk_binding_pending"
    LEGACY_CLASS_LIFECYCLE_V0 = "legacy_class_lifecycle_v0"
    LEGACY_SINGLE_TARGET_SCOPE_V0 = "legacy_single_target_scope_v0"
    LEGACY_AGGREGATED_GEOMETRY_V0 = "legacy_aggregated_geometry_v0"
    BEHAVIOR_SPELLING_ADAPTER_V0 = "behavior_spelling_adapter_v0"
    CONTROL_RECONCILIATION_CONTRACT_PENDING = (
        "control_reconciliation_contract_pending"
    )
    RUNTIME_CLOSE_CONTRACT_PENDING = "runtime_close_contract_pending"
    ATTACHMENT_COMMAND_CONTRACT_PENDING = "attachment_command_contract_pending"
    RECOVERY_SERVICE_CONTRACT_PENDING = "recovery_service_contract_pending"


@dataclass(frozen=True, slots=True)
class CompatibilityStatus:
    marker: CompatibilityMarker
    scope: str
    limitation: str
    removal_trigger: str
    fail_closed: bool


ACTIVE_COMPATIBILITY: tuple[CompatibilityStatus, ...] = (
    CompatibilityStatus(
        CompatibilityMarker.FASTSIM_SDK_BINDING_PENDING,
        "adapter",
        "No authoritative installable FastSim vNext SDK is available.",
        "Pin and pass conformance with the official SDK package.",
        True,
    ),
    CompatibilityStatus(
        CompatibilityMarker.LEGACY_CLASS_LIFECYCLE_V0,
        "lifecycle",
        "The compatibility entry point still uses compile/prepare/run/stop.",
        "Ship the official factory and prepare/start/stop/close wrapper.",
        False,
    ),
    CompatibilityStatus(
        CompatibilityMarker.LEGACY_SINGLE_TARGET_SCOPE_V0,
        "control",
        "The legacy path supports one resolved robot target per motion intent.",
        "Resolve official target descriptors and resource grants.",
        True,
    ),
    CompatibilityStatus(
        CompatibilityMarker.LEGACY_AGGREGATED_GEOMETRY_V0,
        "geometry",
        "The storage driver consumes one aggregate exact-revision snapshot.",
        "Adapt official catalog, transforms, resources, leases, and reset.",
        True,
    ),
    CompatibilityStatus(
        CompatibilityMarker.BEHAVIOR_SPELLING_ADAPTER_V0,
        "configuration",
        "Scenario keeps behaviour while the target platform uses behavior.",
        "Apply the spelling conversion in the versioned SDK adapter.",
        True,
    ),
    CompatibilityStatus(
        CompatibilityMarker.CONTROL_RECONCILIATION_CONTRACT_PENDING,
        "control",
        "The legacy port lacks client identity, deadlines, and authoritative query.",
        "Adopt the official admission, result, cancel, query, and timeout contract.",
        True,
    ),
    CompatibilityStatus(
        CompatibilityMarker.RUNTIME_CLOSE_CONTRACT_PENDING,
        "lifecycle",
        "The legacy ports cannot close SDK sessions, subscriptions, or leases.",
        "Implement and test the official idempotent close contract.",
        True,
    ),
    CompatibilityStatus(
        CompatibilityMarker.ATTACHMENT_COMMAND_CONTRACT_PENDING,
        "control",
        "The target atomic attachment command representation is unsettled.",
        "Accept and test an official primary-command attachment boundary.",
        True,
    ),
    CompatibilityStatus(
        CompatibilityMarker.RECOVERY_SERVICE_CONTRACT_PENDING,
        "recovery",
        "The target snapshot and restore service ownership is unsettled.",
        "Accept and test the official recovery service contract.",
        True,
    ),
)


__all__ = [
    "ACTIVE_COMPATIBILITY",
    "CompatibilityMarker",
    "CompatibilityStatus",
]
