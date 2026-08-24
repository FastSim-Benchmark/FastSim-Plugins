"""Pure retry decision logic for completed Action attempts."""

from __future__ import annotations

from dataclasses import dataclass

from fastsim_plugin_mission.task.config.policy import RetryPolicy
from fastsim_plugin_mission.task.ports.models import RetryHint
from fastsim_plugin_mission.task.runtime.results import (
    ActionExecutionResult,
    ExecutionStatus,
    FailureOrigin,
)


@dataclass(frozen=True, slots=True)
class RecoveryDecision:
    retry: bool
    reason: str


def decide_retry(
    attempt_result: ActionExecutionResult,
    policy: RetryPolicy,
    *,
    attempt: int,
) -> RecoveryDecision:
    """Retry only a retryable Simulator execution failure within budget."""

    if attempt_result.status is not ExecutionStatus.FAILED:
        return RecoveryDecision(False, "attempt did not fail")
    if attempt >= policy.max_attempts:
        return RecoveryDecision(False, "retry budget exhausted")
    if not attempt_result.motions:
        return RecoveryDecision(False, "failure did not originate from a Motion")
    failure = attempt_result.motions[-1]
    if failure.failure_origin is not FailureOrigin.SIMULATOR:
        return RecoveryDecision(False, "failure did not originate from Simulator execution")
    if failure.retry_hint is not RetryHint.RETRY:
        return RecoveryDecision(False, "Simulator marked the failure non-retryable")
    return RecoveryDecision(True, "Simulator requested retry")

