"""Resolve per-motion execution without changing the shared solver constructor."""

from dataclasses import replace

from ..unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from .models import RevoluteDoorMotion


def door_execution_config(
    config: WholeBodyQPConfig, motion: RevoluteDoorMotion, *, external_release: bool = False,
) -> WholeBodyQPConfig:
    """Keep legacy dispatch by default; explicit modes fail on conflicting settings."""
    if motion.push_retreat_distance_m and (
        config.pipelined_execution or config.continuation_horizon_s or external_release
        or (motion.execution_mode == "solver_default" and config.full_trajectory_duration_s)
    ):
        raise ValueError("push retreat requires incremental execution without external release")
    if motion.execution_mode == "solver_default":
        return config
    if config.pipelined_execution or config.continuation_horizon_s:
        raise ValueError("explicit door execution_mode cannot combine with pipeline or continuation")
    if motion.execution_mode == "incremental":
        return replace(config, full_trajectory_duration_s=0.0)
    if config.full_trajectory_duration_s <= 0:
        raise ValueError("full_trajectory execution_mode requires positive full_trajectory_duration_s")
    if external_release:
        raise ValueError("full_trajectory execution_mode does not support external release")
    return config
