"""Compatibility adapter for the scenario-internal/0.1 runtime context."""

from __future__ import annotations

from fastsim_plugin_mission.runtime.control import LegacyPluginRuntimeContext, PoseResolutionAdapterPort
from fastsim_plugin_mission.runtime.runtime_store import ServiceBackedRuntimeStore


def build_legacy_runtime_store(
    context: LegacyPluginRuntimeContext,
    poses: PoseResolutionAdapterPort,
) -> ServiceBackedRuntimeStore:
    """Quarantine the legacy client collection behind one runtime store."""

    return ServiceBackedRuntimeStore(
        observations=context.observations,
        geometry=context.geometry,
        controls=context.controls,
        recovery=context.recovery,
        poses=poses,
    )


__all__ = ["build_legacy_runtime_store"]
