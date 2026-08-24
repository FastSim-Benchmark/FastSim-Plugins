"""Non-wire-compatible aliases for scenario-internal/0.1 consumers."""

from fastsim_plugin_mission.runtime.context import PluginCompileContext
from fastsim_plugin_mission.runtime.control import (
    ControlChunk,
    ControlClient,
    ControlResult,
    ControlResultStatus,
    ControlTicket,
    ObservationClient,
    PlannerClient,
    PluginRuntimeContext,
    PoseResolverClient,
    RecoveryClient,
    RecoverySnapshot,
    ScenarioReadContext,
    encode_control_chunk,
)
from fastsim_plugin_mission.runtime.geometry import GeometryClient
from fastsim_plugin_mission.runtime.plugin import PluginPrepareContext

CONTRACT_ORIGIN = "scenario-internal/0.1"
WIRE_COMPATIBLE = False

__all__ = [
    "CONTRACT_ORIGIN",
    "WIRE_COMPATIBLE",
    "ControlChunk",
    "ControlClient",
    "ControlResult",
    "ControlResultStatus",
    "ControlTicket",
    "GeometryClient",
    "ObservationClient",
    "PlannerClient",
    "PluginCompileContext",
    "PluginPrepareContext",
    "PluginRuntimeContext",
    "PoseResolverClient",
    "RecoveryClient",
    "RecoverySnapshot",
    "ScenarioReadContext",
    "encode_control_chunk",
]
