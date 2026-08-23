"""Non-wire-compatible aliases for scenario-internal/0.1 consumers."""

from scenario.control import (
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
from scenario.context import PluginCompileContext
from scenario.geometry import GeometryClient
from scenario.plugin import PluginPrepareContext

CONTRACT_ORIGIN = "scenario-internal/0.1"
WIRE_COMPATIBLE = False

__all__ = [
    "CONTRACT_ORIGIN",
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
    "WIRE_COMPATIBLE",
    "encode_control_chunk",
]
