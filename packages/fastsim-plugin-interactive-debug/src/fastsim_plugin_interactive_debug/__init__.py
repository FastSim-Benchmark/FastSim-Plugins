"""Official demand-activated interactive debugging for FastSim."""

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .coordinator import InteractiveDebugSession
from .errors import (
    DebugActionRejectedError,
    DebugCapabilityUnavailableError,
    DebugExpressionError,
    InteractiveDebugError,
)
from .model import (
    BreakpointAction,
    BreakpointDefinition,
    BreakpointHit,
    BreakpointOperator,
    DebugHistoryRecord,
    DebugLifecycle,
    DebugStatus,
    EntityInspection,
    ScreenshotCapture,
    ScreenshotMetadata,
    WatchDefinition,
    WatchResult,
)

__version__ = PLUGIN_VERSION

__all__ = (
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "BreakpointAction",
    "BreakpointDefinition",
    "BreakpointHit",
    "BreakpointOperator",
    "DebugActionRejectedError",
    "DebugCapabilityUnavailableError",
    "DebugExpressionError",
    "DebugHistoryRecord",
    "DebugLifecycle",
    "DebugStatus",
    "EntityInspection",
    "InteractiveDebugError",
    "InteractiveDebugSession",
    "ScreenshotCapture",
    "ScreenshotMetadata",
    "WatchDefinition",
    "WatchResult",
    "__version__",
)
