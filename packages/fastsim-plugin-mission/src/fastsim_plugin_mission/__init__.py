"""FastSim Mission installed plugin and internal Task domain."""

from __future__ import annotations

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .behavior import MissionBehaviorError, admit_behavior_task
from .factory import MissionPluginFactory, plugin_factory
from .plugin import (
    MissionExecutionSummary,
    MissionGeometryResourceEvidence,
    MissionPlugin,
    MissionPluginState,
    MissionWorldCaptureEvidence,
)

__version__ = PLUGIN_VERSION

__all__ = (
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "MissionBehaviorError",
    "MissionExecutionSummary",
    "MissionGeometryResourceEvidence",
    "MissionPlugin",
    "MissionPluginFactory",
    "MissionPluginState",
    "MissionWorldCaptureEvidence",
    "admit_behavior_task",
    "plugin_factory",
)
