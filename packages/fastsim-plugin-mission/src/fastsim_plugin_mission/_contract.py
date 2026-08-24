"""Stable installed identity for FastSim Mission."""

PLUGIN_ID = "plugin://fastsim/mission"
PLUGIN_VERSION = "0.1.0"
PLUGIN_API_VERSION = "fastsim-plugin-runtime/1"

REQUIRED_SERVICE_KEYS = (
    "control",
    "control.targets",
    "planning.capture",
    "scenario.read",
)

__all__ = (
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "REQUIRED_SERVICE_KEYS",
)
