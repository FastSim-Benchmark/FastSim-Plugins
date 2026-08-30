"""Stable installed identity for FastSim Mission."""

PLUGIN_ID = "plugin://fastsim/mission"
PLUGIN_VERSION = "0.1.12"
PLUGIN_API_VERSION = "fastsim-plugin-runtime/1"

REQUIRED_SERVICE_KEYS = (
    "control",
    "control.targets",
    "event.publish",
    "run.lifecycle",
    "scenario.read",
)
OPTIONAL_SERVICE_KEYS = (
    "fluid.emitters",
    "planning.capture",
    "scene.command",
    "visualization",
)

__all__ = (
    "OPTIONAL_SERVICE_KEYS",
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "REQUIRED_SERVICE_KEYS",
)
