"""Stable installed identity for FastSim Mission."""

PLUGIN_ID = "plugin://fastsim/mission"
EVALUATION_PLUGIN_ID = "plugin://fastsim/mission-evaluation"
PLUGIN_VERSION = "0.1.49"
DISTRIBUTION_VERSION = "0.1.51"
PLUGIN_API_VERSION = "fastsim-plugin-runtime/1"

REQUIRED_SERVICE_KEYS = (
    "control",
    "control.targets",
    "event.publish",
    "run.lifecycle",
    "scenario.read",
    "run.info",
)
OPTIONAL_SERVICE_KEYS = (
    "checkpoint",
    "fluid.emitters",
    "planning.capture",
    "scene.command",
    "visualization",
    "physics.pause",
)

__all__ = (
    "EVALUATION_PLUGIN_ID",
    "OPTIONAL_SERVICE_KEYS",
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "REQUIRED_SERVICE_KEYS",
)
