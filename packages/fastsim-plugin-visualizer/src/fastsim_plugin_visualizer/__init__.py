"""Official native-overlay and live-diagnostics plugin for FastSim."""

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .config import NativeOverlayConfig, TelemetryConfig, VisualizerConfig, WebConfig
from .model import VisualizerLifecycle, VisualizerSnapshot, VisualizerStatus
from .plugin import VisualizerPlugin

__version__ = PLUGIN_VERSION

__all__ = (
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "NativeOverlayConfig",
    "TelemetryConfig",
    "VisualizerConfig",
    "VisualizerLifecycle",
    "VisualizerPlugin",
    "VisualizerSnapshot",
    "VisualizerStatus",
    "WebConfig",
    "__version__",
)
