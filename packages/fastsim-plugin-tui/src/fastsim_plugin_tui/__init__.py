"""FastSim terminal control plane."""

from .client import FastSimHttpClient
from .config import ClientConfig
from .errors import ApiFailure, ClientFailure, ProtocolFailure, TransportFailure
from .models import CameraFrame, ConsoleSnapshot, EncodedCameraFrame, PhysicalTracksInput
from .realtime import FastSimRealtimeClient
from .telemetry import TelemetryService

__all__ = (
    "ApiFailure",
    "CameraFrame",
    "ClientConfig",
    "ClientFailure",
    "ConsoleSnapshot",
    "EncodedCameraFrame",
    "FastSimHttpClient",
    "FastSimRealtimeClient",
    "PhysicalTracksInput",
    "ProtocolFailure",
    "TelemetryService",
    "TransportFailure",
)
__version__ = "0.1.0"
FASTSIM_CORE_COMPAT = "0.1.0a15"
FASTSIM_SERVER_COMPAT = "0.7.5"
FASTSIM_HTTP_COMPAT = "fastsim-http/1"
FASTSIM_REALTIME_COMPAT = "fastsim-realtime/1"
