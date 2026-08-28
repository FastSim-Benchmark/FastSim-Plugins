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
    "FASTSIM_HTTP_COMPAT",
    "FASTSIM_REALTIME_COMPAT",
    "FASTSIM_SERVER_TESTED_WITH",
    "PhysicalTracksInput",
    "ProtocolFailure",
    "TelemetryService",
    "TransportFailure",
)
__version__ = "0.1.2"
FASTSIM_SERVER_TESTED_WITH = "0.7.6"
FASTSIM_HTTP_COMPAT = "fastsim-http/1"
FASTSIM_REALTIME_COMPAT = "fastsim-realtime/1"
