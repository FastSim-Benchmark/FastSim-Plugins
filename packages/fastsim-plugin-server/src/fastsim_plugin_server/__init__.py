"""Optional HTTP v1 transport for :class:`fastsim.FastSimApplication`."""

__version__ = "0.7.6"

from .application import create_http_app
from .contract import (
    ApplicationControlOperationProtocol,
    ApplicationControlProtocol,
    FastSimApplicationProtocol,
    LaunchMaterial,
    LaunchRoot,
    ParticleFluidFrame,
    RgbFrame,
    ServerSettings,
    normalize_browser_origin,
    normalize_trusted_host,
)

__all__ = (
    "__version__",
    "ApplicationControlOperationProtocol",
    "ApplicationControlProtocol",
    "FastSimApplicationProtocol",
    "LaunchMaterial",
    "LaunchRoot",
    "ParticleFluidFrame",
    "RgbFrame",
    "ServerSettings",
    "create_http_app",
    "normalize_browser_origin",
    "normalize_trusted_host",
)
