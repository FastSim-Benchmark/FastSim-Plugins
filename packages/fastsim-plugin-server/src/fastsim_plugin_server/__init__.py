"""Optional HTTP v1 transport for :class:`fastsim.FastSimApplication`."""

__version__ = "0.8.5"

from .application import create_http_app
from .contract import (
    ApplicationControlOperationProtocol,
    ApplicationControlProtocol,
    ApplicationSceneProtocol,
    DeformableFrame,
    FastSimApplicationProtocol,
    LaunchMaterial,
    LaunchRoot,
    ParticleFluidFrame,
    RgbFrame,
    ServerSettings,
    normalize_browser_origin,
    normalize_trusted_host,
)
from .studio_auth import StudioGrantTrust

__all__ = (
    "__version__",
    "ApplicationControlOperationProtocol",
    "ApplicationControlProtocol",
    "ApplicationSceneProtocol",
    "DeformableFrame",
    "FastSimApplicationProtocol",
    "LaunchMaterial",
    "LaunchRoot",
    "ParticleFluidFrame",
    "RgbFrame",
    "ServerSettings",
    "StudioGrantTrust",
    "create_http_app",
    "normalize_browser_origin",
    "normalize_trusted_host",
)
