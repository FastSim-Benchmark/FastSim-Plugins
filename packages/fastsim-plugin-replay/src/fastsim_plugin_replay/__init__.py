"""SDK-free offline API for official FastSim Replay."""

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .errors import (
    ReplayCancelled,
    ReplayCodecError,
    ReplayCompatibilityError,
    ReplayControlError,
    ReplayError,
    ReplayInputError,
)
from .model import NumericFrame, OfflineRecord, RGBFrame
from .offline import ReplayReader, classify_stream

__all__ = (
    "NumericFrame",
    "OfflineRecord",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "RGBFrame",
    "ReplayCancelled",
    "ReplayCodecError",
    "ReplayCompatibilityError",
    "ReplayControlError",
    "ReplayError",
    "ReplayInputError",
    "ReplayReader",
    "classify_stream",
)

__version__ = PLUGIN_VERSION
