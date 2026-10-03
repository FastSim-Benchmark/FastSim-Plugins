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
from .deformable_topology import load_deformable_topologies, restore_deformable_world_spec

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
    "load_deformable_topologies",
    "restore_deformable_world_spec",
)

__version__ = PLUGIN_VERSION
