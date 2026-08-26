"""Public API for the dependency-free FastSim single-file recording format."""

from __future__ import annotations

from .errors import FSRError, FSRFormatError, FSRIntegrityError, FSRLimitError, FSRStateError
from .model import (
    CANONICAL_PROFILE,
    FAST_INTEGRITY_PROFILE,
    FORMAT_SCHEMA,
    GAP_SCHEMA,
    STRONG_INTEGRITY_PROFILE,
    BinaryReadPort,
    BinaryWritePort,
    Footer,
    FSRLimits,
    GapRecord,
    RecordRef,
    SeekMode,
    StreamDefinition,
)
from .reader import FSRReader
from .writer import FSRWriter

__all__ = [
    "CANONICAL_PROFILE",
    "FAST_INTEGRITY_PROFILE",
    "FORMAT_SCHEMA",
    "GAP_SCHEMA",
    "STRONG_INTEGRITY_PROFILE",
    "BinaryReadPort",
    "BinaryWritePort",
    "FSRError",
    "FSRFormatError",
    "FSRIntegrityError",
    "FSRLimitError",
    "FSRReader",
    "FSRStateError",
    "FSRWriter",
    "FSRLimits",
    "Footer",
    "GapRecord",
    "RecordRef",
    "SeekMode",
    "StreamDefinition",
]

__version__ = "0.2.0"
