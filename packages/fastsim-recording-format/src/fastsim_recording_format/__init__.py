"""Public API for the dependency-free FastSim single-file recording format."""

from __future__ import annotations

from .errors import FSRCodecError, FSRError, FSRFormatError, FSRIntegrityError, FSRLimitError, FSRStateError
from .model import (
    CANONICAL_PROFILE,
    FAST_INTEGRITY_PROFILE,
    FORMAT_SCHEMA,
    GAP_SCHEMA,
    STRONG_INTEGRITY_PROFILE,
    STRUCTURAL_INTEGRITY_PROFILE,
    BinaryReadPort,
    BinaryWritePort,
    DecodedRecord,
    Footer,
    FSRLimits,
    GapRecord,
    NumericFrame,
    RecordRef,
    RGBFrame,
    SeekMode,
    StreamDefinition,
    StreamKind,
)
from .reader import FSRReader
from .typed import FSRTypedReader, classify_stream, decode_payload
from .writer import FSRWriter

__all__ = [
    "CANONICAL_PROFILE",
    "FAST_INTEGRITY_PROFILE",
    "FORMAT_SCHEMA",
    "GAP_SCHEMA",
    "STRONG_INTEGRITY_PROFILE",
    "STRUCTURAL_INTEGRITY_PROFILE",
    "BinaryReadPort",
    "BinaryWritePort",
    "DecodedRecord",
    "FSRCodecError",
    "FSRError",
    "FSRFormatError",
    "FSRIntegrityError",
    "FSRLimitError",
    "FSRReader",
    "FSRTypedReader",
    "FSRStateError",
    "FSRWriter",
    "FSRLimits",
    "Footer",
    "GapRecord",
    "NumericFrame",
    "RGBFrame",
    "RecordRef",
    "SeekMode",
    "StreamKind",
    "StreamDefinition",
    "classify_stream",
    "decode_payload",
]

__version__ = "0.3.0"
