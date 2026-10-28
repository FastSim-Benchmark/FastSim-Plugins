"""Bounded finalization evidence, not independent validation of recording contents.

Reads only the header, fixed trailer and size-limited footer. No index or record
payload is read. Writer-maintained evidence is suitable for normal completion;
use FSRReader explicitly when a full independent integrity check is requested.
"""

from __future__ import annotations

import hashlib
import io
from typing import Any

from ._binary import (
    COMPRESSED_HEADER_MINOR,
    FAST_HEADER_MINOR,
    FRAME_STRUCT,
    HEADER_MAJOR,
    HEADER_MINOR,
    HEADER_STRUCT,
    LEGACY_HEADER_MINOR,
    TRAILER_MAGIC,
    TRAILER_RESERVED,
    TRAILER_STRUCT,
    FrameKind,
    decode_frame_prefix,
    port_size,
    read_exact,
    require_range,
    validate_header,
)
from ._canonical import decode_canonical_object
from .errors import FSRFormatError, FSRIntegrityError, FSRLimitError
from .model import (
    FAST_INTEGRITY_PROFILE,
    STRONG_INTEGRITY_PROFILE,
    STRUCTURAL_INTEGRITY_PROFILE,
    BinaryReadPort,
    FSRLimits,
)
from .reader import validate_footer


def read_finalization(port: BinaryReadPort, *, limits: FSRLimits | None = None) -> dict[str, Any]:
    """Return file_size, footer and sha256-prefixed footer_identity with bounded I/O."""
    limits = FSRLimits.for_reading() if limits is None else limits
    size = port_size(port)
    if size < HEADER_STRUCT.size + FRAME_STRUCT.size * 2 + TRAILER_STRUCT.size:
        raise FSRFormatError("input is too small to contain a finalized FSR file")
    if size > limits.max_file_bytes:
        raise FSRLimitError("input exceeds the configured file size limit")
    port.seek(0, io.SEEK_SET)
    version = validate_header(read_exact(port, HEADER_STRUCT.size))
    profile = {
        (HEADER_MAJOR, LEGACY_HEADER_MINOR): STRONG_INTEGRITY_PROFILE,
        (HEADER_MAJOR, FAST_HEADER_MINOR): FAST_INTEGRITY_PROFILE,
        (HEADER_MAJOR, HEADER_MINOR): STRUCTURAL_INTEGRITY_PROFILE,
        (HEADER_MAJOR, COMPRESSED_HEADER_MINOR): STRUCTURAL_INTEGRITY_PROFILE,
    }[version]
    trailer_offset = size - TRAILER_STRUCT.size
    port.seek(trailer_offset, io.SEEK_SET)
    magic, offset, length, digest, reserved = TRAILER_STRUCT.unpack(read_exact(port, TRAILER_STRUCT.size))
    if magic != TRAILER_MAGIC or reserved != TRAILER_RESERVED:
        raise FSRFormatError("invalid FSR trailer magic or reserved bytes")
    if length > limits.max_footer_bytes:
        raise FSRLimitError("footer exceeds the configured size limit")
    if length < FRAME_STRUCT.size:
        raise FSRFormatError("footer frame is smaller than its prefix")
    require_range(offset, length, lower=HEADER_STRUCT.size, upper=trailer_offset, label="footer")
    if offset + length != trailer_offset:
        raise FSRIntegrityError("footer does not end immediately before the fixed trailer")
    port.seek(offset, io.SEEK_SET)
    frame = read_exact(port, length)
    if hashlib.sha256(frame).digest() != digest:
        raise FSRIntegrityError("footer SHA-256 does not match the fixed trailer")
    header = decode_frame_prefix(frame[: FRAME_STRUCT.size])
    if header.kind is not FrameKind.FOOTER or header.payload_length != 0 or header.size_bytes != length:
        raise FSRFormatError("invalid footer frame prefix")
    footer = decode_canonical_object(frame[FRAME_STRUCT.size :], limits=limits, limit=limits.max_footer_bytes)
    validate_footer(footer, offset, integrity_profile=profile, limits=limits)
    if port_size(port) != size:
        raise FSRIntegrityError("recording size changed while reading finalization")
    return {"file_size": size, "footer": footer, "footer_identity": "sha256:" + digest.hex()}
