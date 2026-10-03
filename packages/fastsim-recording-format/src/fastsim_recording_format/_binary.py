"""Private binary layout constants and checked I/O helpers."""

from __future__ import annotations

import hashlib
import io
import struct
import zlib
from dataclasses import dataclass
from enum import IntEnum

from .errors import FSRFormatError, FSRIntegrityError, FSRLimitError
from .model import BinaryReadPort, BinaryWritePort, FSRLimits

HEADER_MAGIC = b"FSIMFSR\x00"
HEADER_MAJOR = 1
HEADER_MINOR = 2
COMPRESSED_HEADER_MINOR = 3
FAST_HEADER_MINOR = 1
LEGACY_HEADER_MINOR = 0
HEADER_STRUCT = struct.Struct("<8sHHI16s")
HEADER_BYTES = HEADER_STRUCT.pack(HEADER_MAGIC, HEADER_MAJOR, HEADER_MINOR, HEADER_STRUCT.size, bytes(16))
COMPRESSED_HEADER_BYTES = HEADER_STRUCT.pack(
    HEADER_MAGIC, HEADER_MAJOR, COMPRESSED_HEADER_MINOR, HEADER_STRUCT.size, bytes(16)
)
FAST_HEADER_BYTES = HEADER_STRUCT.pack(
    HEADER_MAGIC,
    HEADER_MAJOR,
    FAST_HEADER_MINOR,
    HEADER_STRUCT.size,
    bytes(16),
)
LEGACY_HEADER_BYTES = HEADER_STRUCT.pack(
    HEADER_MAGIC,
    HEADER_MAJOR,
    LEGACY_HEADER_MINOR,
    HEADER_STRUCT.size,
    bytes(16),
)

FRAME_MAGIC = b"FSRF"
FRAME_STRUCT = struct.Struct("<4sBBHIQ")

TRAILER_MAGIC = b"FSRTAIL\x00"
TRAILER_STRUCT = struct.Struct("<8sQQ32s8s")
TRAILER_RESERVED = bytes(8)

U64_MAX = (1 << 64) - 1


class FrameKind(IntEnum):
    STREAM = 1
    SCHEMA = 2
    MANIFEST = 3
    RECORD = 4
    GAP = 5
    INDEX = 6
    FOOTER = 7
    ASSET = 8


FRAME_NAMES = {
    FrameKind.STREAM: "stream",
    FrameKind.SCHEMA: "schema",
    FrameKind.MANIFEST: "manifest",
    FrameKind.RECORD: "record",
    FrameKind.GAP: "gap",
    FrameKind.INDEX: "index",
    FrameKind.FOOTER: "footer",
    FrameKind.ASSET: "asset",
}


@dataclass(frozen=True, slots=True)
class FrameHeader:
    kind: FrameKind
    flags: int
    metadata_length: int
    payload_length: int

    @property
    def size_bytes(self) -> int:
        return checked_add(FRAME_STRUCT.size, self.metadata_length, self.payload_length)


def checked_add(*values: int) -> int:
    total = 0
    for value in values:
        if not isinstance(value, int) or isinstance(value, bool) or value < 0:
            raise FSRFormatError("binary length or offset is not a non-negative integer")
        if value > U64_MAX - total:
            raise FSRFormatError("binary length or offset overflows uint64")
        total += value
    return total


def encode_frame_prefix(kind: FrameKind, metadata_length: int, payload_length: int, *, flags: int = 0) -> bytes:
    if metadata_length < 0 or metadata_length > (1 << 32) - 1:
        raise FSRLimitError("metadata length does not fit uint32")
    if payload_length < 0 or payload_length > U64_MAX:
        raise FSRLimitError("payload length does not fit uint64")
    return FRAME_STRUCT.pack(FRAME_MAGIC, int(kind), flags, 0, metadata_length, payload_length)


def decode_frame_prefix(data: bytes, *, allow_compression: bool = False) -> FrameHeader:
    if len(data) != FRAME_STRUCT.size:
        raise FSRFormatError("truncated frame prefix")
    magic, raw_kind, flags, reserved, metadata_length, payload_length = FRAME_STRUCT.unpack(data)
    if magic != FRAME_MAGIC:
        raise FSRFormatError("invalid frame magic")
    if reserved != 0 or flags not in ({0, 1} if allow_compression else {0}):
        raise FSRFormatError("unsupported frame flags or non-zero reserved field")
    try:
        kind = FrameKind(raw_kind)
    except ValueError as exc:
        raise FSRFormatError(f"unknown frame kind: {raw_kind}") from exc
    if flags and kind is not FrameKind.RECORD:
        raise FSRFormatError("compression is allowed only on record frames")
    return FrameHeader(kind=kind, flags=flags, metadata_length=metadata_length, payload_length=payload_length)


def validate_header(data: bytes) -> tuple[int, int]:
    if len(data) != HEADER_STRUCT.size:
        raise FSRFormatError("truncated FSR header")
    magic, major, minor, header_size, reserved = HEADER_STRUCT.unpack(data)
    if magic != HEADER_MAGIC:
        raise FSRFormatError("invalid FSR magic")
    supported_minors = {LEGACY_HEADER_MINOR, FAST_HEADER_MINOR, HEADER_MINOR, COMPRESSED_HEADER_MINOR}
    if major != HEADER_MAJOR or minor not in supported_minors:
        raise FSRFormatError(f"unsupported FSR binary version {major}.{minor}")
    if header_size != HEADER_STRUCT.size or reserved != bytes(16):
        raise FSRFormatError("invalid FSR header size or reserved bytes")
    return major, minor


def write_all(port: BinaryWritePort, data: bytes | bytearray | memoryview) -> None:
    view = memoryview(data)
    written = 0
    while written < len(view):
        count = port.write(view[written:])
        if count is None:
            count = len(view) - written
        if not isinstance(count, int) or isinstance(count, bool) or count <= 0:
            raise OSError("binary port made no progress while writing")
        if count > len(view) - written:
            raise OSError("binary port reported writing more bytes than supplied")
        written += count


def read_exact(port: BinaryReadPort, size: int) -> bytes:
    if size < 0:
        raise FSRFormatError("negative read size")
    chunks: list[bytes] = []
    remaining = size
    while remaining:
        chunk = port.read(remaining)
        if not isinstance(chunk, bytes):
            raise FSRFormatError("binary port read() must return bytes")
        if not chunk:
            raise FSRFormatError(f"truncated input; expected {remaining} more bytes")
        if len(chunk) > remaining:
            raise FSRFormatError("binary port returned more bytes than requested")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def port_size(port: BinaryReadPort) -> int:
    try:
        original = port.tell()
        end = port.seek(0, io.SEEK_END)
        if not isinstance(end, int) or end < 0:
            end = port.tell()
        port.seek(original, io.SEEK_SET)
    except (AttributeError, OSError, ValueError) as exc:
        raise FSRFormatError("FSR input must be a seekable binary port") from exc
    if not isinstance(end, int) or isinstance(end, bool) or end < 0:
        raise FSRFormatError("binary port returned an invalid file size")
    return end


def hash_range(port: BinaryReadPort, offset: int, length: int, *, limits: FSRLimits) -> str:
    checked_add(offset, length)
    port.seek(offset, io.SEEK_SET)
    digest = hashlib.sha256()
    remaining = length
    while remaining:
        chunk = port.read(min(remaining, limits.io_chunk_bytes))
        if not isinstance(chunk, bytes) or not chunk:
            raise FSRFormatError("truncated input while hashing")
        if len(chunk) > remaining:
            raise FSRFormatError("binary port returned more bytes than requested")
        digest.update(chunk)
        remaining -= len(chunk)
    return digest.hexdigest()


def require_sha256(value: object, *, field: str) -> str:
    if not isinstance(value, str) or len(value) != 64:
        raise FSRFormatError(f"{field} must be a lowercase SHA-256 hex digest")
    try:
        decoded = bytes.fromhex(value)
    except ValueError as exc:
        raise FSRFormatError(f"{field} is not hexadecimal") from exc
    if len(decoded) != 32 or value != value.lower():
        raise FSRFormatError(f"{field} must be a lowercase SHA-256 hex digest")
    return value


def require_range(offset: int, length: int, *, lower: int, upper: int, label: str) -> None:
    end = checked_add(offset, length)
    if offset < lower or end > upper:
        raise FSRIntegrityError(f"{label} range [{offset}, {end}) is outside [{lower}, {upper})")


def decode_record_payload(payload: bytes, *, flags: int, limits: FSRLimits) -> bytes:
    """Decode the 1.3 physical payload, keeping application bytes unchanged."""
    if not flags:
        return payload
    if len(payload) < 8:
        raise FSRFormatError("truncated compressed record length")
    raw_length = struct.unpack("<Q", payload[:8])[0]
    if raw_length > limits.max_payload_bytes:
        raise FSRLimitError("decompressed record exceeds configured payload limit")
    decoder = zlib.decompressobj()
    try:
        raw = decoder.decompress(payload[8:], raw_length + 1)
    except zlib.error as exc:
        raise FSRIntegrityError("invalid compressed record") from exc
    if len(raw) != raw_length or not decoder.eof or decoder.unused_data or decoder.unconsumed_tail:
        raise FSRIntegrityError("compressed record length, termination or trailing bytes mismatch")
    return raw
