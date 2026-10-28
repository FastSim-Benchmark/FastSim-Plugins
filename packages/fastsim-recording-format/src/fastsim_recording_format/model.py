"""Dependency-free public values used by the FSR reader and writer."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any, Literal, Protocol, runtime_checkable

FORMAT_SCHEMA = "fastsim-recording/1"
GAP_SCHEMA = "fastsim-recording-gap/1"
CANONICAL_PROFILE = "fastsim-fsr-cjson/1"
FAST_INTEGRITY_PROFILE = "fast-frame-sha256"
STRONG_INTEGRITY_PROFILE = "strong-sha256-inventory"
STRUCTURAL_INTEGRITY_PROFILE = "structural-validation"


@runtime_checkable
class BinaryWritePort(Protocol):
    """Minimum port required by :class:`FSRWriter`.

    The writer does not close the port. Partial writes are supported.
    """

    def write(self, data: bytes | bytearray | memoryview, /) -> int | None: ...

    def seek(self, offset: int, whence: int = 0, /) -> int: ...

    def tell(self) -> int: ...

    def flush(self) -> None: ...


@runtime_checkable
class BinaryReadPort(Protocol):
    """Minimum seekable port required by :class:`FSRReader`."""

    def read(self, size: int = -1, /) -> bytes: ...

    def seek(self, offset: int, whence: int = 0, /) -> int: ...

    def tell(self) -> int: ...


@dataclass(frozen=True, slots=True)
class FSRLimits:
    """Allocation and structural limits enforced before reading variable data."""

    max_file_bytes: int = 1 << 40  # 1 TiB local policy default
    max_metadata_bytes: int = 1 << 20
    max_payload_bytes: int = 64 << 20
    max_index_bytes: int = 256 << 20
    max_footer_bytes: int = 4 << 20
    max_frames: int = 10_000_000
    max_streams: int = 65_536
    max_schemas: int = 65_536
    max_assets: int = 100_000
    max_json_nodes: int = 2_000_000
    max_json_depth: int = 64
    io_chunk_bytes: int = 1 << 20

    @classmethod
    def for_reading(cls) -> FSRLimits:
        """Default reader allocation policy; writer defaults stay at 256 MiB.

        Only the index bound differs. Explicit caller-supplied limits always
        replace this default without being widened.
        """
        return cls(max_index_bytes=1 << 30)

    def __post_init__(self) -> None:
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            if not isinstance(value, int) or isinstance(value, bool) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")


@dataclass(frozen=True, slots=True)
class GapRecord:
    """An explicit globally ordered range that was not retained."""

    stream_id: str
    reason: str
    first_record_sequence: int
    last_record_sequence: int
    first_source_sequence: int
    last_source_sequence: int
    generation: int
    first_tick: int
    last_tick: int
    item_count: int
    byte_count: int


@dataclass(frozen=True, slots=True)
class StreamDefinition:
    stream_id: str
    record_schema_id: str
    required: bool
    media_type: str
    payload_codec: str
    attributes: Mapping[str, Any] = field(default_factory=dict)


@dataclass(frozen=True, slots=True)
class AssetRef:
    """Validated immutable location and declaration of one embedded asset."""

    asset_id: str
    media_type: str
    payload_codec: str
    attributes: Mapping[str, Any]
    ordinal: int
    offset: int
    size_bytes: int
    metadata_length: int
    payload_length: int
    frame_sha256: str | None
    metadata_sha256: str | None
    payload_sha256: str | None
    _reader_token: object = field(repr=False, compare=False)


@dataclass(frozen=True, slots=True)
class RecordRef:
    """Validated immutable location of one data record or one gap."""

    ordinal: int
    kind: Literal["record", "gap"]
    stream_id: str
    offset: int
    size_bytes: int
    metadata_length: int
    payload_length: int
    frame_sha256: str | None
    metadata_sha256: str | None
    payload_sha256: str | None
    record_sequence: int
    source_sequence: int
    generation: int
    tick: int
    sim_time_s: float | None
    _reader_token: object = field(repr=False, compare=False)


@dataclass(frozen=True, slots=True)
class Footer:
    format: str
    canonical_profile: str
    binary_version: tuple[int, int]
    integrity_profile: Literal[
        "structural-validation",
        "fast-frame-sha256",
        "strong-sha256-inventory",
    ]
    primary_integrity: Literal["complete", "degraded"]
    command_replayable: bool
    completion: Mapping[str, Any]
    last_record_sequence: int
    frame_count: int
    data_record_count: int
    gap_count: int
    stream_count: int
    schema_count: int
    content_sha256: str | None
    index_sha256: str


SeekMode = Literal["exact", "at_or_after", "at_or_before"]

StreamKind = Literal[
    "observation",
    "event",
    "lifecycle",
    "media",
    "calibration",
    "control.authored",
    "control.applied",
    "control.submitted",
    "control.rejected",
    "control.events",
    "control.results",
    "control.result",
    "unknown",
]


@dataclass(frozen=True, slots=True)
class RGBFrame:
    """One decoded row-major RGB24 image."""

    width: int
    height: int
    pixels_rgb24: bytes
    color_space: str = "srgb"
    layout: str = "HWC"


@dataclass(frozen=True, slots=True)
class NumericFrame:
    """One finite little-endian float64 tensor with its declared shape."""

    shape: tuple[int, ...]
    dtype: str
    values: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class DecodedRecord:
    """A validated FSR record together with its safely decoded typed payload."""

    stream: StreamDefinition
    kind: StreamKind
    ref: RecordRef
    metadata: Mapping[str, Any]
    payload: bytes
    decoded: object
