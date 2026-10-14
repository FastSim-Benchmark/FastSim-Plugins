"""Strict capture-glove records and bounded incremental serial framing."""

from __future__ import annotations

import math
import re
from dataclasses import dataclass

_NUMBER = re.compile(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?")
MAG_CHANNEL_COUNT = 28


def _finite(value: float, name: str) -> float:
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{name} must be finite numeric values")
    return float(value)


def _timestamp(value: float) -> float:
    result = _finite(value, "device timestamp")
    if result < 0.0:
        raise ValueError("device timestamp must be nonnegative")
    return result


@dataclass(frozen=True, slots=True)
class MagRecord:
    """Raw encoder degrees in protocol order, before hardware calibration."""

    timestamp_s: float
    angles_deg: tuple[float, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", _timestamp(self.timestamp_s))
        values = tuple(_finite(value, "MAG angles") for value in self.angles_deg)
        if len(values) != MAG_CHANNEL_COUNT:
            raise ValueError("MAG requires exactly 28 angles")
        if any(not 0.0 <= value <= 360.0 for value in values):
            raise ValueError("MAG angles must be in [0,360] degrees")
        object.__setattr__(self, "angles_deg", values)


@dataclass(frozen=True, slots=True)
class ImuRecord:
    """Six raw IMU fields; units and coordinate frames are device metadata."""

    timestamp_s: float
    values: tuple[float, ...]

    def __post_init__(self) -> None:
        object.__setattr__(self, "timestamp_s", _timestamp(self.timestamp_s))
        values = tuple(_finite(value, "IMU values") for value in self.values)
        if len(values) != 6:
            raise ValueError("IMU requires exactly 6 values")
        object.__setattr__(self, "values", values)


@dataclass(frozen=True, slots=True)
class ForceRecord:
    """Five raw force triples; each third field is optional, with no timestamp."""

    groups: tuple[tuple[float | None, float | None, int | None], ...]

    def __post_init__(self) -> None:
        if len(self.groups) != 5 or any(len(group) != 3 for group in self.groups):
            raise ValueError("FOR requires exactly 5 triples")
        groups: list[tuple[float | None, float | None, int | None]] = []
        for group in self.groups:
            if all(value is None for value in group):
                groups.append((None, None, None))
                continue
            if group[0] is None or group[1] is None:
                raise ValueError("FOR requires both Fn and Ft or an entirely empty finger group")
            direction = None
            if group[2] is not None:
                raw_direction = _finite(group[2], "FOR direction")
                if not raw_direction.is_integer() or not 0.0 <= raw_direction <= 360.0:
                    raise ValueError("FOR direction must be an integer in [0,360] degrees")
                direction = int(raw_direction)
            groups.append((_finite(group[0], "FOR Fn"), _finite(group[1], "FOR Ft"), direction))
        object.__setattr__(self, "groups", tuple(groups))


Record = MagRecord | ImuRecord | ForceRecord


def _parse_number(field: str) -> float:
    if _NUMBER.fullmatch(field) is None:
        raise ValueError("record contains an invalid numeric field")
    return _finite(float(field), "record fields")


def _parse_force_group(fields: list[str]) -> tuple[float | None, float | None, int | None]:
    if fields == ["", "", ""]:
        return None, None, None
    direction = None
    if fields[2] != "":
        if re.fullmatch(r"[+-]?[0-9]+", fields[2]) is None:
            raise ValueError("FOR direction must be an integer in [0,360] degrees")
        numeric_direction = _parse_number(fields[2])
        if not 0.0 <= numeric_direction <= 360.0:
            raise ValueError("FOR direction must be an integer in [0,360] degrees")
        direction = int(numeric_direction)
    return _parse_number(fields[0]), _parse_number(fields[1]), direction


def parse_line(line: bytes | str) -> Record:
    """Parse one ASCII CSV record, optionally followed by LF or CRLF.

    Empty optional FOR fields are part of the protocol. Incomplete MAG records
    are rejected because they cannot provide an atomic 28-channel control frame.
    Whitespace, embedded line endings, quoting, unknown packet types, and
    nonfinite values are errors.
    """

    try:
        if isinstance(line, bytes):
            text = line.decode("ascii")
        elif isinstance(line, str):
            line.encode("ascii")
            text = line
        else:
            raise ValueError("record must be ASCII bytes or text")
    except UnicodeError as exc:
        raise ValueError("record must be ASCII") from exc
    if text.endswith("\r\n"):
        text = text[:-2]
    elif text.endswith("\n"):
        text = text[:-1]
    if "\r" in text or "\n" in text:
        raise ValueError("record contains an embedded line ending")
    fields = text.split(",")
    tag = fields[0]
    if tag == "MAG":
        if len(fields) != 30:
            raise ValueError("MAG requires timestamp and exactly 28 angles")
        return MagRecord(_parse_number(fields[1]), tuple(_parse_number(field) for field in fields[2:]))
    if tag == "IMU":
        if len(fields) != 8:
            raise ValueError("IMU requires timestamp and exactly 6 values")
        return ImuRecord(_parse_number(fields[1]), tuple(_parse_number(field) for field in fields[2:]))
    if tag == "FOR":
        if len(fields) != 16:
            raise ValueError("FOR requires five value,value,optional groups including the final optional field")
        return ForceRecord(tuple(_parse_force_group(fields[index : index + 3]) for index in (1, 4, 7, 10, 13)))
    raise ValueError("unknown capture-glove packet type")


def shortest_signed_delta_degrees(angle: float, reference: float) -> float:
    """Return angle minus reference in [-180,180), with the 180-degree tie negative."""

    angle = _finite(angle, "angle")
    reference = _finite(reference, "reference")
    # Adding 180 before modulo can round a near-zero negative dividend up
    # to 360 and produce the excluded +180 endpoint. IEEE remainder keeps
    # the wrapped difference within [-180,180] without that addition.
    delta = math.remainder((angle % 360.0) - (reference % 360.0), 360.0)
    return -180.0 if delta == 180.0 else delta


class ByteFramer:
    """Frame LF/CRLF byte streams and count rejected lines while resynchronizing.

    ``max_line_bytes`` limits bytes before LF, including an optional trailing CR.
    Oversized lines are counted once and discarded through the next LF. Memory
    retained between calls never exceeds that limit. ``feed`` never treats an
    unterminated fragment as a record; ``finalize`` is an explicit offline EOF
    operation and must not be used to flush serial read timeouts.
    """

    def __init__(self, max_line_bytes: int = 4096) -> None:
        if type(max_line_bytes) is not int or max_line_bytes <= 0:
            raise ValueError("max_line_bytes must be a positive integer")
        self._max_line_bytes = max_line_bytes
        self._buffer = bytearray()
        self._discarding = False
        self.invalid_lines = 0
        self.oversized_lines = 0
        self.valid_records = 0
        self.last_error: str | None = None

    @property
    def buffered_bytes(self) -> int:
        return len(self._buffer)

    def _accept(self, line: bytes) -> Record | None:
        try:
            record = parse_line(line)
        except ValueError as exc:
            self.invalid_lines += 1
            self.last_error = str(exc)
            return None
        self.valid_records += 1
        return record

    def feed(self, data: bytes) -> tuple[Record, ...]:
        """Return all complete valid records; retain only the incomplete tail."""

        if not isinstance(data, bytes):
            raise ValueError("serial input must be bytes")
        records: list[Record] = []
        for value in data:
            if value == 10:
                if self._discarding:
                    self._discarding = False
                    continue
                line = bytes(self._buffer)
                self._buffer.clear()
                if line.endswith(b"\r"):
                    line = line[:-1]
                record = self._accept(line)
                if record is not None:
                    records.append(record)
            elif not self._discarding:
                if len(self._buffer) == self._max_line_bytes:
                    self._buffer.clear()
                    self._discarding = True
                    self.invalid_lines += 1
                    self.oversized_lines += 1
                    self.last_error = "serial line exceeds max_line_bytes"
                else:
                    self._buffer.append(value)
        return tuple(records)

    def finalize(self) -> tuple[Record, ...]:
        """Parse an unterminated final record at offline EOF, then clear the tail."""

        if self._discarding:
            self._discarding = False
            return ()
        if not self._buffer:
            return ()
        line = bytes(self._buffer)
        self._buffer.clear()
        record = self._accept(line)
        return () if record is None else (record,)
