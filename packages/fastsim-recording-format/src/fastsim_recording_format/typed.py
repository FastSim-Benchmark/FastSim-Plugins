"""Simulator-free typed access over one already validated FSR reader."""

from __future__ import annotations

import json
import math
import struct
from collections.abc import Iterator, Mapping
from dataclasses import replace
from io import BytesIO
from types import MappingProxyType
from typing import Any, cast

from .errors import FSRCodecError, FSRLimitError
from .model import (
    DecodedRecord,
    Footer,
    NumericFrame,
    RecordRef,
    RGBFrame,
    SeekMode,
    StreamDefinition,
    StreamKind,
)
from .reader import FSRReader
from .render_state import RENDER_STATE_PAYLOAD_CODEC, decode_render_state_payload

_JSON_CODECS = frozenset(
    {
        "fastsim-json-v1",
        "utf8-json-v1",
        "fastsim-control-json-v1",
        "fastsim-applied-control-frame-json-v1",
        "fastsim-applied-control-json-v1",
        "fastsim-control-result-json-v1",
        "fastsim-observation-json-v1",
        "fastsim-portable-json-v1",
    }
)
_RGB_CODECS = frozenset({"rgb24-srgb", "raw-rgb24-srgb"})
_COMPRESSED_RGB_CODECS = {
    "jpeg-rgb24-srgb": "JPEG",
    "png-rgb24-srgb": "PNG",
}
_CALIBRATION_CODECS = frozenset({"float64-le"})
_OPAQUE_CODECS = frozenset({"raw"})
_MAX_DECODED_RGB_BYTES = 64 << 20
_MAX_JSON_INTEGER_CHARS = 1024
_MAX_JSON_FLOAT_CHARS = 128


class FSRTypedReader:
    """Borrow a fully validated :class:`FSRReader` and decode known payloads.

    Construction performs no file reads and never creates a second ``FSRReader``.
    The caller keeps ownership of the underlying binary port for the complete lifetime
    of this borrowed facade.
    """

    def __init__(self, reader: FSRReader) -> None:
        if not isinstance(reader, FSRReader):
            raise TypeError("reader must be an FSRReader")
        self._reader = reader
        self._limits = reader.limits
        self._streams = {
            stream_id: replace(stream, attributes=_freeze_portable_mapping(stream.attributes))
            for stream_id, stream in reader.streams.items()
        }

    @classmethod
    def from_validated_reader(cls, reader: FSRReader) -> FSRTypedReader:
        """Create a borrowed typed facade without repeating container validation."""

        return cls(reader)

    @property
    def manifest(self) -> Mapping[str, Any]:
        return _freeze_portable_mapping(self._reader.manifest)

    @property
    def footer(self) -> Footer:
        return self._reader.footer

    @property
    def file_sha256(self) -> str:
        return self._reader.file_sha256

    @property
    def streams(self) -> tuple[StreamDefinition, ...]:
        return tuple(self._streams[key] for key in sorted(self._streams))

    def stream_kind(self, stream_id: str) -> StreamKind:
        try:
            stream = self._streams[stream_id]
        except KeyError:
            raise KeyError(stream_id) from None
        return classify_stream(stream)

    def read(self, ref: RecordRef) -> DecodedRecord:
        """Read and decode one record reference owned by the borrowed reader."""

        metadata, payload = self._reader.read_record(ref)
        try:
            stream = self._streams[ref.stream_id]
        except KeyError:
            raise FSRCodecError(f"record references undefined stream {ref.stream_id!r}") from None
        return DecodedRecord(
            stream=stream,
            kind=classify_stream(stream),
            ref=ref,
            metadata=_freeze_portable_mapping(metadata),
            payload=payload,
            decoded=decode_payload(
                stream,
                payload,
                max_json_nodes=self._limits.max_json_nodes,
                max_json_depth=self._limits.max_json_depth,
            ),
        )

    def seek(
        self,
        stream_id: str,
        *,
        generation: int | None = None,
        tick: int | None = None,
        sim_time_s: float | None = None,
        mode: SeekMode = "at_or_after",
    ) -> DecodedRecord | None:
        ref = self._reader.seek(
            stream_id,
            generation=generation,
            tick=tick,
            sim_time_s=sim_time_s,
            mode=mode,
        )
        return None if ref is None else self.read(ref)

    def iter_records(
        self,
        stream_id: str,
        *,
        start_generation: int | None = None,
        start_tick: int | None = None,
        start_sim_time_s: float | None = None,
    ) -> Iterator[DecodedRecord]:
        for ref in self._reader.iter_records(
            stream_id,
            start_generation=start_generation,
            start_tick=start_tick,
            start_sim_time_s=start_sim_time_s,
        ):
            yield self.read(ref)

    def iter_observations(self) -> Iterator[DecodedRecord]:
        yield from self._iter_kinds({"observation", "calibration"})

    def iter_events(self) -> Iterator[DecodedRecord]:
        yield from self._iter_kinds({"event", "lifecycle"})

    def iter_media(self) -> Iterator[DecodedRecord]:
        yield from self._iter_kinds({"media"})

    def _iter_kinds(self, accepted: set[StreamKind]) -> Iterator[DecodedRecord]:
        stream_ids = {stream.stream_id for stream in self.streams if classify_stream(stream) in accepted}
        for ref in self._reader.records():
            if ref.stream_id in stream_ids:
                yield self.read(ref)


def classify_stream(stream: StreamDefinition) -> StreamKind:
    """Classify a stream from its explicit kind, schema, or sensor convention."""

    raw_kind = stream.attributes.get("kind")
    if raw_kind in {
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
    }:
        return cast(StreamKind, raw_kind)
    schema = stream.record_schema_id
    control_schema_kinds: dict[str, StreamKind] = {
        "fastsim-control/1": "control.authored",
        "fastsim-applied-control-frame/1": "control.applied",
        "fastsim-control-submission-attempt/1": "control.submitted",
        "fastsim-control-admission-failure/1": "control.rejected",
        "fastsim-control-event/1": "control.events",
        "fastsim-control-result/1": "control.results",
    }
    if schema in control_schema_kinds:
        return control_schema_kinds[schema]
    if schema.startswith("sensor.camera.rgb"):
        return "media"
    if "intrinsics" in schema or "extrinsics" in schema:
        return "calibration"
    if schema.startswith("fastsim-plugin-event"):
        return "event"
    if schema.startswith("fastsim-run-lifecycle"):
        return "lifecycle"
    if schema.startswith("fastsim-observation") or schema.startswith("sensor."):
        return "observation"
    return "unknown"


def decode_payload(
    stream: StreamDefinition,
    payload: bytes,
    *,
    max_json_nodes: int = 1_000_000,
    max_json_depth: int = 64,
) -> object:
    """Decode exactly the safe codec declared by a validated stream definition."""

    if type(payload) is not bytes:
        raise TypeError("payload must be exact bytes")
    codec = stream.payload_codec
    kind = _attribute_text(stream.attributes, "kind")
    if codec in _JSON_CODECS:
        return _decode_json(payload, max_nodes=max_json_nodes, max_depth=max_json_depth)
    if codec in _RGB_CODECS:
        return _decode_rgb(stream, payload)
    if codec in _COMPRESSED_RGB_CODECS:
        return _decode_compressed_rgb(stream, payload, image_format=_COMPRESSED_RGB_CODECS[codec])
    if codec in _CALIBRATION_CODECS:
        return _decode_float64(stream, payload)
    if codec in {RENDER_STATE_PAYLOAD_CODEC, "fastsim-render-state-zlib-f32-v1", "fastsim-render-state-zlib-f32-v2"}:
        return decode_render_state_payload(payload)
    if codec in _OPAQUE_CODECS:
        if _is_rgb_or_calibration(kind, stream):
            raise FSRCodecError("RGB and calibration streams require an explicit supported codec")
        return payload
    raise FSRCodecError(f"unsupported FSR payload codec: {codec!r}")


def _decode_rgb(stream: StreamDefinition, payload: bytes) -> RGBFrame:
    width, height, expected = _rgb_contract(stream)
    if len(payload) != expected:
        raise FSRCodecError(f"RGB payload has {len(payload)} bytes; expected {expected}")
    return RGBFrame(width=width, height=height, pixels_rgb24=payload)


def _decode_compressed_rgb(stream: StreamDefinition, payload: bytes, *, image_format: str) -> RGBFrame:
    width, height, expected = _rgb_contract(stream)
    try:
        from PIL import Image, UnidentifiedImageError
    except ImportError as error:
        raise FSRCodecError("compressed RGB decoding requires the fastsim-recording-format[images] extra") from error
    try:
        with Image.open(BytesIO(payload)) as image:
            if image.format != image_format:
                raise FSRCodecError(f"{image_format} RGB codec received {image.format or 'unknown'} image data")
            if image.size != (width, height):
                raise FSRCodecError(
                    f"compressed RGB dimensions {image.size!r} differ from declared {(width, height)!r}"
                )
            if image.mode != "RGB":
                raise FSRCodecError(f"compressed RGB image mode must be RGB, got {image.mode!r}")
            image.load()
            pixels = image.tobytes()
    except FSRCodecError:
        raise
    except (Image.DecompressionBombError, UnidentifiedImageError, OSError, SyntaxError, ValueError) as error:
        raise FSRCodecError(f"{image_format} RGB payload is invalid") from error
    if len(pixels) != expected:
        raise FSRCodecError(f"decoded RGB payload has {len(pixels)} bytes; expected {expected}")
    return RGBFrame(width=width, height=height, pixels_rgb24=pixels)


def _rgb_contract(stream: StreamDefinition) -> tuple[int, int, int]:
    shape = _shape(stream.attributes)
    if len(shape) != 3 or shape[2] != 3:
        raise FSRCodecError("RGB stream shape must be [height,width,3]")
    height, width, _ = shape
    if _attribute_text(stream.attributes, "dtype") != "uint8":
        raise FSRCodecError("RGB stream dtype must be uint8")
    if _attribute_text(stream.attributes, "layout") != "HWC":
        raise FSRCodecError("RGB stream layout must be HWC")
    if _attribute_text(stream.attributes, "color_space") != "srgb":
        raise FSRCodecError("RGB stream color_space must be srgb")
    expected = _checked_product(shape)
    if expected > _MAX_DECODED_RGB_BYTES:
        raise FSRLimitError(f"decoded RGB payload exceeds {_MAX_DECODED_RGB_BYTES} bytes")
    return width, height, expected


def _decode_float64(stream: StreamDefinition, payload: bytes) -> NumericFrame:
    shape = _shape(stream.attributes)
    if _attribute_text(stream.attributes, "dtype") != "float64":
        raise FSRCodecError("float64-le stream dtype must be float64")
    count = _checked_product(shape)
    expected = count * 8
    if len(payload) != expected:
        raise FSRCodecError(f"float64 payload has {len(payload)} bytes; expected {expected}")
    values = struct.unpack(f"<{count}d", payload)
    if any(not math.isfinite(value) for value in values):
        raise FSRCodecError("numeric payload contains a non-finite value")
    return NumericFrame(shape=shape, dtype="float64", values=tuple(values))


def _decode_json(payload: bytes, *, max_nodes: int, max_depth: int) -> object:
    if type(max_nodes) is not int or max_nodes < 1 or type(max_depth) is not int or max_depth < 1:
        raise ValueError("JSON limits must be positive exact integers")

    def reject_constant(value: str) -> None:
        raise FSRCodecError(f"JSON payload contains non-finite number {value!r}")

    def unique_pairs(pairs: list[tuple[str, object]]) -> dict[str, object]:
        result: dict[str, object] = {}
        for key, value in pairs:
            if key in result:
                raise FSRCodecError(f"JSON payload contains duplicate key {key!r}")
            result[key] = value
        return result

    def parse_integer(token: str) -> int:
        if len(token) > _MAX_JSON_INTEGER_CHARS:
            raise FSRCodecError("JSON integer token exceeds the hard length limit")
        try:
            return int(token)
        except (ValueError, OverflowError) as error:
            raise FSRCodecError("JSON integer token is invalid") from error

    def parse_float(token: str) -> float:
        if len(token) > _MAX_JSON_FLOAT_CHARS:
            raise FSRCodecError("JSON float token exceeds the hard length limit")
        try:
            value = float(token)
        except (ValueError, OverflowError) as error:
            raise FSRCodecError("JSON float token is invalid") from error
        if not math.isfinite(value):
            raise FSRCodecError("JSON float token is not finite")
        return value

    try:
        _validate_json_nesting(payload, max_depth=max_depth)
        value = json.loads(
            payload,
            parse_constant=reject_constant,
            parse_float=parse_float,
            parse_int=parse_integer,
            object_pairs_hook=unique_pairs,
        )
    except (FSRCodecError, FSRLimitError):
        raise
    except UnicodeDecodeError as error:
        raise FSRCodecError("JSON payload is not valid UTF-8") from error
    except json.JSONDecodeError as error:
        raise FSRCodecError(f"JSON payload is invalid: {error.msg}") from error
    except (OverflowError, RecursionError, ValueError) as error:
        raise FSRCodecError(f"JSON payload cannot be decoded safely: {type(error).__name__}") from error
    _validate_json_tree(value, max_nodes=max_nodes, max_depth=max_depth)
    return _freeze_portable(value)


def _validate_json_nesting(payload: bytes, *, max_depth: int) -> None:
    depth = 0
    in_string = False
    escaped = False
    for byte in payload:
        if in_string:
            if escaped:
                escaped = False
            elif byte == 0x5C:
                escaped = True
            elif byte == 0x22:
                in_string = False
            continue
        if byte == 0x22:
            in_string = True
        elif byte in {0x5B, 0x7B}:
            depth += 1
            if depth > max_depth:
                raise FSRLimitError(f"decoded JSON exceeds depth {max_depth}")
        elif byte in {0x5D, 0x7D}:
            depth -= 1
            if depth < 0:
                return


def _validate_json_tree(value: object, *, max_nodes: int, max_depth: int) -> None:
    stack: list[tuple[object, int]] = [(value, 0)]
    count = 0
    while stack:
        item, depth = stack.pop()
        count += 1
        if count > max_nodes:
            raise FSRLimitError(f"decoded JSON exceeds {max_nodes} nodes")
        if depth > max_depth:
            raise FSRLimitError(f"decoded JSON exceeds depth {max_depth}")
        if item is None or type(item) in {bool, int, str}:
            continue
        if type(item) is float:
            if not math.isfinite(item):
                raise FSRCodecError("JSON payload contains a non-finite value")
            continue
        if isinstance(item, dict):
            stack.extend((nested, depth + 1) for nested in item.values())
            continue
        if isinstance(item, list):
            stack.extend((nested, depth + 1) for nested in item)
            continue
        raise FSRCodecError("JSON payload contains an unsupported value")


def _shape(attributes: Mapping[str, Any]) -> tuple[int, ...]:
    raw = attributes.get("shape")
    if not isinstance(raw, (tuple, list)) or not raw:
        raise FSRCodecError("self-described numeric/media stream requires a non-empty shape")
    result: list[int] = []
    for value in raw:
        if type(value) is not int or value < 1:
            raise FSRCodecError("stream shape dimensions must be positive exact integers")
        result.append(value)
    return tuple(result)


def _checked_product(values: tuple[int, ...]) -> int:
    result = 1
    for value in values:
        if result > (1 << 63) // value:
            raise FSRCodecError("stream shape product overflows the supported bound")
        result *= value
    return result


def _attribute_text(attributes: Mapping[str, Any], key: str) -> str | None:
    value = attributes.get(key)
    return value if type(value) is str else None


def _is_rgb_or_calibration(kind: str | None, stream: StreamDefinition) -> bool:
    if kind in {"media", "camera.rgb", "calibration"}:
        return True
    schema = stream.record_schema_id
    return "camera.rgb" in schema or "intrinsics" in schema or "extrinsics" in schema


def _freeze_portable_mapping(value: Mapping[str, Any]) -> Mapping[str, Any]:
    frozen = _freeze_portable(value)
    if not isinstance(frozen, Mapping):
        raise FSRCodecError("validated metadata is not a portable mapping")
    return frozen


def _freeze_portable(value: object) -> Any:
    if value is None or type(value) in {bool, int, float, str, bytes}:
        return value
    if isinstance(value, Mapping):
        result: dict[str, Any] = {}
        for key, item in value.items():
            if type(key) is not str:
                raise FSRCodecError("portable metadata keys must be exact strings")
            result[key] = _freeze_portable(item)
        return MappingProxyType(result)
    if isinstance(value, (list, tuple)):
        return tuple(_freeze_portable(item) for item in value)
    raise FSRCodecError("portable metadata contains an unsupported value")


__all__ = ("FSRTypedReader", "classify_stream", "decode_payload")
