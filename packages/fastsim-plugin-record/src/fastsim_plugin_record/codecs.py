"""Worker-only deterministic codecs for portable Core envelopes."""

from __future__ import annotations

import base64
import dataclasses
import io
import json
import math
import struct
from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
from typing import Any, cast


def encode_portable_json(value: object) -> bytes:
    """Serialize only in the writer worker; never call this from a service pump."""

    return json.dumps(
        _plain(value),
        ensure_ascii=False,
        allow_nan=False,
        separators=(",", ":"),
        sort_keys=True,
    ).encode("utf-8")


@dataclass(frozen=True, slots=True)
class RGB24Encoder:
    """Worker-side zero-copy projection of one immutable RGB observation."""

    shape: tuple[int, int, int]

    def __post_init__(self) -> None:
        height, width, channels = self.shape
        if height < 1 or width < 1 or channels != 3:
            raise ValueError("RGB24Encoder shape must be [positive height, positive width, 3]")

    def __call__(self, envelope: object) -> memoryview:
        return _rgb24_view(envelope, self.shape)


@dataclass(frozen=True, slots=True)
class RGBImageEncoder:
    """Worker-only JPEG/PNG encoding of one immutable RGB observation."""

    shape: tuple[int, int, int]
    codec: str = "jpeg"
    quality: int | None = 92

    def __post_init__(self) -> None:
        height, width, channels = self.shape
        if height < 1 or width < 1 or channels != 3:
            raise ValueError("RGBImageEncoder shape must be [positive height, positive width, 3]")
        if self.codec not in {"jpeg", "png"}:
            raise ValueError("RGBImageEncoder codec must be 'jpeg' or 'png'")
        if self.codec == "jpeg":
            if type(self.quality) is not int or not 1 <= self.quality <= 100:
                raise ValueError("JPEG quality must be an exact integer in [1, 100]")
        elif self.quality is not None:
            raise ValueError("PNG encoding does not accept JPEG quality")

    def __call__(self, envelope: object) -> bytes:
        view = _rgb24_view(envelope, self.shape)
        try:
            from PIL import Image
        except ImportError as error:  # pragma: no cover - wheel dependency contract
            raise RuntimeError("RGB image encoding requires Pillow") from error

        height, width, _ = self.shape
        output = io.BytesIO()
        try:
            # Pillow accepts contiguous memoryview objects at runtime; its stub omits that buffer protocol.
            image = Image.frombuffer("RGB", (width, height), view, "raw", "RGB", 0, 1)  # type: ignore[arg-type]
            try:
                if self.codec == "jpeg":
                    image.save(
                        output,
                        format="JPEG",
                        quality=self.quality,
                        optimize=False,
                        progressive=False,
                        subsampling=0,
                    )
                else:
                    image.save(output, format="PNG", compress_level=1, optimize=False)
            finally:
                image.close()
        except (OSError, ValueError) as error:
            raise RuntimeError(f"{self.codec.upper()} RGB encoding failed") from error
        return output.getvalue()


def _rgb24_view(envelope: object, shape: tuple[int, int, int]) -> memoryview:
    sample = _channel_sample(envelope)
    _require_sample_contract(sample, dtype="uint8", shape=shape)
    value = getattr(sample, "value", None)
    try:
        view = memoryview(cast(Any, value))
    except TypeError as error:
        raise TypeError("RGB observation value must expose an immutable buffer") from error
    if not view.readonly:
        raise TypeError("RGB observation buffer must be immutable")
    if not view.c_contiguous:
        raise TypeError("RGB observation buffer must be C-contiguous")
    expected = _shape_product(shape)
    if view.nbytes != expected:
        raise ValueError(f"RGB observation contains {view.nbytes} bytes; expected {expected}")
    try:
        byte_view = (
            view
            if view.ndim == 1 and view.itemsize == 1 and view.format in {"B", "b", "c"}
            else view.cast("B")
        )
    except (TypeError, ValueError) as error:
        raise TypeError("RGB observation buffer cannot be viewed as packed bytes") from error
    if not byte_view.readonly or byte_view.nbytes != expected:
        raise TypeError("RGB observation byte view changed immutability or size")
    return byte_view


@dataclass(frozen=True, slots=True)
class Float64LEEncoder:
    """Worker-side deterministic little-endian encoding for calibration arrays."""

    shape: tuple[int, ...]

    def __post_init__(self) -> None:
        if not self.shape or any(type(size) is not int or size < 1 for size in self.shape):
            raise ValueError("Float64LEEncoder shape must contain positive exact integers")

    def __call__(self, envelope: object) -> bytes:
        sample = _channel_sample(envelope)
        _require_sample_contract(sample, dtype="float64", shape=self.shape)
        values = tuple(_flatten_finite_floats(getattr(sample, "value", None)))
        expected = _shape_product(self.shape)
        if len(values) != expected:
            raise ValueError(f"float64 observation contains {len(values)} values; expected {expected}")
        return struct.pack(f"<{expected}d", *values)


def _channel_sample(envelope: object) -> object:
    sample = getattr(envelope, "sample", None)
    if sample is None:
        raise TypeError("observation channel envelope has no sample")
    return sample


def _require_sample_contract(sample: object, *, dtype: str, shape: tuple[int, ...]) -> None:
    observed_dtype = getattr(sample, "dtype", None)
    observed_shape = getattr(sample, "shape", None)
    if observed_dtype != dtype:
        raise TypeError(f"observation dtype {observed_dtype!r} does not match {dtype!r}")
    if not isinstance(observed_shape, tuple | list) or tuple(observed_shape) != shape:
        raise TypeError(f"observation shape {observed_shape!r} does not match {shape!r}")


def _shape_product(shape: tuple[int, ...]) -> int:
    result = 1
    for size in shape:
        result *= size
    return result


def _flatten_finite_floats(value: object) -> list[float]:
    if hasattr(value, "tolist"):
        value = value.tolist()
    pending = [value]
    result: list[float] = []
    while pending:
        item = pending.pop()
        if isinstance(item, tuple | list):
            pending.extend(reversed(item))
            continue
        if not isinstance(item, int | float) or isinstance(item, bool):
            raise TypeError("float64 observation values must be finite numbers")
        number = float(item)
        if not math.isfinite(number):
            raise ValueError("float64 observation values must be finite")
        result.append(number)
    return result


def _plain(value: object) -> Any:
    if value is None or type(value) in {bool, int, str}:
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("portable Record JSON rejects non-finite floats")
        return value
    if isinstance(value, bytes):
        return {"encoding": "base64", "value": base64.b64encode(value).decode("ascii")}
    if isinstance(value, Enum):
        return _plain(value.value)
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return {
            item.name: _plain(getattr(value, item.name))
            for item in dataclasses.fields(value)
            if item.metadata.get("portable", True)
        }
    if isinstance(value, Mapping):
        return {key: _plain(item) for key, item in sorted(value.items())}
    if isinstance(value, tuple | list):
        return [_plain(item) for item in value]
    if isinstance(value, frozenset | set):
        return sorted((_plain(item) for item in value), key=lambda item: repr(item))
    module = type(value).__module__.split(".", 1)[0]
    if module == "numpy" and hasattr(value, "dtype") and hasattr(value, "shape") and hasattr(value, "tobytes"):
        return {
            "data": base64.b64encode(value.tobytes(order="C")).decode("ascii"),
            "dtype": str(value.dtype),
            "encoding": "base64-c-order",
            "shape": list(value.shape),
        }
    raise TypeError(f"unsupported portable Record value type {type(value).__name__}")


__all__ = ("Float64LEEncoder", "RGB24Encoder", "RGBImageEncoder", "encode_portable_json")
