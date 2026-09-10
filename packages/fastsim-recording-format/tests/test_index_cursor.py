from __future__ import annotations

import json
from dataclasses import replace
from io import BytesIO

import pytest

from fastsim_recording_format import FSRFormatError, FSRLimitError, FSRLimits
from fastsim_recording_format.reader import _IndexCursor


def cursor(data: bytes, *, chunk: int = 16, maximum: int = 1 << 20) -> _IndexCursor:
    return _IndexCursor(
        BytesIO(data), offset=0, size=len(data),
        limits=replace(FSRLimits(), io_chunk_bytes=chunk, max_metadata_bytes=maximum),
    )


@pytest.mark.parametrize("chunk", [1, 2, 3, 7, 16, 4096])
def test_index_objects_preserve_strings_escapes_nesting_and_next_entry(chunk: int) -> None:
    value = {"a": [None, {"escaped": '\\"}][{中文', "number": -1.25}], "z": "ordinary" * 200}
    encoded = json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode()
    source = cursor(encoded + b',{"next":true}', chunk=chunk)
    assert source.read_object(field="entry") == value
    source.expect(b",")
    assert source.read_object(field="entry") == {"next": True}
    source.ensure_exhausted()


@pytest.mark.parametrize("data", [b'{"x":"unfinished', b'{"x":[1}', b'{"x":1,"x":2}', b'{ "x":1}'])
def test_index_object_scanner_still_rejects_invalid_or_noncanonical_json(data: bytes) -> None:
    with pytest.raises(FSRFormatError):
        cursor(data, chunk=3).read_object(field="entry")


def test_index_object_metadata_limit_accepts_exact_boundary_and_rejects_overflow() -> None:
    data = b'{"x":"' + b'a' * 128 + b'"}'
    assert cursor(data, maximum=len(data)).read_object(field="entry") == {"x": "a" * 128}
    with pytest.raises(FSRLimitError, match="metadata limit"):
        cursor(data, maximum=len(data) - 1).read_object(field="entry")


def test_long_index_strings_are_scanned_without_per_byte_cursor_calls(monkeypatch: pytest.MonkeyPatch) -> None:
    source = cursor(b'{"x":"' + b'a' * 100_000 + b'"}', chunk=4096)
    original = source.read_byte
    calls = 0

    def counted() -> int:
        nonlocal calls
        calls += 1
        return original()

    monkeypatch.setattr(source, "read_byte", counted)
    assert source.read_object(field="entry") == {"x": "a" * 100_000}
    assert calls == 1
