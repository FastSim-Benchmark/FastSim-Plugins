from __future__ import annotations

import math
from dataclasses import FrozenInstanceError
from itertools import cycle, islice

import pytest

from fastsim_teleop_capture_glove.protocol import (
    ByteFramer,
    ForceRecord,
    ImuRecord,
    MagRecord,
    parse_line,
    shortest_signed_delta_degrees,
)


def _mag(timestamp: str = "22.128000", angle: str = "359.91") -> bytes:
    return ("MAG," + timestamp + "," + ",".join([angle] * 28)).encode("ascii")


def test_parse_real_packet_shapes_and_keep_force_pair_positions() -> None:
    mag = parse_line(_mag() + b"\r\n")
    assert mag == MagRecord(22.128, (359.91,) * 28)
    assert parse_line("MAG,0," + ",".join(["0"] * 28)) == MagRecord(0.0, (0.0,) * 28)
    assert parse_line(_mag(angle="360.00")) == MagRecord(22.128, (360.0,) * 28)
    assert parse_line("IMU,21.540000,1.223437,-2.480392,9.612719,-0.004261,-0.007989,-0.001331\n") == ImuRecord(
        21.54, (1.223437, -2.480392, 9.612719, -0.004261, -0.007989, -0.001331)
    )
    assert parse_line("FOR,0,1,,2,3,,4,5,,6,7,,8,9,") == ForceRecord(
        ((0.0, 1.0, None), (2.0, 3.0, None), (4.0, 5.0, None), (6.0, 7.0, None), (8.0, 9.0, None))
    )
    assert parse_line("FOR,0.16,0.01,124,0,0,,0,0,,0,0,,0,0,") == ForceRecord(
        ((0.16, 0.01, 124), (0.0, 0.0, None), (0.0, 0.0, None), (0.0, 0.0, None), (0.0, 0.0, None))
    )
    assert parse_line("FOR,1.23,0.45,90,,,,2,0.10,,0,0,360,0,0,0") == ForceRecord(
        ((1.23, 0.45, 90), (None, None, None), (2.0, 0.1, None), (0.0, 0.0, 360), (0.0, 0.0, 0))
    )
    assert parse_line("FOR," + ",".join([""] * 15)) == ForceRecord(((None, None, None),) * 5)


def test_records_are_deeply_immutable() -> None:
    angles = [0.0] * 28
    mag = MagRecord(1.0, angles)  # type: ignore[arg-type]
    angles[0] = 1.0
    assert mag.angles_deg[0] == 0.0
    with pytest.raises(FrozenInstanceError):
        mag.timestamp_s = 2.0  # type: ignore[misc]
    groups = [[0.0, 1.0, None] for _ in range(5)]
    force = ForceRecord(groups)  # type: ignore[arg-type]
    groups[0][0] = 2.0
    assert force.groups[0] == (0.0, 1.0, None)


@pytest.mark.parametrize("angle", ["-0.01", "360.01", "361", "nan", "NaN", "inf", "1e999", "", " 1", "1_0"])
def test_mag_rejects_out_of_range_and_invalid_angles(angle: str) -> None:
    with pytest.raises(ValueError):
        parse_line(_mag(angle=angle))


@pytest.mark.parametrize("timestamp", ["-1", "nan", "inf", "", " 1"])
def test_timestamp_requires_a_finite_nonnegative_value(timestamp: str) -> None:
    with pytest.raises(ValueError):
        parse_line(_mag(timestamp=timestamp))


@pytest.mark.parametrize(
    "line",
    [
        b"",
        b"UNKNOWN,1,2",
        b".728613,-1,2,3,4,5",
        b"MAG,1,2",
        _mag() + b",1",
        b"IMU,1,1,2,3,4,5",
        b"IMU,1,1,2,3,4,5,6,7",
        b"IMU,1,1,2,3,4,5,nan",
        b"FOR,0,0,,0,0,,0,0,,0,0,,0,0",
        b"FOR,0,0,nan,0,0,,0,0,,0,0,,0,0,",
        b"FOR,0,0,361,0,0,,0,0,,0,0,,0,0,",
        b"FOR,0,0,-1,0,0,,0,0,,0,0,,0,0,",
        b"FOR,0,0,90.0,0,0,,0,0,,0,0,,0,0,",
        b"FOR,0,0,9e1,0,0,,0,0,,0,0,,0,0,",
        b"FOR,,0,,0,0,,0,0,,0,0,,0,0,",
        b"FOR,0,,,0,0,,0,0,,0,0,,0,0,",
        b"FOR,,,90,0,0,,0,0,,0,0,,0,0,",
        b"FOR,0,0,,0,0,,0,0,,0,0,,0,nan,",
        b"FOR,0,,0,0,,0,0,,0,0,,0,0,",
        _mag() + b"\r",
        _mag() + b"\n\n",
        _mag() + b"\x00",
        b"\xff",
        "MAG,中文",
    ],
)
def test_strict_parser_rejects_malformed_packets(line: bytes | str) -> None:
    with pytest.raises(ValueError):
        parse_line(line)


def test_split_and_coalesced_reads_produce_identical_records() -> None:
    lines = [_mag(), b"IMU,0,1,2,3,4,5,6", b"FOR,0,0,,0,0,,0,0,,0,0,,0,0,"]
    stream = lines[0] + b"\r\n" + lines[1] + b"\n" + lines[2] + b"\r\n"
    expected = tuple(parse_line(line) for line in lines)
    for chunk_size in range(1, len(stream) + 1):
        framer = ByteFramer()
        records = tuple(
            record
            for start in range(0, len(stream), chunk_size)
            for record in framer.feed(stream[start : start + chunk_size])
        )
        assert records == expected
        assert framer.buffered_bytes == 0
        assert framer.valid_records == 3
        assert framer.invalid_lines == 0


def test_bad_lines_resynchronize_and_remain_visible() -> None:
    framer = ByteFramer()
    stream = b".728613,-1,2,3,4,5\r\n\xff\n\n" + _mag() + b"\n"
    assert framer.feed(stream) == (parse_line(_mag()),)
    assert framer.invalid_lines == 3
    assert framer.oversized_lines == 0
    assert framer.valid_records == 1
    assert framer.last_error == "unknown capture-glove packet type"


def test_buffer_is_bounded_and_oversized_line_is_counted_once() -> None:
    framer = ByteFramer(max_line_bytes=32)
    assert framer.feed(b"X" * 32) == ()
    assert framer.buffered_bytes == 32
    assert framer.feed(b"X" * 100_000) == ()
    assert framer.buffered_bytes == 0
    assert framer.invalid_lines == 1
    assert framer.oversized_lines == 1
    assert framer.feed(b"more\nIMU,0,1,2,3,4,5,6\n") == (ImuRecord(0.0, (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)),)
    assert framer.invalid_lines == 1


def test_line_size_boundary_includes_cr_before_lf() -> None:
    line = b"IMU,0,1,2,3,4,5,6"
    assert ByteFramer(len(line)).feed(line + b"\n") == (parse_line(line),)
    framer = ByteFramer(len(line))
    assert framer.feed(line + b"\r\n") == ()
    assert framer.oversized_lines == 1
    assert ByteFramer(len(line) + 1).feed(line + b"\r\n") == (parse_line(line),)


def test_finalize_is_explicit_and_does_not_accept_partial_serial_reads() -> None:
    framer = ByteFramer()
    assert framer.feed(_mag()) == ()
    assert framer.feed(b"") == ()
    assert framer.valid_records == 0
    assert framer.finalize() == (parse_line(_mag()),)
    assert framer.finalize() == ()
    assert framer.feed(b"MAG,1,2") == ()
    assert framer.finalize() == ()
    assert framer.invalid_lines == 1
    assert framer.buffered_bytes == 0


def test_finalize_discarded_oversized_tail_without_double_counting() -> None:
    framer = ByteFramer(4)
    framer.feed(b"broken")
    assert framer.finalize() == ()
    assert framer.invalid_lines == 1
    assert framer.oversized_lines == 1
    assert framer.feed(b"bad\n") == ()
    assert framer.invalid_lines == 2


def test_mixed_packet_order_has_no_three_line_cycle_assumption() -> None:
    framer = ByteFramer()
    lines = [_mag(), _mag(timestamp="22.14"), b"FOR,0,0,,0,0,,0,0,,0,0,,0,0,", _mag(timestamp="22.15")]
    stream = b"\n".join(islice(cycle(lines), 1000)) + b"\n"
    assert len(framer.feed(stream)) == 1000
    assert framer.invalid_lines == 0


@pytest.mark.parametrize("limit", [0, -1, True, 1.5])
def test_invalid_buffer_limit_is_rejected(limit: int) -> None:
    with pytest.raises(ValueError, match="positive integer"):
        ByteFramer(limit)


@pytest.mark.parametrize(
    ("angle", "reference", "expected"),
    [
        (0, 359.91, 0.09),
        (359.91, 0, -0.09),
        (10, 350, 20),
        (350, 10, -20),
        (180, 0, -180),
        (0, 180, -180),
        (0, 0, 0),
        (720, -720, 0),
        (360, 0, 0),
        (0, 360, 0),
    ],
)
def test_shortest_signed_delta_handles_wrap_without_assumed_zero(
    angle: float, reference: float, expected: float
) -> None:
    assert shortest_signed_delta_degrees(angle, reference) == pytest.approx(expected)


def test_real_ring3_antipodal_rounding_stays_inside_half_open_interval() -> None:
    angle, reference = 134.91, 314.91
    assert angle - reference == math.nextafter(-180.0, -math.inf)
    delta = shortest_signed_delta_degrees(angle, reference)
    assert delta == math.nextafter(180.0, 0.0)
    assert -180.0 <= delta < 180.0
    assert shortest_signed_delta_degrees(reference, angle) == -delta


@pytest.mark.parametrize(
    ("angle", "expected"),
    [
        (math.nextafter(180.0, 0.0), math.nextafter(180.0, 0.0)),
        (180.0, -180.0),
        (math.nextafter(180.0, math.inf), math.nextafter(-180.0, 0.0)),
        (math.nextafter(-180.0, -math.inf), math.nextafter(180.0, 0.0)),
        (-180.0, -180.0),
        (math.nextafter(-180.0, 0.0), math.nextafter(-180.0, 0.0)),
    ],
)
def test_delta_preserves_antipodal_neighbors_and_negative_exact_tie(angle: float, expected: float) -> None:
    delta = shortest_signed_delta_degrees(angle, 0.0)
    assert delta == expected
    assert -180.0 <= delta < 180.0


@pytest.mark.parametrize(
    "value",
    [
        -1.7976931348623157e308,
        -720.0,
        -360.0,
        math.nextafter(0.0, -math.inf),
        0.0,
        math.nextafter(0.0, math.inf),
        134.91,
        180.0,
        314.91,
        math.nextafter(360.0, 0.0),
        360.0,
        720.0,
        1.7976931348623157e308,
    ],
)
def test_delta_half_open_range_survives_normalization_and_large_finite_values(value: float) -> None:
    for reference in (0.0, 180.0, 314.91, -1.7976931348623157e308, 1.7976931348623157e308):
        delta = shortest_signed_delta_degrees(value, reference)
        assert math.isfinite(delta)
        assert -180.0 <= delta < 180.0


@pytest.mark.parametrize(("angle", "reference"), [(math.nan, 0), (0, math.inf), (True, 0), (0, "0")])
def test_delta_rejects_nonfinite_or_nonnumeric_values(angle: float, reference: float) -> None:
    with pytest.raises(ValueError):
        shortest_signed_delta_degrees(angle, reference)
