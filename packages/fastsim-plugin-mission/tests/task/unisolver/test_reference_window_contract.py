from __future__ import annotations

from dataclasses import FrozenInstanceError
from typing import Any

import pytest

from fastsim_plugin_mission.task.unisolver.wholebody import (
    WholeBodyCommand,
    WholeBodyReferenceFrame,
    WholeBodyReferenceWindow,
)


def _frame(offset: float, value: float = 0.) -> WholeBodyReferenceFrame:
    return WholeBodyReferenceFrame(offset, {"joint": value})


def _command(**overrides: Any) -> WholeBodyCommand:
    fields: dict[str, Any] = {
        "positions": {"joint": .004},
        "done": False,
        "measured_angle": -.7,
        "minimum_distance": .05,
        "grasp_error_m": 0.,
        "secondary_error_m": None,
    }
    fields.update(overrides)
    return WholeBodyCommand(**fields)


def test_legacy_command_keeps_optional_window_absent() -> None:
    positions = {"joint": .004}
    command = _command(positions=positions, done=True)
    assert command.reference_window is None
    assert command.positions is positions
    assert command.done is True


def test_window_copies_frames_and_matches_the_literal_final_command() -> None:
    positions = {"joint": .004}
    final = WholeBodyReferenceFrame(.1, positions)
    window = WholeBodyReferenceWindow(12., (_frame(0.), final))
    command = _command(reference_window=window)
    positions["joint"] = 99.
    assert window.frames[-1].positions["joint"] == .004
    assert command.positions is final.positions
    assert window.basis_timestamp_s == 12.
    assert window.duration_s == .1
    with pytest.raises(TypeError):
        command.positions["joint"] = 3.  # type: ignore[index]
    with pytest.raises(FrozenInstanceError):
        window.basis_timestamp_s = 13.  # type: ignore[misc]


def test_window_accepts_zero_basis_and_sixteen_frames_at_the_duration_bound() -> None:
    frames = tuple(_frame(index / 150.) for index in range(16))
    window = WholeBodyReferenceWindow(0., frames)
    assert len(window.frames) == 16
    assert window.duration_s == .1


@pytest.mark.parametrize("value", [True, -1., float("nan"), float("inf"), "0", 10**400])
def test_window_rejects_invalid_basis_timestamps(value: Any) -> None:
    with pytest.raises(ValueError, match="reference window"):
        WholeBodyReferenceWindow(value, (_frame(0.), _frame(.1)))


@pytest.mark.parametrize("value", [True, -1., float("nan"), float("inf"), "0", 10**400])
def test_frame_rejects_invalid_offsets(value: Any) -> None:
    with pytest.raises(ValueError, match="reference window"):
        WholeBodyReferenceFrame(value, {"joint": 0.})


@pytest.mark.parametrize("positions", [
    {}, {"": 0.}, {" ": 0.}, {1: 0.}, {"joint": True}, {"joint": "0"},
    {"joint": float("nan")}, {"joint": float("inf")}, {"joint": 10**400}, [],
])
def test_frame_rejects_invalid_joint_maps(positions: Any) -> None:
    with pytest.raises(ValueError, match="reference window"):
        WholeBodyReferenceFrame(0., positions)


@pytest.mark.parametrize("frames", [
    (), (_frame(0.),), tuple(_frame(index / 200.) for index in range(17)),
    [_frame(0.), _frame(.1)], (_frame(.01), _frame(.1)),
    (_frame(0.), _frame(0.)), (_frame(0.), _frame(.08), _frame(.04)),
    (_frame(0.), _frame(.1000000001)), (_frame(0.), object()),
    (_frame(0.), WholeBodyReferenceFrame(.1, {"other": 0.})),
])
def test_window_rejects_invalid_shape_or_timing(frames: Any) -> None:
    with pytest.raises(ValueError, match="reference window"):
        WholeBodyReferenceWindow(1., frames)


def test_command_rejects_endpoint_mismatch_and_predicted_completion() -> None:
    window = WholeBodyReferenceWindow(1., (_frame(0.), _frame(.1, .004)))
    with pytest.raises(ValueError, match="final reference frame"):
        _command(positions={"joint": .003}, reference_window=window)
    with pytest.raises(ValueError, match="measured completion"):
        _command(done=True, reference_window=window)
    with pytest.raises(ValueError, match="WholeBodyReferenceWindow"):
        _command(reference_window=object())
