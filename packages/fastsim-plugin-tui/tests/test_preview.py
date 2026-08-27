from __future__ import annotations

import pytest

from fastsim_plugin_tui.models import CameraFrame, JointPathInput
from fastsim_plugin_tui.preview import render_rgb24


def test_camera_frame_rejects_inconsistent_payload() -> None:
    with pytest.raises(ValueError, match="payload length"):
        CameraFrame("camera", 2, 2, 1, 1, b"short")


def test_real_rgb_preview_has_bounded_cells_and_color() -> None:
    frame = CameraFrame(
        "camera",
        2,
        2,
        1,
        1,
        bytes([255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255]),
    )
    preview = render_rgb24(frame, max_width=2, max_rows=1)
    assert preview.plain == "▀▀"
    assert len(preview.spans) == 2
    assert "rgb(255,0,0)" in str(preview.spans[0].style)


def test_joint_path_input_is_rectangular_and_finite() -> None:
    assert JointPathInput(actor="robot", group="arm", path=[[0.0, 1.0]], dt=0.1).dt == 0.1
    with pytest.raises(ValueError, match="equal width"):
        JointPathInput(actor="robot", group="arm", path=[[0.0], [0.0, 1.0]], dt=0.1)
