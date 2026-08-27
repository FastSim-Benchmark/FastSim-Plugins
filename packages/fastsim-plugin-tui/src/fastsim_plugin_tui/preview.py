"""Render real encoded or RGB24 camera samples with terminal color cells."""

from __future__ import annotations

from io import BytesIO

from PIL import Image, UnidentifiedImageError
from rich.style import Style
from rich.text import Text

from .models import CameraFrame, EncodedCameraFrame


def decode_encoded_frame(frame: EncodedCameraFrame) -> CameraFrame:
    """Decode one bounded Server JPEG/PNG response without changing its identity."""

    try:
        with Image.open(BytesIO(frame.data)) as image:
            image.load()
            if image.width != frame.width or image.height != frame.height:
                raise ValueError("encoded camera dimensions do not match FastSim headers")
            rgb = image.convert("RGB").tobytes()
    except (UnidentifiedImageError, OSError) as exc:
        raise ValueError("camera response is not a valid JPEG or PNG image") from exc
    return CameraFrame(
        entity_id=frame.entity_id,
        width=frame.width,
        height=frame.height,
        generation=frame.generation,
        tick=frame.tick,
        data=rgb,
        sim_time_s=frame.sim_time_s,
        run_id=frame.run_id,
    )


def render_encoded(frame: EncodedCameraFrame, *, max_width: int = 64, max_rows: int = 22) -> Text:
    return render_rgb24(decode_encoded_frame(frame), max_width=max_width, max_rows=max_rows)


def render_rgb24(frame: CameraFrame, *, max_width: int = 64, max_rows: int = 22) -> Text:
    """Downsample one real frame into upper-half-block terminal cells.

    Each cell stores two source pixels: the upper pixel is the foreground and
    the lower pixel is the background. This is an inspection preview, not a
    generated or substituted image.
    """

    if max_width < 1 or max_rows < 1:
        raise ValueError("preview dimensions must be positive")
    columns = min(frame.width, max_width)
    rows = min((frame.height + 1) // 2, max_rows)
    result = Text(no_wrap=True, overflow="crop")
    for row in range(rows):
        upper_y = min(frame.height - 1, int(row * frame.height / rows))
        lower_y = min(frame.height - 1, int((row + 0.5) * frame.height / rows))
        for column in range(columns):
            x = min(frame.width - 1, int(column * frame.width / columns))
            upper = _pixel(frame, x, upper_y)
            lower = _pixel(frame, x, lower_y)
            result.append(
                "▀",
                Style(
                    color=f"rgb({upper[0]},{upper[1]},{upper[2]})",
                    bgcolor=f"rgb({lower[0]},{lower[1]},{lower[2]})",
                ),
            )
        if row + 1 < rows:
            result.append("\n")
    return result


def _pixel(frame: CameraFrame, x: int, y: int) -> tuple[int, int, int]:
    offset = (y * frame.width + x) * 3
    return frame.data[offset], frame.data[offset + 1], frame.data[offset + 2]


__all__ = ("decode_encoded_frame", "render_encoded", "render_rgb24")
