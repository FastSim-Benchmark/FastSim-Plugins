"""Replay exception adapter over the canonical FSR typed codecs."""

from __future__ import annotations

from fastsim_recording_format import FSRCodecError, StreamDefinition
from fastsim_recording_format import decode_payload as decode_fsr_payload

from .errors import ReplayCodecError


def decode_payload(
    stream: StreamDefinition,
    payload: bytes,
    *,
    max_json_nodes: int = 1_000_000,
    max_json_depth: int = 64,
) -> object:
    """Decode through recording-format while preserving Replay's public codec error."""

    try:
        return decode_fsr_payload(
            stream,
            payload,
            max_json_nodes=max_json_nodes,
            max_json_depth=max_json_depth,
        )
    except FSRCodecError as error:
        raise ReplayCodecError(str(error)) from error


__all__ = ("decode_payload",)
