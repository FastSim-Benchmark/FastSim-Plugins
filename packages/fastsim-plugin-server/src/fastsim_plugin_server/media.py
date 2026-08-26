"""Truthful media selection and the public WebRTC provider boundary."""

from __future__ import annotations

import importlib.util
from dataclasses import dataclass
from typing import Literal

from .realtime_protocol import MEDIA_SCHEMA

INSTALL_HINT = "python -m pip install 'fastsim-plugin-server[webrtc]'"


class MediaDependencyError(RuntimeError):
    pass


@dataclass(frozen=True, slots=True)
class MediaSelection:
    requested_mode: Literal["webrtc", "snapshot", "auto"]
    selected_transport: Literal["webrtc", "snapshot"]
    active_transport: Literal["webrtc", "snapshot", "unavailable"]
    provider: str | None
    encoder: str | None
    acceleration: Literal["software", "none"]
    codecs: tuple[str, ...]
    fallback_reason: dict[str, str] | None

    def capability_document(self, *, max_cameras: int) -> dict[str, object]:
        return {
            "requested_mode": self.requested_mode,
            "selected_transport": self.selected_transport,
            "active_transport": self.active_transport,
            "signaling": MEDIA_SCHEMA,
            "provider": self.provider,
            "encoder": self.encoder,
            "acceleration": self.acceleration,
            "codecs": list(self.codecs),
            "max_cameras_per_session": max_cameras,
            "fallback_reason": self.fallback_reason,
            "snapshot": {"jpeg": True, "png": True},
        }


def webrtc_dependencies_available() -> bool:
    return importlib.util.find_spec("aiortc") is not None and importlib.util.find_spec("av") is not None


def select_media_transport(mode: str) -> MediaSelection:
    if mode not in {"webrtc", "snapshot", "auto"}:
        raise ValueError("media mode must be webrtc, snapshot, or auto")
    installed = webrtc_dependencies_available()
    probe = _probe_software_provider() if installed else None
    if mode == "webrtc" and not installed:
        raise MediaDependencyError(f"WebRTC dependencies are unavailable. Install them with: {INSTALL_HINT}")
    if mode == "webrtc" and probe is None:
        raise MediaDependencyError("The installed WebRTC software provider has no usable H264 or VP8 encoder.")
    if mode == "snapshot":
        return MediaSelection(
            requested_mode="snapshot",
            selected_transport="snapshot",
            active_transport="snapshot",
            provider=None,
            encoder=None,
            acceleration="none",
            codecs=(),
            fallback_reason=None,
        )
    if probe is not None:
        encoder, codecs = probe
        return MediaSelection(
            requested_mode=mode,  # type: ignore[arg-type]
            selected_transport="webrtc",
            active_transport="webrtc",
            provider="aiortc",
            encoder=encoder,
            acceleration="software",
            codecs=codecs,
            fallback_reason=None,
        )
    return MediaSelection(
        requested_mode="auto",
        selected_transport="snapshot",
        active_transport="snapshot",
        provider=None,
        encoder=None,
        acceleration="none",
        codecs=(),
        fallback_reason=(
            {"code": "webrtc_extra_missing", "message": "Install fastsim-plugin-server[webrtc]."}
            if not installed
            else {
                "code": "media_provider_unavailable",
                "message": "The installed WebRTC software provider has no usable H264 or VP8 encoder.",
            }
        ),
    )


def _probe_software_provider() -> tuple[str, tuple[str, ...]] | None:
    """Import and probe only public codec APIs; never claim hardware acceleration."""

    try:
        from aiortc import RTCRtpSender
        from av import Codec

        rtc_codecs = {codec.mimeType.lower() for codec in RTCRtpSender.getCapabilities("video").codecs}
        codecs: list[str] = []
        encoder = ""
        if "video/h264" in rtc_codecs:
            Codec("libx264", "w")
            codecs.append("video/H264")
            encoder = "libx264"
        if "video/vp8" in rtc_codecs:
            Codec("libvpx", "w")
            codecs.append("video/VP8")
            if not encoder:
                encoder = "libvpx"
    except (ImportError, LookupError, RuntimeError, ValueError):
        return None
    return (encoder, tuple(codecs)) if codecs else None


__all__ = (
    "INSTALL_HINT",
    "MediaDependencyError",
    "MediaSelection",
    "select_media_transport",
    "webrtc_dependencies_available",
)
