"""Complete-peer WebRTC provider SPI; hardware providers stay isolated here."""

from __future__ import annotations

from collections.abc import Awaitable, Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Protocol

from .media_broker import CameraBrokerPool

SignalSink = Callable[[Mapping[str, object]], Awaitable[None]]


@dataclass(frozen=True, slots=True)
class CameraTrackRequest:
    entity_id: str
    max_fps: float
    max_width: int
    max_height: int
    target_bitrate_kbps: int


@dataclass(frozen=True, slots=True)
class IceServer:
    urls: tuple[str, ...]
    username: str | None = None
    credential: str | None = None

    def public(self) -> dict[str, object]:
        # Credentials are intentionally delivered only inside authenticated
        # signaling and are never represented by this object's repr.
        value: dict[str, object] = {"urls": list(self.urls)}
        if self.username is not None:
            value["username"] = self.username
        if self.credential is not None:
            value["credential"] = self.credential
        return value


class WebRtcPeer(Protocol):
    peer_id: str
    revision: int

    async def offer(
        self,
        *,
        request_id: str,
        cameras: Sequence[CameraTrackRequest],
        preferred_codecs: Sequence[str],
    ) -> dict[str, object]: ...

    async def answer(self, *, peer_id: str, revision: int, sdp: str) -> None: ...

    async def ice(self, *, peer_id: str, revision: int, candidate: object) -> None: ...

    async def close(self) -> None: ...


class WebRtcProvider(Protocol):
    name: str
    encoder: str
    acceleration: str
    codecs: tuple[str, ...]

    def create_peer(
        self,
        *,
        generation: int,
        brokers: CameraBrokerPool,
        signal_sink: SignalSink,
        ice_servers: Sequence[IceServer] = (),
    ) -> WebRtcPeer: ...


def portable_aiortc_provider() -> WebRtcProvider:
    # The optional modules remain absent from every base-import path.
    from .webrtc_aiortc import AiortcSoftwareProvider

    return AiortcSoftwareProvider()


__all__ = (
    "CameraTrackRequest",
    "IceServer",
    "SignalSink",
    "WebRtcPeer",
    "WebRtcProvider",
    "portable_aiortc_provider",
)
