"""Portable software WebRTC provider using only public aiortc/PyAV APIs."""

from __future__ import annotations

import asyncio
import json
import time
import uuid
from collections.abc import Sequence
from contextlib import suppress
from fractions import Fraction
from typing import Any, cast

from aiortc import (
    RTCConfiguration,
    RTCIceCandidate,
    RTCIceServer,
    RTCPeerConnection,
    RTCRtpSender,
    RTCSessionDescription,
    VideoStreamTrack,
)
from aiortc.sdp import candidate_from_sdp, candidate_to_sdp
from av import VideoFrame

from .media_broker import BrokerFrame, CameraBrokerPool, CameraConsumer
from .performance import PerformanceCollector
from .realtime_protocol import MEDIA_SCHEMA
from .webrtc_provider import CameraTrackRequest, IceServer, SignalSink


class _CameraVideoTrack(VideoStreamTrack):
    def __init__(
        self,
        *,
        request: CameraTrackRequest,
        consumer: CameraConsumer,
        generation: int,
        metadata_channel: Any,
        performance: PerformanceCollector | None = None,
    ) -> None:
        super().__init__()
        self.request = request
        self._consumer = consumer
        self._generation = generation
        self._metadata_channel = metadata_channel
        self._closed = False
        self._performance = performance

    async def recv(self) -> VideoFrame:
        received = await self._consumer.receive(timeout=None)
        if self._performance is not None and self._performance.active:
            with self._performance.measure("video_frame_prepare"):
                frame = _video_frame(received, self.request)
        else:
            frame = _video_frame(received, self.request)
        self._send_metadata(received, frame.width, frame.height)
        return frame

    def stop(self) -> None:
        if self._closed:
            return
        self._closed = True
        super().stop()
        asyncio.create_task(self._consumer.close(), name=f"fastsim-webrtc:track-close:{self.id}")

    def _send_metadata(self, received: BrokerFrame, width: int, height: int) -> None:
        channel = self._metadata_channel
        if getattr(channel, "readyState", None) != "open" or getattr(channel, "bufferedAmount", 0) > 64 * 1024:
            return
        source = received.frame
        value: dict[str, object] = {
            "entity_id": self.request.entity_id,
            "generation": self._generation,
            "capture_sequence": received.capture_sequence,
            "tick": source.tick,
            "width": width,
            "height": height,
            "dropped_since_last": received.dropped_since_last,
        }
        if source.sim_time_s is not None:
            value["sim_time_s"] = source.sim_time_s
        with suppress(Exception):
            if self._performance is not None and self._performance.active:
                with self._performance.measure("camera_metadata_serialize"):
                    encoded = json.dumps(value, allow_nan=False, separators=(",", ":"))
                with self._performance.measure("camera_metadata_send"):
                    channel.send(encoded)
            else:
                channel.send(json.dumps(value, allow_nan=False, separators=(",", ":")))


class AiortcPeer:
    def __init__(
        self,
        *,
        generation: int,
        brokers: CameraBrokerPool,
        signal_sink: SignalSink,
        ice_servers: Sequence[IceServer],
    ) -> None:
        self.peer_id = f"peer-{uuid.uuid4()}"
        self.revision = 0
        self._generation = generation
        self._brokers = brokers
        self._signal_sink = signal_sink
        self._ice_servers = tuple(ice_servers)
        self._connection: RTCPeerConnection | None = None
        self._tracks: list[_CameraVideoTrack] = []
        self._lock = asyncio.Lock()
        self._closed = False

    async def offer(
        self,
        *,
        request_id: str,
        cameras: Sequence[CameraTrackRequest],
        preferred_codecs: Sequence[str],
    ) -> dict[str, object]:
        async with self._lock:
            if self._closed:
                raise RuntimeError("the WebRTC peer is closed")
            await self._replace_connection()
            configuration = RTCConfiguration(
                iceServers=[
                    RTCIceServer(
                        urls=list(server.urls),
                        username=server.username,
                        credential=server.credential,
                    )
                    for server in self._ice_servers
                ]
            )
            connection = RTCPeerConnection(configuration=configuration)
            self._connection = connection
            self.revision += 1
            revision = self.revision

            @connection.on("icecandidate")
            async def on_icecandidate(candidate: RTCIceCandidate | None) -> None:
                if self._connection is not connection or self.revision != revision:
                    return
                value: object = None
                if candidate is not None:
                    value = {
                        "candidate": "candidate:" + candidate_to_sdp(candidate),
                        "sdpMid": getattr(candidate, "sdpMid", None),
                        "sdpMLineIndex": getattr(candidate, "sdpMLineIndex", None),
                    }
                await self._signal_sink(
                    {
                        "schema": MEDIA_SCHEMA,
                        "type": "media.ice",
                        "peer_id": self.peer_id,
                        "revision": revision,
                        "candidate": value,
                    }
                )

            @connection.on("connectionstatechange")
            async def on_connectionstatechange() -> None:
                if connection.connectionState == "failed":
                    await self._signal_sink(
                        {
                            "schema": MEDIA_SCHEMA,
                            "type": "media.ended",
                            "peer_id": self.peer_id,
                            "revision": revision,
                            "reason": "ice_failed",
                        }
                    )

            metadata = connection.createDataChannel(
                "fastsim-camera-meta-v1",
                ordered=False,
                maxRetransmits=0,
            )
            selected_codecs = _codec_preferences(preferred_codecs)
            track_descriptors: list[dict[str, object]] = []
            for camera in cameras:
                consumer = await self._brokers.acquire(
                    camera.entity_id,
                    generation=self._generation,
                    max_fps=camera.max_fps,
                )
                track = _CameraVideoTrack(
                    request=camera,
                    consumer=consumer,
                    generation=self._generation,
                    metadata_channel=metadata,
                    performance=self._brokers.performance,
                )
                self._tracks.append(track)
                sender = connection.addTrack(track)
                transceiver = next(item for item in connection.getTransceivers() if item.sender is sender)
                transceiver.direction = "sendonly"
                if selected_codecs:
                    transceiver.setCodecPreferences(selected_codecs)
                width, height = _bounded_dimensions(camera.max_width, camera.max_height)
                track_descriptors.append(
                    {
                        "entity_id": camera.entity_id,
                        "mid": str(len(track_descriptors)),
                        "track_id": track.id,
                        "width": width,
                        "height": height,
                        "max_fps": camera.max_fps,
                    }
                )

            offer = await connection.createOffer()
            await connection.setLocalDescription(offer)
            local = connection.localDescription
            if local is None:
                raise RuntimeError("aiortc did not produce a local offer")
            for descriptor, transceiver in zip(track_descriptors, connection.getTransceivers(), strict=False):
                if transceiver.kind == "video" and transceiver.mid is not None:
                    descriptor["mid"] = transceiver.mid
            return {
                "schema": MEDIA_SCHEMA,
                "type": "media.offer",
                "request_id": request_id,
                "peer_id": self.peer_id,
                "revision": revision,
                "sdp": local.sdp,
                "ice_servers": [server.public() for server in self._ice_servers],
                "tracks": track_descriptors,
            }

    async def answer(self, *, peer_id: str, revision: int, sdp: str) -> None:
        connection = self._current(peer_id, revision)
        if type(sdp) is not str or not 1 <= len(sdp.encode("utf-8")) <= 256 * 1024:
            raise ValueError("answer SDP is invalid")
        await connection.setRemoteDescription(RTCSessionDescription(sdp=sdp, type="answer"))

    async def ice(self, *, peer_id: str, revision: int, candidate: object) -> None:
        connection = self._current(peer_id, revision)
        if candidate is None:
            await connection.addIceCandidate(None)
            return
        if type(candidate) is not dict or set(candidate) - {"candidate", "sdpMid", "sdpMLineIndex"}:
            raise ValueError("ICE candidate is invalid")
        raw = candidate.get("candidate")
        if type(raw) is not str or not 1 <= len(raw.encode("utf-8")) <= 4096:
            raise ValueError("ICE candidate is invalid")
        parsed = candidate_from_sdp(raw.removeprefix("candidate:"))
        mid = candidate.get("sdpMid")
        line = candidate.get("sdpMLineIndex")
        if mid is not None and type(mid) is not str:
            raise ValueError("ICE sdpMid is invalid")
        if line is not None and (type(line) is not int or not 0 <= line <= 128):
            raise ValueError("ICE sdpMLineIndex is invalid")
        parsed.sdpMid = mid
        parsed.sdpMLineIndex = line
        await connection.addIceCandidate(parsed)

    async def close(self) -> None:
        async with self._lock:
            if self._closed:
                return
            self._closed = True
            await self._replace_connection()

    async def _replace_connection(self) -> None:
        connection = self._connection
        self._connection = None
        tracks = self._tracks
        self._tracks = []
        for track in tracks:
            track.stop()
        if connection is not None:
            await connection.close()

    def _current(self, peer_id: str, revision: int) -> RTCPeerConnection:
        connection = self._connection
        if peer_id != self.peer_id or revision != self.revision or connection is None or self._closed:
            raise LookupError("the WebRTC peer or revision is stale")
        return connection


class AiortcSoftwareProvider:
    name = "aiortc"
    encoder = "libx264"
    acceleration = "software"
    codecs: tuple[str, ...] = ("video/H264", "video/VP8")

    def create_peer(
        self,
        *,
        generation: int,
        brokers: CameraBrokerPool,
        signal_sink: SignalSink,
        ice_servers: Sequence[IceServer] = (),
    ) -> AiortcPeer:
        return AiortcPeer(
            generation=generation,
            brokers=brokers,
            signal_sink=signal_sink,
            ice_servers=ice_servers,
        )


def _codec_preferences(preferred: Sequence[str]) -> list[Any]:
    requested = tuple(preferred) or ("video/H264", "video/VP8")
    supported = RTCRtpSender.getCapabilities("video").codecs
    selected: list[Any] = []
    for mime_type in requested:
        selected.extend(codec for codec in supported if codec.mimeType.lower() == mime_type.lower())
    return selected


def _video_frame(received: BrokerFrame, request: CameraTrackRequest) -> VideoFrame:
    source = received.frame
    frame = VideoFrame(source.width, source.height, format="rgb24")
    plane = frame.planes[0]
    row_bytes = source.width * 3
    if plane.line_size == row_bytes:
        plane.update(source.data)
    else:
        padded = bytearray(plane.buffer_size)
        for row in range(source.height):
            source_start = row * row_bytes
            target_start = row * plane.line_size
            padded[target_start : target_start + row_bytes] = source.data[source_start : source_start + row_bytes]
        # PyAV accepts every contiguous buffer here, although its annotation is
        # narrower than the runtime Buffer Protocol contract.  Keep the mutable
        # staging buffer to avoid a second full-frame allocation and copy.
        plane.update(cast(bytes, padded))
    width, height = _fit_dimensions(source.width, source.height, request.max_width, request.max_height)
    if width != source.width or height != source.height:
        frame = frame.reformat(width=width, height=height, format="yuv420p")
    frame.pts = int(time.monotonic() * 90_000)
    frame.time_base = Fraction(1, 90_000)
    return frame


def _fit_dimensions(width: int, height: int, max_width: int, max_height: int) -> tuple[int, int]:
    scale = min(1.0, max_width / width, max_height / height)
    fitted_width = max(2, int(width * scale) // 2 * 2)
    fitted_height = max(2, int(height * scale) // 2 * 2)
    return fitted_width, fitted_height


def _bounded_dimensions(max_width: int, max_height: int) -> tuple[int, int]:
    return max(160, min(max_width, 3840)), max(120, min(max_height, 2160))


__all__ = ("AiortcPeer", "AiortcSoftwareProvider")
