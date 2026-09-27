from __future__ import annotations

import asyncio
import subprocess
import sys
import time
import tomllib
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from test_realtime import _ORIGIN, _prepare, _session, _ticket
from test_server import FakeApplication

from fastsim_plugin_server import RgbFrame, ServerSettings, create_http_app
from fastsim_plugin_server.media import INSTALL_HINT, MediaDependencyError, select_media_transport
from fastsim_plugin_server.media_broker import CameraBrokerPool
from fastsim_plugin_server.realtime_protocol import MEDIA_SCHEMA


def test_distribution_has_exact_webrtc_isaac_compatible_constraints() -> None:
    project = tomllib.loads((Path(__file__).parents[1] / "pyproject.toml").read_text(encoding="utf-8"))
    assert "websockets>=12,<17" in project["project"]["dependencies"]
    assert project["project"]["optional-dependencies"]["webrtc"] == [
        "aiortc>=1.15,<2",
        "av>=17.1,<18",
        "cryptography==46.0.7",
        "pyOpenSSL==25.3.0",
    ]


def test_missing_extra_fails_webrtc_with_exact_hint_and_auto_explains(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("fastsim_plugin_server.media.importlib.util.find_spec", lambda name: None)
    with pytest.raises(MediaDependencyError) as caught:
        select_media_transport("webrtc")
    assert INSTALL_HINT in str(caught.value)
    fallback = select_media_transport("auto")
    assert fallback.active_transport == "snapshot"
    assert fallback.fallback_reason == {
        "code": "webrtc_extra_missing",
        "message": "Install fastsim-plugin-server[webrtc].",
    }
    assert select_media_transport("snapshot").fallback_reason is None


def test_base_package_import_does_not_eagerly_import_aiortc_or_av() -> None:
    # Isolate the cold import from other tests' intentional media/observer use.
    result = subprocess.run(
        [sys.executable, "-c", (
            "import sys; import fastsim_plugin_server; "
            "assert 'fastsim_plugin_server.webrtc_aiortc' not in sys.modules; "
            "assert 'fastsim_plugin_server.encode_observer' not in sys.modules"
        )],
        capture_output=True, text=True, timeout=10,
    )
    assert result.returncode == 0, result.stderr


def test_aiortc_offer_has_multiple_tracks_strict_fields_and_software_capability() -> None:
    pytest.importorskip("aiortc")
    pytest.importorskip("av")
    fake = FakeApplication()

    async def camera(entity_id: str, timeout: float | None = None) -> RgbFrame:
        del timeout
        return RgbFrame(
            b"\x00" * 12,
            width=2,
            height=2,
            generation=1,
            tick=1,
            run_id="demo",
            entity_id=entity_id,
            sim_time_s=1 / 60,
        )

    fake.camera_rgb = camera  # type: ignore[method-assign]
    api = create_http_app(fake, settings=ServerSettings(media_mode="webrtc"))
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        capabilities = client.get("/api/v1/capabilities").json()["features"]["media"]
        assert capabilities["provider"] == "aiortc"
        assert capabilities["encoder"] == "libx264"
        assert capabilities["acceleration"] == "software"
        assert capabilities["codecs"] == ["video/H264", "video/VP8"]
        with _session(client, ticket=_ticket(client)) as websocket:
            websocket.send_json(
                {
                    "schema": MEDIA_SCHEMA,
                    "type": "media.open",
                    "request_id": "media-1",
                    "expected_generation": 1,
                    "cameras": [
                        {
                            "entity_id": "sensors.front",
                            "max_fps": 30,
                            "max_width": 1280,
                            "max_height": 720,
                            "target_bitrate_kbps": 4000,
                        },
                        {
                            "entity_id": "sensors.overview",
                            "max_fps": 20,
                            "max_width": 640,
                            "max_height": 480,
                            "target_bitrate_kbps": 2000,
                        },
                    ],
                    "preferred_codecs": ["video/H264", "video/VP8"],
                }
            )
            offer = websocket.receive_json()
            assert set(offer) == {
                "schema",
                "type",
                "request_id",
                "peer_id",
                "revision",
                "sdp",
                "ice_servers",
                "tracks",
            }
            assert offer["type"] == "media.offer"
            assert offer["revision"] == 1
            assert [track["entity_id"] for track in offer["tracks"]] == ["sensors.front", "sensors.overview"]
            assert len({track["mid"] for track in offer["tracks"]}) == 2
            video_sections = [section for section in offer["sdp"].split("m=") if section.startswith("video ")]
            assert len(video_sections) == 2
            assert all("a=sendonly" in section and "a=sendrecv" not in section for section in video_sections)

            websocket.send_json(
                {
                    "schema": MEDIA_SCHEMA,
                    "type": "media.configure",
                    "request_id": "media-2",
                    "peer_id": offer["peer_id"],
                    "revision": 1,
                    "expected_generation": 1,
                    "cameras": [
                        {
                            "entity_id": "sensors.front",
                            "max_fps": 15,
                            "max_width": 640,
                            "max_height": 360,
                            "target_bitrate_kbps": 1000,
                        }
                    ],
                }
            )
            configured = websocket.receive_json()
            assert configured["type"] == "media.offer"
            assert configured["peer_id"] == offer["peer_id"]
            assert configured["revision"] == 2
            assert len(configured["tracks"]) == 1
            websocket.send_json({"schema": MEDIA_SCHEMA, "type": "media.close", "request_id": "media-close"})
            assert websocket.receive_json()["type"] == "media.closed"


def test_unexpected_media_provider_failure_is_a_safe_protocol_error(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pytest.importorskip("aiortc")
    pytest.importorskip("av")

    class FailingPeer:
        peer_id = "peer-test"
        revision = 0

        async def offer(self, **kwargs: object) -> dict[str, object]:
            del kwargs
            raise RuntimeError("private codec failure details")

        async def close(self) -> None:
            return None

    class FailingProvider:
        def create_peer(self, **kwargs: object) -> FailingPeer:
            del kwargs
            return FailingPeer()

    monkeypatch.setattr(
        "fastsim_plugin_server.realtime.portable_aiortc_provider",
        lambda: FailingProvider(),
    )
    api = create_http_app(FakeApplication(), settings=ServerSettings(media_mode="webrtc"))
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        with _session(client, ticket=_ticket(client)) as websocket:
            websocket.send_json(
                {
                    "schema": MEDIA_SCHEMA,
                    "type": "media.open",
                    "request_id": "media-failure",
                    "expected_generation": 1,
                    "cameras": [{"entity_id": "sensors.front"}],
                }
            )
            failure = websocket.receive_json()
            assert failure["type"] == "error"
            assert failure["request_id"] == "media-failure"
            assert failure["error"] == {
                "code": "media_negotiation_failed",
                "message": "the media provider could not complete negotiation",
                "retryable": False,
            }
            assert "private codec failure details" not in str(failure)

            # Media failure is isolated: the same WebSocket remains usable for
            # control-plane subscriptions.
            websocket.send_json(
                {
                    "schema": "fastsim-realtime/1",
                    "type": "subscription.open",
                    "request_id": "run-after-media-failure",
                    "channel": "run",
                    "options": {},
                }
            )
            assert websocket.receive_json()["type"] == "subscription.accepted"
            assert websocket.receive_json()["stream"] == "run"


class _SyntheticSubscription:
    def __init__(self, *, rate: float, generation: int, entity_id: str) -> None:
        self.rate = rate
        self.run_id = "demo"
        self.generation = generation
        self.entity_id = entity_id
        self.tick = 0
        self.closed = False

    async def receive(self, timeout: float | None = None) -> RgbFrame:
        del timeout
        await asyncio.sleep(1.0 / self.rate)
        self.tick += 1
        return RgbFrame(
            b"\x00\x00\x00",
            width=1,
            height=1,
            generation=self.generation,
            tick=self.tick,
            run_id=self.run_id,
            entity_id=self.entity_id,
        )

    async def close(self) -> None:
        self.closed = True


class _SyntheticApplication:
    def __init__(self) -> None:
        self.rates: list[float] = []
        self.subscriptions: list[_SyntheticSubscription] = []

    async def subscribe_camera_rgb(
        self,
        entity_id: str,
        *,
        max_rate_hz: float,
        capacity: int,
        timeout: float | None,
    ) -> _SyntheticSubscription:
        assert capacity == 1
        assert timeout is None
        self.rates.append(max_rate_hz)
        subscription = _SyntheticSubscription(rate=max_rate_hz, generation=1, entity_id=entity_id)
        self.subscriptions.append(subscription)
        return subscription


@pytest.mark.asyncio
async def test_broker_renegotiates_10hz_and_30hz_and_gates_slow_consumer() -> None:
    application = _SyntheticApplication()

    async def forbidden_one_shot(entity_id: str, timeout: float | None) -> RgbFrame:
        raise AssertionError((entity_id, timeout))

    pool = CameraBrokerPool(
        application_getter=lambda: application,
        one_shot_reader=forbidden_one_shot,
        normalizer=lambda value: value if isinstance(value, RgbFrame) else pytest.fail("bad frame"),
    )
    slow = await pool.acquire("sensors.front", generation=1, max_fps=10)
    await slow.receive(timeout=1.0)
    fast = await pool.acquire("sensors.front", generation=1, max_fps=30)
    await fast.receive(timeout=1.0)
    for _ in range(100):
        if application.rates[-1:] == [30]:
            break
        await asyncio.sleep(0.005)
    assert application.rates[:2] == [10, 30]

    started = time.monotonic()
    await slow.receive(timeout=1.0)
    await slow.receive(timeout=1.0)
    assert time.monotonic() - started >= 0.09

    started = time.monotonic()
    await fast.receive(timeout=1.0)
    await fast.receive(timeout=1.0)
    assert time.monotonic() - started >= 0.025

    await fast.close()
    for _ in range(100):
        if application.rates[-1:] == [10]:
            break
        await asyncio.sleep(0.005)
    assert application.rates[-1] == 10
    await slow.close()
    await pool.close()
    assert all(subscription.closed for subscription in application.subscriptions)


@pytest.mark.asyncio
async def test_real_aiortc_reconfigures_two_one_two_cameras_during_source_cleanup() -> None:
    pytest.importorskip("aiortc")
    pytest.importorskip("av")
    from fastsim_plugin_server.webrtc_aiortc import AiortcSoftwareProvider
    from fastsim_plugin_server.webrtc_provider import CameraTrackRequest

    cleanup_allowed = asyncio.Event()

    class ClosingSubscription(_SyntheticSubscription):
        async def close(self) -> None:
            await cleanup_allowed.wait()
            await super().close()

    class Application(_SyntheticApplication):
        async def subscribe_camera_rgb(self, entity_id: str, **options: object) -> ClosingSubscription:
            source = ClosingSubscription(rate=30, generation=1, entity_id=entity_id)
            self.subscriptions.append(source)
            return source

    application = Application()

    async def unused(entity_id: str, timeout: float | None) -> RgbFrame:
        raise AssertionError((entity_id, timeout))

    async def signal(value: object) -> None:
        return None

    pool = CameraBrokerPool(
        application_getter=lambda: application, one_shot_reader=unused, normalizer=lambda value: value,
    )
    peer = AiortcSoftwareProvider().create_peer(generation=3, brokers=pool, signal_sink=signal)
    cameras = [CameraTrackRequest(entity, 30, 640, 480, 1000) for entity in ("sensors.front", "sensors.overview")]
    try:
        for revision, selected in enumerate((cameras, cameras[:1], cameras), start=1):
            offer = await asyncio.wait_for(
                peer.offer(request_id=f"selection-{revision}", cameras=selected, preferred_codecs=()), timeout=3,
            )
            assert offer["revision"] == revision
            assert len(offer["tracks"]) == len(selected)
            for track in peer._tracks:
                frame = await asyncio.wait_for(track.recv(), timeout=1)
                assert frame.width > 0 and frame.height > 0
    finally:
        cleanup_allowed.set()
        await peer.close()
        await pool.close()
