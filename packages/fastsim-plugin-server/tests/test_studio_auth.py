from __future__ import annotations

import asyncio
import base64
import json
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import httpx
import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from test_server import FakeApplication

from fastsim_plugin_server import ServerSettings, StudioGrantTrust, create_http_app
from fastsim_plugin_server.cli import build_parser, main
from fastsim_plugin_server.gateway import HttpGateway
from fastsim_plugin_server.realtime import _RealtimeSession
from fastsim_plugin_server.realtime_protocol import (
    MEDIA_SCHEMA,
    REALTIME_SCHEMA,
    TICKET_SCHEMA,
    WEBSOCKET_SUBPROTOCOL,
    ProtocolError,
)
from fastsim_plugin_server.studio_auth import (
    StudioGrantBindings,
    StudioGrantError,
    StudioGrantVerifier,
    read_studio_trust_file,
    reject_relay_candidate,
    reject_relay_sdp,
)

pytest.importorskip("cryptography")
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey  # noqa: E402

_FIXTURE = json.loads((Path(__file__).parent / "fixtures/studio_grant_interop.json").read_text())
_ORIGIN = "https://studio.example"
_SERVICE = "https://service.example"
_CLIENT = _FIXTURE["claims"]["client_id"]
_KEY = Ed25519PrivateKey.from_private_bytes(bytes.fromhex(_FIXTURE["private_seed_hex"]))


def _trust() -> StudioGrantTrust:
    return StudioGrantTrust(
        _ORIGIN, "workspace-test", "service-test", (("synthetic-test-key", _FIXTURE["public_key"]),)
    )


def _encode(value: bytes) -> str:
    return base64.urlsafe_b64encode(value).rstrip(b"=").decode("ascii")


def _token(*, changes: dict[str, Any] | None = None, header: dict[str, Any] | None = None) -> str:
    now = int(time.time())
    claims = {**_FIXTURE["claims"], "iat": now, "nbf": now, "exp": now + 120, **(changes or {})}
    protected = {**_FIXTURE["header"], **(header or {})}
    data = ".".join(_encode(json.dumps(value, separators=(",", ":")).encode()) for value in (protected, claims))
    return data + "." + _encode(_KEY.sign(data.encode()))


def _headers(token: str) -> dict[str, str]:
    return {
        "Origin": _ORIGIN,
        "Authorization": f"Bearer {token}",
        "X-FastSim-Client-Id": _CLIENT,
        "Sec-Fetch-Site": "cross-site",
        "Sec-Fetch-Mode": "cors",
        "Sec-Fetch-Dest": "empty",
    }


def _settings(**extra: Any) -> ServerSettings:
    return ServerSettings(
        host="0.0.0.0",
        port=443,
        trusted_hosts=("service.example",),
        browser_origins=(_ORIGIN,),
        studio_grant_trust=_trust(),
        media_mode="snapshot",
        **extra,
    )


def test_fixed_cross_language_fixture_verifies(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("fastsim_plugin_server.studio_auth.time.time", lambda: _FIXTURE["verified_at"])
    verified = StudioGrantVerifier(_trust()).verify(_FIXTURE["token"], client_id=_CLIENT, origin=_ORIGIN)
    assert verified.identity == (_ORIGIN, "user-test", "workspace-test", "service-test", _CLIENT, _ORIGIN)
    assert verified.expires_at == 1800000120


@pytest.mark.parametrize("prefix", ["", "web-client-"])
def test_browser_client_uuid_and_native_web_client_prefix_bind_exactly(prefix: str) -> None:
    client = prefix + _CLIENT
    token = _token(changes={"client_id": client})
    verifier = StudioGrantVerifier(_trust())
    verified = verifier.verify(token, client_id=client, origin=_ORIGIN)
    assert verified.identity[4] == client
    with pytest.raises(StudioGrantError):
        verifier.verify(token, client_id=(_CLIENT if prefix else "web-client-" + _CLIENT), origin=_ORIGIN)


@pytest.mark.parametrize("client", [
    "web-client-not-a-uuid", "web-client-web-client-" + _CLIENT,
    "other-client-" + _CLIENT, "WEB-CLIENT-" + _CLIENT,
    "web-client-" + _CLIENT.replace("-", ""), "web-client-{" + _CLIENT + "}",
    "web-client-ABCDEF00-0000-4000-8000-000000000001",
])
def test_browser_client_prefix_never_weakens_canonical_uuid_validation(client: str) -> None:
    with pytest.raises(StudioGrantError):
        StudioGrantVerifier(_trust()).verify(_token(changes={"client_id": client}), client_id=client, origin=_ORIGIN)


@pytest.mark.parametrize(
    "changes",
    [
        {"iss": "https://wrong.example"},
        {"aud": "other-service"},
        {"workspace_id": "other-workspace"},
        {"scope": "service.modify"},
        {"sub": None},
        {"jti": ""},
        {"client_id": "not-a-uuid"},
        {"iat": True},
        {"nbf": True},
        {"exp": True},
        {"exp": 0},
        {"exp": 9999999999},
        {"nbf": 9999999999},
        {"iat": 9999999999},
    ],
)
def test_wrong_claims_fail_closed(changes: dict[str, Any]) -> None:
    with pytest.raises(StudioGrantError):
        StudioGrantVerifier(_trust()).verify(_token(changes=changes), client_id=_CLIENT, origin=_ORIGIN)


@pytest.mark.parametrize(
    "header",
    [
        {"alg": "none"},
        {"alg": "HS256"},
        {"typ": "JWT"},
        {"kid": "unknown"},
        {"jku": "https://attacker.example/keys"},
        {"jwk": {"kty": "OKP"}},
        {"crit": ["ignored"]},
    ],
)
def test_wrong_protected_headers_fail_closed(header: dict[str, Any]) -> None:
    with pytest.raises(StudioGrantError):
        StudioGrantVerifier(_trust()).verify(_token(header=header), client_id=_CLIENT, origin=_ORIGIN)


def test_bad_signature_duplicate_json_and_client_origin_fail_closed() -> None:
    verifier = StudioGrantVerifier(_trust())
    valid = _token()
    header, payload, _ = valid.split(".")
    tampered = header + "." + payload + "." + _encode(bytes(64))
    duplicate = _encode(b'{"alg":"EdDSA","alg":"EdDSA","typ":"fastsim-studio-access+jwt","kid":"synthetic-test-key"}')
    for token in (tampered, duplicate + "." + payload + "." + _encode(bytes(64)), "a.b.c", valid + "=", "x" * 8193):
        with pytest.raises(StudioGrantError):
            verifier.verify(token, client_id=_CLIENT, origin=_ORIGIN)
    for client, origin in ((None, _ORIGIN), (_CLIENT, None), ("other", _ORIGIN), (_CLIENT, "https://other.example")):
        with pytest.raises(StudioGrantError):
            verifier.verify(valid, client_id=client, origin=origin)


def test_trust_file_cli_is_local_bounded_and_pinned(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "trust.json"
    document = {
        "schema": "fastsim-studio-trust/1",
        "issuer": _ORIGIN,
        "workspace_id": "workspace-test",
        "service_id": "service-test",
        "keys": [{"kid": "synthetic-test-key", "public_key": _FIXTURE["public_key"]}],
    }
    path.write_text(json.dumps(document))
    assert read_studio_trust_file(path) == _trust()
    assert "--studio-trust-file" in build_parser().format_help()
    captured: dict[str, Any] = {}
    monkeypatch.setattr(
        "fastsim_plugin_server.cli.create_http_app", lambda app, settings, **kw: captured.update(settings=settings)
    )
    monkeypatch.setitem(__import__("sys").modules, "uvicorn", SimpleNamespace(run=lambda *args, **kw: None))
    assert main(["--studio-trust-file", str(path), "--media-mode", "snapshot"]) == 0
    assert captured["settings"].studio_grant_trust == _trust()
    with pytest.raises(ValueError):
        read_studio_trust_file(Path("relative.json"))
    path.write_text(json.dumps({**document, "jwks_url": "https://not-fetched.example"}))
    with pytest.raises(ValueError):
        read_studio_trust_file(path)
    with pytest.raises(ValueError):
        StudioGrantTrust(_ORIGIN, "workspace-test", "service-test", _trust().keys * 2)


async def test_grant_rest_ticket_binding_cors_tls_and_bearer_compatibility() -> None:
    bearer = "personal-cli-token-kept-private-32-chars"
    api = create_http_app(FakeApplication(), settings=_settings(bearer_token=bearer))
    async with api.router.lifespan_context(api):  # noqa: SIM117
        async with httpx.AsyncClient(transport=httpx.ASGITransport(app=api), base_url=_SERVICE) as client:
            headers = _headers(_token())
            assert (await client.get("/health/live", headers=headers)).status_code == 200
            assert (await client.get("/health/live", headers={"Authorization": f"Bearer {bearer}"})).status_code == 200
            assert (await client.get("/health/live")).status_code == 401
            assert (
                await client.get("/health/live", headers={**headers, "X-FastSim-Client-Id": "other"})
            ).status_code == 401
            preflight = await client.options(
                "/health/live",
                headers={
                    "Sec-Fetch-Site": "cross-site",
                    "Sec-Fetch-Mode": "cors",
                    "Sec-Fetch-Dest": "empty",
                    "Origin": _ORIGIN,
                    "Access-Control-Request-Method": "GET",
                    "Access-Control-Request-Headers": "authorization,x-fastsim-client-id",
                },
            )
            assert preflight.status_code == 204
            ticket_body = {"schema": TICKET_SCHEMA, "protocol": REALTIME_SCHEMA, "client_id": _CLIENT}
            assert (await client.post("/api/v1/realtime/tickets", headers=headers, json=ticket_body)).status_code == 201
            denied = await client.post(
                "/api/v1/realtime/tickets",
                headers=headers,
                json={**ticket_body, "client_id": "different"},
            )
            assert denied.status_code == 403
            insecure = await client.get("http://service.example:443/health/live", headers=headers)
            assert insecure.status_code == 426


def test_same_binding_renews_without_old_tokens_extending_or_other_client_crossing() -> None:
    verifier = StudioGrantVerifier(_trust())
    registry = StudioGrantBindings(capacity=2)
    now = int(time.time())
    old = verifier.verify(_token(changes={"exp": now + 20}), client_id=_CLIENT, origin=_ORIGIN)
    fresh = verifier.verify(_token(changes={"exp": now + 90}), client_id=_CLIENT, origin=_ORIGIN)
    binding = registry.bind(old)
    assert registry.bind(fresh) is binding
    renewed_deadline = binding.deadline
    assert registry.bind(old) is binding
    assert binding.deadline == renewed_deadline
    other = verifier.verify(_token(changes={"sub": "different"}), client_id=_CLIENT, origin=_ORIGIN)
    assert registry.bind(other) is not binding
    with pytest.raises(StudioGrantError):
        registry.bind(verifier.verify(_token(changes={"sub": "third"}), client_id=_CLIENT, origin=_ORIGIN))
    binding.deadline = time.monotonic() - 1
    registry.bind(verifier.verify(_token(changes={"sub": "third"}), client_id=_CLIENT, origin=_ORIGIN))
    assert len(registry._bindings) == 2


def test_realtime_media_survive_direct_renewal_and_close_at_expiry() -> None:
    api = create_http_app(FakeApplication(), settings=_settings())
    controller = api.state.fastsim_controller
    closed: list[str] = []

    class Peer:
        peer_id = "same-media-peer"
        revision = 1

        async def close(self) -> None:
            closed.append(self.peer_id)

    peer = Peer()
    now = int(time.time())
    with TestClient(api, base_url=_SERVICE) as client:
        ticket = client.post(
            "/api/v1/realtime/tickets",
            headers=_headers(_token(changes={"exp": now + 2})),
            json={
                "schema": TICKET_SCHEMA,
                "protocol": REALTIME_SCHEMA,
                "client_id": _CLIENT,
            },
        ).json()["ticket"]
        with client.websocket_connect(
            "wss://service.example/api/v1/realtime",
            subprotocols=[WEBSOCKET_SUBPROTOCOL],
            headers={"Origin": _ORIGIN},
        ) as websocket:
            websocket.send_json(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "session.open",
                    "request_id": "open",
                    "ticket": ticket,
                    "client": {"id": _CLIENT},
                }
            )
            assert websocket.receive_json()["type"] == "session.accepted"

            async def attach_peer() -> Any:
                session = next(iter(controller.realtime._sessions))
                session._media_peer = peer
                return session

            session = client.portal.call(attach_peer)
            assert client.get("/health/live", headers=_headers(_token(changes={"exp": now + 4}))).status_code == 200
            time.sleep(2.05)
            assert session._media_peer is peer
            assert closed == []
            websocket.send_json({"schema": REALTIME_SCHEMA, "type": "unsupported", "request_id": "still-open"})
            assert websocket.receive_json()["type"] == "error"
            with pytest.raises(WebSocketDisconnect) as expired:
                websocket.receive_json()
            assert expired.value.code == 4401
        assert closed == ["same-media-peer"]


async def test_expiry_stops_stream_bytes_but_not_already_accepted_jobs(monkeypatch: pytest.MonkeyPatch) -> None:
    original = StudioGrantBindings.bind

    def short_binding(self: StudioGrantBindings, grant: Any) -> Any:
        binding = original(self, grant)
        binding.deadline = time.monotonic() + 0.03
        return binding

    monkeypatch.setattr(StudioGrantBindings, "bind", short_binding)
    job_done = asyncio.Event()
    stream_closed = asyncio.Event()

    async def accepted_job() -> None:
        await asyncio.sleep(0.08)
        job_done.set()

    async def app(scope: Any, receive: Any, send: Any) -> None:
        asyncio.create_task(accepted_job())
        try:
            await send({"type": "http.response.start", "status": 200, "headers": []})
            await send({"type": "http.response.body", "body": b"first", "more_body": True})
            await asyncio.sleep(1)
            await send({"type": "http.response.body", "body": b"forbidden-after-expiry", "more_body": False})
        finally:
            stream_closed.set()

    messages: list[dict[str, Any]] = []

    async def receive() -> dict[str, Any]:
        return {"type": "http.request", "body": b"", "more_body": False}

    async def send(message: dict[str, Any]) -> None:
        messages.append(message)

    await HttpGateway(app, _settings())(
        {
            "type": "http",
            "scheme": "https",
            "method": "GET",
            "path": "/stream",
            "server": ("service.example", 443),
            "headers": [
                (b"host", b"service.example"),
                *[(k.lower().encode(), v.encode()) for k, v in _headers(_token()).items()],
            ],
        },
        receive,
        send,
    )
    assert stream_closed.is_set()
    assert [message.get("body") for message in messages if message["type"] == "http.response.body"] == [b"first"]
    await asyncio.wait_for(job_done.wait(), timeout=1)


def test_direct_media_rejects_relay_both_sdp_and_trickle_but_allows_global_host() -> None:
    direct = "candidate:1 1 udp 123 8.8.8.8 4500 typ host"
    reject_relay_candidate(direct)
    reject_relay_candidate(direct.replace("typ host", "typ srflx"))
    relay = direct.replace("typ host", "typ relay")
    with pytest.raises(ValueError):
        reject_relay_candidate(relay)
    with pytest.raises(ValueError):
        reject_relay_sdp("v=0\r\na=" + relay + "\r\n")


async def test_grant_signaling_never_delivers_relay_candidates_to_media_peer() -> None:
    delivered: list[dict[str, object]] = []

    class Peer:
        peer_id = "peer-test"
        revision = 1

        async def answer(self, **kwargs: object) -> None:
            delivered.append(kwargs)

        async def ice(self, **kwargs: object) -> None:
            delivered.append(kwargs)

    session = _RealtimeSession(SimpleNamespace(performance=None), None, origin=_ORIGIN)
    session._media_peer = Peer()
    grant = StudioGrantVerifier(_trust()).verify(_token(), client_id=_CLIENT, origin=_ORIGIN)
    session._studio_binding = StudioGrantBindings().bind(grant)
    relay = "candidate:1 1 udp 123 8.8.8.8 4500 typ relay"
    common = {"schema": MEDIA_SCHEMA, "request_id": "ice-test", "peer_id": "peer-test", "revision": 1}
    with pytest.raises(ProtocolError, match="invalid or stale"):
        await session._dispatch_media({**common, "type": "media.answer", "sdp": "v=0\r\na=" + relay + "\r\n"})
    await session._dispatch_media({**common, "type": "media.ice", "candidate": {"candidate": relay}})
    assert delivered == []
    await session._dispatch_media({
        **common, "type": "media.ice", "candidate": {"candidate": relay.replace("typ relay", "typ host")},
    })
    assert len(delivered) == 1


async def test_auth_expiry_stops_media_before_waiting_for_socket_close() -> None:
    media_closed = asyncio.Event()
    socket_closing = asyncio.Event()
    release_socket = asyncio.Event()

    class Peer:
        async def close(self) -> None:
            media_closed.set()

    async def close_socket(**kwargs: object) -> None:
        socket_closing.set()
        await release_socket.wait()

    session = _RealtimeSession(SimpleNamespace(performance=None), SimpleNamespace(close=close_socket), origin=_ORIGIN)
    grant = StudioGrantVerifier(_trust()).verify(_token(), client_id=_CLIENT, origin=_ORIGIN)
    session._studio_binding = StudioGrantBindings().bind(grant)
    session._studio_binding.deadline = time.monotonic() - 1
    session._media_peer = Peer()
    expiry = asyncio.create_task(session._authorization_expiry())
    await asyncio.wait_for(socket_closing.wait(), timeout=1)
    assert media_closed.is_set()
    expiry.cancel()
    with pytest.raises(asyncio.CancelledError):
        await expiry
