"""Private HTTP keeps credentials, exact origins and realtime tickets enforced."""
from __future__ import annotations

import sys
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient
from starlette.websockets import WebSocketDisconnect
from test_server import FakeApplication

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server.cli import main
from fastsim_plugin_server.contract import is_private_http_host
from fastsim_plugin_server.realtime_protocol import REALTIME_SCHEMA, TICKET_SCHEMA, WEBSOCKET_SUBPROTOCOL

TOKEN = "private-http-test-bearer-token-32-characters"
BASE = "http://192.168.0.36:8006"
ORIGIN = "https://studio.example"


@pytest.mark.parametrize("host", ["127.0.0.1", "localhost", "10.0.0.1", "172.16.0.1", "192.168.0.36", "::1", "fd12::1"])
def test_private_literal_hosts(host):
    assert is_private_http_host(host)
    assert ServerSettings(host=host, bearer_token=TOKEN, allow_private_http=True)


@pytest.mark.parametrize("host", ["0.0.0.0", "::", "8.8.8.8", "169.254.1.1", "100.64.0.1", "192.0.2.1", "private.example", "2001:db8::1"])
def test_non_private_bind_cannot_enable_http(host):
    assert not is_private_http_host(host)
    with pytest.raises(ValueError, match="concrete loopback or private IP"):
        ServerSettings(host=host, bearer_token=TOKEN, allow_private_http=True)


def test_private_http_does_not_remove_authentication_requirement():
    with pytest.raises(ValueError, match="bearer token"):
        ServerSettings(host="192.168.0.36", allow_private_http=True)


def make_api(enabled=True):
    return create_http_app(FakeApplication(), settings=ServerSettings(
        host="192.168.0.36", port=8006, bearer_token=TOKEN,
        browser_origins=(ORIGIN,), allow_private_http=enabled,
    ))


def test_private_http_auth_origin_and_socket_boundaries():
    with TestClient(make_api(), base_url=BASE) as client:
        assert client.get("/health/live").status_code == 401
        headers = {"Authorization": f"Bearer {TOKEN}", "Origin": ORIGIN}
        ok = client.get("/health/live", headers=headers)
        assert ok.status_code == 200
        assert ok.headers["access-control-allow-origin"] == ORIGIN
        assert client.get("/health/live", headers={"Origin": ORIGIN}).status_code == 401
        assert client.get("/health/live", headers={**headers, "Sec-Fetch-Mode": "cors"}).status_code == 403
        metadata = {"Sec-Fetch-Mode": "cors", "Sec-Fetch-Site": "cross-site", "Sec-Fetch-Dest": "empty"}
        assert client.get("/health/live", headers={**headers, **metadata}).status_code == 200
        preflight = client.options("/health/live", headers={
            "Origin": ORIGIN, "Access-Control-Request-Method": "GET",
            "Access-Control-Request-Headers": "authorization",
            "Access-Control-Request-Private-Network": "true",
        })
        assert preflight.status_code == 204
        assert preflight.headers["access-control-allow-private-network"] == "true"
        assert client.get("/health/live", headers={**headers, "Origin": "https://evil.example"}).status_code == 403
        assert client.get("http://8.8.8.8:8006/health/live", headers={"Authorization": f"Bearer {TOKEN}"}).status_code == 426
    with TestClient(make_api(False), base_url=BASE) as client:
        assert client.get("/health/live", headers={"Authorization": f"Bearer {TOKEN}"}).status_code == 426


def test_private_ws_requires_ticket_and_accepts_authenticated_session():
    with TestClient(make_api(), base_url=BASE) as client:
        url = BASE.replace("http:", "ws:") + "/api/v1/realtime"
        response = client.post("/api/v1/realtime/tickets", headers={
            "Authorization": f"Bearer {TOKEN}", "Origin": ORIGIN,
        }, json={"schema": TICKET_SCHEMA, "client_id": "private-http-browser", "protocol": REALTIME_SCHEMA})
        assert response.status_code == 201
        ticket = response.json()["ticket"]
        with client.websocket_connect(url, subprotocols=[WEBSOCKET_SUBPROTOCOL], headers={"Origin": ORIGIN}) as ws:
            ws.send_json({"schema": REALTIME_SCHEMA, "type": "session.open", "request_id": "hello",
                          "ticket": ticket, "client": {"id": "private-http-browser"}})
            assert ws.receive_json()["type"] == "session.accepted"
        with pytest.raises(WebSocketDisconnect) as caught:
            with client.websocket_connect(url, subprotocols=[WEBSOCKET_SUBPROTOCOL], headers={"Origin": ORIGIN}) as ws:
                ws.send_json({"schema": REALTIME_SCHEMA, "type": "session.open", "request_id": "reused",
                              "ticket": ticket, "client": {"id": "private-http-browser"}})
                ws.receive_json()
        assert caught.value.code == 4401


def test_cli_private_http_explicit_flag_passes_to_single_worker(tmp_path, monkeypatch):
    token = tmp_path / "token"
    token.write_text(TOKEN)
    token.chmod(0o600)
    captured = {}
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda api, **kwargs: captured.update(api=api, **kwargs)))
    monkeypatch.setattr("fastsim_plugin_server.cli.create_http_app", lambda app, settings, **kwargs: settings)
    assert main(["--host", "192.168.0.36", "--port", "8006", "--allow-private-http", "--token-file", str(token)]) == 0
    assert captured["api"].allow_private_http is True
    assert captured["host"] == "192.168.0.36"
    assert captured["ssl_certfile"] is None
    assert captured["proxy_headers"] is False
    assert captured["workers"] == 1


@pytest.mark.parametrize("path,method", [("/health/live", "GET"), ("/api/v1/realtime/tickets", "POST")])
def test_chromium_private_http_preflight_with_only_fetch_mode(path, method):
    # Captured from Chrome to an HTTP LAN target: Site/Dest are absent.
    headers = {"Origin": ORIGIN, "Sec-Fetch-Mode": "cors",
               "Access-Control-Request-Method": method,
               "Access-Control-Request-Headers": "authorization,x-fastsim-client-id"}
    with TestClient(make_api(), base_url=BASE) as client:
        response = client.options(path, headers=headers)
        assert response.status_code == 204
        assert response.headers["access-control-allow-origin"] == ORIGIN
        assert response.headers["access-control-allow-methods"] == method
        assert client.get("/health/live", headers={"Origin": ORIGIN}).status_code == 401
        # The exception only covers OPTIONS, never a partial-metadata API request.
        assert client.get("/health/live", headers={"Origin": ORIGIN, "Sec-Fetch-Mode": "cors",
                          "Authorization": f"Bearer {TOKEN}"}).status_code == 403
        for extra in ({"Origin": "https://evil.example"}, {"Cookie": "session=invalid"},
                      {"Host": "evil.example:8006"}, {"Sec-Fetch-Mode": "no-cors"},
                      {"Sec-Fetch-Dest": "document"}, {"Sec-Fetch-Site": "same-origin"},
                      {"Access-Control-Request-Headers": "x-unknown-header"},
                      {"Access-Control-Request-Method": "TRACE"}):
            assert client.options(path, headers={**headers, **extra}).status_code == 403
        assert client.options("/not-a-route", headers=headers).status_code == 403
    with TestClient(make_api(False), base_url=BASE) as client:
        assert client.options(path, headers=headers).status_code != 204
    with TestClient(make_api(), base_url=BASE.replace("http:", "https:")) as client:
        assert client.options(path, headers=headers).status_code == 403
