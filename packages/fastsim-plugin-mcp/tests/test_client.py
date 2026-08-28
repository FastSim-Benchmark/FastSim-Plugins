from __future__ import annotations

import httpx
import pytest

from fastsim_plugin_mcp.client import FastSimClientError, FastSimHttpClient, HttpClientSettings


def test_settings_reject_unsafe_or_ambiguous_origins() -> None:
    for value in (
        "ftp://127.0.0.1:8000",
        "http://user:secret@127.0.0.1:8000",
        "http://127.0.0.1:8000/api",
        "http://127.0.0.1:8000?next=http://elsewhere",
    ):
        with pytest.raises(ValueError):
            HttpClientSettings(base_url=value)


@pytest.mark.asyncio
async def test_construction_and_close_perform_no_network_io() -> None:
    calls = 0

    def handler(_: httpx.Request) -> httpx.Response:
        nonlocal calls
        calls += 1
        return httpx.Response(500)

    client = FastSimHttpClient(transport=httpx.MockTransport(handler))
    assert calls == 0
    await client.aclose()
    assert calls == 0


@pytest.mark.asyncio
async def test_requests_identify_the_current_gateway_release() -> None:
    seen_user_agent = ""

    def handler(request: httpx.Request) -> httpx.Response:
        nonlocal seen_user_agent
        seen_user_agent = request.headers["user-agent"]
        return httpx.Response(200, json={"api_version": "fastsim-http/1"})

    async with FastSimHttpClient(transport=httpx.MockTransport(handler)) as client:
        await client.request_json("GET", "/api/v1/capabilities")
    assert seen_user_agent == "fastsim-plugin-mcp/0.2.1"


@pytest.mark.asyncio
async def test_bearer_auth_is_operator_configuration_and_errors_are_sanitized() -> None:
    seen_authorization = ""

    def handler(request: httpx.Request) -> httpx.Response:
        nonlocal seen_authorization
        seen_authorization = request.headers["authorization"]
        return httpx.Response(
            503,
            json={
                "schema": "fastsim-http-error/1",
                "request_id": "req-1",
                "error": {"code": "application_not_ready", "message": "application is cold", "retryable": True},
            },
        )

    settings = HttpClientSettings(bearer_token="operator-secret")
    async with FastSimHttpClient(settings, transport=httpx.MockTransport(handler)) as client:
        with pytest.raises(FastSimClientError) as caught:
            await client.request_json("GET", "/api/v1/run")
    assert seen_authorization == "Bearer operator-secret"
    assert caught.value.as_dict() == {
        "code": "application_not_ready",
        "message": "application is cold",
        "retryable": True,
        "http_status": 503,
        "request_id": "req-1",
    }
    assert "operator-secret" not in str(caught.value.as_dict())


@pytest.mark.asyncio
async def test_scene_command_error_details_are_preserved_for_agents() -> None:
    def handler(_: httpx.Request) -> httpx.Response:
        return httpx.Response(
            409,
            json={
                "schema": "fastsim-http-error/1",
                "request_id": "req-scene-1",
                "error": {
                    "code": "stale_generation",
                    "message": "scene command targets a stale generation",
                    "retryable": False,
                    "details": {
                        "service_id": "fastsim.scene.command@1",
                        "command_id": "pose-1",
                        "entity_id": "objects.block",
                        "generation": 6,
                    },
                },
            },
        )

    async with FastSimHttpClient(transport=httpx.MockTransport(handler)) as client:
        with pytest.raises(FastSimClientError) as caught:
            await client.request_json("POST", "/api/v1/scene/entities/objects.block/pose", json_body={})
    assert caught.value.as_dict() == {
        "code": "stale_generation",
        "message": "scene command targets a stale generation",
        "retryable": False,
        "http_status": 409,
        "request_id": "req-scene-1",
        "details": {
            "service_id": "fastsim.scene.command@1",
            "command_id": "pose-1",
            "entity_id": "objects.block",
            "generation": 6,
        },
    }


@pytest.mark.asyncio
async def test_response_limit_is_enforced_while_streaming() -> None:
    payload = b'{"value":"' + b"x" * 4096 + b'"}'

    def handler(_: httpx.Request) -> httpx.Response:
        return httpx.Response(200, content=payload, headers={"Content-Type": "application/json"})

    settings = HttpClientSettings(max_json_bytes=1024)
    async with FastSimHttpClient(settings, transport=httpx.MockTransport(handler)) as client:
        with pytest.raises(FastSimClientError) as caught:
            await client.request_json("GET", "/api/v1/run")
    assert caught.value.code == "response_too_large"


@pytest.mark.asyncio
async def test_protocol_version_mismatch_fails_closed() -> None:
    def handler(_: httpx.Request) -> httpx.Response:
        return httpx.Response(200, json={"api_version": "fastsim-http/2"})

    async with FastSimHttpClient(transport=httpx.MockTransport(handler)) as client:
        with pytest.raises(FastSimClientError) as caught:
            await client.ensure_protocol()
    assert caught.value.code == "unsupported_api_version"
