from types import SimpleNamespace

import pytest
from fastsim.api import ApplicationAuthority, ApplicationControlError

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server.application import ApiError, _read_control_state
from test_server import FakeApplication, _browser_headers, _client, _prepare_run


@pytest.mark.asyncio
@pytest.mark.parametrize("authority", ["read_only", ApplicationAuthority.READ_ONLY])
async def test_read_only_control_state_is_unsupported_with_cors_and_lifecycle(authority):
    fake = FakeApplication()
    fake.authority = authority
    origin = "http://127.0.0.1:4173"
    api = create_http_app(fake, settings=ServerSettings(browser_origins=(origin,)))
    async with api.router.lifespan_context(api), await _client(api, base_url="http://127.0.0.1:8000") as client:
        await _prepare_run(client)
        capabilities = (await client.get("/api/v1/capabilities")).json()
        assert capabilities["reads"]["control_state"] is False
        assert capabilities["reads"]["state"] is True
        assert capabilities["lifecycle"]["start"] is True
        result = await client.get("/api/v1/control/state", headers=_browser_headers(origin))
        assert result.status_code == 501, result.text
        assert result.json()["error"]["code"] == "capability_unavailable"
        assert result.headers["access-control-allow-origin"] == origin
        assert fake.control.state_timeouts == []
        # Realtime sampling shares the same check and cannot open a forbidden session.
        with pytest.raises(ApiError) as error:
            await _read_control_state(SimpleNamespace(application=fake), None)
        assert error.value.status_code == 501


@pytest.mark.asyncio
async def test_background_control_context_remains_available():
    fake = FakeApplication()
    fake.authority = "background"
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api, base_url="http://127.0.0.1:8000") as client:
        await _prepare_run(client)
        assert (await client.get("/api/v1/capabilities")).json()["reads"]["control_state"] is True
        result = await client.get("/api/v1/control/state", params={"timeout_s": 1.25})
        assert result.status_code == 200
        assert fake.control.state_timeouts == [1.25]
        assert fake.control.calls == []


@pytest.mark.asyncio
async def test_no_actuator_context_maps_to_capability_unavailable():
    fake = FakeApplication()

    async def no_targets(timeout=None):
        raise ApplicationControlError("NO_CONTROL_TARGETS", "this Run has no actuator resources")

    fake.control.state = no_targets
    api = create_http_app(fake)
    async with api.router.lifespan_context(api), await _client(api, base_url="http://127.0.0.1:8000") as client:
        await _prepare_run(client)
        result = await client.get("/api/v1/control/state")
        assert result.status_code == 501, result.text
        assert result.json()["error"]["code"] == "capability_unavailable"
