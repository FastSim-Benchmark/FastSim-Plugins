from __future__ import annotations

import asyncio
import json
import threading
from collections.abc import Iterable
from typing import Any

import httpx
import pytest

from fastsim_plugin_server import create_http_app
from fastsim_plugin_server import installation as module


class Entry:
    def __init__(self, group: str, name: str) -> None:
        self.group = group
        self.name = name

    @property
    def value(self) -> str:
        raise AssertionError("installation inventory must not inspect provider paths")

    def load(self) -> object:
        raise AssertionError("installation inventory must never load an entry point")


class Distribution:
    def __init__(self, name: object, version: object, entries: Iterable[Entry] = ()) -> None:
        self.metadata = {"Name": name, "Version": version}
        self.entry_points = tuple(entries)


def test_real_entry_point_groups_include_custom_distributions_and_skip_unrelated_environment(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    backend = Distribution("acme-robotics-provider", "2.5", [Entry("unirobosim.backends", "custom-backend")])
    monkeypatch.setattr(
        module.metadata,
        "distributions",
        lambda: iter(
            [
                Distribution("fastsim", "0.1.0a37"),
                Distribution("unirobosim", "0.10.5"),
                Distribution("fastsim-plugin-record", "0.3.12", [Entry("fastsim.plugins", "fastsim.record")]),
                Distribution("acme-fast-plugin", "1.2", [Entry("fastsim.plugins", "acme.motion")]),
                Distribution("fastsim-plugin-server", "0.8.5"),
                backend,
                backend,
                Distribution("unirobosim-usd-converter", "0.9.0", [Entry("unirobosim.asset_converters", "usd-rigid")]),
                Distribution("unrelated-private-package", "7.2"),
            ]
        ),
    )
    document = module._read_installation()
    assert document["scope"] == "python_environment"
    assert document["components"] == [
        {"name": "FastSim", "distribution": "fastsim", "version": "0.1.0a37"},
        {"name": "UniRoboSim", "distribution": "unirobosim", "version": "0.10.5"},
    ]
    assert document["plugins"] == [
        {"name": "acme.motion", "distribution": "acme-fast-plugin", "version": "1.2", "discovery": "entry_point"},
        {
            "name": "fastsim.record",
            "distribution": "fastsim-plugin-record",
            "version": "0.3.12",
            "discovery": "entry_point",
        },
        {
            "name": "server",
            "distribution": "fastsim-plugin-server",
            "version": "0.8.5",
            "discovery": "distribution_name",
        },
    ]
    assert document["backends"] == [
        {
            "name": "custom-backend",
            "distribution": "acme-robotics-provider",
            "version": "2.5",
            "discovery": "entry_point",
        },
    ]
    encoded = json.dumps(document)
    assert "unrelated-private-package" not in encoded
    assert "unirobosim-usd-converter" not in encoded
    assert "loaded, compatible, or runnable" in encoded
    assert document["truncated"] is False


def test_bad_metadata_is_partial_safe_and_does_not_expose_paths(monkeypatch: pytest.MonkeyPatch) -> None:
    class BrokenDistribution:
        @property
        def metadata(self) -> Any:
            raise OSError("/private/environment/token=secret")

    monkeypatch.setattr(
        module.metadata,
        "distributions",
        lambda: iter(
            [
                BrokenDistribution(),
                Distribution("", "1", [Entry("fastsim.plugins", "do-not-publish")]),
                Distribution("/private/package", "1", [Entry("fastsim.plugins", "do-not-publish")]),
                Distribution("fastsim", "0.1"),
                Distribution("fastsim", "0.2"),
                Distribution("valid-plugin", "/private/version", [Entry("fastsim.plugins", "valid.name")]),
                Distribution("second-plugin", "x" * 129, [Entry("fastsim.plugins", "")]),
                Distribution("working-backend", "5.0", [Entry("unirobosim.backends", "working")]),
            ]
        ),
    )
    value = module._read_installation()
    assert value["plugins"] == [
        {"name": "valid.name", "distribution": "valid-plugin", "version": None, "discovery": "entry_point"},
    ]
    assert value["components"][0]["version"] is None
    assert value["backends"][0]["version"] == "5.0"
    assert any("invalid or unreadable" in reason for reason in value["limitations"])
    assert "/private" not in json.dumps(value)
    assert "token=secret" not in json.dumps(value)


def test_scan_and_output_limits_are_explicit(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(module, "_MAX_ROWS", 2)
    monkeypatch.setattr(module, "_MAX_DISTRIBUTIONS", 4)
    monkeypatch.setattr(module, "_MAX_ENTRY_POINTS_PER_DISTRIBUTION", 3)
    visited: list[int] = []

    def distributions() -> Any:
        for index in range(100):
            visited.append(index)
            yield Distribution(
                f"plugin-{index}", "1", [Entry("fastsim.plugins", f"p{index}.{item}") for item in range(20)]
            )

    monkeypatch.setattr(module.metadata, "distributions", distributions)
    value = module._read_installation()
    assert len(visited) == 5
    assert len(value["plugins"]) == 2
    assert value["truncated"] is True
    assert any("Inventory is incomplete" in reason for reason in value["limitations"])


def test_scan_time_budget_returns_explicit_partial_inventory(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(module, "_SCAN_BUDGET_S", 0)
    monkeypatch.setattr(module.metadata, "distributions", lambda: iter([Distribution("fastsim", "1")]))
    value = module._read_installation()
    assert value["truncated"] is True
    assert value["components"][0]["version"] is None


async def test_demand_cache_and_cancelled_timeout_readers_keep_only_one_worker(monkeypatch: pytest.MonkeyPatch) -> None:
    started = threading.Event()
    release = threading.Event()
    reads: list[int] = []
    document = module._unavailable("synthetic test metadata")

    def read() -> dict[str, Any]:
        reads.append(threading.get_ident())
        started.set()
        assert release.wait(timeout=2)
        return document

    monkeypatch.setattr(module, "_read_installation", read)
    monkeypatch.setattr(module, "_RESPONSE_TIMEOUT_S", 0.03)
    sampler = module.InstallationSampler()
    assert reads == []
    first = asyncio.create_task(sampler.sample())
    assert await asyncio.to_thread(started.wait, 1)
    first.cancel()
    with pytest.raises(asyncio.CancelledError):
        await first
    timed_out = await sampler.sample()
    assert timed_out["truncated"] is True
    assert "two-second response deadline" in timed_out["limitations"][1]
    assert len(reads) == 1
    assert reads[0] != threading.get_ident()
    release.set()
    assert await sampler.sample() == document
    assert await sampler.sample() == document
    assert len(reads) == 1


async def test_installation_is_direct_grant_authenticated_cors_and_idle_readable(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    pytest.importorskip("cryptography")
    from test_studio_auth import _SERVICE, _headers, _settings, _token

    calls: list[bool] = []
    document = module._unavailable("synthetic metadata")

    async def sample(self: Any, *, refresh: bool = False) -> dict[str, Any]:
        calls.append(refresh)
        return document

    monkeypatch.setattr(module.InstallationSampler, "sample", sample)
    api = create_http_app(settings=_settings())
    async with httpx.AsyncClient(transport=httpx.ASGITransport(app=api), base_url=_SERVICE) as client:
        denied = await client.get("/api/v1/service/installation")
        assert denied.status_code == 401
        assert calls == []
        headers = _headers(_token())
        response = await client.get("/api/v1/service/installation", headers=headers)
        assert response.status_code == 200
        assert response.json() == document
        assert response.headers["access-control-allow-origin"] == headers["Origin"]
        assert response.headers["cache-control"] == "no-store"
        discovery = await client.get("/api/v1", headers=headers)
        assert discovery.json()["installation"] == "/api/v1/service/installation"
        assert calls == [False]
        refreshed = await client.get("/api/v1/service/installation?refresh=true", headers=headers)
        assert refreshed.status_code == 200
        assert calls == [False, True]


async def test_complete_inventory_is_long_cached_and_background_failure_is_visible(monkeypatch):
    complete = module._document([], [{'name':'fastsim.record'}], [], truncated=False, limitations=[])
    partial = module._unavailable('scan budget exhausted under CPU load')
    reads = []
    def read():
        reads.append(1)
        return complete if len(reads) == 1 else partial
    monkeypatch.setattr(module, '_read_installation', read)
    sampler = module.InstallationSampler()
    assert await sampler.sample() == complete
    sampler._sampled_at -= 60  # Former five-second cache would scan again.
    assert await sampler.sample() == complete
    assert len(reads) == 1
    sampler._sampled_at -= module._CACHE_TTL_S
    pending = await sampler.sample()
    assert pending['plugins'] == complete['plugins']
    assert pending['freshness']['refresh_state'] == 'pending'
    await sampler._pending
    stale = await sampler.sample()
    assert stale['truncated'] is False
    assert stale['freshness']['state'] == 'stale'
    assert stale['freshness']['limitations'][-1] == 'scan budget exhausted under CPU load'
    assert stale['sampled_at'] == complete['sampled_at']
    # Explicit refresh cannot retain abilities from an earlier environment.
    refreshed = await sampler.sample(refresh=True)
    assert refreshed['truncated'] is True
    assert refreshed['plugins'] == []
    assert 'freshness' not in refreshed


async def test_refresh_replaces_complete_capabilities_after_package_removal(monkeypatch):
    documents = iter([
        module._document([], [{'name':'fastsim.record'}], [], truncated=False, limitations=[]),
        module._document([], [], [], truncated=False, limitations=[]),
    ])
    monkeypatch.setattr(module, '_read_installation', lambda: next(documents))
    sampler = module.InstallationSampler()
    assert (await sampler.sample())['plugins']
    assert (await sampler.sample(refresh=True))['plugins'] == []
    assert (await sampler.sample())['plugins'] == []


async def test_refresh_invalidates_inflight_old_scan_without_parallel_worker(monkeypatch):
    started, release = threading.Event(), threading.Event()
    reads = []
    def read():
        reads.append(1)
        if len(reads) == 1:
            started.set()
            assert release.wait(2)
            return module._document([], [{'name':'removed.plugin'}], [], truncated=False, limitations=[])
        return module._document([], [], [], truncated=False, limitations=[])
    monkeypatch.setattr(module, '_read_installation', read)
    sampler = module.InstallationSampler()
    first = asyncio.create_task(sampler.sample())
    assert await asyncio.to_thread(started.wait, 1)
    refreshed = asyncio.create_task(sampler.sample(refresh=True))
    await asyncio.sleep(0)
    assert len(reads) == 1
    release.set()
    a, b = await asyncio.gather(first, refreshed)
    assert a['plugins'] == b['plugins'] == []
    assert len(reads) == 2
