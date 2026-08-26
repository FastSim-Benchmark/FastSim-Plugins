from __future__ import annotations

import asyncio
import concurrent.futures
import os
import subprocess
import sys
import threading
from pathlib import Path
from typing import Any

import httpx
import pytest

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server import artifacts as artifact_module
from fastsim_plugin_server.artifacts import ArtifactStore, ArtifactStoreError
from fastsim_plugin_server.contract import LaunchMaterial


class _Control:
    async def targets(self) -> tuple[object, ...]:
        return ()

    async def state(self, timeout: float | None = None) -> dict[str, object]:
        del timeout
        return {}

    async def submit_joints(self, **kwargs: object) -> object:
        del kwargs
        raise AssertionError("control is not used by artifact tests")

    async def submit_tracks(self, tracks: object, **kwargs: object) -> object:
        del tracks, kwargs
        raise AssertionError("control is not used by artifact tests")


class _Application:
    def __init__(self) -> None:
        self.control = _Control()
        self.authority = "exclusive"
        self.scenario = {"source": {}, "scene": {}, "behavior": None, "evaluation": None, "digest": "d" * 64}
        self.calls: list[str] = []

    async def __aenter__(self) -> _Application:
        return self

    async def __aexit__(self, exc_type: object, exc: object, tb: object) -> None:
        del exc_type, exc, tb

    async def _call(self, name: str, timeout: float | None = None) -> dict[str, str]:
        del timeout
        self.calls.append(name)
        return {"state": name}

    async def prepare(self, timeout: float | None = None) -> object:
        return await self._call("prepare", timeout)

    async def start(self, timeout: float | None = None) -> object:
        return await self._call("start", timeout)

    async def pause(self, timeout: float | None = None) -> object:
        return await self._call("pause", timeout)

    async def resume(self, timeout: float | None = None) -> object:
        return await self._call("resume", timeout)

    async def single_step(self, timeout: float | None = None) -> object:
        return await self._call("single_step", timeout)

    async def reset(self, timeout: float | None = None) -> object:
        return await self._call("reset", timeout)

    async def stop(self, timeout: float | None = None) -> object:
        return await self._call("stop", timeout)

    async def close(self, timeout: float | None = None) -> object:
        return await self._call("close", timeout)

    async def state(self) -> object:
        return {}

    async def snapshot(self) -> object:
        return {}

    async def plugin_status(self) -> object:
        return {"state": "started", "instances": []}

    async def plugin_events(self) -> object:
        return ()

    async def camera_rgb(self, entity_id: str, timeout: float | None = None) -> object:
        del entity_id, timeout
        raise AssertionError("camera is not used by artifact tests")

    async def particle_fluid(self, entity_id: str, timeout: float | None = None) -> object:
        del entity_id, timeout
        raise AssertionError("fluid is not used by artifact tests")


async def _client(api: Any) -> httpx.AsyncClient:
    return httpx.AsyncClient(transport=httpx.ASGITransport(app=api), base_url="http://127.0.0.1")


async def _terminal(client: httpx.AsyncClient, operation_id: str) -> dict[str, object]:
    for _index in range(200):
        response = await client.get(f"/api/v1/operations/{operation_id}")
        assert response.status_code == 200
        value = response.json()
        if value["state"] in {"succeeded", "failed", "cancelled"}:
            return value
        await asyncio.sleep(0.005)
    raise AssertionError("operation did not become terminal")


def _settings(root: Path, **kwargs: object) -> ServerSettings:
    return ServerSettings(run_output_root=root, **kwargs)


def test_store_uses_one_generation_directory_and_hides_uncommitted_or_unsafe_files(tmp_path: Path) -> None:
    store = ArtifactStore(_settings(tmp_path))
    try:
        generation_path = store.begin_generation(3)
        assert generation_path is not None
        (generation_path / "episode.fsr").write_bytes(b"fsr")
        (generation_path / "camera.mp4").write_bytes(b"video")
        (generation_path / "metrics.json").write_text("{}", encoding="utf-8")
        (generation_path / "large-report.md").write_bytes(b"x" * (1024 * 1024 + 1))
        nested = generation_path / "nested"
        nested.mkdir()
        (nested / "frame.png").write_bytes(b"png")
        (generation_path / ".episode.fsr.part").write_bytes(b"partial")
        (generation_path / "unknown.bin").write_bytes(b"unknown")
        (generation_path / "empty.csv").touch()
        (generation_path / "link.png").symlink_to(generation_path / "metrics.json")
        fifo = generation_path / "pipe.log"
        os.mkfifo(fifo)

        listing = store.list_artifacts(3)
        assert [item["name"] for item in listing["artifacts"]] == [
            "camera.mp4",
            "episode.fsr",
            "large-report.md",
            "metrics.json",
            "nested/frame.png",
        ]
        assert [item["type"] for item in listing["artifacts"]] == [
            "video",
            "recording",
            "report",
            "data",
            "image",
        ]
        assert listing["artifacts"][0]["preview_supported"] is True
        assert listing["artifacts"][1]["preview_supported"] is False
        assert listing["artifacts"][2]["preview_supported"] is False

        with pytest.raises(ArtifactStoreError, match="unsafe"):
            store.open(3, "link.png")
        with pytest.raises(ArtifactStoreError, match="unsafe"):
            store.open(3, "pipe.log")
        with pytest.raises(ArtifactStoreError, match="invalid"):
            store.open(3, "../episode.fsr")
        with pytest.raises(ArtifactStoreError, match="unsupported"):
            store.open(3, "unknown.bin")
        with pytest.raises(ArtifactStoreError, match="stale"):
            store.list_artifacts(2)

        pinned = store.open(3, "episode.fsr")
        store.begin_generation(4)
        try:
            assert os.pread(pinned.descriptor_fd, 3, 0) == b"fsr"
        finally:
            pinned.close()
        with pytest.raises(ArtifactStoreError, match="stale"):
            store.list_artifacts(3)
    finally:
        store.close()


def test_generation_switch_is_linearized_with_an_in_flight_open(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    store = ArtifactStore(_settings(tmp_path))
    release_pin = threading.Event()
    pin_entered = threading.Event()
    begin_entered = threading.Event()
    try:
        generation_three = store.begin_generation(3)
        assert generation_three is not None
        (generation_three / "episode.fsr").write_bytes(b"old")
        generation_four = generation_three.parent / "generation-4"
        generation_four.mkdir()
        (generation_four / "episode.fsr").write_bytes(b"new")
        old_generation_fd = store._generation_fd
        assert old_generation_fd is not None
        original_dup = artifact_module.os.dup
        blocked = False

        def controlled_dup(descriptor: int) -> int:
            nonlocal blocked
            if descriptor == old_generation_fd and not blocked:
                blocked = True
                pin_entered.set()
                assert release_pin.wait(5.0)
            return original_dup(descriptor)

        def switch_generation() -> Path | None:
            begin_entered.set()
            return store.begin_generation(4)

        monkeypatch.setattr(artifact_module.os, "dup", controlled_dup)
        with concurrent.futures.ThreadPoolExecutor(max_workers=2) as executor:
            old_open_future = executor.submit(store.open, 3, "episode.fsr")
            assert pin_entered.wait(2.0)
            switch_future = executor.submit(switch_generation)
            assert begin_entered.wait(2.0)
            assert not switch_future.done()
            release_pin.set()
            opened = old_open_future.result(timeout=2.0)
            assert switch_future.result(timeout=2.0) == generation_four
        try:
            assert os.pread(opened.descriptor_fd, 3, 0) == b"old"
        finally:
            opened.close()
        with pytest.raises(ArtifactStoreError, match="stale"):
            store.open(3, "episode.fsr")
        current = store.open(4, "episode.fsr")
        try:
            assert os.pread(current.descriptor_fd, 3, 0) == b"new"
        finally:
            current.close()
    finally:
        release_pin.set()
        store.close()


def test_wide_tree_scan_succeeds_under_a_low_file_descriptor_limit(tmp_path: Path) -> None:
    script = r"""
import resource
import sys
from pathlib import Path

from fastsim_plugin_server.artifacts import ArtifactStore
from fastsim_plugin_server.contract import ServerSettings

root = Path(sys.argv[1])
soft, hard = resource.getrlimit(resource.RLIMIT_NOFILE)
target = 32 if hard == resource.RLIM_INFINITY else min(32, hard)
resource.setrlimit(resource.RLIMIT_NOFILE, (target, hard))
store = ArtifactStore(ServerSettings(run_output_root=root, max_run_artifacts=512))
try:
    generation = store.begin_generation(1)
    assert generation is not None
    for index in range(256):
        directory = generation / f"dir-{index:03d}"
        directory.mkdir()
        (directory / "value.json").write_text("{}", encoding="utf-8")
    listing = store.list_artifacts(1)
    assert listing["count"] == 256
    assert listing["truncated"] is False
finally:
    store.close()
"""
    result = subprocess.run(
        [sys.executable, "-c", script, str(tmp_path)],
        check=False,
        capture_output=True,
        text=True,
        timeout=20.0,
    )
    assert result.returncode == 0, result.stderr


def test_scan_entry_budget_aborts_and_releases_the_generation_lease(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    store = ArtifactStore(_settings(tmp_path))
    try:
        generation = store.begin_generation(1)
        assert generation is not None
        for index in range(4):
            (generation / f"value-{index}.json").write_text("{}", encoding="utf-8")
        monkeypatch.setattr(artifact_module, "_SCAN_ENTRY_CAP", 3)
        with pytest.raises(ArtifactStoreError, match="scan limit"):
            store.list_artifacts(1)
        opened = store.open(1, "value-0.json")
        try:
            assert os.pread(opened.descriptor_fd, 2, 0) == b"{}"
        finally:
            opened.close()
    finally:
        store.close()


@pytest.mark.asyncio
async def test_artifact_api_lists_downloads_and_ranges_allowlisted_outputs(tmp_path: Path) -> None:
    settings = _settings(tmp_path)
    api = create_http_app(_Application(), settings=settings)
    generation_path = api.state.fastsim_controller.artifacts.generation_path
    assert generation_path is not None
    payload = b"0123456789"
    (generation_path / "episode.fsr").write_bytes(payload)
    (generation_path / "report.md").write_text("# result\n", encoding="utf-8")
    nested = generation_path / "images"
    nested.mkdir()
    (nested / "frame.png").write_bytes(b"png")
    headers = {"X-FastSim-Slot-Generation": "1"}

    async with api.router.lifespan_context(api), await _client(api) as client:
        capabilities = await client.get("/api/v1/capabilities")
        assert capabilities.status_code == 200
        assert capabilities.json()["reads"]["run_artifacts"] is True
        missing_fence = await client.get("/api/v1/run/artifacts")
        assert missing_fence.status_code == 409
        assert missing_fence.json()["error"]["code"] == "slot_generation_required"

        listing = await client.get("/api/v1/run/artifacts", headers=headers)
        assert listing.status_code == 200
        assert listing.json()["slot_generation"] == 1
        assert [item["name"] for item in listing.json()["artifacts"]] == [
            "episode.fsr",
            "images/frame.png",
            "report.md",
        ]

        complete = await client.get("/api/v1/run/artifacts/episode.fsr", headers=headers)
        assert complete.status_code == 200
        assert complete.content == payload
        assert complete.headers["content-disposition"] == 'attachment; filename="episode.fsr"'
        assert complete.headers["x-fastsim-slot-generation"] == "1"
        assert complete.headers["x-fastsim-total-bytes"] == str(len(payload))

        partial = await client.get(
            "/api/v1/run/artifacts/episode.fsr",
            headers={**headers, "Range": "bytes=2-5"},
        )
        assert partial.status_code == 206
        assert partial.content == b"2345"
        assert partial.headers["content-range"] == "bytes 2-5/10"
        assert partial.headers["content-length"] == "4"

        nested_download = await client.get("/api/v1/run/artifacts/images/frame.png", headers=headers)
        assert nested_download.status_code == 200
        assert nested_download.content == b"png"
        traversal = await client.get("/api/v1/run/artifacts/%2E%2E/report.md", headers=headers)
        assert traversal.status_code in {404, 422}

        invalid = await client.get(
            "/api/v1/run/artifacts/episode.fsr",
            headers={**headers, "Range": "bytes=20-30"},
        )
        assert invalid.status_code == 416
        assert invalid.headers["content-range"] == "bytes */10"

        missing = await client.get("/api/v1/run/artifacts/missing.fsr", headers=headers)
        assert missing.status_code == 404
        assert missing.json()["error"]["code"] == "artifact_not_found"


@pytest.mark.asyncio
async def test_dynamic_terminal_slot_retains_artifacts_and_rejects_stale_generation(tmp_path: Path) -> None:
    materials: list[LaunchMaterial] = []
    second_compile_entered = threading.Event()
    second_compile_release = threading.Event()

    def factory(material: LaunchMaterial) -> _Application:
        materials.append(material)
        assert material.run_output_root is not None
        assert material.output_policy is not None
        if len(materials) == 2:
            second_compile_entered.set()
            assert second_compile_release.wait(5.0)
        (material.run_output_root / "episode.json").write_text('{"ok":true}', encoding="utf-8")
        return _Application()

    api = create_http_app(None, settings=_settings(tmp_path), application_factory=factory)
    async with api.router.lifespan_context(api), await _client(api) as client:
        launch = await client.post(
            "/api/v1/run/launch",
            headers={"Idempotency-Key": "artifact-launch-one"},
            json={
                "schema": "fastsim-run-launch/1",
                "source": {"kind": "upload", "filename": "run.yaml", "content": "schema: fastsim/2\n"},
                "target_state": "running",
            },
        )
        assert (await _terminal(client, launch.json()["operation_id"]))["state"] == "succeeded"
        generation_headers = {"X-FastSim-Slot-Generation": "1"}
        assert (await client.get("/api/v1/run/artifacts", headers=generation_headers)).json()["count"] == 1

        close = await client.post(
            "/api/v1/run/close",
            headers={
                "Idempotency-Key": "artifact-close-one",
                "X-FastSim-Slot-Generation": "1",
            },
        )
        assert (await _terminal(client, close.json()["operation_id"]))["state"] == "succeeded"
        assert (await client.get("/api/v1/launch")).json()["slot_state"] == "idle"
        retained = await client.get("/api/v1/run/artifacts/episode.json", headers=generation_headers)
        assert retained.status_code == 200
        assert retained.json() == {"ok": True}

        second = await client.post(
            "/api/v1/run/launch",
            headers={"Idempotency-Key": "artifact-launch-two"},
            json={
                "schema": "fastsim-run-launch/1",
                "source": {"kind": "upload", "filename": "run.yaml", "content": "schema: fastsim/2\n"},
                "target_state": "open",
            },
        )
        try:
            assert await asyncio.to_thread(second_compile_entered.wait, 2.0)
            stale = await client.get("/api/v1/run/artifacts", headers=generation_headers)
            assert stale.status_code == 409
            assert stale.json()["error"]["code"] == "stale_slot_generation"
        finally:
            second_compile_release.set()
        assert (await _terminal(client, second.json()["operation_id"]))["state"] == "succeeded"
        assert materials[0].run_output_root != materials[1].run_output_root


@pytest.mark.asyncio
async def test_artifact_list_and_byte_limits_are_enforced(tmp_path: Path) -> None:
    settings = _settings(
        tmp_path,
        max_run_artifacts=2,
        max_run_artifact_bytes=4,
        max_run_artifact_preview_bytes=4,
    )
    api = create_http_app(_Application(), settings=settings)
    generation_path = api.state.fastsim_controller.artifacts.generation_path
    assert generation_path is not None
    for name in ("a.json", "b.csv", "c.png"):
        (generation_path / name).write_bytes(b"x")
    (generation_path / "large.fsr").write_bytes(b"12345")
    headers = {"X-FastSim-Slot-Generation": "1"}

    async with api.router.lifespan_context(api), await _client(api) as client:
        listing = (await client.get("/api/v1/run/artifacts", headers=headers)).json()
        assert listing["count"] == 2
        assert listing["truncated"] is True
        too_large = await client.get("/api/v1/run/artifacts/large.fsr", headers=headers)
        assert too_large.status_code == 413
        assert too_large.json()["error"]["code"] == "artifact_too_large"
