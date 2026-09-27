"""No-runtime source inspection and launch-time snapshot/profile guarantees."""

from __future__ import annotations

import hashlib
import json
import sys
from dataclasses import replace
from types import SimpleNamespace

import pytest
from test_dynamic_launch import _Application, _client, _terminal

from fastsim_plugin_server import LaunchRoot, ServerSettings, create_http_app
from fastsim_plugin_server.cli import main
from fastsim_plugin_server.launch import LaunchSourceStore
from fastsim_plugin_server.models import ServerPathLaunchSource, UploadLaunchSource


def config(profile: str | None = None) -> str:
    runtime = f"\nruntime: {{launch_profile: {profile}}}" if profile else ""
    return f"schema: fastsim/2\nname: inspection\nbackend: pybullet\nscenario: {{scene: {{}}}}{runtime}\n"


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "profile,expected",
    [(None, "headless"), ("visible", "visible"), ("headless", "headless"), ("headless-physics", "headless-physics")],
)
@pytest.mark.parametrize("kind", ["server_path", "upload"])
async def test_inspect_sources_without_opening_run(tmp_path, profile, expected, kind):
    content = config(profile)
    (tmp_path / "run.yaml").write_text(content)

    def no_factory(material):
        raise AssertionError("inspection must never construct a simulation")

    api = create_http_app(
        None, settings=ServerSettings(launch_roots=(LaunchRoot("demo", tmp_path),)), application_factory=no_factory
    )
    source = (
        {"kind": kind, "root": "demo", "config": "run.yaml"}
        if kind == "server_path"
        else {"kind": kind, "filename": "run.yaml", "content": content}
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        result = await client.post("/api/v1/run/inspect", json={"schema": "fastsim-run-inspect/1", "source": source})
        assert result.status_code == 200, result.text
        assert result.json() == {
            "schema": "fastsim-run-inspection/1",
            "source_sha256": hashlib.sha256(content.encode()).hexdigest(),
            "launch_profile": expected,
            "headless": expected != "visible",
            "model_bindings": [],
        }
        assert (await client.get("/api/v1/launch")).json()["generation"] == 0
    assert (tmp_path / "run.yaml").read_text() == content


@pytest.mark.asyncio
@pytest.mark.parametrize("kind", ["server_path", "upload"])
async def test_inspect_named_model_bindings_without_resolving_components(tmp_path, monkeypatch, kind):
    def no_resolution(*args, **kwargs):
        raise AssertionError("model inspection must not prepare assets or construct a simulation")

    monkeypatch.setattr("fastsim_plugin_server.assets.bind_launch_assets", no_resolution)
    monkeypatch.setattr("fastsim_plugin_server.inputs.bind_launch_inputs", no_resolution)
    content = config() + """
plugins:
  policy:
    use: plugin://fastsim/model
    config:
      transport:
        use: model-transport://uninstalled/transport
        config:
          endpoint: https://private-user:private-password@model.example/v1?token=private-query#private-fragment
          token: private-token
  worker:
    use: plugin://fastsim/model@0.2.9
    config:
      preset: model-preset://uninstalled/preset
      params:
        endpoint: tcp://127.0.0.1:9000
  missing:
    use: plugin://fastsim/model
  disabled:
    use: plugin://fastsim/model
    enabled: false
  recorder:
    use: plugin://fastsim/record
  lookalike:
    use: plugin://fastsim/model-other
  invalid: text
"""
    (tmp_path / "run.yaml").write_text(content)
    api = create_http_app(
        None, settings=ServerSettings(launch_roots=(LaunchRoot("demo", tmp_path),)), application_factory=no_resolution
    )
    source = (
        {"kind": kind, "root": "demo", "config": "run.yaml"}
        if kind == "server_path"
        else {"kind": kind, "filename": "run.yaml", "content": content}
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post("/api/v1/run/inspect", json={"schema": "fastsim-run-inspect/1", "source": source})
        assert response.status_code == 200, response.text
        assert response.json()["model_bindings"] == [
            {"name": "policy", "endpoint": ""},
            {"name": "worker", "endpoint": "tcp://127.0.0.1:9000"},
            {"name": "missing", "endpoint": ""},
        ]
        assert "private-" not in response.text
        assert (await client.get("/api/v1/launch")).json()["generation"] == 0


@pytest.mark.parametrize(
    "endpoint,expected",
    [
        ("tcp://[::1]:9000", "tcp://[::1]:9000"),
        ("wss://user:secret@model.example/infer?key=secret#secret", ""),
        ("http://model.example:bad", ""),
        ("https://[broken", ""),
        ("${MODEL_ENDPOINT}", ""),
        ("Bearer private-token", ""),
        ("tcp://host\\@secret", ""),
        ({"token": "secret"}, ""),
        (None, ""),
    ],
)
def test_inspect_model_endpoint_display_defaults(tmp_path, endpoint, expected):
    content = {
        "schema": "fastsim/2",
        "plugins": {"policy": {"use": "plugin://fastsim/model", "config": {
            "transport": {"config": {"endpoint": endpoint}}
        }}},
    }
    store = LaunchSourceStore(ServerSettings(upload_workspace=tmp_path))
    try:
        result = store.inspect(UploadLaunchSource(kind="upload", filename="run.json", content=json.dumps(content)))
        assert result["model_bindings"] == [{"name": "policy", "endpoint": expected}]
        assert list(tmp_path.iterdir()) == []
    finally:
        store.close()


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "source,status",
    [
        ({"kind": "server_path", "root": "demo", "config": "absent.yaml"}, 404),
        ({"kind": "server_path", "root": "demo", "config": "../secret.yaml"}, 422),
        ({"kind": "upload", "filename": "run.yaml", "content": "schema: [broken"}, 422),
        ({"kind": "upload", "filename": "run.yaml", "content": config("nonsense")}, 422),
        ({"kind": "upload", "filename": "run.yaml", "content": "schema: fastsim/1\n"}, 422),
    ],
)
async def test_inspect_safe_errors(tmp_path, source, status):
    api = create_http_app(
        None,
        settings=ServerSettings(launch_roots=(LaunchRoot("demo", tmp_path),)),
        application_factory=lambda _: _Application(),
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        response = await client.post("/api/v1/run/inspect", json={"schema": "fastsim-run-inspect/1", "source": source})
        assert response.status_code == status, response.text
        assert str(tmp_path) not in response.text


@pytest.mark.asyncio
async def test_inspect_requires_same_bearer_as_launch():
    api = create_http_app(
        None,
        settings=ServerSettings(bearer_token="inspection-test-token-at-least-32-bytes"),
        application_factory=lambda _: _Application(),
    )
    async with api.router.lifespan_context(api), await _client(api) as client:
        body = {
            "schema": "fastsim-run-inspect/1",
            "source": {"kind": "upload", "filename": "run.yaml", "content": config()},
        }
        assert (await client.post("/api/v1/run/inspect", json=body)).status_code == 401
        assert (
            await client.post(
                "/api/v1/run/inspect",
                json=body,
                headers={"Authorization": "Bearer inspection-test-token-at-least-32-bytes"},
            )
        ).status_code == 200


@pytest.mark.asyncio
@pytest.mark.parametrize("changed", [False, True])
async def test_launch_checks_snapshot_before_asset_binding(tmp_path, monkeypatch, changed):
    content = config("visible")
    target = tmp_path / "run.yaml"
    target.write_text(content)
    captured = []

    def factory(material):
        captured.append(material)
        return _Application()

    api = create_http_app(
        None, settings=ServerSettings(launch_roots=(LaunchRoot("demo", tmp_path),)), application_factory=factory
    )
    source = {"kind": "server_path", "root": "demo", "config": "run.yaml"}
    async with api.router.lifespan_context(api), await _client(api) as client:
        inspected = (
            await client.post("/api/v1/run/inspect", json={"schema": "fastsim-run-inspect/1", "source": source})
        ).json()
        if changed:
            target.write_text(config("headless"))
        response = await client.post(
            "/api/v1/run/launch",
            headers={"Idempotency-Key": "inspect-launch"},
            json={
                "schema": "fastsim-run-launch/1",
                "source": source,
                "source_sha256": inspected["source_sha256"],
                "launch_profile": "headless",
                "target_state": "open",
            },
        )
        assert response.status_code == 202, response.text
        result = await _terminal(client, response.json()["operation_id"])
        if changed:
            assert result["state"] == "failed", result
            assert "source_changed" in str(result)
            assert captured == []
        else:
            assert result["state"] == "succeeded", result
            assert captured[0].launch_profile == "headless"
    assert target.read_text() == (config("headless") if changed else content)


@pytest.mark.parametrize("kind", ["server_path", "upload", "asset_project"])
def test_cli_compiles_override_into_actual_plan(tmp_path, monkeypatch, kind):
    import fastsim

    captured = {}
    monkeypatch.setitem(sys.modules, "uvicorn", SimpleNamespace(run=lambda *a, **kw: None))
    monkeypatch.setattr(
        "fastsim_plugin_server.cli.create_http_app", lambda app, settings, **kw: captured.update(kw) or object()
    )
    plans = []
    monkeypatch.setattr(fastsim, "application_plan", lambda plan, **kw: plans.append(plan) or _Application())
    (tmp_path / ".fastsim").mkdir()
    project = tmp_path / ".fastsim/project.yaml"
    project.write_text("schema: fastsim-project/1\ninstalled_packages: true\n")
    path = tmp_path / "run.yaml"
    path.write_text(config("visible"))
    assert main(["--launch-root", f"demo={tmp_path}"]) == 0
    store = LaunchSourceStore(ServerSettings(launch_roots=(LaunchRoot("demo", tmp_path),)))
    source = (
        UploadLaunchSource(kind="upload", filename="run.yaml", content=config("visible"))
        if kind == "upload"
        else ServerPathLaunchSource(kind="server_path", root="demo", config="run.yaml")
    )
    material = store.prepare(source).material
    try:
        material = replace(
            material, launch_profile="headless", asset_project_path=project if kind == "asset_project" else None
        )
        captured["application_factory"](material)
        assert plans[0].runtime["launch_profile"] == "headless"
        assert path.read_text() == config("visible")
    finally:
        store.release(material)
        store.close()


def test_inspection_obeys_authoring_overrides_and_cleans_staging(tmp_path):
    store = LaunchSourceStore(ServerSettings(upload_workspace=tmp_path))
    source = UploadLaunchSource(
        kind="upload",
        filename="run.yaml",
        content=config("headless") + "overrides:\n  - path: runtime.launch_profile\n    value: visible\n",
    )
    try:
        assert store.inspect(source)["headless"] is False
        assert list(tmp_path.iterdir()) == []
    finally:
        store.close()
