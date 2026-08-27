from __future__ import annotations

import io
import json
from typing import Any

import pytest
from mcp import Client, types

from fastsim_plugin_mcp.audit import AuditTrail
from fastsim_plugin_mcp.client import FastSimHttpClient
from fastsim_plugin_mcp.server import create_mcp_server

from .fake_server import OPERATION_ID, PNG, FakeFastSimServer


def _data(result: types.CallToolResult) -> dict[str, Any]:
    assert result.is_error is False
    assert type(result.structured_content) is dict
    value = result.structured_content["data"]
    assert isinstance(value, dict)
    return value


@pytest.mark.asyncio
async def test_mcp_tool_catalog_publishes_exact_bounded_schemas() -> None:
    fake = FakeFastSimServer()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    assert fake.requests == []
    async with http, Client(server) as client:
        listing = await client.list_tools()
    assert fake.requests == []
    names = [tool.name for tool in listing.tools]
    assert len(names) == len(set(names)) == 27
    assert {
        "fastsim_health",
        "fastsim_capabilities",
        "fastsim_run_lifecycle",
        "fastsim_debug_bundle",
        "fastsim_plugin_status",
        "fastsim_list_entities",
        "fastsim_inspect_entity",
        "fastsim_robot_state",
        "fastsim_camera_screenshot",
        "fastsim_geometry_references",
        "fastsim_launch_config",
        "fastsim_submit_joint_path",
        "fastsim_submit_tracks",
        "fastsim_cancel_operation",
    } <= set(names)
    for tool in listing.tools:
        assert tool.input_schema["type"] == "object"
        assert tool.input_schema["additionalProperties"] is False
        assert tool.output_schema is not None
        assert tool.output_schema["type"] == "object"
        assert tool.output_schema["additionalProperties"] is False
        assert tool.output_schema["required"] == ["ok", "tool", "api_version"]
        assert tool.output_schema["properties"]["tool"]["const"] == tool.name
        assert len(tool.output_schema["oneOf"]) == 2
    lifecycle = next(tool for tool in listing.tools if tool.name == "fastsim_run_lifecycle")
    assert lifecycle.input_schema["properties"]["confirm"]["const"] is True
    assert lifecycle.input_schema["properties"]["count"]["maximum"] == 1000
    assert lifecycle.annotations is not None
    assert lifecycle.annotations.read_only_hint is False
    assert lifecycle.annotations.destructive_hint is True


@pytest.mark.asyncio
async def test_core_read_tools_run_end_to_end_through_mcp_and_fake_http() -> None:
    fake = FakeFastSimServer()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    async with http, Client(server) as client:
        health = _data(await client.call_tool("fastsim_health", {"target": "both"}))
        assert health == {
            "live": {"status": "live"},
            "ready": {"status": "ready", "application_opened": True, "accepting_work": True},
        }
        assert _data(await client.call_tool("fastsim_capabilities", {}))["authority"] == "operator"
        assert _data(await client.call_tool("fastsim_run_status", {}))["run"]["slot_generation"] == 7
        assert _data(await client.call_tool("fastsim_run_snapshot", {}))["snapshot"]["run_id"] == "run-1"
        assert _data(await client.call_tool("fastsim_scenario", {"section": "scene"}))["scene"] == {"name": "demo"}
        assert (
            _data(await client.call_tool("fastsim_plugin_status", {"instance": "record"}))["instance"]["state"]
            == "started"
        )
        events = _data(
            await client.call_tool(
                "fastsim_plugin_events",
                {"after_sequence": 3, "limit": 5, "instance": "record", "topic": "progress"},
            )
        )
        assert events["events"][0]["sequence"] == 4
        logs = _data(
            await client.call_tool(
                "fastsim_server_logs",
                {"after_sequence": 0, "limit": 20, "wait_s": 0.0},
            )
        )
        assert logs["entries"][0]["event"] == "run.started"
        metrics = _data(await client.call_tool("fastsim_process_metrics", {}))
        assert metrics["schema"] == "fastsim-process-metrics/1"
        artifacts = _data(await client.call_tool("fastsim_run_artifacts", {"generation": 7}))
        assert artifacts["artifacts"][0]["path"] == "recording/run.fsr"
        artifact_request = next(request for request in fake.requests if request.path == "/api/v1/run/artifacts")
        assert artifact_request.headers["x-fastsim-slot-generation"] == "7"
        entities = _data(
            await client.call_tool(
                "fastsim_list_entities",
                {"entity_ids": ["robots.droid"], "kinds": ["robot"], "enabled": True, "limit": 10},
            )
        )
        assert entities["entities"][0]["entity_id"] == "robots.droid"
        inspected = _data(await client.call_tool("fastsim_inspect_entity", {"entity_id": "robots.droid"}))
        assert inspected["catalog"]["articulations"][0]["entity_id"] == "robots.droid"
        robot = _data(await client.call_tool("fastsim_robot_state", {"entity_id": "robots.droid"}))
        assert robot["articulation_state"]["positions"] == [0.25]
        transform = _data(
            await client.call_tool(
                "fastsim_frame_transform",
                {"source": "robots.droid/tool", "target": "world", "generation": 7},
            )
        )
        assert transform["transform"]["target_frame"] == "world"
        geometry = _data(
            await client.call_tool(
                "fastsim_geometry_references",
                {
                    "entity_ids": ["robots.droid"],
                    "purposes": ["collision"],
                    "representations": ["triangle_mesh"],
                    "include_transforms": True,
                    "limit": 20,
                },
            )
        )
        assert geometry["catalog"]["entries"][0]["geometry_id"] == "robots.droid/base/collision"
        assert geometry["transforms"]["transforms"][0]["geometry_id"] == "robots.droid/base/collision"
        assert _data(await client.call_tool("fastsim_control_targets", {}))["targets"][0]["group"] == "arm"
        assert _data(await client.call_tool("fastsim_control_status", {"timeout_s": 2.0}))["state"]["generation"] == 7
        assert _data(await client.call_tool("fastsim_list_operations", {"limit": 10}))["total"] == 1
        assert (
            _data(await client.call_tool("fastsim_operation_status", {"operation_id": OPERATION_ID}))["operation_id"]
            == OPERATION_ID
        )


@pytest.mark.asyncio
async def test_camera_tool_returns_png_content_and_bounded_metadata() -> None:
    fake = FakeFastSimServer()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    async with http, Client(server) as client:
        result = await client.call_tool(
            "fastsim_camera_screenshot",
            {"entity_id": "sensors.overview", "timeout_s": 3.0},
        )
    assert result.is_error is False
    images = [block for block in result.content if isinstance(block, types.ImageContent)]
    assert len(images) == 1
    import base64

    assert base64.b64decode(images[0].data) == PNG
    assert result.structured_content["data"] == {
        "run_id": "run-1",
        "entity_id": "sensors.overview",
        "generation": 7,
        "tick": 42,
        "sim_time_s": 0.7,
        "media_type": "image/png",
        "byte_size": len(PNG),
    }


@pytest.mark.asyncio
async def test_debug_bundle_collects_concurrent_agent_evidence_and_one_camera() -> None:
    fake = FakeFastSimServer()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    async with http, Client(server) as client:
        result = await client.call_tool(
            "fastsim_debug_bundle",
            {
                "entity_ids": ["robots.droid"],
                "camera_entity_id": "sensors.overview",
                "include_geometry": True,
                "log_limit": 20,
                "event_limit": 10,
                "operation_limit": 10,
            },
        )

    data = _data(result)
    assert data["run"]["slot_generation"] == 7
    assert data["errors"] == {}
    assert data["sections"]["scene_state"]["state"]["sim_tick"] == 42
    assert data["sections"]["control_targets"]["targets"][0]["group"] == "arm"
    assert data["sections"]["geometry"]["catalog"]["entries"][0]["geometry_id"].endswith("collision")
    assert data["sections"]["camera"]["tick"] == 42
    images = [block for block in result.content if isinstance(block, types.ImageContent)]
    assert len(images) == 1
    assert [request.path for request in fake.requests].count("/api/v1/capabilities") == 1


@pytest.mark.asyncio
async def test_debug_bundle_keeps_other_evidence_when_one_optional_section_fails() -> None:
    fake = FakeFastSimServer(
        path_errors={
            "/api/v1/metrics/process": (503, "metrics_unavailable", "metrics are temporarily unavailable", True)
        }
    )
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    async with http, Client(server) as client:
        result = await client.call_tool("fastsim_debug_bundle", {})

    data = _data(result)
    assert data["sections"]["application"]["snapshot"]["run_id"] == "run-1"
    assert data["errors"]["metrics"] == {
        "code": "metrics_unavailable",
        "message": "metrics are temporarily unavailable",
        "retryable": True,
        "http_status": 503,
        "request_id": "request-fake-1",
    }


@pytest.mark.asyncio
async def test_invalid_or_unconfirmed_mutation_never_reaches_fastsim() -> None:
    fake = FakeFastSimServer()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    async with http, Client(server) as client:
        result = await client.call_tool(
            "fastsim_run_lifecycle",
            {
                "action": "pause",
                "expected_generation": 7,
                "idempotency_key": "pause-1",
                "reason": "operator asked to inspect a stable frame",
                "confirm": False,
            },
        )
    assert result.is_error is True
    assert result.structured_content["error"]["code"] == "invalid_arguments"
    assert fake.requests == []


@pytest.mark.asyncio
async def test_launch_config_rejects_invalid_text_before_http_and_honors_server_limit() -> None:
    fake = FakeFastSimServer()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    common = {
        "target_state": "open",
        "idempotency_key": "agent-scene-limit-1",
        "reason": "validate an agent-authored scene",
        "confirm": True,
    }
    async with http, Client(server) as client:
        invalid = await client.call_tool(
            "fastsim_launch_config",
            {**common, "filename": "../run.yaml", "content": "schema: fastsim/2\n"},
        )
        oversized = await client.call_tool(
            "fastsim_launch_config",
            {**common, "filename": "run.yaml", "content": "x" * 1001},
        )

    assert invalid.is_error is True
    assert invalid.structured_content["error"]["code"] == "invalid_arguments"
    assert oversized.is_error is True
    assert oversized.structured_content["error"]["code"] == "upload_too_large"
    assert not any(request.method == "POST" for request in fake.requests)


@pytest.mark.asyncio
async def test_lifecycle_launch_and_control_mutations_are_fenced_and_audited() -> None:
    fake = FakeFastSimServer()
    audit_output = io.StringIO()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=audit_output))
    async with http, Client(server) as client:
        lifecycle = await client.call_tool(
            "fastsim_run_lifecycle",
            {
                "action": "step",
                "count": 3,
                "expected_generation": 7,
                "idempotency_key": "step-7-3",
                "reason": "advance three inspected ticks",
                "confirm": True,
            },
        )
        launch = await client.call_tool(
            "fastsim_launch_catalog_run",
            {
                "root": "examples",
                "config": "kitchen/run.yaml",
                "target_state": "prepared",
                "idempotency_key": "launch-kitchen-1",
                "reason": "prepare allowlisted kitchen scenario",
                "confirm": True,
            },
        )
        uploaded_launch = await client.call_tool(
            "fastsim_launch_config",
            {
                "filename": "agent-scene.yaml",
                "content": "schema: fastsim/2\nname: agent-scene\nbackend: pybullet\nscenario:\n  scene: {}\n",
                "target_state": "open",
                "idempotency_key": "launch-agent-scene-1",
                "reason": "inspect an agent-authored scene before starting physics",
                "confirm": True,
            },
        )
        joint = await client.call_tool(
            "fastsim_submit_joint_path",
            {
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0], [0.25]],
                "dt": 0.1,
                "expected_generation": 7,
                "idempotency_key": "arm-path-1",
                "reason": "move arm along reviewed path",
                "confirm": True,
            },
        )
        tracks = await client.call_tool(
            "fastsim_submit_tracks",
            {
                "tracks": [
                    {
                        "entity_id": "robots.droid",
                        "resource_group": "arm",
                        "controller": "joint.passthrough@1",
                        "command_space": "joint.position@1",
                        "frames": [
                            {
                                "time_from_start_s": 0.0,
                                "axes": ["joint1"],
                                "values": [0.25],
                                "units": ["rad"],
                            }
                        ],
                    }
                ],
                "expected_generation": 7,
                "idempotency_key": "arm-track-1",
                "reason": "hold reviewed target",
                "confirm": True,
            },
        )
    for result in (lifecycle, launch, uploaded_launch, joint, tracks):
        assert result.is_error is False
        assert result.structured_content["audit"]["audit_id"]
    posts = [request for request in fake.requests if request.method == "POST"]
    assert [request.path for request in posts] == [
        "/api/v1/run/step",
        "/api/v1/run/launch",
        "/api/v1/run/launch",
        "/api/v1/control/joint-paths",
        "/api/v1/control/tracks",
    ]
    assert posts[0].json == {"count": 3}
    assert posts[0].headers["idempotency-key"] == "step-7-3"
    assert posts[0].headers["x-fastsim-slot-generation"] == "7"
    launch_body = posts[1].json
    assert isinstance(launch_body, dict)
    assert launch_body["source"] == {
        "kind": "server_path",
        "root": "examples",
        "config": "kitchen/run.yaml",
    }
    uploaded_body = posts[2].json
    assert isinstance(uploaded_body, dict)
    assert uploaded_body["source"] == {
        "kind": "upload",
        "filename": "agent-scene.yaml",
        "content": "schema: fastsim/2\nname: agent-scene\nbackend: pybullet\nscenario:\n  scene: {}\n",
    }
    assert uploaded_body["target_state"] == "open"
    records = [json.loads(line) for line in audit_output.getvalue().splitlines()]
    assert len(records) == 10
    assert [record["outcome"] for record in records] == ["requested", "accepted"] * 5
    assert all("reason" in record for record in records)
    assert all("idempotency_key" not in record for record in records)
    assert all("idempotency_key_sha256" in record for record in records)


@pytest.mark.asyncio
async def test_capability_denial_is_audited_and_prevents_http_mutation() -> None:
    fake = FakeFastSimServer()
    writes = fake.capabilities["writes"]
    assert isinstance(writes, dict)
    writes["control"] = False
    audit_output = io.StringIO()
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=audit_output))
    async with http, Client(server) as client:
        result = await client.call_tool(
            "fastsim_submit_joint_path",
            {
                "actor": "robots.droid",
                "group": "arm",
                "path": [[0.0]],
                "dt": 0.1,
                "expected_generation": 7,
                "idempotency_key": "denied-1",
                "reason": "test capability fence",
                "confirm": True,
            },
        )
    assert result.is_error is True
    assert result.structured_content["error"]["code"] == "capability_unavailable"
    assert not any(request.method == "POST" for request in fake.requests)
    outcomes = [json.loads(line)["outcome"] for line in audit_output.getvalue().splitlines()]
    assert outcomes == ["requested", "rejected"]


@pytest.mark.asyncio
async def test_cancel_checks_status_then_requests_cancel_and_terminal_cancel_is_refused() -> None:
    fake = FakeFastSimServer(operation_state="running")
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    arguments = {"operation_id": OPERATION_ID, "reason": "cancel stale command", "confirm": True}
    async with http, Client(server) as client:
        cancelled = await client.call_tool("fastsim_cancel_operation", arguments)
        fake.operation_state = "succeeded"
        terminal = await client.call_tool("fastsim_cancel_operation", arguments)
    assert cancelled.is_error is False
    assert cancelled.structured_content["data"]["state"] == "cancellation_requested"
    assert terminal.is_error is True
    assert terminal.structured_content["error"]["code"] == "operation_terminal"
    assert len([request for request in fake.requests if request.method == "DELETE"]) == 1


@pytest.mark.asyncio
async def test_fastsim_http_error_remains_structured_and_sanitized() -> None:
    fake = FakeFastSimServer(force_error=(503, "data_plane_unavailable", "Run is transitioning", True))
    http = FastSimHttpClient(transport=fake.transport)
    server = create_mcp_server(http, audit=AuditTrail(stream=io.StringIO()))
    async with http, Client(server) as client:
        result = await client.call_tool("fastsim_run_status", {})
    assert result.is_error is True
    assert result.structured_content["error"] == {
        "code": "data_plane_unavailable",
        "message": "Run is transitioning",
        "retryable": True,
        "http_status": 503,
        "request_id": "request-fake-1",
    }
