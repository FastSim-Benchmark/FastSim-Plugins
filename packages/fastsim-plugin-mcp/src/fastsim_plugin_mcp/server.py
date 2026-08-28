"""Exact MCP tool catalog and dispatch over the public FastSim HTTP API."""

from __future__ import annotations

import asyncio
import base64
import json
import math
import struct
from collections.abc import Awaitable, Callable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Final, Generic, TypeVar, cast
from urllib.parse import quote

from mcp import types
from mcp.server import Server, ServerRequestContext
from pydantic import ValidationError

from .audit import AuditTrail, AuditWriteError, MutationAudit
from .client import API_VERSION, BinaryResponse, FastSimClientError, FastSimHttpClient
from .models import (
    AttachEntityRequest,
    BeginEntityDragRequest,
    CameraScreenshotRequest,
    CancelOperationRequest,
    ClearVisualizationRequest,
    ControlStateRequest,
    DebugBundleRequest,
    DeformableStateRequest,
    DetachEntityRequest,
    EmptyRequest,
    EntityRequest,
    FinishEntityDragRequest,
    FrameTransformRequest,
    GeometryReferencesRequest,
    HealthRequest,
    JointPathRequest,
    LaunchCatalogRunRequest,
    LaunchConfigRunRequest,
    LifecycleRequest,
    ListEntitiesRequest,
    ListOperationsRequest,
    OperationRequest,
    PhysicalTracksRequest,
    PluginEventsRequest,
    PluginStatusRequest,
    RunArtifactsRequest,
    ScenarioRequest,
    ServerLogsRequest,
    SetEntityPoseRequest,
    SolveIkRequest,
    StrictRequest,
    UpdateEntityDragRequest,
    VisualizationEventRequest,
    VisualizationMetricRequest,
    VisualizationSnapshotRequest,
    VisualizeRequest,
)

SERVER_NAME: Final = "fastsim"
SERVER_VERSION: Final = "0.2.3"
_M = TypeVar("_M", bound=StrictRequest)
_Handler = Callable[[StrictRequest], Awaitable["ToolPayload"]]


@dataclass(frozen=True, slots=True)
class ToolPayload:
    data: object
    audit: dict[str, object] | None = None
    image: BinaryResponse | None = None


@dataclass(frozen=True, slots=True)
class ToolBinding(Generic[_M]):
    name: str
    description: str
    model: type[_M]
    method_name: str
    read_only: bool = True
    destructive: bool = False
    idempotent: bool = True

    def mcp_tool(self) -> types.Tool:
        schema = self.model.model_json_schema(mode="validation")
        schema["$schema"] = "https://json-schema.org/draft/2020-12/schema"
        return types.Tool(
            name=self.name,
            description=self.description,
            input_schema=schema,
            output_schema=_output_schema(self.name),
            annotations=types.ToolAnnotations(
                title=self.name.replace("fastsim_", "FastSim ").replace("_", " ").title(),
                read_only_hint=self.read_only,
                destructive_hint=self.destructive,
                idempotent_hint=self.idempotent,
                open_world_hint=True,
            ),
        )


_BINDINGS: Final[tuple[ToolBinding[Any], ...]] = (
    ToolBinding(
        "fastsim_health",
        "Check FastSim HTTP process liveness and/or admission readiness without opening a simulation.",
        HealthRequest,
        "health",
    ),
    ToolBinding(
        "fastsim_capabilities",
        "Read the authority-aware fastsim-http/1 capability declaration, including explicit unsupported features.",
        EmptyRequest,
        "capabilities",
    ),
    ToolBinding(
        "fastsim_run_status",
        "Read the current Run metadata and persistent launch-slot generation without changing lifecycle state.",
        EmptyRequest,
        "run_status",
    ),
    ToolBinding(
        "fastsim_run_snapshot",
        "Read the bounded public FastSim application snapshot for a data-plane-ready Run.",
        EmptyRequest,
        "run_snapshot",
    ),
    ToolBinding(
        "fastsim_debug_bundle",
        (
            "Collect one bounded, concurrent Agent-ready diagnostic bundle with Run, scene, control, plugin, "
            "operation, log, metric, optional geometry, and optional camera evidence."
        ),
        DebugBundleRequest,
        "debug_bundle",
    ),
    ToolBinding(
        "fastsim_scenario",
        "Read an immutable authored/resolved Scenario summary or section; this never edits configuration.",
        ScenarioRequest,
        "scenario",
    ),
    ToolBinding(
        "fastsim_plugin_status",
        "Read the bounded plugin-host snapshot or one exact public plugin instance status.",
        PluginStatusRequest,
        "plugin_status",
    ),
    ToolBinding(
        "fastsim_plugin_events",
        "Read a bounded page of public plugin events with sequence, instance, and topic filters.",
        PluginEventsRequest,
        "plugin_events",
    ),
    ToolBinding(
        "fastsim_server_logs",
        "Read bounded redacted Server and plugin events, with an optional bounded long poll.",
        ServerLogsRequest,
        "server_logs",
    ),
    ToolBinding(
        "fastsim_process_metrics",
        "Sample demand-driven CPU, memory, and optional GPU metrics for the FastSim Server process.",
        EmptyRequest,
        "process_metrics",
    ),
    ToolBinding(
        "fastsim_run_artifacts",
        "List bounded descriptors for committed artifacts in one exact persistent Run slot generation.",
        RunArtifactsRequest,
        "run_artifacts",
    ),
    ToolBinding(
        "fastsim_list_entities",
        "List a bounded page of public scene entities, links, and articulations through scene.query.",
        ListEntitiesRequest,
        "list_entities",
    ),
    ToolBinding(
        "fastsim_inspect_entity",
        "Inspect one exact entity by joining its public static scene catalog and committed dynamic state.",
        EntityRequest,
        "inspect_entity",
    ),
    ToolBinding(
        "fastsim_robot_state",
        "Read one robot or other articulation descriptor and ordered joint state from public scene services.",
        EntityRequest,
        "robot_state",
    ),
    ToolBinding(
        "fastsim_set_entity_pose",
        "Move one existing scene entity to a world-space pose. This does not spawn objects or solve IK.",
        SetEntityPoseRequest,
        "set_entity_pose",
        read_only=False,
        destructive=True,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_attach_entity",
        "Attach one existing rigid child to an existing parent or parent Link with a fixed physical constraint.",
        AttachEntityRequest,
        "attach_entity",
        read_only=False,
        destructive=True,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_detach_entity",
        "Remove one runtime attachment without teleporting the child or clearing its velocity.",
        DetachEntityRequest,
        "detach_entity",
        read_only=False,
        destructive=True,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_begin_entity_drag",
        "Start dragging one existing scene entity from a world-space grab point and return a drag_id.",
        BeginEntityDragRequest,
        "begin_entity_drag",
        read_only=False,
        destructive=True,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_update_entity_drag",
        "Move an active drag to a new world-space pose using the drag_id returned by the begin tool.",
        UpdateEntityDragRequest,
        "update_entity_drag",
        read_only=False,
        destructive=True,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_end_entity_drag",
        "Finish an active drag and keep the entity at its current settled pose.",
        FinishEntityDragRequest,
        "end_entity_drag",
        read_only=False,
        destructive=True,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_cancel_entity_drag",
        "Cancel an active drag transaction using its drag_id.",
        FinishEntityDragRequest,
        "cancel_entity_drag",
        read_only=False,
        destructive=True,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_camera_screenshot",
        "Capture one bounded PNG from a public sensors.* RGB camera and return it as MCP image content.",
        CameraScreenshotRequest,
        "camera_screenshot",
    ),
    ToolBinding(
        "fastsim_deformable_state",
        (
            "Read one deformable body's committed node state as bounded whole-body statistics and optional "
            "evenly distributed node samples."
        ),
        DeformableStateRequest,
        "deformable_state",
    ),
    ToolBinding(
        "fastsim_frame_transform",
        "Read one explicit source-to-target planning frame transform, optionally fenced by generation.",
        FrameTransformRequest,
        "frame_transform",
    ),
    ToolBinding(
        "fastsim_geometry_references",
        (
            "List bounded path-free planning geometry descriptors and optionally their committed transforms; "
            "no bytes or paths."
        ),
        GeometryReferencesRequest,
        "geometry_references",
    ),
    ToolBinding(
        "fastsim_visualization_snapshot",
        "List active debug overlays, live metric samples, and task events with optional layer and group filters.",
        VisualizationSnapshotRequest,
        "visualization_snapshot",
    ),
    ToolBinding(
        "fastsim_visualize",
        (
            "Publish or update bounded points, lines, poses, labels, boxes, and trajectories in the simulator "
            "viewport. Stable layer/group/primitive IDs update an existing overlay."
        ),
        VisualizeRequest,
        "visualize",
        read_only=False,
        destructive=False,
    ),
    ToolBinding(
        "fastsim_clear_visualization",
        "Clear all debug overlays or an exact layer, group, or primitive without changing simulation physics.",
        ClearVisualizationRequest,
        "clear_visualization",
        read_only=False,
        destructive=False,
    ),
    ToolBinding(
        "fastsim_visualization_metric",
        "Publish one named multi-value metric sample with explicit units for live diagnostic charts.",
        VisualizationMetricRequest,
        "visualization_metric",
        read_only=False,
        destructive=False,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_visualization_event",
        "Publish a categorized task or debug event onto the live visual timeline.",
        VisualizationEventRequest,
        "visualization_event",
        read_only=False,
        destructive=False,
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_solve_ik",
        (
            "Solve one robot end-effector pose from the current committed joint state through the Run's selected "
            "kinematics provider. This returns joint solutions and never moves the robot."
        ),
        SolveIkRequest,
        "solve_ik",
        idempotent=False,
    ),
    ToolBinding(
        "fastsim_control_targets",
        "Discover public controllable actors, resource groups, axes, command spaces, and controllers.",
        EmptyRequest,
        "control_targets",
    ),
    ToolBinding(
        "fastsim_control_status",
        "Read the current public FastSim control context without submitting commands.",
        ControlStateRequest,
        "control_status",
    ),
    ToolBinding(
        "fastsim_list_operations",
        "List a bounded page of HTTP lifecycle/control operations and their terminal status.",
        ListOperationsRequest,
        "list_operations",
    ),
    ToolBinding(
        "fastsim_operation_status",
        "Read one exact asynchronous HTTP operation by UUID.",
        OperationRequest,
        "operation_status",
    ),
    ToolBinding(
        "fastsim_run_lifecycle",
        (
            "Explicitly submit one bounded lifecycle transition with confirmation, reason, idempotency, "
            "and generation fence."
        ),
        LifecycleRequest,
        "run_lifecycle",
        read_only=False,
        destructive=True,
    ),
    ToolBinding(
        "fastsim_launch_catalog_run",
        (
            "Explicitly launch one allowlisted server-side configuration; arbitrary host paths and uploads "
            "are not accepted."
        ),
        LaunchCatalogRunRequest,
        "launch_catalog_run",
        read_only=False,
        destructive=True,
    ),
    ToolBinding(
        "fastsim_launch_config",
        (
            "Explicitly launch a complete standalone YAML, JSON, or TOML FastSim configuration supplied in this "
            "request. Use it to prototype or revise scene layouts without writing a server-side file first."
        ),
        LaunchConfigRunRequest,
        "launch_config_run",
        read_only=False,
        destructive=True,
    ),
    ToolBinding(
        "fastsim_submit_joint_path",
        (
            "Explicitly submit a bounded joint-position path with target discovery, idempotency, "
            "and slot-generation fencing."
        ),
        JointPathRequest,
        "submit_joint_path",
        read_only=False,
        destructive=True,
    ),
    ToolBinding(
        "fastsim_submit_tracks",
        "Explicitly submit bounded public physical tracks with confirmation, idempotency, and generation fencing.",
        PhysicalTracksRequest,
        "submit_tracks",
        read_only=False,
        destructive=True,
    ),
    ToolBinding(
        "fastsim_cancel_operation",
        "Explicitly request cancellation of one non-terminal cancellable operation and audit the attempt.",
        CancelOperationRequest,
        "cancel_operation",
        read_only=False,
        destructive=True,
    ),
)
_BINDING_BY_NAME: Final = {binding.name: binding for binding in _BINDINGS}


def _output_schema(tool_name: str) -> dict[str, object]:
    """Publish the exact success/error envelope for one named MCP tool."""

    return {
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "type": "object",
        "additionalProperties": False,
        "required": ["ok", "tool", "api_version"],
        "properties": {
            "ok": {"type": "boolean"},
            "tool": {"type": "string", "const": tool_name},
            "api_version": {"type": "string", "const": API_VERSION},
            "data": {"type": "object"},
            "audit": {
                "type": "object",
                "additionalProperties": False,
                "required": ["audit_id", "tool", "target"],
                "properties": {
                    "audit_id": {"type": "string", "format": "uuid"},
                    "tool": {"type": "string", "const": tool_name},
                    "target": {"type": "string", "minLength": 1, "maxLength": 1024},
                    "expected_generation": {"type": "integer", "minimum": 1},
                },
            },
            "error": {
                "type": "object",
                "additionalProperties": False,
                "required": ["code", "message", "retryable"],
                "properties": {
                    "code": {"type": "string", "minLength": 1, "maxLength": 128},
                    "message": {"type": "string", "minLength": 1, "maxLength": 1024},
                    "retryable": {"type": "boolean"},
                    "http_status": {"type": "integer", "minimum": 100, "maximum": 599},
                    "request_id": {"type": "string", "minLength": 1, "maxLength": 128},
                    "details": {
                        "oneOf": [
                            {
                                "type": "array",
                                "maxItems": 20,
                                "items": {
                                    "type": "object",
                                    "additionalProperties": False,
                                    "required": ["path", "code", "message"],
                                    "properties": {
                                        "path": {"type": "string"},
                                        "code": {"type": "string"},
                                        "message": {"type": "string", "maxLength": 256},
                                    },
                                },
                            },
                            {"type": "object"},
                        ]
                    },
                },
            },
        },
        "oneOf": [
            {
                "properties": {"ok": {"const": True}},
                "required": ["data"],
                "not": {"required": ["error"]},
            },
            {
                "properties": {"ok": {"const": False}},
                "required": ["error"],
                "not": {"anyOf": [{"required": ["data"]}, {"required": ["audit"]}]},
            },
        ],
    }


class FastSimMcpGateway:
    """Translate exact MCP tools to the public HTTP contract only."""

    def __init__(self, client: FastSimHttpClient, audit: AuditTrail | None = None) -> None:
        self.client = client
        self.audit = audit or AuditTrail()

    def tools(self) -> list[types.Tool]:
        return [binding.mcp_tool() for binding in _BINDINGS]

    async def call(self, name: str, arguments: Mapping[str, object] | None) -> types.CallToolResult:
        binding = _BINDING_BY_NAME.get(name)
        if binding is None:
            return _error_result(name, FastSimClientError("unknown_tool", "the requested FastSim tool does not exist"))
        raw_arguments = {} if arguments is None else dict(arguments)
        try:
            request = binding.model.model_validate(raw_arguments)
        except ValidationError as exc:
            details: list[dict[str, object]] = [
                {
                    "path": ".".join(str(part) for part in error["loc"]),
                    "code": error["type"],
                    "message": error["msg"][:256],
                }
                for error in exc.errors(include_url=False, include_context=False, include_input=False)[:20]
            ]
            return _error_result(
                name,
                FastSimClientError("invalid_arguments", "tool arguments do not match the published schema"),
                details=details,
            )
        method = cast(_Handler, getattr(self, binding.method_name))
        try:
            payload = await method(request)
        except AuditWriteError:
            return _error_result(
                name,
                FastSimClientError(
                    "audit_unavailable",
                    "the mutation was refused because its audit record could not be persisted",
                ),
            )
        except FastSimClientError as exc:
            return _error_result(name, exc)
        except (TypeError, ValueError):
            return _error_result(
                name,
                FastSimClientError(
                    "gateway_integrity_error",
                    "the FastSim MCP gateway rejected an invalid public value",
                ),
            )
        except Exception:
            return _error_result(
                name,
                FastSimClientError(
                    "gateway_internal_error",
                    "the FastSim MCP gateway could not complete the request",
                    retryable=True,
                ),
            )
        return _success_result(name, payload)

    async def health(self, request: HealthRequest) -> ToolPayload:
        paths = {
            "live": "/health/live",
            "ready": "/health/ready",
        }
        selected = tuple(paths) if request.target == "both" else (request.target,)
        values = await asyncio.gather(*(self.client.request_json("GET", paths[name]) for name in selected))
        return ToolPayload({name: value for name, value in zip(selected, values, strict=True)})

    async def capabilities(self, _: EmptyRequest) -> ToolPayload:
        return ToolPayload(await self.client.capabilities())

    async def run_status(self, _: EmptyRequest) -> ToolPayload:
        await self.client.ensure_protocol()
        run, launch = await asyncio.gather(
            self.client.request_json("GET", "/api/v1/run"),
            self.client.request_json("GET", "/api/v1/launch"),
        )
        return ToolPayload({"run": run, "launch": launch})

    async def run_snapshot(self, _: EmptyRequest) -> ToolPayload:
        await self._require_capability("reads", "application_snapshot")
        return ToolPayload(await self.client.request_json("GET", "/api/v1/run/snapshot"))

    async def debug_bundle(self, request: DebugBundleRequest) -> ToolPayload:
        """Collect one best-effort public diagnostic snapshot without serial request chaining."""

        capabilities, live, run, launch = await asyncio.gather(
            self.client.capabilities(),
            self.client.request_json("GET", "/health/live"),
            self.client.request_json("GET", "/api/v1/run"),
            self.client.request_json("GET", "/api/v1/launch"),
        )
        data: dict[str, object] = {
            "live": live,
            "capabilities": capabilities,
            "run": run,
            "launch": launch,
            "sections": {},
            "errors": {},
        }
        if run.get("present") is not True:
            return ToolPayload(data)

        entity_params = [("entity_id", entity_id) for entity_id in request.entity_ids]
        calls: list[tuple[str, Awaitable[object]]] = []
        if _capability_enabled(capabilities, "reads", "application_snapshot"):
            calls.append(("application", self.client.request_json("GET", "/api/v1/run/snapshot")))
        if _capability_enabled(capabilities, "reads", "scenario"):
            calls.append(("scenario", self.client.request_json("GET", "/api/v1/scenario")))
        if _capability_enabled(capabilities, "reads", "plugin_status"):
            calls.append(("plugins", self.client.request_json("GET", "/api/v1/plugins/status")))
        if _capability_enabled(capabilities, "reads", "plugin_events"):
            calls.append(
                (
                    "plugin_events",
                    self.client.request_json(
                        "GET",
                        "/api/v1/plugins/events",
                        params=[("after_sequence", "0"), ("limit", str(request.event_limit))],
                    ),
                )
            )
        if _capability_enabled(capabilities, "reads", "logs"):
            calls.append(
                (
                    "logs",
                    self.client.request_json(
                        "GET",
                        "/api/v1/logs",
                        params=[("after_sequence", "0"), ("limit", str(request.log_limit)), ("wait_s", "0")],
                    ),
                )
            )
        if _capability_enabled(capabilities, "reads", "process_metrics"):
            calls.append(("metrics", self.client.request_json("GET", "/api/v1/metrics/process")))
        if _capability_enabled(capabilities, "reads", "scene"):
            calls.extend(
                (
                    (
                        "scene_catalog",
                        self.client.request_json(
                            "GET",
                            "/api/v1/scene/catalog",
                            params=[*entity_params, ("offset", "0"), ("limit", "200")],
                        ),
                    ),
                    (
                        "scene_state",
                        self.client.request_json("GET", "/api/v1/scene/state", params=entity_params),
                    ),
                )
            )
        if _capability_enabled(capabilities, "reads", "control_state"):
            calls.append(("control_state", self.client.request_json("GET", "/api/v1/control/state")))
        if _capability_enabled(capabilities, "writes", "control"):
            calls.append(("control_targets", self.client.request_json("GET", "/api/v1/control/targets")))
        calls.append(
            (
                "operations",
                self.client.request_json(
                    "GET",
                    "/api/v1/operations",
                    params=[("offset", "0"), ("limit", str(request.operation_limit))],
                ),
            )
        )
        if request.include_geometry and _capability_enabled(capabilities, "reads", "geometry"):
            calls.append(("geometry", self._debug_geometry(entity_params)))
        if request.camera_entity_id is not None and _capability_enabled(capabilities, "reads", "camera_png"):
            calls.append(
                (
                    "camera",
                    self.client.request_binary(
                        f"/api/v1/cameras/{quote(request.camera_entity_id, safe='')}/png",
                        expected_media_type="image/png",
                    ),
                )
            )

        results = await asyncio.gather(*(_capture_debug_section(name, call) for name, call in calls))
        sections = cast(dict[str, object], data["sections"])
        errors = cast(dict[str, object], data["errors"])
        image: BinaryResponse | None = None
        for name, value, error in results:
            if error is not None:
                errors[name] = error
            elif isinstance(value, BinaryResponse):
                image = value
                sections[name] = {
                    **value.metadata,
                    "media_type": value.media_type,
                    "byte_size": len(value.data),
                }
            else:
                sections[name] = value
        return ToolPayload(data, image=image)

    async def _debug_geometry(self, entity_params: list[tuple[str, str]]) -> dict[str, object]:
        catalog, transforms = await asyncio.gather(
            self.client.request_json(
                "GET",
                "/api/v1/geometry/catalog",
                params=[*entity_params, ("offset", "0"), ("limit", "200")],
            ),
            self.client.request_json("GET", "/api/v1/geometry/transforms", params=entity_params),
        )
        return {"catalog": catalog, "transforms": transforms}

    async def scenario(self, request: ScenarioRequest) -> ToolPayload:
        await self._require_capability("reads", "scenario")
        suffix = "" if request.section == "summary" else f"/{request.section}"
        return ToolPayload(await self.client.request_json("GET", f"/api/v1/scenario{suffix}"))

    async def plugin_status(self, request: PluginStatusRequest) -> ToolPayload:
        await self._require_capability("reads", "plugin_status")
        if request.instance is None:
            path = "/api/v1/plugins/status"
        else:
            path = f"/api/v1/plugins/{quote(request.instance, safe='')}/status"
        return ToolPayload(await self.client.request_json("GET", path))

    async def plugin_events(self, request: PluginEventsRequest) -> ToolPayload:
        await self._require_capability("reads", "plugin_events")
        params = [("after_sequence", str(request.after_sequence)), ("limit", str(request.limit))]
        _optional_param(params, "instance", request.instance)
        _optional_param(params, "topic", request.topic)
        return ToolPayload(await self.client.request_json("GET", "/api/v1/plugins/events", params=params))

    async def server_logs(self, request: ServerLogsRequest) -> ToolPayload:
        await self._require_capability("reads", "logs")
        params = [
            ("after_sequence", str(request.after_sequence)),
            ("limit", str(request.limit)),
            ("wait_s", str(request.wait_s)),
        ]
        return ToolPayload(await self.client.request_json("GET", "/api/v1/logs", params=params))

    async def process_metrics(self, _: EmptyRequest) -> ToolPayload:
        await self._require_capability("reads", "process_metrics")
        return ToolPayload(await self.client.request_json("GET", "/api/v1/metrics/process"))

    async def run_artifacts(self, request: RunArtifactsRequest) -> ToolPayload:
        await self._require_capability("reads", "run_artifacts")
        return ToolPayload(
            await self.client.request_json(
                "GET",
                "/api/v1/run/artifacts",
                headers={"X-FastSim-Slot-Generation": str(request.generation)},
            )
        )

    async def list_entities(self, request: ListEntitiesRequest) -> ToolPayload:
        await self._require_capability("reads", "scene")
        return ToolPayload(
            await self.client.request_json(
                "GET",
                "/api/v1/scene/catalog",
                params=_scene_params(request, paginated=True),
            )
        )

    async def inspect_entity(self, request: EntityRequest) -> ToolPayload:
        await self._require_capability("reads", "scene")
        params = [("entity_id", request.entity_id)]
        catalog, state = await asyncio.gather(
            self.client.request_json("GET", "/api/v1/scene/catalog", params=[*params, ("limit", "200")]),
            self.client.request_json("GET", "/api/v1/scene/state", params=params),
        )
        _require_entity(catalog, request.entity_id)
        return ToolPayload({"entity_id": request.entity_id, "catalog": catalog, "state": state})

    async def robot_state(self, request: EntityRequest) -> ToolPayload:
        await self._require_capability("reads", "scene")
        params = [("entity_id", request.entity_id)]
        catalog, state_envelope = await asyncio.gather(
            self.client.request_json("GET", "/api/v1/scene/catalog", params=[*params, ("limit", "200")]),
            self.client.request_json("GET", "/api/v1/scene/state", params=params),
        )
        entity = _find_record(catalog.get("entities"), "entity_id", request.entity_id)
        articulation = _find_record(catalog.get("articulations"), "entity_id", request.entity_id)
        state = state_envelope.get("state")
        if type(state) is not dict:
            raise FastSimClientError("scene_protocol_error", "scene state does not contain a public state object")
        articulation_state = _find_record(state.get("articulation_states"), "entity_id", request.entity_id)
        if articulation is None or articulation_state is None:
            raise FastSimClientError(
                "not_an_articulation",
                "the requested entity has no public articulation descriptor and state",
                status=404,
            )
        return ToolPayload(
            {
                "entity_id": request.entity_id,
                "entity": entity,
                "articulation": articulation,
                "articulation_state": articulation_state,
                "envelope": _state_envelope(state),
            }
        )

    async def set_entity_pose(self, request: SetEntityPoseRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_set_entity_pose",
            target=request.entity_id,
            reason=request.reason,
            idempotency_key=request.command_id,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            capabilities = await self._require_capability("writes", "entity_pose")
            headers = await self._scene_mutation_headers(capabilities)
            return _scene_command_result(
                await self.client.request_json(
                    "POST",
                    f"/api/v1/scene/entities/{quote(request.entity_id, safe='')}/pose",
                    json_body=request.model_dump(
                        mode="json",
                        exclude={"confirm", "entity_id", "reason"},
                        exclude_none=True,
                    ),
                    headers=headers,
                )
            )

        return await self._audited_mutation(audit, mutate)

    async def attach_entity(self, request: AttachEntityRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_attach_entity",
            target=f"{request.child_entity_id}->{request.parent_entity_id}",
            reason=request.reason,
            idempotency_key=request.command_id,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            capabilities = await self._require_capability("writes", "entity_attachment")
            headers = await self._scene_mutation_headers(capabilities)
            return _scene_command_result(
                await self.client.request_json(
                    "POST",
                    f"/api/v1/scene/entities/{quote(request.child_entity_id, safe='')}/attachments",
                    json_body=request.model_dump(
                        mode="json",
                        exclude={"child_entity_id", "confirm", "reason"},
                        exclude_none=True,
                    ),
                    headers=headers,
                )
            )

        return await self._audited_mutation(audit, mutate)

    async def detach_entity(self, request: DetachEntityRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_detach_entity",
            target=f"{request.child_entity_id}:{request.attachment_id}",
            reason=request.reason,
            idempotency_key=request.command_id,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            capabilities = await self._require_capability("writes", "entity_attachment")
            headers = await self._scene_mutation_headers(capabilities)
            return _scene_command_result(
                await self.client.request_json(
                    "POST",
                    (
                        f"/api/v1/scene/entities/{quote(request.child_entity_id, safe='')}/attachments/"
                        f"{quote(request.attachment_id, safe='')}/detach"
                    ),
                    json_body=request.model_dump(
                        mode="json",
                        exclude={"attachment_id", "child_entity_id", "confirm", "reason"},
                        exclude_none=True,
                    ),
                    headers=headers,
                )
            )

        return await self._audited_mutation(audit, mutate)

    async def begin_entity_drag(self, request: BeginEntityDragRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_begin_entity_drag",
            target=request.entity_id,
            reason=request.reason,
            idempotency_key=request.command_id,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            capabilities = await self._require_capability("writes", "entity_drag")
            headers = await self._scene_mutation_headers(capabilities)
            return _scene_command_result(
                await self.client.request_json(
                    "POST",
                    f"/api/v1/scene/entities/{quote(request.entity_id, safe='')}/drags",
                    json_body=request.model_dump(
                        mode="json",
                        exclude={"confirm", "entity_id", "reason"},
                        exclude_none=True,
                    ),
                    headers=headers,
                )
            )

        return await self._audited_mutation(audit, mutate)

    async def update_entity_drag(self, request: UpdateEntityDragRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_update_entity_drag",
            target=f"{request.entity_id}:{request.drag_id}",
            reason=request.reason,
            idempotency_key=request.command_id,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            capabilities = await self._require_capability("writes", "entity_drag")
            headers = await self._scene_mutation_headers(capabilities)
            return _scene_command_result(
                await self.client.request_json(
                    "POST",
                    (
                        f"/api/v1/scene/entities/{quote(request.entity_id, safe='')}/drags/"
                        f"{quote(request.drag_id, safe='')}/updates"
                    ),
                    json_body=request.model_dump(
                        mode="json",
                        exclude={"confirm", "drag_id", "entity_id", "reason"},
                        exclude_none=True,
                    ),
                    headers=headers,
                )
            )

        return await self._audited_mutation(audit, mutate)

    async def end_entity_drag(self, request: FinishEntityDragRequest) -> ToolPayload:
        return await self._finish_entity_drag(request, cancel=False)

    async def cancel_entity_drag(self, request: FinishEntityDragRequest) -> ToolPayload:
        return await self._finish_entity_drag(request, cancel=True)

    async def _finish_entity_drag(self, request: FinishEntityDragRequest, *, cancel: bool) -> ToolPayload:
        action = "cancel" if cancel else "end"
        tool = f"fastsim_{action}_entity_drag"
        audit = self.audit.begin(
            tool=tool,
            target=f"{request.entity_id}:{request.drag_id}",
            reason=request.reason,
            idempotency_key=request.command_id,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            capabilities = await self._require_capability("writes", "entity_drag")
            headers = await self._scene_mutation_headers(capabilities)
            return _scene_command_result(
                await self.client.request_json(
                    "POST",
                    (
                        f"/api/v1/scene/entities/{quote(request.entity_id, safe='')}/drags/"
                        f"{quote(request.drag_id, safe='')}/{action}"
                    ),
                    json_body=request.model_dump(
                        mode="json",
                        exclude={"confirm", "drag_id", "entity_id", "reason"},
                        exclude_none=True,
                    ),
                    headers=headers,
                )
            )

        return await self._audited_mutation(audit, mutate)

    async def camera_screenshot(self, request: CameraScreenshotRequest) -> ToolPayload:
        await self._require_capability("reads", "camera_png")
        params: list[tuple[str, str]] = []
        _optional_param(params, "timeout_s", request.timeout_s)
        frame = await self.client.request_binary(
            f"/api/v1/cameras/{quote(request.entity_id, safe='')}/png",
            params=params,
            expected_media_type="image/png",
        )
        metadata = {**frame.metadata, "media_type": frame.media_type, "byte_size": len(frame.data)}
        return ToolPayload(metadata, image=frame)

    async def deformable_state(self, request: DeformableStateRequest) -> ToolPayload:
        await self._require_capability("reads", "deformable")
        params: list[tuple[str, str]] = []
        _optional_param(params, "timeout_s", request.timeout_s)
        frame = await self.client.request_binary(
            f"/api/v1/deformables/{quote(request.entity_id, safe='')}/nodes",
            params=params,
            expected_media_type="application/vnd.fastsim.deformable-f64",
        )
        return ToolPayload(_summarize_deformable(frame, sample_count=request.sample_count))

    async def frame_transform(self, request: FrameTransformRequest) -> ToolPayload:
        await self._require_capability("reads", "frames")
        params = [("source", request.source), ("target", request.target)]
        _optional_param(params, "generation", request.generation)
        return ToolPayload(await self.client.request_json("GET", "/api/v1/frames/transform", params=params))

    async def geometry_references(self, request: GeometryReferencesRequest) -> ToolPayload:
        await self._require_capability("reads", "geometry")
        params = _geometry_params(request)
        catalog_call = self.client.request_json(
            "GET",
            "/api/v1/geometry/catalog",
            params=[*params, ("offset", str(request.offset)), ("limit", str(request.limit))],
        )
        if request.include_transforms:
            catalog, transforms = await asyncio.gather(
                catalog_call,
                self.client.request_json("GET", "/api/v1/geometry/transforms", params=params),
            )
            return ToolPayload({"catalog": catalog, "transforms": transforms})
        return ToolPayload({"catalog": await catalog_call})

    async def visualization_snapshot(self, request: VisualizationSnapshotRequest) -> ToolPayload:
        await self._require_capability("reads", "visualization")
        envelope = await self.client.request_json("GET", "/api/v1/visualization")
        raw = envelope.get("visualization")
        if type(raw) is not dict:
            raise FastSimClientError(
                "visualization_protocol_error",
                "visualization response does not contain a public snapshot",
            )
        result = dict(raw)
        primitives = result.get("active_primitives")
        if type(primitives) is list:
            result["active_primitives"] = [
                item
                for item in primitives
                if type(item) is dict
                and (request.layer is None or item.get("layer") == request.layer)
                and (request.group is None or item.get("group") == request.group)
            ]
        if not request.include_metrics:
            result["metric_samples"] = []
        if not request.include_events:
            result["events"] = []
        return ToolPayload(result)

    async def visualize(self, request: VisualizeRequest) -> ToolPayload:
        layers = sorted({item.layer for item in request.primitives})
        audit = self.audit.begin(
            tool="fastsim_visualize",
            target=f"visualization:{','.join(layers)}",
            reason=request.reason,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "visualization")
            return await self.client.request_json(
                "POST",
                "/api/v1/visualization/primitives",
                json_body=request.model_dump(mode="json", exclude={"confirm", "reason"}, exclude_none=True),
            )

        return await self._audited_mutation(audit, mutate)

    async def clear_visualization(self, request: ClearVisualizationRequest) -> ToolPayload:
        target = "/".join(value or "*" for value in (request.layer, request.group, request.primitive_id))
        audit = self.audit.begin(
            tool="fastsim_clear_visualization",
            target=f"visualization:{target}",
            reason=request.reason,
            expected_generation=request.generation,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "visualization")
            params: list[tuple[str, str]] = []
            _optional_param(params, "layer", request.layer)
            _optional_param(params, "group", request.group)
            _optional_param(params, "primitive_id", request.primitive_id)
            _optional_param(params, "generation", request.generation)
            _optional_param(params, "deadline_s", request.deadline_s)
            return await self.client.request_json("DELETE", "/api/v1/visualization/primitives", params=params)

        return await self._audited_mutation(audit, mutate)

    async def visualization_metric(self, request: VisualizationMetricRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_visualization_metric",
            target=f"metric:{request.series_id}",
            reason=request.reason,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "visualization")
            return await self.client.request_json(
                "POST",
                "/api/v1/visualization/metrics",
                json_body=request.model_dump(mode="json", exclude={"confirm", "reason"}),
            )

        return await self._audited_mutation(audit, mutate)

    async def visualization_event(self, request: VisualizationEventRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_visualization_event",
            target=f"event:{request.event_id}",
            reason=request.reason,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "visualization")
            return await self.client.request_json(
                "POST",
                "/api/v1/visualization/events",
                json_body=request.model_dump(mode="json", exclude={"confirm", "reason"}),
            )

        return await self._audited_mutation(audit, mutate)

    async def solve_ik(self, request: SolveIkRequest) -> ToolPayload:
        await self._require_capability("computes", "kinematics_ik")
        return ToolPayload(
            await self.client.request_json(
                "POST",
                "/api/v1/kinematics/ik",
                json_body=request.model_dump(mode="json", exclude_none=True),
            )
        )

    async def control_targets(self, _: EmptyRequest) -> ToolPayload:
        await self.client.ensure_protocol()
        return ToolPayload(await self.client.request_json("GET", "/api/v1/control/targets"))

    async def control_status(self, request: ControlStateRequest) -> ToolPayload:
        await self._require_capability("reads", "control_state")
        params: list[tuple[str, str]] = []
        _optional_param(params, "timeout_s", request.timeout_s)
        return ToolPayload(await self.client.request_json("GET", "/api/v1/control/state", params=params))

    async def list_operations(self, request: ListOperationsRequest) -> ToolPayload:
        await self.client.ensure_protocol()
        params = [("offset", str(request.offset)), ("limit", str(request.limit))]
        _optional_param(params, "state", request.state)
        _optional_param(params, "kind", request.kind)
        return ToolPayload(await self.client.request_json("GET", "/api/v1/operations", params=params))

    async def operation_status(self, request: OperationRequest) -> ToolPayload:
        await self.client.ensure_protocol()
        return ToolPayload(
            await self.client.request_json("GET", f"/api/v1/operations/{quote(request.operation_id, safe='')}")
        )

    async def run_lifecycle(self, request: LifecycleRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_run_lifecycle",
            target=f"run:{request.action}",
            reason=request.reason,
            idempotency_key=request.idempotency_key,
            expected_generation=request.expected_generation,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("lifecycle", request.action)
            body = {"count": request.count} if request.action == "step" else {}
            operation = await self.client.request_json(
                "POST",
                f"/api/v1/run/{request.action}",
                json_body=body,
                headers=_mutation_headers(request.idempotency_key, request.expected_generation),
            )
            return await self.client.wait_operation(operation, request.wait_timeout_s)

        return await self._audited_mutation(audit, mutate)

    async def launch_catalog_run(self, request: LaunchCatalogRunRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_launch_catalog_run",
            target=f"launch-root:{request.root}",
            reason=request.reason,
            idempotency_key=request.idempotency_key,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "configuration")
            launch = await self.client.request_json("GET", "/api/v1/launch")
            _require_launch_root(launch, request.root)
            operation = await self.client.request_json(
                "POST",
                "/api/v1/run/launch",
                json_body={
                    "schema": "fastsim-run-launch/1",
                    "source": {"kind": "server_path", "root": request.root, "config": request.config},
                    "target_state": request.target_state,
                },
                headers={"Idempotency-Key": request.idempotency_key},
            )
            return await self.client.wait_operation(operation, request.wait_timeout_s)

        return await self._audited_mutation(audit, mutate)

    async def launch_config_run(self, request: LaunchConfigRunRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_launch_config",
            target=f"uploaded-config:{request.filename}",
            reason=request.reason,
            idempotency_key=request.idempotency_key,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "configuration")
            launch = await self.client.request_json("GET", "/api/v1/launch")
            sources = launch.get("sources")
            upload = sources.get("upload") if type(sources) is dict else None
            if type(upload) is not dict or upload.get("enabled") is not True:
                raise FastSimClientError(
                    "upload_unavailable",
                    "FastSim Server does not accept standalone configuration uploads",
                    status=501,
                )
            maximum = upload.get("max_bytes")
            content_bytes = len(request.content.encode("utf-8"))
            if type(maximum) is not int or maximum <= 0 or content_bytes > maximum:
                raise FastSimClientError(
                    "upload_too_large",
                    "configuration text exceeds the Server's advertised upload limit",
                    status=413,
                )
            operation = await self.client.request_json(
                "POST",
                "/api/v1/run/launch",
                json_body={
                    "schema": "fastsim-run-launch/1",
                    "source": {
                        "kind": "upload",
                        "filename": request.filename,
                        "content": request.content,
                    },
                    "target_state": request.target_state,
                },
                headers={"Idempotency-Key": request.idempotency_key},
            )
            return await self.client.wait_operation(operation, request.wait_timeout_s)

        return await self._audited_mutation(audit, mutate)

    async def submit_joint_path(self, request: JointPathRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_submit_joint_path",
            target=f"{request.actor}:{request.group}",
            reason=request.reason,
            idempotency_key=request.idempotency_key,
            expected_generation=request.expected_generation,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "control")
            await self._require_control_target(request.actor, request.group)
            body = {
                "actor": request.actor,
                "group": request.group,
                "path": request.path,
                "dt": request.dt,
                "preempt": request.preempt,
                "timeout_s": request.timeout_s,
            }
            operation = await self.client.request_json(
                "POST",
                "/api/v1/control/joint-paths",
                json_body=body,
                headers=_mutation_headers(request.idempotency_key, request.expected_generation),
            )
            return await self.client.wait_operation(operation, request.wait_timeout_s)

        return await self._audited_mutation(audit, mutate)

    async def submit_tracks(self, request: PhysicalTracksRequest) -> ToolPayload:
        targets = ",".join(f"{track.entity_id}:{track.resource_group}" for track in request.tracks)
        audit = self.audit.begin(
            tool="fastsim_submit_tracks",
            target=targets[:1024],
            reason=request.reason,
            idempotency_key=request.idempotency_key,
            expected_generation=request.expected_generation,
        )

        async def mutate() -> dict[str, object]:
            await self._require_capability("writes", "control")
            for track in request.tracks:
                await self._require_control_target(track.entity_id, track.resource_group)
            body = {
                "tracks": [track.model_dump(mode="json") for track in request.tracks],
                "preempt": request.preempt,
                "timeout_s": request.timeout_s,
            }
            operation = await self.client.request_json(
                "POST",
                "/api/v1/control/tracks",
                json_body=body,
                headers=_mutation_headers(request.idempotency_key, request.expected_generation),
            )
            return await self.client.wait_operation(operation, request.wait_timeout_s)

        return await self._audited_mutation(audit, mutate)

    async def cancel_operation(self, request: CancelOperationRequest) -> ToolPayload:
        audit = self.audit.begin(
            tool="fastsim_cancel_operation",
            target=f"operation:{request.operation_id}",
            reason=request.reason,
        )

        async def mutate() -> dict[str, object]:
            await self.client.ensure_protocol()
            current = await self.client.request_json(
                "GET", f"/api/v1/operations/{quote(request.operation_id, safe='')}"
            )
            if current.get("state") in {"succeeded", "failed", "cancelled"}:
                raise FastSimClientError(
                    "operation_terminal",
                    "a terminal operation cannot be cancelled",
                    status=409,
                )
            return await self.client.request_json(
                "DELETE", f"/api/v1/operations/{quote(request.operation_id, safe='')}"
            )

        return await self._audited_mutation(audit, mutate)

    async def _require_capability(self, category: str, capability: str) -> dict[str, object]:
        document = await self.client.capabilities()
        group = document.get(category)
        available = group.get(capability) if type(group) is dict else None
        if available is not True:
            raise FastSimClientError(
                "capability_unavailable",
                f"FastSim capability {category}.{capability} is not available for this Run and authority",
                status=501,
            )
        return document

    async def _require_control_target(self, entity_id: str, resource_group: str) -> None:
        value = await self.client.request_json("GET", "/api/v1/control/targets")
        if not _contains_control_target(value.get("targets"), entity_id, resource_group):
            raise FastSimClientError(
                "control_target_unavailable",
                "the requested actor/resource group is not in the public control target catalog",
                status=404,
            )

    async def _scene_mutation_headers(self, capabilities: dict[str, object]) -> dict[str, str]:
        """Fence the persistent Server slot without exposing it as beginner input."""

        writes = capabilities.get("writes")
        replaceable = writes.get("configuration") if type(writes) is dict else None
        if type(replaceable) is not bool:
            raise FastSimClientError(
                "capability_protocol_error",
                "FastSim capabilities do not declare whether the Run slot is replaceable",
            )
        if not replaceable:
            return {}
        run = await self.client.request_json("GET", "/api/v1/run")
        slot_generation = run.get("slot_generation")
        if type(slot_generation) is not int or not 1 <= slot_generation <= 2**63 - 1:
            raise FastSimClientError(
                "run_protocol_error",
                "FastSim Run status does not contain a valid slot_generation",
            )
        return {"X-FastSim-Slot-Generation": str(slot_generation)}

    async def _audited_mutation(
        self,
        audit: MutationAudit,
        operation: Callable[[], Awaitable[dict[str, object]]],
    ) -> ToolPayload:
        try:
            value = await operation()
        except FastSimClientError as exc:
            self.audit.rejected(audit, error_code=exc.code)
            raise
        except Exception:
            self.audit.rejected(audit, error_code="gateway_failure")
            raise
        operation_id = value.get("operation_id")
        self.audit.accepted(audit, operation_id=operation_id if type(operation_id) is str else None)
        return ToolPayload(value, audit=audit.public())


def create_mcp_server(
    client: FastSimHttpClient,
    *,
    audit: AuditTrail | None = None,
) -> Server[object]:
    """Create an MCP server without contacting or importing FastSim."""

    gateway = FastSimMcpGateway(client, audit)

    async def list_tools(
        _: ServerRequestContext[object],
        __: types.PaginatedRequestParams | None,
    ) -> types.ListToolsResult:
        return types.ListToolsResult(tools=gateway.tools())

    async def call_tool(
        _: ServerRequestContext[object],
        params: types.CallToolRequestParams,
    ) -> types.CallToolResult:
        return await gateway.call(params.name, params.arguments)

    return Server(
        SERVER_NAME,
        version=SERVER_VERSION,
        title="FastSim MCP",
        description="Bounded MCP stdio gateway for fastsim-http/1",
        instructions=(
            "Operate FastSim on the user's behalf without asking the user for protocol metadata. "
            "When diagnosing an unfamiliar or failed Run, call fastsim_debug_bundle first instead of making a long "
            "serial chain of status requests. "
            "Read capabilities, current generation, and control targets yourself before using optional services. "
            "For an authorized asynchronous mutation, derive a concise reason from the user's request, generate a "
            "fresh idempotency key, and use the latest generation; ask the user only when the intended simulation "
            "change is ambiguous. "
            "For direct scene commands, omit command_id unless retry behavior is needed; then reuse it only for the "
            "exact same command, and carry the drag_id returned by begin into update, end, or cancel. "
            "Every mutation still requires confirm=true and all fences published by its tool schema."
        ),
        on_list_tools=list_tools,
        on_call_tool=call_tool,
    )


def _success_result(name: str, payload: ToolPayload) -> types.CallToolResult:
    envelope: dict[str, object] = {
        "ok": True,
        "tool": name,
        "api_version": API_VERSION,
        "data": payload.data,
    }
    if payload.audit is not None:
        envelope["audit"] = payload.audit
    text = types.TextContent(type="text", text=json.dumps(envelope, ensure_ascii=False, sort_keys=True))
    content: list[types.ContentBlock] = [text]
    if payload.image is not None:
        content.append(
            types.ImageContent(
                type="image",
                data=base64.b64encode(payload.image.data).decode("ascii"),
                mime_type=payload.image.media_type,
            )
        )
    return types.CallToolResult(content=content, structured_content=envelope)


def _error_result(
    name: str,
    error: FastSimClientError,
    *,
    details: list[dict[str, object]] | None = None,
) -> types.CallToolResult:
    error_value = error.as_dict()
    if details:
        error_value["details"] = details
    envelope: dict[str, object] = {
        "ok": False,
        "tool": name,
        "api_version": API_VERSION,
        "error": error_value,
    }
    return types.CallToolResult(
        content=[types.TextContent(type="text", text=json.dumps(envelope, ensure_ascii=False, sort_keys=True))],
        structured_content=envelope,
        is_error=True,
    )


def _scene_params(request: ListEntitiesRequest, *, paginated: bool) -> list[tuple[str, str]]:
    params: list[tuple[str, str]] = []
    _repeat_params(params, "entity_id", request.entity_ids)
    _repeat_params(params, "link_id", request.link_ids)
    _repeat_params(params, "kind", request.kinds)
    _optional_param(params, "enabled", request.enabled)
    if paginated:
        params.extend((("offset", str(request.offset)), ("limit", str(request.limit))))
    return params


def _geometry_params(request: GeometryReferencesRequest) -> list[tuple[str, str]]:
    params: list[tuple[str, str]] = []
    _repeat_params(params, "entity_id", request.entity_ids)
    _repeat_params(params, "motion_class", request.motion_classes)
    _repeat_params(params, "collision_layer", request.collision_layers)
    _repeat_params(params, "purpose", request.purposes)
    _repeat_params(params, "representation", request.representations)
    return params


def _summarize_deformable(frame: BinaryResponse, *, sample_count: int) -> dict[str, object]:
    node_count = frame.metadata.get("node_count")
    if type(node_count) is not int or node_count <= 0:
        raise FastSimClientError("invalid_frame_metadata", "FastSim returned an invalid deformable node count")
    expected_bytes = node_count * 3 * 8 * 2
    if len(frame.data) != expected_bytes:
        raise FastSimClientError("invalid_deformable_payload", "deformable payload length differs from its shape")

    position_min = [math.inf, math.inf, math.inf]
    position_max = [-math.inf, -math.inf, -math.inf]
    position_sum = [0.0, 0.0, 0.0]
    speed_sum = 0.0
    max_speed = 0.0
    velocity_offset = node_count * 3 * 8
    selected_count = min(sample_count, node_count)
    if selected_count == 0:
        selected_indices: tuple[int, ...] = ()
    elif selected_count == 1:
        selected_indices = (0,)
    else:
        selected_indices = tuple(
            round(index * (node_count - 1) / (selected_count - 1)) for index in range(selected_count)
        )
    selected = set(selected_indices)
    samples: list[dict[str, object]] = []
    for index in range(node_count):
        position = struct.unpack_from("<3d", frame.data, index * 24)
        velocity = struct.unpack_from("<3d", frame.data, velocity_offset + index * 24)
        if not all(math.isfinite(value) for value in (*position, *velocity)):
            raise FastSimClientError("invalid_deformable_payload", "deformable payload contains non-finite values")
        for axis in range(3):
            position_min[axis] = min(position_min[axis], position[axis])
            position_max[axis] = max(position_max[axis], position[axis])
            position_sum[axis] += position[axis]
        speed = math.sqrt(sum(value * value for value in velocity))
        speed_sum += speed
        max_speed = max(max_speed, speed)
        if index in selected:
            samples.append(
                {
                    "index": index,
                    "position_m": list(position),
                    "velocity_m_s": list(velocity),
                }
            )

    return {
        **frame.metadata,
        "media_type": frame.media_type,
        "byte_size": len(frame.data),
        "bounds_m": {"min": position_min, "max": position_max},
        "centroid_m": [value / node_count for value in position_sum],
        "speed_m_s": {"mean": speed_sum / node_count, "max": max_speed},
        "samples": samples,
    }


def _repeat_params(params: list[tuple[str, str]], key: str, values: Sequence[str]) -> None:
    params.extend((key, value) for value in values)


def _optional_param(params: list[tuple[str, str]], key: str, value: object | None) -> None:
    if value is not None:
        params.append((key, str(value).lower() if type(value) is bool else str(value)))


def _mutation_headers(idempotency_key: str, generation: int) -> dict[str, str]:
    return {
        "Idempotency-Key": idempotency_key,
        "X-FastSim-Slot-Generation": str(generation),
    }


def _require_entity(catalog: dict[str, object], entity_id: str) -> None:
    if _find_record(catalog.get("entities"), "entity_id", entity_id) is None:
        raise FastSimClientError(
            "entity_not_found",
            "the requested entity is not in the public scene catalog",
            status=404,
        )


def _find_record(value: object, field: str, expected: str) -> dict[str, object] | None:
    if not isinstance(value, list):
        return None
    for item in value:
        if type(item) is dict and item.get(field) == expected:
            return item
    return None


def _state_envelope(state: dict[str, object]) -> dict[str, object]:
    fields = ("run_id", "generation", "sim_tick", "sim_time_s", "sequence", "captured_monotonic_ns")
    return {field: state[field] for field in fields if field in state}


def _scene_command_result(value: dict[str, object]) -> dict[str, object]:
    """Validate the stable HTTP settlement fields before publishing them to an Agent."""

    required = {
        "schema",
        "command_id",
        "entity_id",
        "kind",
        "status",
        "run_id",
        "generation",
        "scene_sequence",
        "sim_tick",
        "sim_time_s",
        "drag_id",
        "attachment_id",
        "error_code",
        "message",
    }
    if not required <= set(value) or value.get("schema") != "fastsim-scene-command-result/1":
        raise FastSimClientError(
            "scene_command_protocol_error",
            "FastSim Server returned an invalid scene command settlement",
        )
    if any(type(value.get(field)) is not str for field in ("command_id", "entity_id", "kind", "status", "run_id")):
        raise FastSimClientError(
            "scene_command_protocol_error",
            "FastSim Server returned invalid scene command identity fields",
        )
    if value["kind"] not in {"set_pose", "attach", "detach", "drag_begin", "drag_update", "drag_end", "drag_cancel"}:
        raise FastSimClientError("scene_command_protocol_error", "FastSim Server returned an invalid command kind")
    if value["status"] not in {"applied", "duplicate", "rejected"}:
        raise FastSimClientError("scene_command_protocol_error", "FastSim Server returned an invalid command status")
    generation = value.get("generation")
    scene_sequence = value.get("scene_sequence")
    sim_tick = value.get("sim_tick")
    if (
        type(generation) is not int
        or not 1 <= generation <= 2**63 - 1
        or type(scene_sequence) is not int
        or not 0 <= scene_sequence <= 2**63 - 1
        or type(sim_tick) is not int
        or not 0 <= sim_tick <= 2**63 - 1
    ):
        raise FastSimClientError(
            "scene_command_protocol_error",
            "FastSim Server returned invalid scene command sequence fields",
        )
    sim_time = value.get("sim_time_s")
    if type(sim_time) not in {int, float}:
        raise FastSimClientError(
            "scene_command_protocol_error",
            "FastSim Server returned an invalid scene command simulation time",
        )
    numeric_sim_time = float(cast(int | float, sim_time))
    if not math.isfinite(numeric_sim_time) or numeric_sim_time < 0.0:
        raise FastSimClientError(
            "scene_command_protocol_error",
            "FastSim Server returned an invalid scene command simulation time",
        )
    for field in ("drag_id", "attachment_id", "error_code", "message"):
        if value[field] is not None and type(value[field]) is not str:
            raise FastSimClientError(
                "scene_command_protocol_error",
                f"FastSim Server returned an invalid {field}",
            )
    rejected = value["status"] == "rejected"
    if rejected != (value["error_code"] is not None):
        raise FastSimClientError(
            "scene_command_protocol_error",
            "FastSim Server returned an incoherent scene command rejection",
        )
    return value


def _require_launch_root(launch: dict[str, object], root: str) -> None:
    if launch.get("slot_state") != "idle":
        raise FastSimClientError("run_slot_occupied", "the persistent Run slot is not idle", status=409)
    sources = launch.get("sources")
    server_path = sources.get("server_path") if type(sources) is dict else None
    roots = server_path.get("roots") if type(server_path) is dict else None
    enabled = server_path.get("enabled") if type(server_path) is dict else None
    if enabled is not True or not isinstance(roots, list) or root not in roots:
        raise FastSimClientError(
            "launch_root_unavailable",
            "the requested server_path launch root is not allowlisted",
            status=404,
        )


def _contains_control_target(value: object, entity_id: str, resource_group: str) -> bool:
    """Accept canonical and compatibility public target shapes without reflection."""

    if type(value) is dict:
        nested = value.get("targets")
        if nested is not None:
            return _contains_control_target(nested, entity_id, resource_group)
        return (value.get("entity_id") == entity_id and value.get("resource_group") == resource_group) or (
            value.get("actor") == entity_id and value.get("group") == resource_group
        )
    if isinstance(value, list):
        return any(_contains_control_target(item, entity_id, resource_group) for item in value)
    return False


def _capability_enabled(document: dict[str, object], category: str, capability: str) -> bool:
    group = document.get(category)
    return type(group) is dict and group.get(capability) is True


async def _capture_debug_section(
    name: str,
    call: Awaitable[object],
) -> tuple[str, object | None, dict[str, object] | None]:
    try:
        return name, await call, None
    except FastSimClientError as error:
        return name, None, error.as_dict()
    except Exception:
        return (
            name,
            None,
            {
                "code": "debug_section_failed",
                "message": "the diagnostic section could not be collected",
                "retryable": True,
            },
        )


__all__ = (
    "SERVER_NAME",
    "SERVER_VERSION",
    "FastSimMcpGateway",
    "ToolPayload",
    "create_mcp_server",
)
