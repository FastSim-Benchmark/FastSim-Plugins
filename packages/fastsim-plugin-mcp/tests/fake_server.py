from __future__ import annotations

import json
import struct
from dataclasses import dataclass, field

import httpx

OPERATION_ID = "12345678-1234-4234-8234-123456789abc"
PNG = b"\x89PNG\r\n\x1a\n" + b"bounded-fake-png"


@dataclass(slots=True)
class RecordedRequest:
    method: str
    path: str
    query: list[tuple[str, str]]
    headers: dict[str, str]
    json: object | None


@dataclass(slots=True)
class FakeFastSimServer:
    requests: list[RecordedRequest] = field(default_factory=list)
    operation_state: str = "succeeded"
    force_error: tuple[int, str, str, bool] | None = None
    path_errors: dict[str, tuple[int, str, str, bool]] = field(default_factory=dict)
    capabilities: dict[str, object] = field(default_factory=lambda: _capabilities())
    slot_generation: int = 7
    scene_command_status: str = "applied"
    error_details: dict[str, object] | None = None

    @property
    def transport(self) -> httpx.MockTransport:
        return httpx.MockTransport(self.handle)

    def handle(self, request: httpx.Request) -> httpx.Response:
        body: object | None = None
        if request.content:
            body = json.loads(request.content)
        self.requests.append(
            RecordedRequest(
                method=request.method,
                path=request.url.path,
                query=list(request.url.params.multi_items()),
                headers={key.lower(): value for key, value in request.headers.items()},
                json=body,
            )
        )
        path = request.url.path
        method = request.method
        selected_error = self.path_errors.get(path, self.force_error)
        if selected_error is not None:
            status, code, message, retryable = selected_error
            return self.error(status, code, message, retryable)
        if method == "GET" and path == "/health/live":
            return self.json({"status": "live"})
        if method == "GET" and path == "/health/ready":
            return self.json({"status": "ready", "application_opened": True, "accepting_work": True})
        if method == "GET" and path == "/api/v1":
            return self.json(
                {
                    "api_version": "fastsim-http/1",
                    "replaceable_mutation_generation_required": True,
                    "limits": {"json_response_bytes": 16 * 1024 * 1024},
                }
            )
        if method == "GET" and path == "/api/v1/capabilities":
            return self.json(self.capabilities)
        if method == "GET" and path == "/api/v1/run":
            return self.json(
                {
                    "api_version": "fastsim-http/1",
                    "present": True,
                    "slot_generation": self.slot_generation,
                    "lifecycle_state": "running",
                    "ready": True,
                }
            )
        if method == "GET" and path == "/api/v1/launch":
            return self.json(
                {
                    "schema": "fastsim-launch-status/1",
                    "slot_state": "idle",
                    "generation": 6,
                    "sources": {
                        "server_path": {"enabled": True, "roots": ["examples"]},
                        "upload": {"enabled": True, "formats": [".yaml"], "max_bytes": 1000},
                    },
                }
            )
        if method == "GET" and path == "/api/v1/run/snapshot":
            return self.json({"snapshot": {"run_id": "run-1", "state": "running"}})
        if method == "GET" and path == "/api/v1/scenario":
            return self.json(
                {
                    "digest": "a" * 64,
                    "sections": {"source": True, "scene": True, "behavior": True, "evaluation": False},
                }
            )
        if method == "GET" and path.startswith("/api/v1/scenario/"):
            section = path.rsplit("/", 1)[-1]
            return self.json({"digest": "a" * 64, section: {"name": "demo"}})
        if method == "GET" and path == "/api/v1/plugins/status":
            return self.json({"status": {"state": "started", "instances": [{"instance": "record"}]}})
        if method == "GET" and path == "/api/v1/plugins/record/status":
            return self.json({"instance": {"instance": "record", "state": "started"}, "host": {"state": "started"}})
        if method == "GET" and path == "/api/v1/plugins/events":
            return self.json(
                {
                    "events": [{"sequence": 4, "instance": "record", "topic": "progress"}],
                    "after_sequence": 3,
                    "next_after_sequence": 4,
                    "limit": 5,
                    "has_more": False,
                }
            )
        if method == "GET" and path == "/api/v1/logs":
            return self.json(
                {
                    "schema": "fastsim-log-page/1",
                    "entries": [{"sequence": 9, "level": "info", "event": "run.started"}],
                    "after_sequence": 0,
                    "next_after_sequence": 9,
                    "has_more": False,
                }
            )
        if method == "GET" and path == "/api/v1/metrics/process":
            return self.json(
                {
                    "schema": "fastsim-process-metrics/1",
                    "cpu_percent": 12.5,
                    "memory": {"rss_bytes": 1048576},
                    "gpu": None,
                }
            )
        if method == "GET" and path == "/api/v1/run/artifacts":
            return self.json(
                {
                    "schema": "fastsim-run-artifact-list/1",
                    "slot_generation": 7,
                    "artifacts": [{"path": "recording/run.fsr", "size_bytes": 4096}],
                }
            )
        if method == "GET" and path == "/api/v1/scene/catalog":
            return self.json(_scene_catalog())
        if method == "GET" and path == "/api/v1/scene/state":
            return self.json({"state": _scene_state()})
        if method == "GET" and path == "/api/v1/frames/transform":
            return self.json(
                {
                    "transform": {
                        "source_frame": "robots.droid/tool",
                        "target_frame": "world",
                        "xyz_m": [0.4, 0.0, 0.8],
                        "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                    }
                }
            )
        if method == "GET" and path == "/api/v1/geometry/catalog":
            return self.json(
                {
                    "entries": [
                        {
                            "geometry_id": "robots.droid/base/collision",
                            "entity_id": "robots.droid",
                            "purpose": "collision",
                            "representation": "triangle_mesh",
                            "content_sha256": "b" * 64,
                        }
                    ],
                    "offset": 0,
                    "limit": 20,
                    "total": 1,
                    "next_offset": None,
                }
            )
        if method == "GET" and path == "/api/v1/geometry/transforms":
            return self.json(
                {
                    "transforms": [
                        {
                            "geometry_id": "robots.droid/base/collision",
                            "xyz_m": [0.0, 0.0, 0.0],
                            "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                        }
                    ]
                }
            )
        if method == "POST" and path == "/api/v1/kinematics/ik":
            request_body = body if isinstance(body, dict) else {}
            return self.json(
                {
                    "schema": "fastsim-ik-solve-result/1",
                    "request_id": request_body.get("request_id", "generated-ik"),
                    "run_id": "run-1",
                    "generation": 7,
                    "robot_entity_id": "robots.droid",
                    "base_frame_id": request_body.get("base_frame", "base_link"),
                    "tip_frame_id": request_body.get("tip_frame", "gripper_center"),
                    "status": "success",
                    "solver_id": "kinematics-solver://fastsim/portable",
                    "solver_version": "0.1.0",
                    "solver_distribution": "fastsim-kinematics-solver-portable",
                    "algorithm": "damped-least-squares",
                    "model_digest": "c" * 64,
                    "solutions": [
                        {
                            "joints": {
                                "joint_ids": ["joint1", "joint2"],
                                "positions": [0.25, -0.5],
                                "units": ["rad", "rad"],
                            },
                            "achieved_pose": {
                                "reference_frame_id": request_body.get("reference_frame")
                                or request_body.get("base_frame", "base_link"),
                                "xyz_m": request_body.get("xyz_m", [0.4, 0.0, 0.8]),
                                "quat_xyzw": request_body.get("quat_xyzw", [0.0, 0.0, 0.0, 1.0]),
                            },
                            "position_residual_m": 1.0e-6,
                            "orientation_residual_rad": 2.0e-6,
                        }
                    ],
                    "iterations": 4,
                    "elapsed_s": 0.002,
                    "collision_mode": request_body.get("collision_mode", "none"),
                    "collision_check_performed": False,
                    "world_revision": None,
                    "geometry_transform_revision": None,
                    "failure_code": None,
                    "message": None,
                    "diagnostics": [],
                }
            )
        if method == "GET" and path == "/api/v1/control/targets":
            return self.json(
                {
                    "targets": [
                        {
                            "actor": "robots.droid",
                            "entity_id": "robots.droid",
                            "group": "arm",
                            "resource_group": "arm",
                            "command_space_ids": ["joint.position@1"],
                        }
                    ]
                }
            )
        if method == "GET" and path == "/api/v1/control/state":
            return self.json({"state": {"run_id": "run-1", "generation": 7, "active_chunks": []}})
        if method == "GET" and path == "/api/v1/operations":
            return self.json({"operations": [self.operation()], "offset": 0, "limit": 50, "total": 1})
        if method == "GET" and path == f"/api/v1/operations/{OPERATION_ID}":
            return self.json(self.operation())
        if method == "DELETE" and path == f"/api/v1/operations/{OPERATION_ID}":
            return self.json({**self.operation(), "state": "cancellation_requested"})
        if method == "GET" and path == "/api/v1/cameras/sensors.overview/png":
            return httpx.Response(
                200,
                content=PNG,
                headers={
                    "Content-Type": "image/png",
                    "X-FastSim-Run-Id": "run-1",
                    "X-FastSim-Entity-Id": "sensors.overview",
                    "X-FastSim-Generation": "7",
                    "X-FastSim-Tick": "42",
                    "X-FastSim-Sim-Time-S": "0.7",
                },
            )
        if method == "GET" and path == "/api/v1/deformables/deformables.cloth/nodes":
            values = (0.0, 0.0, 1.0, 2.0, 4.0, 3.0, 0.0, 0.0, 0.0, 3.0, 4.0, 0.0)
            return httpx.Response(
                200,
                content=struct.pack("<12d", *values),
                headers={
                    "Content-Type": "application/vnd.fastsim.deformable-f64",
                    "X-FastSim-Run-Id": "run-1",
                    "X-FastSim-Entity-Id": "deformables.cloth",
                    "X-FastSim-Generation": "7",
                    "X-FastSim-Tick": "42",
                    "X-FastSim-Sim-Time-S": "0.7",
                    "X-FastSim-Node-Count": "2",
                },
            )
        if method == "POST" and path.startswith("/api/v1/scene/entities/"):
            segments = path.split("/")
            entity_id = segments[5]
            request_body = body if isinstance(body, dict) else {}
            command_id = request_body.get("command_id")
            if not isinstance(command_id, str):
                command_id = f"scene-generated-{len(self.requests)}"
            if path.endswith("/pose"):
                kind = "set_pose"
                drag_id = None
                attachment_id = None
            elif path.endswith("/attachments"):
                kind = "attach"
                drag_id = None
                attachment_id = request_body.get("attachment_id")
                if not isinstance(attachment_id, str):
                    attachment_id = f"attachment-{command_id}"
            elif path.endswith("/detach") and "/attachments/" in path:
                kind = "detach"
                drag_id = None
                attachment_id = segments[7]
            elif path.endswith("/drags"):
                kind = "drag_begin"
                attachment_id = None
                drag_id = request_body.get("drag_id")
                if not isinstance(drag_id, str):
                    drag_id = f"drag-{command_id}"
            else:
                attachment_id = None
                drag_id = segments[7]
                if path.endswith("/updates"):
                    kind = "drag_update"
                elif path.endswith("/end"):
                    kind = "drag_end"
                else:
                    kind = "drag_cancel"
            rejected = self.scene_command_status == "rejected"
            return self.json(
                {
                    "schema": "fastsim-scene-command-result/1",
                    "command_id": command_id,
                    "entity_id": entity_id,
                    "kind": kind,
                    "status": self.scene_command_status,
                    "run_id": "run-1",
                    "generation": request_body.get("generation", 7),
                    "scene_sequence": len(self.requests),
                    "sim_tick": 42,
                    "sim_time_s": 0.7,
                    "drag_id": drag_id,
                    "attachment_id": attachment_id,
                    "error_code": "unsupported_capability" if rejected else None,
                    "message": "backend rejected scene command" if rejected else None,
                }
            )
        if method == "POST" and path in {
            "/api/v1/run/prepare",
            "/api/v1/run/start",
            "/api/v1/run/pause",
            "/api/v1/run/resume",
            "/api/v1/run/step",
            "/api/v1/run/reset",
            "/api/v1/run/stop",
            "/api/v1/run/close",
            "/api/v1/run/launch",
            "/api/v1/control/joint-paths",
            "/api/v1/control/tracks",
        }:
            return self.json({**self.operation(), "duplicate": False}, status=202)
        return self.error(404, "route_not_found", "the requested route does not exist", False)

    def operation(self) -> dict[str, object]:
        return {
            "operation_id": OPERATION_ID,
            "kind": "control.joint_path",
            "state": self.operation_state,
            "cancellable": self.operation_state not in {"succeeded", "failed", "cancelled"},
        }

    @staticmethod
    def json(value: object, *, status: int = 200) -> httpx.Response:
        return httpx.Response(status, json=value, headers={"Cache-Control": "no-store"})

    def error(self, status: int, code: str, message: str, retryable: bool) -> httpx.Response:
        error: dict[str, object] = {"code": code, "message": message, "retryable": retryable}
        if self.error_details is not None:
            error["details"] = self.error_details
        return httpx.Response(
            status,
            json={
                "schema": "fastsim-http-error/1",
                "request_id": "request-fake-1",
                "error": error,
            },
        )


def _capabilities() -> dict[str, object]:
    return {
        "api_version": "fastsim-http/1",
        "authority": "operator",
        "lifecycle": {
            "prepare": True,
            "start": True,
            "pause": True,
            "resume": True,
            "step": True,
            "reset": True,
            "stop": True,
            "close": True,
        },
        "reads": {
            "application_snapshot": True,
            "scenario": True,
            "plugin_status": True,
            "plugin_events": True,
            "logs": True,
            "run_artifacts": True,
            "process_metrics": True,
            "state": True,
            "control_state": True,
            "scene": True,
            "frames": True,
            "geometry": True,
            "geometry_resource_bytes": True,
            "camera_png": True,
            "camera_rgb24": True,
            "deformable": True,
        },
        "writes": {
            "control": True,
            "configuration": True,
            "entity_mutation": True,
            "entity_pose": True,
            "entity_drag": True,
            "entity_attachment": True,
        },
        "computes": {
            "kinematics_descriptor": True,
            "kinematics_ik": True,
        },
        "features": {
            "entity_mutation": True,
            "camera_depth": False,
            "camera_segmentation": False,
            "contacts": False,
            "continuous_subscriptions": False,
        },
    }


def _scene_catalog() -> dict[str, object]:
    return {
        "run_id": "run-1",
        "generation": 7,
        "entities": [
            {
                "entity_id": "robots.droid",
                "authored_name": "droid",
                "kind": "robot",
                "enabled": True,
                "link_ids": ["robots.droid/base"],
                "geometry_ids": ["robots.droid/base/collision"],
            }
        ],
        "links": [{"link_id": "robots.droid/base", "entity_id": "robots.droid"}],
        "articulations": [
            {
                "entity_id": "robots.droid",
                "joints": [
                    {
                        "joint_id": "robots.droid/joint1",
                        "authored_name": "joint1",
                        "position_unit": "rad",
                    }
                ],
            }
        ],
        "pagination": {"offset": 0, "limit": 100, "total": {"entities": 1, "links": 1, "articulations": 1}},
    }


def _scene_state() -> dict[str, object]:
    return {
        "run_id": "run-1",
        "generation": 7,
        "sim_tick": 42,
        "sim_time_s": 0.7,
        "sequence": 9,
        "captured_monotonic_ns": 123456,
        "entity_states": [
            {
                "entity_id": "robots.droid",
                "pose": {"frame_id": "world", "xyz_m": [0.0, 0.0, 0.0], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]},
            }
        ],
        "link_states": [],
        "articulation_states": [
            {
                "entity_id": "robots.droid",
                "joint_ids": ["robots.droid/joint1"],
                "positions": [0.25],
                "velocities": [0.0],
                "position_units": ["rad"],
                "velocity_units": ["rad/s"],
            }
        ],
        "attachments": [],
    }
