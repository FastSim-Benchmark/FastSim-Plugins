from __future__ import annotations

import asyncio
import base64
import io
import json
import os
import socket
import struct
import sys
from pathlib import Path
from typing import Any

import fastsim
import httpx
import pytest
import uvicorn
from fastsim.api import SceneCommandKind, SceneCommandResult, SceneCommandStatus
from fastsim_kinematics_solver_spi import (
    CollisionMode,
    IKSolution,
    IKSolveResponse,
    JointState,
    Pose,
    SolveStatus,
)
from fastsim_plugin_server import (
    DeformableFrame,
    LaunchMaterial,
    LaunchRoot,
    RgbFrame,
    ServerSettings,
    create_http_app,
)
from fastsim_plugin_server import __version__ as server_version
from mcp import ClientSession, StdioServerParameters, types
from mcp.client.stdio import stdio_client
from packaging.specifiers import SpecifierSet
from packaging.version import Version
from PIL import Image


class ReferenceControlOperation:
    def __init__(self, *, held: bool) -> None:
        self.operation_id = "reference-control-operation"
        self.done = asyncio.Event()
        if not held:
            self.done.set()

    async def status(self) -> str:
        return "complete" if self.done.is_set() else "running"

    async def result(self, timeout: float | None = None) -> dict[str, str]:
        if timeout is None:
            await self.done.wait()
        else:
            await asyncio.wait_for(self.done.wait(), timeout)
        return {"status": "complete"}

    async def cancel(self, timeout: float | None = None) -> bool:
        del timeout
        self.done.set()
        return True

    async def release(self) -> bool:
        self.done.set()
        return True


class ReferenceControl:
    def __init__(self) -> None:
        self.hold_next_joint = True
        self.submissions: list[str] = []

    async def targets(self) -> list[dict[str, object]]:
        return [
            {
                "actor": "robots.droid",
                "entity_id": "robots.droid",
                "group": "arm",
                "resource_group": "arm",
                "axes": ["joint1"],
                "unit": "rad",
                "command_space_ids": ["joint.position@1"],
                "controller_ids": ["joint.passthrough@1"],
            }
        ]

    async def state(self, timeout: float | None = None) -> dict[str, object]:
        del timeout
        return {"run_id": "reference-run", "generation": 1, "active_chunks": []}

    async def submit_joints(self, **_: object) -> ReferenceControlOperation:
        held = self.hold_next_joint
        self.hold_next_joint = False
        self.submissions.append("joint_path")
        return ReferenceControlOperation(held=held)

    async def submit_tracks(self, tracks: object, **_: object) -> ReferenceControlOperation:
        assert isinstance(tracks, tuple)
        self.submissions.append("tracks")
        return ReferenceControlOperation(held=False)


class ReferenceVisualization:
    def __init__(self) -> None:
        self.primitives: tuple[object, ...] = ()
        self.metrics: list[dict[str, object]] = []
        self.events: list[dict[str, object]] = []

    async def publish(self, primitives: object, **_: object) -> dict[str, object]:
        self.primitives = tuple(primitives)  # type: ignore[arg-type]
        return {
            "run_id": "reference-run",
            "generation": 1,
            "sim_tick": 42,
            "sim_time_s": 0.7,
            "accepted_count": len(self.primitives),
            "dropped_count": 0,
            "active_count": len(self.primitives),
        }

    async def clear(self, **_: object) -> dict[str, object]:
        count = len(self.primitives)
        self.primitives = ()
        return {"run_id": "reference-run", "generation": 1, "cleared_count": count}

    async def metric(self, series_id: str, values: object, **kwargs: object) -> dict[str, object]:
        record = {"series_id": series_id, "values": values, **kwargs}
        self.metrics.append(record)
        return record

    async def event(self, event_id: str, message: str, **kwargs: object) -> dict[str, object]:
        record = {"event_id": event_id, "message": message, **kwargs}
        self.events.append(record)
        return record

    async def snapshot(self) -> dict[str, object]:
        return {
            "run_id": "reference-run",
            "generation": 1,
            "sim_tick": 42,
            "sim_time_s": 0.7,
            "sequence": 1,
            "active_primitives": self.primitives,
            "metric_samples": self.metrics,
            "events": self.events,
        }


class ReferenceScene:
    def __init__(self) -> None:
        self.command_sequence = 0

    async def catalog(self, query: object | None = None) -> dict[str, object]:
        del query
        return {
            "run_id": "reference-run",
            "generation": 1,
            "entities": [
                {
                    "entity_id": "objects.block",
                    "authored_name": "block",
                    "kind": "object",
                    "enabled": True,
                    "link_ids": [],
                    "frame_ids": ["objects.block"],
                    "geometry_ids": ["objects.block/collision"],
                    "control_resource_groups": [],
                },
                {
                    "entity_id": "robots.droid",
                    "authored_name": "droid",
                    "kind": "robot",
                    "enabled": True,
                    "link_ids": ["robots.droid/base"],
                    "frame_ids": ["robots.droid/base", "robots.droid/tool"],
                    "geometry_ids": ["robots.droid/base/collision"],
                    "control_resource_groups": ["arm"],
                },
            ],
            "links": [
                {
                    "link_id": "robots.droid/base",
                    "entity_id": "robots.droid",
                    "authored_name": "base",
                    "frame_id": "robots.droid/base",
                    "parent_link_id": None,
                    "geometry_ids": ["robots.droid/base/collision"],
                }
            ],
            "articulations": [
                {
                    "entity_id": "robots.droid",
                    "joints": [
                        {
                            "joint_id": "robots.droid/joint1",
                            "authored_name": "joint1",
                            "joint_type": "revolute",
                            "position_unit": "rad",
                        }
                    ],
                }
            ],
        }

    async def state(self, query: object | None = None) -> dict[str, object]:
        del query
        pose = {"frame_id": "world", "xyz_m": [0.0, 0.0, 0.5], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}
        twist = {"frame_id": "world", "linear_m_s": [0.0, 0.0, 0.0], "angular_rad_s": [0.0, 0.0, 0.0]}
        return {
            "run_id": "reference-run",
            "generation": 1,
            "sim_tick": 42,
            "sim_time_s": 0.7,
            "sequence": 42,
            "captured_monotonic_ns": 700_000_000,
            "entity_states": [
                {"entity_id": "objects.block", "pose": pose, "twist": twist},
                {"entity_id": "robots.droid", "pose": pose, "twist": twist},
            ],
            "link_states": [],
            "articulation_states": [
                {
                    "entity_id": "robots.droid",
                    "joint_ids": ["robots.droid/joint1"],
                    "positions": [0.25],
                    "velocities": [0.0],
                    "efforts": [0.0],
                }
            ],
            "attachments": [],
        }

    async def set_pose(self, entity_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command(SceneCommandKind.SET_POSE, entity_id, None, None, kwargs)

    async def attach(self, entity_id: str, **kwargs: object) -> SceneCommandResult:
        command_id = kwargs.get("command_id")
        effective_command_id = command_id if isinstance(command_id, str) else "stdio-attach"
        attachment_id = kwargs.get("attachment_id")
        effective_attachment_id = (
            attachment_id if isinstance(attachment_id, str) else f"attachment-{effective_command_id}"
        )
        return self._command(
            SceneCommandKind.ATTACH,
            entity_id,
            None,
            effective_attachment_id,
            kwargs,
        )

    async def detach(
        self, entity_id: str, attachment_id: str, **kwargs: object
    ) -> SceneCommandResult:
        return self._command(SceneCommandKind.DETACH, entity_id, None, attachment_id, kwargs)

    async def begin_drag(self, entity_id: str, **kwargs: object) -> SceneCommandResult:
        command_id = kwargs.get("command_id")
        effective_command_id = command_id if isinstance(command_id, str) else "stdio-drag-begin"
        drag_id = kwargs.get("drag_id")
        effective_drag_id = drag_id if isinstance(drag_id, str) else f"drag-{effective_command_id}"
        return self._command(SceneCommandKind.DRAG_BEGIN, entity_id, effective_drag_id, None, kwargs)

    async def update_drag(self, entity_id: str, drag_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command(SceneCommandKind.DRAG_UPDATE, entity_id, drag_id, None, kwargs)

    async def end_drag(self, entity_id: str, drag_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command(SceneCommandKind.DRAG_END, entity_id, drag_id, None, kwargs)

    async def cancel_drag(self, entity_id: str, drag_id: str, **kwargs: object) -> SceneCommandResult:
        return self._command(SceneCommandKind.DRAG_CANCEL, entity_id, drag_id, None, kwargs)

    def _command(
        self,
        kind: SceneCommandKind,
        entity_id: str,
        drag_id: str | None,
        attachment_id: str | None,
        kwargs: dict[str, object],
    ) -> SceneCommandResult:
        self.command_sequence += 1
        command_id = kwargs.get("command_id")
        effective_command_id = (
            command_id if isinstance(command_id, str) else f"stdio-scene-{self.command_sequence}"
        )
        generation = kwargs.get("generation")
        return SceneCommandResult(
            command_id=effective_command_id,
            entity_id=entity_id,
            kind=kind,
            status=SceneCommandStatus.APPLIED,
            run_id="reference-run",
            generation=generation if type(generation) is int else 1,
            scene_sequence=self.command_sequence,
            sim_tick=42,
            sim_time_s=0.7,
            drag_id=drag_id,
            attachment_id=attachment_id,
        )


class ReferenceFrames:
    async def transform(self, source: str, target: str, *, generation: int | None = None) -> dict[str, object]:
        return {
            "source_frame": source,
            "target_frame": target,
            "generation": generation,
            "xyz_m": [0.4, 0.0, 0.8],
            "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
        }


class ReferenceGeometry:
    async def capabilities(self) -> dict[str, object]:
        return {"representations": ["triangle_mesh"]}

    async def catalog(self, query: object | None = None) -> dict[str, object]:
        del query
        return {
            "run_id": "reference-run",
            "generation": 1,
            "entries": [
                {
                    "geometry_id": "robots.droid/base/collision",
                    "entity_id": "robots.droid",
                    "motion_class": "dynamic",
                    "collision_layer": "default",
                    "purpose": "collision",
                    "representation": "triangle_mesh",
                    "content_sha256": "b" * 64,
                }
            ],
        }

    async def transforms(self, query: object | None = None) -> dict[str, object]:
        del query
        return {
            "run_id": "reference-run",
            "generation": 1,
            "transforms": [
                {
                    "geometry_id": "robots.droid/base/collision",
                    "world_pose": {
                        "frame_id": "world",
                        "xyz_m": [0.0, 0.0, 0.0],
                        "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                    },
                }
            ],
        }


class ReferenceKinematics:
    async def solve(self, robot: str, base_frame: str, tip_frame: str, **kwargs: object) -> IKSolveResponse:
        assert robot == "robots.droid"
        target = Pose(
            reference_frame_id=str(kwargs.get("reference_frame") or base_frame),
            xyz_m=tuple(kwargs["xyz_m"]),  # type: ignore[arg-type]
            quat_xyzw=tuple(kwargs["quat_xyzw"]),  # type: ignore[arg-type]
        )
        return IKSolveResponse(
            request_id=str(kwargs.get("request_id") or "stdio-ik"),
            run_id="reference-run",
            generation=1,
            robot_entity_id="robots.droid",
            base_frame_id=base_frame,
            tip_frame_id=tip_frame,
            status=SolveStatus.SUCCESS,
            solver_id="kinematics-solver://fastsim/portable",
            solver_version="0.1.0",
            solver_distribution="fastsim-kinematics-solver-portable",
            algorithm="damped-least-squares",
            model_digest="c" * 64,
            solutions=(
                IKSolution(
                    joints=JointState(("joint1",), (0.25,), ("rad",)),
                    achieved_pose=target,
                    position_residual_m=1.0e-6,
                    orientation_residual_rad=2.0e-6,
                ),
            ),
            iterations=4,
            elapsed_s=0.002,
            collision_mode=CollisionMode.NONE,
            collision_check_performed=False,
        )


class ReferenceApplication:
    def __init__(self, material: LaunchMaterial) -> None:
        self.material = material
        self.control = ReferenceControl()
        self.scene = ReferenceScene()
        self.frames = ReferenceFrames()
        self.geometry = ReferenceGeometry()
        self.kinematics = ReferenceKinematics()
        self.visualization = ReferenceVisualization()
        self.authority = "exclusive"
        self.run_id = "reference-run"
        self.plan_digest = "a" * 64
        self.scenario = {
            "source": {"use": "scenario://reference/mcp"},
            "scene": {"objects": {"block": {"enabled": True}}},
            "behavior": {"steps": [{"id": "inspect"}]},
            "evaluation": {"metrics": ["success"]},
            "digest": "d" * 64,
        }
        self.calls: list[str] = []

    async def __aenter__(self) -> ReferenceApplication:
        self.calls.append("open")
        return self

    async def __aexit__(self, exc_type: object, exc: object, tb: object) -> None:
        del exc_type, exc, tb
        self.calls.append("exit")

    async def _lifecycle(self, name: str, timeout: float | None = None) -> None:
        del timeout
        self.calls.append(name)

    async def prepare(self, timeout: float | None = None) -> None:
        await self._lifecycle("prepare", timeout)

    async def start(self, timeout: float | None = None) -> None:
        await self._lifecycle("start", timeout)

    async def pause(self, timeout: float | None = None) -> None:
        await self._lifecycle("pause", timeout)

    async def resume(self, timeout: float | None = None) -> None:
        await self._lifecycle("resume", timeout)

    async def single_step(self, timeout: float | None = None) -> None:
        await self._lifecycle("single_step", timeout)

    async def reset(self, timeout: float | None = None) -> None:
        await self._lifecycle("reset", timeout)

    async def stop(self, timeout: float | None = None) -> None:
        await self._lifecycle("stop", timeout)

    async def close(self, timeout: float | None = None) -> None:
        await self._lifecycle("close", timeout)

    async def state(self) -> dict[str, object]:
        return {"generation": 1, "tick": 42, "values": {"robots.droid.joint_position": [0.25]}}

    async def snapshot(self) -> dict[str, object]:
        return {"run_id": self.run_id, "state": "running", "generation": 1, "tick": 42}

    async def plugin_status(self) -> dict[str, object]:
        return {"run_id": self.run_id, "state": "started", "instances": [{"instance": "record"}]}

    async def plugin_events(self) -> tuple[dict[str, object], ...]:
        return ({"sequence": 1, "instance": "record", "topic": "progress", "payload": {"value": 1}},)

    async def camera_rgb(self, entity_id: str, timeout: float | None = None) -> RgbFrame:
        del timeout
        assert entity_id == "sensors.overview"
        pixels = bytes((255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255))
        return RgbFrame(
            pixels,
            width=2,
            height=2,
            generation=1,
            tick=42,
            run_id=self.run_id,
            entity_id=entity_id,
            sim_time_s=0.7,
        )

    async def particle_fluid(self, entity_id: str, timeout: float | None = None) -> object:
        del entity_id, timeout
        raise RuntimeError("the MCP tool catalog does not request particle-fluid bytes")

    async def deformable(self, entity_id: str, timeout: float | None = None) -> DeformableFrame:
        del timeout
        assert entity_id == "deformables.cloth"
        values = (0.0, 0.0, 1.0, 0.2, 0.4, 1.2, 0.0, 0.0, 0.0, 0.0, 0.1, 0.0)
        return DeformableFrame(
            struct.pack("<12d", *values),
            node_count=2,
            generation=1,
            tick=42,
            sim_time_s=0.7,
            run_id=self.run_id,
            entity_id=entity_id,
        )


def _tool_data(result: types.CallToolResult) -> dict[str, Any]:
    assert result.is_error is False
    assert type(result.structured_content) is dict
    data = result.structured_content.get("data")
    assert type(data) is dict
    return data


async def _call(session: ClientSession, name: str, arguments: dict[str, object]) -> types.CallToolResult:
    result = await session.call_tool(name, arguments)
    assert type(result) is types.CallToolResult
    return result


@pytest.mark.asyncio
async def test_every_tool_over_compatible_server_http_and_real_mcp_stdio(tmp_path: Path) -> None:
    assert Version(fastsim.__version__) in SpecifierSet(">=0.1.0a19,<0.2")
    assert Version(server_version) in SpecifierSet(">=0.8.3,<0.9")
    launch_root = tmp_path / "configs"
    output_root = tmp_path / "outputs"
    launch_root.mkdir()
    output_root.mkdir()
    (launch_root / "run.yaml").write_text(
        "schema: fastsim/2\n"
        "name: mcp-reference\n"
        "backend: pybullet\n"
        "runtime: {physics_hz: 60, control_hz: 60, seed: 1}\n"
        "scenario: {scene: {}}\n",
        encoding="utf-8",
    )
    applications: list[ReferenceApplication] = []

    def factory(material: LaunchMaterial) -> ReferenceApplication:
        application = ReferenceApplication(material)
        applications.append(application)
        return application

    settings = ServerSettings(
        planning_reads_enabled=True,
        launch_roots=(LaunchRoot("examples", launch_root),),
        run_output_root=output_root,
        media_mode="snapshot",
        quiet_access_log=True,
    )
    api = create_http_app(None, settings=settings, application_factory=factory)
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind(("127.0.0.1", 0))
    listener.listen(2048)
    port = listener.getsockname()[1]
    uvicorn_server = uvicorn.Server(
        uvicorn.Config(api, host="127.0.0.1", port=port, log_level="critical", access_log=False, lifespan="on")
    )
    uvicorn_task = asyncio.create_task(uvicorn_server.serve(sockets=[listener]))
    try:
        async with asyncio.timeout(10.0):
            while not uvicorn_server.started:
                await asyncio.sleep(0.01)

        async with httpx.AsyncClient(base_url=f"http://127.0.0.1:{port}") as http:
            assert (await http.get("/api/v1")).json()["api_version"] == "fastsim-http/1"
            assert (await http.get("/api/v1/capabilities")).json()["writes"]["entity_mutation"] is False

        audit_path = tmp_path / "mcp-audit.jsonl"
        stderr_path = tmp_path / "mcp-stderr.log"
        environment = dict(os.environ)
        environment.update(
            {
                "FASTSIM_HTTP_URL": f"http://127.0.0.1:{port}",
                "FASTSIM_MCP_AUDIT_LOG": str(audit_path),
            }
        )
        environment.pop("FASTSIM_HTTP_TOKEN", None)
        parameters = StdioServerParameters(
            command=sys.executable,
            args=["-m", "fastsim_plugin_mcp"],
            env=environment,
        )
        with stderr_path.open("w", encoding="utf-8") as stderr:
            async with stdio_client(parameters, errlog=stderr) as (read_stream, write_stream):
                async with ClientSession(read_stream, write_stream) as session:
                    initialized = await session.initialize()
                    assert initialized.server_info.name == "fastsim"
                    listing = await session.list_tools()
                    names = {tool.name for tool in listing.tools}
                    assert len(names) == 41

                    called: set[str] = set()

                    async def invoke(name: str, arguments: dict[str, object]) -> types.CallToolResult:
                        result = await _call(session, name, arguments)
                        called.add(name)
                        return result

                    assert _tool_data(await invoke("fastsim_health", {"target": "both"}))["live"]["status"] == "live"
                    idle_capabilities = _tool_data(await invoke("fastsim_capabilities", {}))
                    assert idle_capabilities["writes"]["entity_mutation"] is False
                    assert _tool_data(await invoke("fastsim_run_status", {}))["run"]["present"] is False
                    assert "entries" in _tool_data(
                        await invoke("fastsim_server_logs", {"after_sequence": 0, "limit": 50, "wait_s": 0.0})
                    )
                    metrics = _tool_data(await invoke("fastsim_process_metrics", {}))
                    assert metrics["schema"] == "fastsim-process-metrics/1"

                    launch = _tool_data(
                        await invoke(
                            "fastsim_launch_catalog_run",
                            {
                                "root": "examples",
                                "config": "run.yaml",
                                "target_state": "running",
                                "idempotency_key": "stdio-launch-1",
                                "wait_timeout_s": 5.0,
                                "reason": "launch the deterministic MCP acceptance Run",
                                "confirm": True,
                            },
                        )
                    )
                    assert launch["state"] == "succeeded", json.dumps(launch, sort_keys=True)
                    assert applications and applications[0].calls[:3] == ["open", "prepare", "start"]

                    assert _tool_data(await invoke("fastsim_run_snapshot", {}))["snapshot"]["run_id"] == "reference-run"
                    debug_bundle = _tool_data(
                        await invoke(
                            "fastsim_debug_bundle",
                            {
                                "entity_ids": ["objects.block"],
                                "camera_entity_id": "sensors.overview",
                                "include_geometry": True,
                            },
                        )
                    )
                    assert debug_bundle["errors"] == {}
                    assert debug_bundle["sections"]["scene_state"]["state"]["sim_tick"] == 42
                    assert _tool_data(await invoke("fastsim_scenario", {"section": "scene"}))["scene"]["objects"]
                    assert _tool_data(await invoke("fastsim_plugin_status", {}))["status"]["state"] == "started"
                    events = _tool_data(
                        await invoke(
                            "fastsim_plugin_events",
                            {"after_sequence": 0, "limit": 10, "instance": "record", "topic": "progress"},
                        )
                    )
                    assert events["events"][0]["sequence"] == 1
                    artifacts = _tool_data(await invoke("fastsim_run_artifacts", {"generation": 1}))
                    assert artifacts["slot_generation"] == 1

                    entities = _tool_data(
                        await invoke(
                            "fastsim_list_entities",
                            {"entity_ids": [], "link_ids": [], "kinds": [], "limit": 20},
                        )
                    )
                    assert {item["entity_id"] for item in entities["entities"]} == {
                        "objects.block",
                        "robots.droid",
                    }
                    inspected = _tool_data(await invoke("fastsim_inspect_entity", {"entity_id": "objects.block"}))
                    assert inspected["entity_id"] == "objects.block"
                    robot = _tool_data(await invoke("fastsim_robot_state", {"entity_id": "robots.droid"}))
                    assert robot["articulation_state"]["positions"] == [0.25]

                    pose = _tool_data(
                        await invoke(
                            "fastsim_set_entity_pose",
                            {
                                "entity_id": "objects.block",
                                "xyz_m": [0.1, 0.0, 0.5],
                                "command_id": "stdio-pose-1",
                                "reason": "place the acceptance block",
                                "confirm": True,
                            },
                        )
                    )
                    assert pose["status"] == "applied"
                    attached = _tool_data(
                        await invoke(
                            "fastsim_attach_entity",
                            {
                                "child_entity_id": "objects.block",
                                "parent_entity_id": "robots.droid",
                                "parent_link_name": "base",
                                "command_id": "stdio-attach-1",
                                "reason": "attach the acceptance block",
                                "confirm": True,
                            },
                        )
                    )
                    attachment_id = attached["attachment_id"]
                    assert isinstance(attachment_id, str)
                    detached = _tool_data(
                        await invoke(
                            "fastsim_detach_entity",
                            {
                                "child_entity_id": "objects.block",
                                "attachment_id": attachment_id,
                                "command_id": "stdio-detach-1",
                                "reason": "release the acceptance block",
                                "confirm": True,
                            },
                        )
                    )
                    assert detached["kind"] == "detach"
                    begun = _tool_data(
                        await invoke(
                            "fastsim_begin_entity_drag",
                            {
                                "entity_id": "objects.block",
                                "grab_point_world_m": [0.1, 0.0, 0.5],
                                "command_id": "stdio-drag-begin-1",
                                "reason": "begin acceptance drag",
                                "confirm": True,
                            },
                        )
                    )
                    drag_id = begun["drag_id"]
                    assert isinstance(drag_id, str)
                    updated = _tool_data(
                        await invoke(
                            "fastsim_update_entity_drag",
                            {
                                "entity_id": "objects.block",
                                "drag_id": drag_id,
                                "xyz_m": [0.2, 0.0, 0.5],
                                "command_id": "stdio-drag-update-1",
                                "reason": "move acceptance drag",
                                "confirm": True,
                            },
                        )
                    )
                    assert updated["kind"] == "drag_update"
                    ended = _tool_data(
                        await invoke(
                            "fastsim_end_entity_drag",
                            {
                                "entity_id": "objects.block",
                                "drag_id": drag_id,
                                "command_id": "stdio-drag-end-1",
                                "reason": "end acceptance drag",
                                "confirm": True,
                            },
                        )
                    )
                    assert ended["kind"] == "drag_end"
                    second_drag = _tool_data(
                        await invoke(
                            "fastsim_begin_entity_drag",
                            {
                                "entity_id": "objects.block",
                                "grab_point_world_m": [0.2, 0.0, 0.5],
                                "command_id": "stdio-drag-begin-2",
                                "reason": "begin cancellation acceptance drag",
                                "confirm": True,
                            },
                        )
                    )
                    cancel_drag_id = second_drag["drag_id"]
                    assert isinstance(cancel_drag_id, str)
                    cancelled = _tool_data(
                        await invoke(
                            "fastsim_cancel_entity_drag",
                            {
                                "entity_id": "objects.block",
                                "drag_id": cancel_drag_id,
                                "command_id": "stdio-drag-cancel-1",
                                "reason": "exercise acceptance cancellation",
                                "confirm": True,
                            },
                        )
                    )
                    assert cancelled["kind"] == "drag_cancel"

                    screenshot = await invoke(
                        "fastsim_camera_screenshot",
                        {"entity_id": "sensors.overview", "timeout_s": 2.0},
                    )
                    image_blocks = [block for block in screenshot.content if isinstance(block, types.ImageContent)]
                    assert len(image_blocks) == 1
                    png = base64.b64decode(image_blocks[0].data, validate=True)
                    assert png.startswith(b"\x89PNG\r\n\x1a\n")
                    (tmp_path / "mcp-scene-camera.png").write_bytes(png)
                    with Image.open(io.BytesIO(png)) as image:
                        assert image.format == "PNG"
                        assert image.mode == "RGB"
                        assert image.size == (2, 2)
                        assert image.tobytes() == bytes((255, 0, 0, 0, 255, 0, 0, 0, 255, 255, 255, 255))
                    assert _tool_data(screenshot)["byte_size"] == len(png)

                    deformable = _tool_data(
                        await invoke(
                            "fastsim_deformable_state",
                            {"entity_id": "deformables.cloth", "sample_count": 2, "timeout_s": 2.0},
                        )
                    )
                    assert deformable["node_count"] == 2
                    assert deformable["bounds_m"] == {
                        "min": [0.0, 0.0, 1.0],
                        "max": [0.2, 0.4, 1.2],
                    }

                    transform = _tool_data(
                        await invoke(
                            "fastsim_frame_transform",
                            {"source": "robots.droid/tool", "target": "world", "generation": 1},
                        )
                    )
                    assert transform["transform"]["target_frame"] == "world"
                    geometry = _tool_data(
                        await invoke(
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

                    visualized = _tool_data(
                        await invoke(
                            "fastsim_visualize",
                            {
                                "primitives": [
                                    {
                                        "primitive_id": "agent.target",
                                        "kind": "poses",
                                        "layer": "mission",
                                        "group": "grasp",
                                        "pose_values": [[0.4, 0.0, 0.8, 0.0, 0.0, 0.0, 1.0]],
                                    }
                                ],
                                "event_id": "agent.layout.check",
                                "generation": 1,
                                "reason": "show the candidate end-effector target",
                                "confirm": True,
                            },
                        )
                    )
                    assert visualized["result"]["accepted_count"] == 1
                    metric = _tool_data(
                        await invoke(
                            "fastsim_visualization_metric",
                            {
                                "series_id": "planner.clearance",
                                "values": {"minimum": 0.08},
                                "units": {"minimum": "m"},
                                "reason": "chart planner clearance",
                                "confirm": True,
                            },
                        )
                    )
                    assert metric["metric"]["series_id"] == "planner.clearance"
                    event = _tool_data(
                        await invoke(
                            "fastsim_visualization_event",
                            {
                                "event_id": "mission.pick.ready",
                                "message": "Pick plan is ready",
                                "category": "mission.pick",
                                "severity": "info",
                                "reason": "mark the accepted plan",
                                "confirm": True,
                            },
                        )
                    )
                    assert event["event"]["event_id"] == "mission.pick.ready"
                    visual_snapshot = _tool_data(
                        await invoke(
                            "fastsim_visualization_snapshot",
                            {"layer": "mission", "group": "grasp"},
                        )
                    )
                    assert visual_snapshot["active_primitives"][0]["primitive_id"] == "agent.target"
                    cleared_visuals = _tool_data(
                        await invoke(
                            "fastsim_clear_visualization",
                            {
                                "layer": "mission",
                                "generation": 1,
                                "reason": "remove the accepted candidate overlays",
                                "confirm": True,
                            },
                        )
                    )
                    assert cleared_visuals["result"]["cleared_count"] == 1

                    ik = _tool_data(
                        await invoke(
                            "fastsim_solve_ik",
                            {
                                "robot": "robots.droid",
                                "base_frame": "base_link",
                                "tip_frame": "gripper_center",
                                "xyz_m": [0.4, 0.0, 0.8],
                                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                                "request_id": "stdio-ik-1",
                            },
                        )
                    )
                    assert ik["status"] == "success"
                    assert ik["solutions"][0]["joints"]["positions"] == [0.25]

                    assert _tool_data(await invoke("fastsim_control_targets", {}))["targets"][0]["group"] == "arm"
                    control_status = _tool_data(await invoke("fastsim_control_status", {"timeout_s": 2.0}))
                    assert control_status["state"]["generation"] == 1
                    lifecycle = _tool_data(
                        await invoke(
                            "fastsim_run_lifecycle",
                            {
                                "action": "pause",
                                "expected_generation": 1,
                                "idempotency_key": "stdio-pause-1",
                                "wait_timeout_s": 5.0,
                                "reason": "pause after the inspected frame",
                                "confirm": True,
                            },
                        )
                    )
                    assert lifecycle["state"] == "succeeded"

                    joint = _tool_data(
                        await invoke(
                            "fastsim_submit_joint_path",
                            {
                                "actor": "robots.droid",
                                "group": "arm",
                                "path": [[0.0], [0.25]],
                                "dt": 0.1,
                                "expected_generation": 1,
                                "idempotency_key": "stdio-joint-1",
                                "reason": "submit the reviewed joint path",
                                "confirm": True,
                            },
                        )
                    )
                    joint_id = joint["operation_id"]
                    assert isinstance(joint_id, str)
                    operation = _tool_data(await invoke("fastsim_operation_status", {"operation_id": joint_id}))
                    assert operation["operation_id"] == joint_id
                    operations = _tool_data(await invoke("fastsim_list_operations", {"limit": 100}))
                    assert any(item["operation_id"] == joint_id for item in operations["operations"])
                    cancelled = _tool_data(
                        await invoke(
                            "fastsim_cancel_operation",
                            {
                                "operation_id": joint_id,
                                "reason": "cancel the held acceptance operation",
                                "confirm": True,
                            },
                        )
                    )
                    assert cancelled["state"] in {"cancellation_requested", "cancelled"}

                    tracks = _tool_data(
                        await invoke(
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
                                "expected_generation": 1,
                                "idempotency_key": "stdio-track-1",
                                "wait_timeout_s": 5.0,
                                "reason": "submit the reviewed physical track",
                                "confirm": True,
                            },
                        )
                    )
                    assert tracks["state"] == "succeeded"
                    closed = _tool_data(
                        await invoke(
                            "fastsim_run_lifecycle",
                            {
                                "action": "close",
                                "expected_generation": 1,
                                "idempotency_key": "stdio-close-1",
                                "wait_timeout_s": 5.0,
                                "reason": "close the inspected Run before replacing its slot",
                                "confirm": True,
                            },
                        )
                    )
                    assert closed["state"] == "succeeded"
                    uploaded = _tool_data(
                        await invoke(
                            "fastsim_launch_config",
                            {
                                "filename": "agent-scene.yaml",
                                "content": (
                                    "schema: fastsim/2\n"
                                    "name: agent-scene\n"
                                    "backend: pybullet\n"
                                    "runtime: {physics_hz: 60, control_hz: 60, seed: 2}\n"
                                    "scenario: {scene: {}}\n"
                                ),
                                "target_state": "open",
                                "idempotency_key": "stdio-upload-1",
                                "wait_timeout_s": 5.0,
                                "reason": "open an Agent-authored scene for inspection",
                                "confirm": True,
                            },
                        )
                    )
                    assert uploaded["state"] == "succeeded"
                    assert applications[-1].material.isolated_upload is True
                    assert applications[-1].calls == []
                    assert called == names

        audit_records = [json.loads(line) for line in audit_path.read_text(encoding="utf-8").splitlines()]
        assert {record["tool"] for record in audit_records} == {
            "fastsim_attach_entity",
            "fastsim_begin_entity_drag",
            "fastsim_cancel_entity_drag",
            "fastsim_detach_entity",
            "fastsim_launch_catalog_run",
            "fastsim_launch_config",
            "fastsim_end_entity_drag",
            "fastsim_run_lifecycle",
            "fastsim_set_entity_pose",
            "fastsim_submit_joint_path",
            "fastsim_cancel_operation",
            "fastsim_submit_tracks",
            "fastsim_update_entity_drag",
            "fastsim_visualize",
            "fastsim_clear_visualization",
            "fastsim_visualization_metric",
            "fastsim_visualization_event",
        }
        assert all("idempotency_key" not in record for record in audit_records)
    finally:
        uvicorn_server.should_exit = True
        await asyncio.wait_for(uvicorn_task, timeout=10.0)
