from __future__ import annotations

import hashlib
import json
from io import BytesIO
from pathlib import Path
from types import SimpleNamespace

from fastsim.control import (
    ActuatorResource,
    ChunkExecutionPolicy,
    CommandSpaceId,
    CompletionPolicy,
    ControlChunk,
    ControlFrame,
    ControllerId,
    ControlObservationRef,
    ControlProvenance,
    ControlTrack,
    InterpolationMode,
    ResourceGroupId,
    TerminalPolicy,
    WorldDependencyStamp,
    encode_chunk,
)
from fastsim_recording_format import FSRWriter, encode_render_state_payload

from fastsim_plugin_replay._contract import (
    APPLIED_KIND,
    APPLIED_SCHEMA_ID,
    APPLIED_STREAM_ID,
    ARTIFACT_FORMAT,
    ARTIFACT_ID,
    AUTHORED_KIND,
    AUTHORED_MEDIA_TYPE,
    AUTHORED_PAYLOAD_CODEC,
    AUTHORED_SCHEMA_ID,
    AUTHORED_STREAM_ID,
    FLUID_AUDIT_SCHEMA_ID,
    FLUID_EMISSION_KIND,
    FLUID_EMISSION_MEDIA_TYPE,
    FLUID_EMISSION_PAYLOAD_CODEC,
    FLUID_EMISSION_SCHEMA_ID,
    FLUID_EMISSION_STREAM_ID,
    LIFECYCLE_KIND,
    LIFECYCLE_MEDIA_TYPE,
    LIFECYCLE_PAYLOAD_CODEC,
    LIFECYCLE_SCHEMA_ID,
    LIFECYCLE_STREAM_ID,
    PLUGIN_ID,
    PLUGIN_VERSION,
    RENDER_STATE_AUDIT_SCHEMA_ID,
    RENDER_STATE_KIND,
    RENDER_STATE_MEDIA_TYPE,
    RENDER_STATE_PAYLOAD_CODEC,
    RENDER_STATE_SCHEMA_ID,
    RENDER_STATE_STREAM_ID,
    TERMINAL_SEMANTIC_CUT,
)

CONTRACT_DIGEST = "a" * 64
AXES = ("joint_b", "joint_a")
TARGET_AXES = ("joint_a", "joint_b")


def make_chunk(
    index: int,
    *,
    run_id: str = "source-run",
    session_id: str = "source-session",
    frame_name: str | None = None,
    interpolation: InterpolationMode = InterpolationMode.ZERO_ORDER_HOLD,
    semantics: dict[str, object] | None = None,
    terminal: TerminalPolicy = TerminalPolicy.HOLD,
    completion: CompletionPolicy = CompletionPolicy.ALL_FRAMES_APPLIED,
) -> ControlChunk:
    frame = ControlFrame(
        time_from_start_s=0.0,
        axes=AXES,
        values=(float(index) + 0.2, float(index) + 0.1),
        units=("rad", "rad"),
        frame=frame_name,
    )
    return ControlChunk(
        run_id=run_id,
        chunk_id=f"source-chunk-{index}",
        session_id=session_id,
        generation=3,
        dependency=WorldDependencyStamp(3, "source-scene", "source-collision"),
        observation=ControlObservationRef(
            run_id=run_id,
            generation=3,
            sim_tick=index,
            sim_time_s=float(index),
            sequence=index,
            captured_monotonic_ns=index,
            schema_version="fastsim-observation/1",
        ),
        tracks=(
            ControlTrack(
                track_id="arm-track",
                resource=ActuatorResource("source.robot", ResourceGroupId("arm")),
                controller=ControllerId("joint.position@1"),
                command_space=CommandSpaceId("joint.position@1"),
                frames=(frame,),
                interpolation=interpolation,
                semantics={} if semantics is None else semantics,
            ),
        ),
        execution=ChunkExecutionPolicy(completion=completion, terminal=terminal),
        provenance=ControlProvenance("fixture", "1", f"source-{index}"),
    )


def write_recording(
    path: Path,
    *,
    include_control: bool = True,
    applied_only: bool = False,
    chunks: tuple[ControlChunk, ...] | None = None,
    terminal_sim_time_s: float | None = None,
    dynamic_calibration: bool = False,
    camera_codec: str = "rgb24-srgb",
    authored_generations: tuple[int, ...] | None = None,
    integrity: str = "structural",
    fluid_batches: tuple[dict[str, object], ...] | None = None,
    render_state_frames: tuple[object, ...] | None = None,
    control_results: tuple[dict[str, object], ...] | None = None,
) -> Path:
    media_type, camera_attributes = _camera_contract(camera_codec)
    with path.open("w+b") as port:
        writer = FSRWriter(port, integrity=integrity)
        writer.write_manifest(
            {
                "run_id": "source-run",
                "simulation_contract_digest": CONTRACT_DIGEST,
            }
        )
        writer.define_schema(AUTHORED_SCHEMA_ID, {"schema": AUTHORED_SCHEMA_ID})
        if control_results is not None:
            writer.define_schema("fastsim-control-result/1", {"schema": "fastsim-control-result/1"})
            writer.define_stream(
                "control.results",
                "fastsim-control-result/1",
                required=True,
                media_type="application/json",
                payload_codec="fastsim-portable-json-v1",
                attributes={"kind": "event"},
            )
        writer.define_schema("fastsim-observation/1", {"schema": "fastsim-observation/1"})
        writer.define_schema("fastsim-plugin-event-envelope/1", {"schema": "fastsim-plugin-event-envelope/1"})
        writer.define_schema("sensor.camera.rgb/1", {"schema": "sensor.camera.rgb@1"})
        writer.define_schema("sensor.camera.intrinsics/1", {"schema": "sensor.camera.intrinsics@1"})
        writer.define_schema(
            "sensor.camera.extrinsics-translation/1",
            {"schema": "sensor.camera.extrinsics-translation@1"},
        )
        writer.define_schema(
            "sensor.camera.extrinsics-quaternion-xyzw/1",
            {"schema": "sensor.camera.extrinsics-quaternion-xyzw@1"},
        )
        writer.define_schema(APPLIED_SCHEMA_ID, {"schema": APPLIED_SCHEMA_ID})
        if fluid_batches is not None:
            writer.define_schema(FLUID_EMISSION_SCHEMA_ID, {"schema": FLUID_EMISSION_SCHEMA_ID})
        if render_state_frames is not None:
            writer.define_schema(RENDER_STATE_SCHEMA_ID, {"schema": RENDER_STATE_SCHEMA_ID})
        if terminal_sim_time_s is not None:
            writer.define_schema(LIFECYCLE_SCHEMA_ID, {"schema": LIFECYCLE_SCHEMA_ID})
        if include_control:
            writer.define_stream(
                AUTHORED_STREAM_ID,
                AUTHORED_SCHEMA_ID,
                required=True,
                media_type=AUTHORED_MEDIA_TYPE,
                payload_codec=AUTHORED_PAYLOAD_CODEC,
                attributes={"kind": AUTHORED_KIND},
            )
        writer.define_stream(
            "observations.joints",
            "fastsim-observation/1",
            required=False,
            media_type="application/json",
            payload_codec="fastsim-json-v1",
            attributes={"kind": "observation"},
        )
        writer.define_stream(
            "events.plugins",
            "fastsim-plugin-event-envelope/1",
            required=False,
            media_type="application/json",
            payload_codec="fastsim-json-v1",
            attributes={"kind": "event"},
        )
        writer.define_stream(
            "cameras.overview.rgb",
            "sensor.camera.rgb/1",
            required=False,
            media_type=media_type,
            payload_codec=camera_codec,
            attributes={
                "color_space": "srgb",
                "dtype": "uint8",
                "kind": "media",
                "layout": "HWC",
                "shape": [2, 3, 3],
                "calibration_digest": "c" * 64,
                **camera_attributes,
            },
        )
        writer.define_stream(
            "cameras.overview.intrinsics",
            "sensor.camera.intrinsics/1",
            required=False,
            media_type="application/octet-stream",
            payload_codec="float64-le",
            attributes={
                "calibration_digest": "c" * 64,
                "dtype": "float64",
                "kind": "calibration",
                "shape": [3, 3],
            },
        )
        writer.define_stream(
            "cameras.overview.extrinsics.translation",
            "sensor.camera.extrinsics-translation/1",
            required=False,
            media_type="application/octet-stream",
            payload_codec="float64-le",
            attributes={
                "calibration_digest": "c" * 64,
                "dtype": "float64",
                "kind": "calibration",
                "shape": [3],
                "transform": "T_world_from_camera_optical_cv",
            },
        )
        writer.define_stream(
            "cameras.overview.extrinsics.quaternion_xyzw",
            "sensor.camera.extrinsics-quaternion-xyzw/1",
            required=False,
            media_type="application/octet-stream",
            payload_codec="float64-le",
            attributes={
                "calibration_digest": "c" * 64,
                "dtype": "float64",
                "kind": "calibration",
                "quaternion_order": "xyzw",
                "shape": [4],
                "transform": "T_world_from_camera_optical_cv",
            },
        )
        if applied_only:
            writer.define_stream(
                APPLIED_STREAM_ID,
                APPLIED_SCHEMA_ID,
                required=True,
                media_type="application/vnd.fastsim.applied-control+json",
                payload_codec="fastsim-applied-control-json-v1",
                attributes={"kind": APPLIED_KIND},
            )
        if terminal_sim_time_s is not None:
            writer.define_stream(
                LIFECYCLE_STREAM_ID,
                LIFECYCLE_SCHEMA_ID,
                required=True,
                media_type=LIFECYCLE_MEDIA_TYPE,
                payload_codec=LIFECYCLE_PAYLOAD_CODEC,
                attributes={"kind": LIFECYCLE_KIND},
            )
        if fluid_batches is not None:
            writer.define_stream(
                FLUID_EMISSION_STREAM_ID,
                FLUID_EMISSION_SCHEMA_ID,
                required=True,
                media_type=FLUID_EMISSION_MEDIA_TYPE,
                payload_codec=FLUID_EMISSION_PAYLOAD_CODEC,
                attributes={"kind": FLUID_EMISSION_KIND},
            )
        if render_state_frames is not None:
            writer.define_stream(
                RENDER_STATE_STREAM_ID,
                RENDER_STATE_SCHEMA_ID,
                required=True,
                media_type=RENDER_STATE_MEDIA_TYPE,
                payload_codec=RENDER_STATE_PAYLOAD_CODEC,
                attributes={"kind": RENDER_STATE_KIND},
            )

        sequence = 1
        sources: dict[str, int] = {}

        def record(
            stream: str,
            tick: int,
            sim_time: float,
            payload: bytes,
            *,
            attributes: dict[str, object] | None = None,
            generation: int = 1,
        ) -> None:
            nonlocal sequence
            sources[stream] = sources.get(stream, 0) + 1
            writer.write_record(
                stream,
                record_sequence=sequence,
                source_sequence=sources[stream],
                generation=generation,
                tick=tick,
                sim_time_s=sim_time,
                attributes=attributes,
                payload=payload,
            )
            sequence += 1

        authored = chunks if chunks is not None else (make_chunk(1), make_chunk(2))
        generations = authored_generations or (1,) * len(authored)
        if len(generations) != len(authored):
            raise ValueError("authored_generations must match authored chunks")
        if include_control:
            record(AUTHORED_STREAM_ID, 1, 0.1, encode_chunk(authored[0]), generation=generations[0])
        if render_state_frames is not None:
            for index, payload in enumerate(render_state_frames, 1):
                record(
                    RENDER_STATE_STREAM_ID,
                    index,
                    index / 30.0,
                    encode_render_state_payload(payload),
                    attributes={
                        "audit_schema_version": RENDER_STATE_AUDIT_SCHEMA_ID,
                        "estimated_size_bytes": 4096,
                    },
                    generation=generations[0],
                )
        if fluid_batches is not None:
            for index, batch in enumerate(fluid_batches, 1):
                record(
                    FLUID_EMISSION_STREAM_ID,
                    index + 1,
                    (index + 1) / 10.0,
                    json.dumps(batch, sort_keys=True, separators=(",", ":")).encode("utf-8"),
                    attributes={
                        "audit_schema_version": FLUID_AUDIT_SCHEMA_ID,
                        "estimated_size_bytes": 4096,
                    },
                    generation=generations[0],
                )
        record("observations.joints", 1, 0.1, b'{"positions":[0.1,0.2]}')
        record("events.plugins", 1, 0.1, b'{"topic":"ready"}')
        record("cameras.overview.rgb", 1, 0.1, _camera_payload(camera_codec, bytes(range(18))))
        import struct

        record(
            "cameras.overview.intrinsics",
            1,
            0.1,
            struct.pack("<9d", *range(9)),
            attributes={
                "calibration_declaration": True,
                "calibration_digest": "c" * 64,
                "calibration": {
                    "calibration_digest": "c" * 64,
                    "distortion_model": "none",
                    "distortion_parameters": [],
                    "far_plane_m": 20.0,
                    "height_px": 2,
                    "horizontal_fov_degrees": 58.0,
                    "near_plane_m": 0.05,
                    "optical_frame_convention": "opencv",
                    "pixel_convention": "center",
                    "projection_model": "pinhole",
                    "width_px": 3,
                },
            },
        )
        record("cameras.overview.extrinsics.translation", 1, 0.1, struct.pack("<3d", 0.1, 0.2, 0.3))
        record(
            "cameras.overview.extrinsics.quaternion_xyzw",
            1,
            0.1,
            struct.pack("<4d", 0.0, 0.0, 0.0, 1.0),
        )
        if include_control:
            for offset, chunk in enumerate(authored[1:], 1):
                record(
                    AUTHORED_STREAM_ID,
                    10 * offset,
                    float(offset) if generations[offset] == generations[0] else 0.0,
                    encode_chunk(chunk),
                    generation=generations[offset],
                )
        if applied_only:
            record(APPLIED_STREAM_ID, 2, 0.2, b'{"schema_version":"fastsim-applied-control-frame/1"}')
        if control_results is not None:
            for result in control_results:
                tick = result.get("finished_tick") or 0
                record("control.results", tick, tick / 30.0, json.dumps(result).encode())
        if terminal_sim_time_s is not None:
            terminal_payload = {
                "committed": {"sim_time_s": terminal_sim_time_s},
                "event_kind": TERMINAL_SEMANTIC_CUT,
                "schema": LIFECYCLE_SCHEMA_ID,
            }
            record(
                LIFECYCLE_STREAM_ID,
                max(1, round(terminal_sim_time_s * 10)),
                terminal_sim_time_s,
                json.dumps(terminal_payload, sort_keys=True, separators=(",", ":")).encode("utf-8"),
            )
        if dynamic_calibration:
            dynamic_digest = "d" * 64
            dynamic_profile = {
                "calibration_digest": dynamic_digest,
                "distortion_model": "none",
                "distortion_parameters": [],
                "far_plane_m": 20.0,
                "height_px": 2,
                "horizontal_fov_degrees": 60.0,
                "near_plane_m": 0.05,
                "optical_frame_convention": "opencv",
                "pixel_convention": "center",
                "projection_model": "pinhole",
                "width_px": 3,
            }
            record(
                "cameras.overview.intrinsics",
                0,
                0.0,
                struct.pack("<9d", *range(10, 19)),
                attributes={
                    "calibration_declaration": True,
                    "calibration_digest": dynamic_digest,
                    "calibration": dynamic_profile,
                },
                generation=2,
            )
            record(
                "cameras.overview.rgb",
                0,
                0.0,
                _camera_payload(camera_codec, bytes(reversed(range(18)))),
                attributes={"calibration_digest": dynamic_digest},
                generation=2,
            )
        writer.finalize(
            completion={"status": "succeeded"},
            last_record_sequence=sequence - 1,
            command_replayable=True,
        )
    return path


def _camera_contract(codec: str) -> tuple[str, dict[str, object]]:
    if codec == "rgb24-srgb":
        return "image/rgb", {}
    if codec == "jpeg-rgb24-srgb":
        return "image/jpeg", {
            "chroma_subsampling": "4:4:4",
            "encoding": "jpeg",
            "lossy": True,
            "quality": 92,
        }
    if codec == "png-rgb24-srgb":
        return "image/png", {
            "compression_level": 1,
            "encoding": "png",
            "lossy": False,
        }
    raise ValueError(f"unsupported camera fixture codec {codec!r}")


def _camera_payload(codec: str, pixels: bytes) -> bytes:
    if codec == "rgb24-srgb":
        return pixels
    from PIL import Image

    image_format = "JPEG" if codec == "jpeg-rgb24-srgb" else "PNG"
    output = BytesIO()
    image = Image.frombytes("RGB", (3, 2), pixels)
    try:
        if image_format == "JPEG":
            image.save(output, format=image_format, quality=92, optimize=False, progressive=False, subsampling=0)
        else:
            image.save(output, format=image_format, compress_level=1, optimize=False)
    finally:
        image.close()
    return output.getvalue()


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def replay_binding(
    path: Path,
    *,
    mode: str = "sequential",
    max_bytes: int = 1 << 30,
    replay_mode: str = "resimulate",
):
    return SimpleNamespace(
        plugin_id=PLUGIN_ID,
        plugin_version=PLUGIN_VERSION,
        role="control_producer",
        config={
            "mode": replay_mode,
            "source": {"uri": "artifact://recording", "sha256": sha256(path)},
            "timing": {"mode": "as_fast_as_valid", "speed": 1.0},
            "execution": {"mode": mode, "chunk_timeout_s": 2.0, "max_in_flight": 32},
            "render": {"max_frames": 1_000_000, "max_bytes": 1 << 34, "completion_timeout_s": 600.0},
            "input": {"max_bytes": max_bytes},
        },
    )


def target_descriptor(
    *,
    axes_names: tuple[str, ...] = TARGET_AXES,
    unit: str = "rad",
    controller: str = "joint.position@1",
    entity_id: str = "target.robot",
    resource_group: str = "arm",
    frame_requirement: str = "forbidden",
    allowed_frames: tuple[str, ...] | None = None,
    supports_linear: bool = True,
    required_semantics: dict[str, tuple[str, ...]] | None = None,
    terminal_policies: tuple[str, ...] = ("hold", "zero", "controller_default"),
    supports_convergence: bool = True,
):
    axes = tuple(SimpleNamespace(name=name, units=(unit,)) for name in axes_names)
    space = SimpleNamespace(
        command_space_id="joint.position@1",
        controller_ids=(controller,),
        axes=axes,
        frame_requirement=frame_requirement,
        allowed_frames=allowed_frames,
        unit_rule="exact",
        supports_linear=supports_linear,
        required_semantics={} if required_semantics is None else required_semantics,
    )
    return SimpleNamespace(
        binding_role="robot",
        entity_id=entity_id,
        resource_group=resource_group,
        command_spaces=(space,),
        controller_executions=(
            SimpleNamespace(
                controller_id=controller,
                terminal_policies=terminal_policies,
                supports_convergence=supports_convergence,
            ),
        ),
    )


class FakeSubmission:
    def __init__(self, chunk, log: list[str], *, status: str = "succeeded") -> None:
        self.chunk = chunk
        self._log = log
        self._status = status

    async def wait_admitted_async(self, timeout: float):
        assert timeout > 0
        self._log.append(f"admit:{self.chunk.chunk_id}")
        return SimpleNamespace(chunk_id=self.chunk.chunk_id)

    async def wait_result_async(self, timeout: float):
        assert timeout > 0
        self._log.append(f"result:{self.chunk.chunk_id}")
        return SimpleNamespace(status=self._status, reason_code=None)


class FakeSession:
    def __init__(self, log: list[str], *, statuses: tuple[str, ...] = ()) -> None:
        self.session_id = "fresh-session"
        self.run_id = "target-run"
        self.closed = False
        self.log = log
        self.chunks = []
        self.cancelled = []
        self.heartbeats = 0
        self.heartbeat_timeouts: list[float | None] = []
        self._statuses = statuses
        self._observe_count = 0

    async def observe(self, timeout: float | None = None):
        assert timeout is None or timeout > 0
        self._observe_count += 1
        sim_time = 0.2 + self._observe_count * 0.1
        observation = ControlObservationRef(
            run_id=self.run_id,
            generation=9,
            sim_tick=self._observe_count,
            sim_time_s=sim_time,
            sequence=self._observe_count,
            captured_monotonic_ns=self._observe_count,
            schema_version="fastsim-observation/1",
        )
        return SimpleNamespace(
            run_id=self.run_id,
            generation=9,
            dependency=WorldDependencyStamp(9, "fresh-scene", "fresh-collision"),
            observation_ref=observation,
        )

    async def submit(self, chunk, *, planning_submission=None):
        assert planning_submission is None
        self.log.append(f"submit:{chunk.chunk_id}")
        self.chunks.append(chunk)
        index = len(self.chunks) - 1
        status = self._statuses[index] if index < len(self._statuses) else "succeeded"
        return FakeSubmission(chunk, self.log, status=status)

    async def cancel(self, chunk_id: str, timeout: float | None = None):
        self.cancelled.append(chunk_id)
        return None

    async def heartbeat(self, timeout: float | None = None):
        assert timeout is None or timeout > 0
        self.heartbeats += 1
        self.heartbeat_timeouts.append(timeout)
        return None

    async def close(self, timeout: float | None = None):
        self.closed = True
        self.log.append("close")


class FakeControl:
    service_id = "fastsim.control@1"

    def __init__(self, session: FakeSession) -> None:
        self.session = session
        self.open_calls = 0

    async def open_session(self, timeout: float | None = None):
        self.open_calls += 1
        return self.session


class FakeArtifact:
    service_id = "fastsim.artifact.read@1"

    def __init__(self, path: Path, *, size_bytes: int | None = None, digest: str | None = None) -> None:
        self.path = path
        self.size_bytes = path.stat().st_size if size_bytes is None else size_bytes
        self.digest = sha256(path) if digest is None else digest
        self.resolve_calls = 0

    async def resolve(self, artifact_id: str):
        assert artifact_id == ARTIFACT_ID
        self.resolve_calls += 1
        return SimpleNamespace(
            artifact_id=ARTIFACT_ID,
            format=ARTIFACT_FORMAT,
            sha256=self.digest,
            size_bytes=self.size_bytes,
            local_path=str(self.path.resolve()),
        )


class FakeLifecycle:
    service_id = "fastsim.run.lifecycle@1"

    def __init__(self) -> None:
        self.requests = []

    async def request_completion(self, request):
        assert request.schema == "fastsim-run-completion-request/1"
        assert request.reason_code in {"REPLAY_COMPLETED", "REPLAY_FAILED", "REPLAY_CANCELLED"}
        self.requests.append(request)
        return SimpleNamespace(won=True)


class FakeEvents:
    service_id = "fastsim.event.publish@1"

    def __init__(self) -> None:
        self.values = []

    def publish(self, topic: str, payload):
        self.values.append((topic, dict(payload)))


class FakeServices:
    def __init__(self, values: dict[str, object]) -> None:
        self.values = values
        self.requested = []

    def require(self, name: str):
        self.requested.append(name)
        return self.values[name]

    def __iter__(self):
        return iter(self.values)


def runtime_context(
    path: Path,
    binding,
    control: FakeControl,
    *,
    artifact: FakeArtifact | None = None,
    descriptor: object | None = None,
    descriptors: tuple[object, ...] | None = None,
    target_contract_digest: object = CONTRACT_DIGEST,
    fluid_replay: object | None = None,
    render_state_apply: object | None = None,
):
    lifecycle = FakeLifecycle()
    events = FakeEvents()
    services = FakeServices(
        {
            "artifact.read": artifact or FakeArtifact(path),
            "control": control,
            "control.targets": SimpleNamespace(
                service_id="fastsim.control.targets@1",
                descriptors=(descriptor or target_descriptor(),) if descriptors is None else descriptors,
            ),
            "run.lifecycle": lifecycle,
            "run.manifest": SimpleNamespace(
                service_id="fastsim.run.manifest@1",
                get=lambda: SimpleNamespace(simulation_contract_digest=target_contract_digest),
            ),
            "event.publish": events,
        }
    )
    if fluid_replay is not None:
        services.values["fluid.replay"] = fluid_replay
    if render_state_apply is not None:
        services.values["render.state.apply"] = render_state_apply
    return SimpleNamespace(binding=binding, services=services), lifecycle, events
