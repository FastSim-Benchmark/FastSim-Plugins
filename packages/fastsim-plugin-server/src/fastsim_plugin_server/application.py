"""FastAPI transport for the public FastSimApplication contract."""

from __future__ import annotations

import asyncio
import inspect
import json
import logging
import math
import os
import re
from collections.abc import AsyncIterator, Awaitable, Callable, Mapping, Sequence
from contextlib import asynccontextmanager, suppress
from dataclasses import replace
from enum import Enum
from typing import Annotated, Any, Literal, NoReturn, Protocol, TypeVar, cast

from fastapi import Body, Depends, FastAPI, Header, Path, Query, Request, WebSocket
from fastapi.exceptions import RequestValidationError
from fastapi.openapi.utils import get_openapi
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastsim.api import (
    ApplicationControlError,
    FrameKind,
    FrameQuery,
    FrameQueryError,
    GeometryMotionClass,
    GeometryPurpose,
    GeometryQuery,
    GeometryRepresentation,
    KinematicsSolveError,
    SceneCommandError,
    SceneGeometryError,
    SceneQuery,
    SceneQueryError,
    ScopedControlAuditSubscription,
    SimulationQueryError,
    VisualizationError,
    VisualizationLifetime,
    boxes,
    labels,
    lines,
    points,
    poses,
    trajectory,
)
from fastsim.api.output import RunOutputPolicy
from fastsim.control import (
    ActuatorResource,
    CommandSpaceId,
    ControlAuditOverflowError,
    ControlAuditOverloadPolicy,
    ControlFrame,
    ControllerId,
    ControlTrack,
    InterpolationMode,
    ResourceGroupId,
)
from fastsim.runtime import EntityId
from starlette.exceptions import HTTPException as StarletteHttpException

from .artifacts import ArtifactStore, ArtifactStoreError, OpenArtifact
from .codecs import (
    MAX_PNG_BYTES,
    MAX_PORTABLE_JSON_BYTES,
    MAX_PORTABLE_STRING_BYTES,
    NOT_HANDLED,
    PublicCodecError,
    PublicPayloadTooLargeError,
    chunk_result_summary,
    encode_catalog_page,
    encode_known_public,
    encode_plugin_instance_status,
    geometry_resource_metadata,
    normalize_deformable,
    normalize_particle_fluid,
    normalize_rgb_frame,
    rgb24_to_jpeg,
    rgb24_to_png,
)
from .contract import (
    DeformableFrame,
    FastSimApplicationProtocol,
    JsonValue,
    LaunchMaterial,
    ParticleFluidFrame,
    RgbFrame,
    RunApplicationFactory,
    ServerSettings,
    normalize_browser_origin,
)
from .control_applied import (
    CONTROL_APPLIED_BATCH_SCHEMA,
    CONTROL_APPLIED_CAPACITY,
    CONTROL_APPLIED_MAX_ITEM_BYTES,
    PreparedControlAppliedItem,
    drain_control_applied_batch,
)
from .gateway import HttpGateway
from .host_metrics import HostMetricsSampler
from .installation import InstallationSampler
from .launch import LaunchSourceError, LaunchSourceStore, source_sha256
from .logs import ServerLogBuffer
from .media import select_media_transport
from .media_broker import CameraBrokerPool
from .metrics import PROCESS_METRICS_SCHEMA, ProcessMetricsSampler
from .models import (
    ApiErrorResponse,
    AttachEntityRequest,
    BeginEntityDragRequest,
    DetachEntityRequest,
    EmptyRequest,
    FinishEntityDragRequest,
    JointPathRequest,
    KinematicsIkRequest,
    PhysicalTracksRequest,
    RunInspectRequest,
    RunLaunchRequest,
    SetEntityPoseRequest,
    StepRequest,
    UpdateEntityDragRequest,
    VisualizationEventRequest,
    VisualizationMetricRequest,
    VisualizationPrimitiveRequest,
    VisualizationPublishRequest,
    validate_idempotency_key,
)
from .operations import (
    IdempotencyConflictError,
    OperationContext,
    OperationDrainTimeoutError,
    OperationNotCancellableError,
    OperationNotFoundError,
    OperationRegistry,
    OperationState,
    RegistryClosedError,
    RegistryFullError,
    request_fingerprint,
)
from .performance import (
    PERFORMANCE_SCHEMA,
    PerformanceCollector,
    current_collector,
    sampled_at,
    simulation_document,
    unavailable_simulation,
)
from .performance_observation import PerformanceObservation, PerformanceObservationUnsupported
from .realtime import CHANNEL_STREAMS, RealtimeHub, Sample
from .realtime_protocol import REALTIME_SCHEMA, TICKET_SCHEMA, ProtocolError
from .tickets import TicketPrincipal

API_VERSION = "fastsim-http/1"
_ENTITY_PATTERN = r"^[A-Za-z0-9][A-Za-z0-9_.:/-]{0,255}$"
_CAMERA_ENTITY_PATTERN = r"^sensors\.[A-Za-z][A-Za-z0-9_-]{0,127}$"
_FLUID_ENTITY_PATTERN = r"^fluids\.[A-Za-z][A-Za-z0-9_-]{0,127}$"
_DEFORMABLE_ENTITY_PATTERN = r"^deformables\.[A-Za-z][A-Za-z0-9_-]{0,127}$"
_SCENE_ENTITY_PATTERN = (
    r"^(?:environment|(?:robots|articulations|objects|deformables|fluids|sensors|lights)\."
    r"[A-Za-z][A-Za-z0-9_-]{0,127})$"
)
_SCENE_COMMAND_ID_PATTERN = r"^[A-Za-z0-9][A-Za-z0-9_.:/-]{0,127}$"
_QUERY_ITEM_LIMIT = 256
_PLUGIN_EVENT_HISTORY_LIMIT = 10_000
_GEOMETRY_RANGE_LIMIT_BYTES = 64 * 1024 * 1024
_LOGGER = logging.getLogger("fastsim.server")
_EmptyBody = Annotated[EmptyRequest | None, Body()]
_RealtimeTicketBody = Annotated[dict[str, Any], Body()]
_StepBody = Annotated[StepRequest | None, Body()]
_IdempotencyHeader = Annotated[str | None, Header(alias="Idempotency-Key")]
_RequiredIdempotencyHeader = Annotated[str, Header(alias="Idempotency-Key")]
_SlotGenerationHeader = Annotated[
    int | None,
    Header(alias="X-FastSim-Slot-Generation", ge=1, le=2**63 - 1),
]
_QueryTimeout = Annotated[float | None, Query(gt=0.0, le=3600.0)]
_RangeHeader = Annotated[str | None, Header(alias="Range", max_length=128)]
_FilterValues = Annotated[list[str] | None, Query()]
_OperationStateFilter = Annotated[
    Literal["queued", "running", "cancellation_requested", "succeeded", "failed", "cancelled"] | None,
    Query(),
]
_COMMON_ERROR_RESPONSES: dict[int | str, dict[str, Any]] = {
    status: {"model": ApiErrorResponse, "description": description}
    for status, description in {
        400: "Malformed HTTP request",
        408: "Request body deadline exceeded",
        401: "Bearer authentication required",
        403: "Access denied",
        404: "Resource not found",
        409: "State or idempotency conflict",
        413: "Request or response exceeds a hard bound",
        416: "Requested byte range is unavailable",
        422: "Request does not match fastsim-http/1",
        429: "HTTP concurrency capacity exhausted",
        500: "Internal or integrity failure",
        501: "Capability unavailable",
        503: "Application or server unavailable",
        504: "Bounded operation or application open timed out",
    }.items()
}
_BINARY_SCHEMA: dict[str, Any] = {"schema": {"type": "string", "format": "binary"}}
_FRAME_HEADERS: dict[str, dict[str, Any]] = {
    "X-FastSim-Run-Id": {"description": "Immutable Run identity", "schema": {"type": "string"}},
    "X-FastSim-Entity-Id": {"description": "Requested entity identity", "schema": {"type": "string"}},
    "X-FastSim-Generation": {"description": "Run generation", "schema": {"type": "integer"}},
    "X-FastSim-Tick": {"description": "Committed simulation tick", "schema": {"type": "integer"}},
    "X-FastSim-Sim-Time-S": {
        "description": "Committed simulation time in seconds",
        "schema": {"type": "number"},
    },
}
_RGB_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "Packed row-major sRGB RGB24 frame",
        "content": {"application/vnd.fastsim.rgb24": _BINARY_SCHEMA},
        "headers": _FRAME_HEADERS,
    }
}
_PNG_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "Lossless non-interlaced RGB PNG frame",
        "content": {"image/png": _BINARY_SCHEMA},
        "headers": _FRAME_HEADERS,
    }
}
_JPEG_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "Low-latency baseline JPEG frame for live monitoring",
        "content": {"image/jpeg": _BINARY_SCHEMA},
        "headers": _FRAME_HEADERS,
    }
}
_PARTICLE_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "Little-endian float64 positions followed by velocities",
        "content": {"application/vnd.fastsim.particle-fluid-f64": _BINARY_SCHEMA},
        "headers": _FRAME_HEADERS,
    }
}
_DEFORMABLE_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "Little-endian float64 node positions followed by velocities",
        "content": {"application/vnd.fastsim.deformable-f64": _BINARY_SCHEMA},
        "headers": _FRAME_HEADERS,
    }
}
_GEOMETRY_RESOURCE_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "Complete immutable geometry resource",
        "content": {"application/octet-stream": _BINARY_SCHEMA},
        "headers": {
            "Accept-Ranges": {"schema": {"type": "string"}},
            "X-FastSim-Geometry-Id": {"schema": {"type": "string"}},
            "X-FastSim-Content-SHA256": {"schema": {"type": "string"}},
            "X-FastSim-Total-Bytes": {"schema": {"type": "integer"}},
        },
    },
    206: {
        "description": "Bounded immutable geometry resource byte range",
        "content": {"application/octet-stream": _BINARY_SCHEMA},
        "headers": {
            "Accept-Ranges": {"schema": {"type": "string"}},
            "Content-Range": {"schema": {"type": "string"}},
            "X-FastSim-Geometry-Id": {"schema": {"type": "string"}},
            "X-FastSim-Content-SHA256": {"schema": {"type": "string"}},
            "X-FastSim-Total-Bytes": {"schema": {"type": "integer"}},
        },
    },
    416: {
        "model": ApiErrorResponse,
        "description": "Requested immutable byte range is unavailable",
        "headers": {
            "Content-Range": {"schema": {"type": "string"}},
        },
    },
}
_ARTIFACT_RESPONSES: dict[int | str, dict[str, Any]] = {
    200: {
        "description": "Complete committed Run artifact",
        "content": {"application/octet-stream": _BINARY_SCHEMA},
        "headers": {
            "Accept-Ranges": {"schema": {"type": "string"}},
            "Content-Disposition": {"schema": {"type": "string"}},
            "X-FastSim-Slot-Generation": {"schema": {"type": "integer"}},
            "X-FastSim-Artifact-Name": {"schema": {"type": "string"}},
            "X-FastSim-Total-Bytes": {"schema": {"type": "integer"}},
        },
    },
    206: {
        "description": "Bounded committed Run artifact byte range",
        "content": {"application/octet-stream": _BINARY_SCHEMA},
        "headers": {
            "Accept-Ranges": {"schema": {"type": "string"}},
            "Content-Range": {"schema": {"type": "string"}},
            "Content-Disposition": {"schema": {"type": "string"}},
            "X-FastSim-Slot-Generation": {"schema": {"type": "integer"}},
            "X-FastSim-Artifact-Name": {"schema": {"type": "string"}},
            "X-FastSim-Total-Bytes": {"schema": {"type": "integer"}},
        },
    },
}


class ApiError(RuntimeError):
    def __init__(
        self,
        status_code: int,
        code: str,
        message: str,
        *,
        choices: Sequence[str] | None = None,
        details: Mapping[str, JsonValue] | None = None,
        headers: Mapping[str, str] | None = None,
    ) -> None:
        super().__init__(message)
        self.status_code = status_code
        self.code = code
        self.message = message
        self.choices = tuple(choices) if choices else ()
        self.details = dict(details) if details else {}
        self.headers = dict(headers) if headers else {}
        self.operation_error_result: dict[str, object] | None = None


class _LaunchOperationError(RuntimeError):
    """Bounded launch failure retained by the public operation registry."""

    def __init__(
        self,
        code: str,
        *,
        message: str | None = None,
        details: dict[str, object] | None = None,
        diagnostics: list[dict[str, object]] | None = None,
    ) -> None:
        self.operation_error_code = code
        result: dict[str, object] = {}
        if message is not None:
            result["message"] = message
        if details is not None:
            result["details"] = details
        if diagnostics:
            result["diagnostics"] = diagnostics
        if result:
            self.operation_error_result = result
        super().__init__(code)


class _ServerController:
    _DATA_PLANE_STATES = frozenset({"prepared", "running", "paused"})
    _LIFECYCLE_ACTIONS: dict[str, tuple[str, ...]] = {
        "idle": (),
        "open": ("prepare", "close"),
        "prepared": ("start", "reset", "close"),
        "running": ("pause", "reset", "stop", "close"),
        "paused": ("resume", "step", "reset", "stop", "close"),
        "stopped": ("close",),
        "failed": ("close",),
        "closed": (),
    }

    def __init__(
        self,
        application: FastSimApplicationProtocol | None,
        settings: ServerSettings,
        application_factory: RunApplicationFactory | None,
        initial_output_policy: RunOutputPolicy | None,
        model_service_defaults: dict[str, str | dict[str, str]] | None = None,
    ) -> None:
        if application is None and not settings.manage_application:
            raise ValueError("an externally managed Server requires an initial application")
        if not settings.manage_application and application_factory is not None:
            raise ValueError("an externally managed Server cannot own a replaceable Run factory")
        from fastsim.config.model_services import normalize_model_services

        self._model_service_defaults = normalize_model_services(model_service_defaults)
        self._application = application
        self._terminal_snapshot: tuple[int, int, object] | None = None
        self._application_factory = application_factory
        self._active_output_policy = initial_output_policy
        self.settings = settings
        self._launch_sources = LaunchSourceStore(settings)
        self.artifacts = ArtifactStore(settings, initial_generation=1 if application is not None else None)
        self.operations = OperationRegistry(
            capacity=settings.max_operations,
            terminal_ttl_s=settings.operation_ttl_s,
            cancel_timeout_s=settings.shutdown_timeout_s,
        )
        self.logs = ServerLogBuffer(capacity=settings.max_log_entries)
        self.process_metrics = ProcessMetricsSampler()
        self.performance = PerformanceCollector()
        self.performance_observation = PerformanceObservation(self.performance, timeout_s=settings.query_timeout_s)
        self.live = False
        self.ready = False
        self.lifecycle_state = "open" if application is not None else "idle"
        self._slot_generation = 1 if application is not None else 0
        self._active_launch_material: LaunchMaterial | None = None
        self._last_result_upload: object | None = None
        self._upload_registry = None
        import os
        registry_path = os.environ.get("FASTSIM_RESULT_UPLOAD_REGISTRY")
        if registry_path:
            from .result_uploads import UploadRegistry
            from pathlib import Path as FilePath
            self._upload_registry = UploadRegistry(FilePath(registry_path), int(os.environ.get("FASTSIM_RESULT_UPLOAD_LIMIT", "0")))
            self._upload_registry.start_recovery()
        # An initial positional Run preserves the established cold-close path:
        # it is entered and stopped before close.  A dynamically attached
        # target_state=open Run is deliberately lazy and must be detachable
        # without ever opening the simulator.
        self._dynamic_lazy_attached = False
        self._quarantined = False
        self._entered = False
        self._application_open_lock = asyncio.Lock()
        self._lifecycle_lock = asyncio.Lock()
        self._mutation_lock = asyncio.Lock()
        self._shutdown_lock = asyncio.Lock()
        self._draining = False
        self._application_closed = False
        self._open_failed = False
        self._lifecycle_transition: str | None = None
        self._binary_lock = asyncio.Lock()
        self._binary_in_flight = 0
        self._pending_compile_tasks: set[asyncio.Task[Any]] = set()
        self._abandoned_cleanup_tasks: set[asyncio.Task[None]] = set()
        self._read_condition = asyncio.Condition()
        self._active_application_reads = 0
        self._read_barriers = 0
        self._plugin_log_cursor = 0
        self._plugin_log_run_id: str | None = None
        self._plugin_host_log_state: str | None = None
        self._plugin_failure_log_keys: set[tuple[str, str, str]] = set()
        self._control_applied_lock = asyncio.Lock()
        self._control_applied_subscription: ScopedControlAuditSubscription | None = None
        self._control_applied_generation = 0
        self._control_applied_pending: PreparedControlAppliedItem | None = None
        self.media = select_media_transport(settings.media_mode)
        self.camera_brokers = CameraBrokerPool(
            application_getter=lambda: self.application,
            one_shot_reader=self._realtime_camera_read,
            normalizer=_rgb_frame,
            performance=self.performance,
        )
        self.realtime = RealtimeHub(
            settings=settings,
            media=self.media,
            sample_source=self._realtime_sample,
            generation_source=self._realtime_generation,
            broker_pool=self.camera_brokers,
            channel_activate=self._realtime_channel_activate,
            channel_deactivate=self._realtime_channel_deactivate,
            performance=self.performance,
        )

    async def performance_document(self, *, observe: bool = False) -> dict[str, object]:
        generation = self._slot_generation
        observation_serial: int | None = None
        simulation = unavailable_simulation("run_not_configured", enabled=False)
        if self._application is not None:
            try:
                async with self.data_plane_read():
                    application = self.application
                    if observe:
                        observation_serial = await self.performance_observation.renew(
                            application,
                            encoder_enabled=self.media.active_transport == "webrtc",
                        )
                    elif not all(
                        callable(getattr(application, name, None))
                        for name in (
                            "observe_performance",
                            "stop_performance_observation",
                            "performance",
                        )
                    ):
                        raise PerformanceObservationUnsupported("performance_observation_unsupported")
                    method = getattr(application, "performance", None)
                    assert callable(method)
                    raw = await _call_with_query_timeout(self, method, None)
                    simulation = simulation_document(raw, run_id=_safe_run_id(application))
            except PerformanceObservationUnsupported as error:
                simulation = unavailable_simulation(str(error))
            except ApiError as error:
                simulation = unavailable_simulation(error.code)
            except SimulationQueryError as error:
                simulation = unavailable_simulation(error.code.value)
            except TimeoutError:
                simulation = unavailable_simulation("performance_timeout")
            except Exception:
                simulation = unavailable_simulation("performance_unavailable")
        if generation != self._slot_generation:
            simulation = unavailable_simulation("stale_slot_generation")
        if observe and simulation.get("available") is not True:
            await self.performance_observation.release(expected_serial=observation_serial)
        if observe:
            self.performance.fence(
                (
                    self._slot_generation,
                    simulation.get("run_id"),
                    simulation.get("generation"),
                    simulation.get("epoch"),
                )
            )
        return {
            "schema": PERFORMANCE_SCHEMA,
            "sampled_at": sampled_at(),
            "server_epoch": self.realtime.server_epoch,
            "slot_generation": self._slot_generation,
            "simulation": simulation,
            "server": self.performance.snapshot(),
        }

    @property
    def planning_reads_mode(self) -> bool | None:
        """Return the declared planning-read mode for the active Run."""

        material = self._active_launch_material
        if material is not None and material.planning_reads_enabled is not None:
            return material.planning_reads_enabled
        return self.settings.planning_reads_enabled

    @property
    def planning_reads_enabled(self) -> bool:
        """Treat the legacy unknown mode as available while honoring exact Run modes."""

        return self.planning_reads_mode is not False

    async def open(self) -> None:
        # Listening and health checks do not create an application loop or open
        # a simulator.  The first Run/read/control operation enters the public
        # facade under one lock.
        self.live = True
        if self.media.fallback_reason is not None:
            warning = f"FastSim Server is using snapshot compatibility media; {self.media.fallback_reason['message']}"
            _LOGGER.warning(warning)
            await self.emit_log(
                level="warning",
                source="server.media",
                event="media.compatibility_mode",
                message=warning,
            )
        await self.emit_log(
            level="info",
            source="server",
            event="server.ready",
            message="FastSim Server is ready to accept a Run.",
        )
        if not self.settings.manage_application:
            # With external ownership, the caller is responsible for entering
            # the application before serving this ASGI app.
            self.ready = True

    @property
    def application(self) -> FastSimApplicationProtocol:
        application = self._application
        if application is None:
            raise ApiError(409, "run_not_configured", "no FastSim Run is configured in this Server")
        return application

    @property
    def current_application(self) -> FastSimApplicationProtocol | None:
        return self._application

    @property
    def run_present(self) -> bool:
        return self._application is not None

    @property
    def application_opened(self) -> bool:
        return self._application is not None and (not self.settings.manage_application or self._entered)

    @property
    def data_plane_lifecycle_stable(self) -> bool:
        return self.lifecycle_state in self._DATA_PLANE_STATES or (
            not self.settings.manage_application and self.lifecycle_state == "open"
        )

    @property
    def accepting_work(self) -> bool:
        return (
            self.live
            and not self._draining
            and not self._open_failed
            and not self._quarantined
            and self._lifecycle_transition is None
            and (
                self._application is None
                and self._application_factory is not None
                or self._application is not None
                and not self._application_closed
            )
        )

    def _realtime_generation(self) -> tuple[int, str | None]:
        return self._slot_generation, _safe_run_id(self._application)

    async def _realtime_camera_read(self, entity_id: str, timeout: float | None) -> RgbFrame:
        async with self.data_plane_read():
            await _ensure_query_open(self)
            provider = getattr(self.application, "camera_rgb", None)
            if not callable(provider):
                raise ApiError(501, "capability_unavailable", "camera RGB is unavailable in this Run")
            frame = _rgb_frame(await _call_entity_query(self, provider, entity_id, timeout))
            _require_frame_entity(frame.entity_id, entity_id, "camera")
            return frame

    async def _realtime_channel_activate(self, channel: str, generation: int) -> None:
        if channel == "control_applied":
            await self._ensure_control_applied_subscription(generation)

    async def _realtime_channel_deactivate(self, channel: str, generation: int) -> None:
        if channel == "control_applied":
            await self._close_control_applied_subscription(generation)

    async def _ensure_control_applied_subscription(
        self,
        generation: int,
    ) -> ScopedControlAuditSubscription | None:
        async with self._control_applied_lock:
            existing = self._control_applied_subscription
            if existing is not None and self._control_applied_generation == generation and not existing.closed:
                return existing
            if existing is not None:
                self._control_applied_subscription = None
                self._control_applied_generation = 0
                self._control_applied_pending = None
                await asyncio.to_thread(existing.close)
            if generation <= 0 or generation != self._slot_generation:
                raise ProtocolError("stale_slot_generation", "Read the current Run and resubscribe.")
            try:
                async with self.data_plane_read():
                    await _ensure_query_open(self)
                    provider = getattr(getattr(self.application, "control", None), "subscribe_applied_frames", None)
                    if not callable(provider):
                        raise ApiError(
                            501,
                            "capability_unavailable",
                            "applied control frames are unavailable in this Run",
                        )
                    subscription = await provider(
                        capacity=CONTROL_APPLIED_CAPACITY,
                        max_item_bytes=CONTROL_APPLIED_MAX_ITEM_BYTES,
                        overload=ControlAuditOverloadPolicy.DROP_OLDEST,
                    )
            except ApiError as error:
                if error.code in {
                    "application_not_ready",
                    "application_reads_quiescing",
                    "data_plane_unavailable",
                    "lifecycle_transition_in_progress",
                    "run_not_configured",
                }:
                    return None
                raise ProtocolError(error.code, error.message) from None
            except ProtocolError:
                raise
            except Exception:
                raise ProtocolError(
                    "data_plane_unavailable",
                    "the applied-control stream is temporarily unavailable",
                ) from None
            if not callable(getattr(subscription, "get", None)) or not callable(getattr(subscription, "close", None)):
                close = getattr(subscription, "close", None)
                if callable(close):
                    await asyncio.to_thread(close)
                raise ProtocolError(
                    "capability_unavailable",
                    "the applied-control subscription is not portable",
                )
            if generation != self._slot_generation:
                await asyncio.to_thread(subscription.close)
                raise ProtocolError("stale_slot_generation", "Read the current Run and resubscribe.")
            portable_subscription = cast(ScopedControlAuditSubscription, subscription)
            self._control_applied_subscription = portable_subscription
            self._control_applied_generation = generation
            return portable_subscription

    async def _close_control_applied_subscription(self, generation: int | None = None) -> None:
        async with self._control_applied_lock:
            if generation is not None and self._control_applied_generation not in {0, generation}:
                return
            subscription = self._control_applied_subscription
            self._control_applied_subscription = None
            self._control_applied_generation = 0
            self._control_applied_pending = None
            if subscription is not None:
                await asyncio.to_thread(subscription.close)

    async def _realtime_control_applied_sample(self) -> tuple[Sample, ...]:
        generation = self._slot_generation
        subscription = await self._ensure_control_applied_subscription(generation)
        if subscription is None:
            return ()
        try:
            drained = await asyncio.to_thread(
                drain_control_applied_batch,
                subscription,
                self._control_applied_pending,
            )
        except ControlAuditOverflowError:
            raise ProtocolError(
                "control_applied_overflow",
                "the applied-control loss ledger overflowed",
            ) from None
        except ValueError:
            raise ProtocolError(
                "portable_codec_unavailable",
                "an applied-control item exceeds the realtime codec limit",
            ) from None
        async with self._control_applied_lock:
            if self._control_applied_subscription is not subscription:
                return ()
            self._control_applied_pending = drained.pending
            if drained.closed:
                self._control_applied_subscription = None
                self._control_applied_generation = 0
        batch = drained.batch
        if batch is None:
            return ()
        run_id = _safe_run_id(self._application)
        batch_items = batch["items"]
        assert isinstance(batch_items, list) and batch_items
        last = batch_items[-1]
        assert isinstance(last, dict)
        is_gap = last.get("kind") == "gap"
        tick = last.get("last_tick" if is_gap else "sim_tick")
        sim_time_s = None if is_gap else last.get("sim_time_s")
        return (
            Sample(
                value=batch,
                generation=generation,
                run_id=run_id,
                tick=tick if type(tick) is int and tick >= 0 else None,
                sim_time_s=(
                    sim_time_s
                    if isinstance(sim_time_s, float) and not isinstance(sim_time_s, bool) and sim_time_s >= 0.0
                    else None
                ),
            ),
        )

    async def _realtime_sample(self, stream: str, options: Mapping[str, object]) -> Sample | tuple[Sample, ...]:
        generation = self._slot_generation
        if stream == "run":
            value = {"launch": self.launch_status(), "run": await _realtime_run_document(self)}
            return Sample(value=value, generation=0)
        if stream == "operation":
            value = await self.operations.list_operations(offset=0, limit=200)
            return Sample(value=value, generation=0)
        if stream == "log":
            await self.refresh_plugin_logs()
            value = await self.logs.page(after_sequence=0, limit=500, wait_s=0.0)
            return Sample(value=value, generation=0)
        if stream == "metrics":
            return Sample(value=await self.process_metrics.sample(), generation=0)
        if stream == "control_applied":
            return await self._realtime_control_applied_sample()
        if stream == "scene/scenario":
            scenario = await _scenario(self)
            value = {"scene": _portable_json(_scenario_value(scenario, "scene")), "digest": _scenario_digest(scenario)}
            return Sample(value=value, generation=generation, run_id=_safe_run_id(self._application))
        async with self.data_plane_read():
            if stream == "state":
                await _ensure_query_open(self)
                value = {"state": _portable_json(await _invoke_query(self, self.application.state))}
            elif stream == "control_state":
                await _ensure_query_open(self)
                value = {"state": _portable_json(await _read_control_state(self, None))}
            elif stream == "scene/catalog":
                entity_ids = options.get("entity_ids")
                query = _scene_query(
                    entity_id=list(entity_ids) if isinstance(entity_ids, list) else None,
                    link_id=None,
                    kind=None,
                    enabled=None,
                )
                raw = await _optional_read(self, "scene", "catalog", query)
                response = _catalog_response(raw, "entities", offset=0, limit=100)
                value = json.loads(bytes(response.body))
            elif stream == "scene/state":
                entity_ids = options.get("entity_ids")
                query = _scene_query(
                    entity_id=list(entity_ids) if isinstance(entity_ids, list) else None,
                    link_id=None,
                    kind=None,
                    enabled=None,
                )
                raw = await _optional_read(self, "scene", "state", query)
                value = {"state": _portable_json(raw)}
            elif stream == "plugin/status":
                value = {"status": _portable_json(await _optional_application_call(self, "plugin_status"))}
            elif stream == "plugin/event":
                raw = await _optional_application_call(self, "plugin_events")
                if not isinstance(raw, (list, tuple)):
                    raise ApiError(501, "portable_codec_unavailable", "plugin events are not a bounded sequence")
                value = {"events": [_portable_json(item) for item in raw[-200:]]}
            else:
                raise ApiError(501, "capability_unavailable", f"realtime stream '{stream}' is unavailable")
        metadata = _realtime_metadata(value, generation, _safe_run_id(self._application))
        return Sample(value=value, **metadata)

    def launch_status(self) -> dict[str, object]:
        if self._quarantined:
            slot_state = "quarantined"
        elif self._lifecycle_transition == "launch":
            slot_state = "launching"
        elif self._lifecycle_transition == "close":
            slot_state = "closing"
        elif self._application is not None:
            slot_state = "active"
        else:
            slot_state = "idle"
        roots = self._launch_sources.root_aliases
        enabled = self._application_factory is not None
        upload = self._last_result_upload
        upload_status = None
        if upload is not None:
            upload_status = self._upload_registry.get(upload.run_id) if self._upload_registry is not None else {key: value for key, value in upload.status().items() if key != "journal"}
        return {
            "schema": "fastsim-launch-status/1",
            "inspection": {"enabled": enabled},
            "slot_state": slot_state,
            **({"upload_backlog": self._upload_registry.backlog()} if self._upload_registry is not None else {}),
            "generation": self._slot_generation,
            **({"result_upload": upload_status} if upload_status is not None else {}),
            "sources": {
                "server_path": {"enabled": enabled and bool(roots), "roots": list(roots)},
                "upload": {
                    "enabled": enabled and self._launch_sources.max_upload_bytes > 0,
                    "formats": [".yaml", ".yml", ".json", ".toml"],
                    "max_bytes": self._launch_sources.max_upload_bytes,
                },
            },
        }

    async def try_enter_binary(self) -> bool:
        async with self._binary_lock:
            if self._binary_in_flight >= self.settings.max_binary_requests:
                return False
            self._binary_in_flight += 1
            return True

    async def leave_binary(self) -> None:
        async with self._binary_lock:
            self._binary_in_flight -= 1

    async def emit_log(
        self,
        *,
        level: str,
        source: str,
        event: str,
        message: str,
        run_id: str | None = None,
        generation: int | None = None,
    ) -> None:
        """Publish an operator event without letting observability affect simulation."""

        with suppress(Exception):
            await self.logs.publish(
                level=level,
                source=source,
                event=event,
                message=message,
                run_id=run_id,
                generation=self._slot_generation if generation is None and self._slot_generation > 0 else generation,
            )

    async def _emit_run_identity(self, application: FastSimApplicationProtocol, generation: int) -> None:
        provider = getattr(application, "run_info", None)
        if not callable(provider):
            return
        try:
            value = await _call_with_query_timeout(self, provider, min(self.settings.query_timeout_s, 5.0))
        except Exception:
            return
        name = _diagnostic_value(value, "name")
        backend = _diagnostic_value(value, "backend")
        digest = _diagnostic_value(value, "plan_digest")
        run_id = _diagnostic_value(value, "run_id")
        if not all(type(item) is str and item for item in (name, backend, digest)):
            return
        await self.emit_log(
            level="info",
            source="fastsim.application",
            event="run.identity",
            message=f"Run '{name}' uses backend '{backend}' with plan digest {digest}.",
            run_id=run_id if type(run_id) is str else None,
            generation=generation,
        )

    async def refresh_plugin_logs(self) -> None:
        """Project new public plugin events/status into the operator log ring."""

        application = self._application
        if (
            application is None
            or not self.data_plane_lifecycle_stable
            or not self.ready
            or self._draining
            or self._application_closed
        ):
            return
        events_method = getattr(application, "plugin_events", None)
        status_method = getattr(application, "plugin_status", None)
        try:
            async with self.data_plane_read():
                events = (
                    await _call_with_query_timeout(self, events_method, min(self.settings.query_timeout_s, 2.0))
                    if callable(events_method)
                    else ()
                )
                status = (
                    await _call_with_query_timeout(self, status_method, min(self.settings.query_timeout_s, 2.0))
                    if callable(status_method)
                    else None
                )
        except Exception:
            return
        if isinstance(events, (list, tuple)) and len(events) <= _PLUGIN_EVENT_HISTORY_LIMIT:
            await self._publish_plugin_events(events)
        await self._publish_plugin_status(status)

    async def refresh_application_terminal_state(self) -> object | None:
        """Reconcile an asynchronously terminated Application on explicit demand.

        The simulation hot path never polls Application state.  Run-document
        readers call this method, which obtains one public immutable snapshot
        under the ordinary data-plane read lease and then coordinates only a
        newly observed terminal state into the Server slot.
        """

        application = self._application
        generation = self._slot_generation
        if (
            application is None
            or not self.data_plane_lifecycle_stable
            or self._lifecycle_transition is not None
            or not self.application_opened
            or not self.ready
            or self._draining
            or self._application_closed
            or self._open_failed
        ):
            return None
        try:
            async with self.data_plane_read():
                snapshot = await _application_snapshot(self)
        except Exception:
            # Run metadata must remain available even when an optional status
            # refresh races a transition or its provider is unavailable.
            return None
        await self.reconcile_application_snapshot(
            snapshot,
            application=application,
            generation=generation,
        )
        return snapshot

    async def reconcile_application_snapshot(
        self,
        snapshot: object,
        *,
        application: FastSimApplicationProtocol,
        generation: int,
    ) -> None:
        """Coordinate one already-read public snapshot into slot metadata."""

        terminal_state = _application_snapshot_state(snapshot)
        if terminal_state not in {"failed", "stopped"}:
            return
        transitioned = False
        async with self._mutation_lock:
            if (
                self._application is application
                and self._slot_generation == generation
                and self.data_plane_lifecycle_stable
                and self._lifecycle_transition is None
                and not self._application_closed
            ):
                self._terminal_snapshot = (id(application), generation, snapshot)
                self.lifecycle_state = terminal_state
                self.ready = False
                self._draining = True
                transitioned = True
        if not transitioned:
            return

        await self.realtime.end_run_scoped(reason="run_" + terminal_state)
        if terminal_state == "stopped":
            await self.emit_log(
                level="info",
                source="fastsim.application",
                event="application.stopped",
                message="FastSim application stopped.",
                run_id=_safe_run_id(application),
                generation=generation,
            )
            return
        operation, error_type = _application_failure_identity(snapshot)
        source = (
            "fastsim.runtime" if operation is not None and operation.startswith("runtime.") else "fastsim.application"
        )
        event = "runtime.failed" if source == "fastsim.runtime" else "application.failed"
        if operation is not None and error_type is not None:
            message = f"FastSim application failed during '{operation}' ({error_type})."
        elif operation is not None:
            message = f"FastSim application failed during '{operation}'."
        else:
            message = "FastSim application entered the failed state."
        await self.emit_log(
            level="error",
            source=source,
            event=event,
            message=message,
            run_id=_safe_run_id(application),
            generation=generation,
        )

    async def _publish_plugin_events(self, events: Sequence[object]) -> None:
        for value in events:
            sequence = _diagnostic_value(value, "sequence")
            run_id = _diagnostic_value(value, "run_id")
            if type(sequence) is not int or sequence <= 0 or type(run_id) is not str or not run_id:
                continue
            if self._plugin_log_run_id != run_id:
                self._plugin_log_run_id = run_id
                self._plugin_log_cursor = 0
            if sequence <= self._plugin_log_cursor:
                continue
            self._plugin_log_cursor = sequence
            instance = _diagnostic_value(value, "instance")
            topic = _diagnostic_value(value, "topic")
            if type(instance) is not str or not instance or type(topic) is not str or not topic:
                continue
            payload = _diagnostic_value(value, "payload")
            payload_message = payload.get("message") if isinstance(payload, Mapping) else None
            payload_level = payload.get("level") if isinstance(payload, Mapping) else None
            level = (
                payload_level
                if type(payload_level) is str and payload_level in {"debug", "info", "warning", "error"}
                else "info"
            )
            if level == "info" and any(marker in topic.lower() for marker in ("fail", "error")):
                level = "error"
            message = (
                payload_message
                if type(payload_message) is str and payload_message
                else f"Plugin '{instance}' published event '{topic}'."
            )
            source = f"plugin.{instance}" if _safe_log_name(instance) else "plugin"
            event = f"plugin.{topic}" if _safe_log_name(topic) else "plugin.event"
            await self.emit_log(
                level=level,
                source=source,
                event=event,
                message=message,
                run_id=run_id,
            )

    async def _publish_plugin_status(self, status: object) -> None:
        state = _diagnostic_value(status, "state")
        state_text = state.value if isinstance(state, Enum) else state
        status_run_id = _diagnostic_value(status, "run_id")
        public_run_id = status_run_id if type(status_run_id) is str else None
        if type(state_text) is str and state_text and state_text != self._plugin_host_log_state:
            self._plugin_host_log_state = state_text
            await self.emit_log(
                level="error" if state_text == "failed" else "warning" if state_text == "degraded" else "info",
                source="plugin_host",
                event="plugin_host.state",
                message=f"Plugin host state changed to '{state_text}'.",
                run_id=public_run_id,
            )
        failures = _diagnostic_value(status, "failures")
        if not isinstance(failures, (list, tuple)):
            return
        for failure in failures[:128]:
            instance = _diagnostic_value(failure, "instance")
            phase = _diagnostic_value(failure, "phase")
            phase_text = phase.value if isinstance(phase, Enum) else phase
            error_type = _diagnostic_value(failure, "error_type")
            message = _diagnostic_value(failure, "message")
            key = (
                instance if type(instance) is str else "plugin_host",
                phase_text if type(phase_text) is str else "unknown",
                error_type if type(error_type) is str else "Exception",
            )
            if key in self._plugin_failure_log_keys:
                continue
            self._plugin_failure_log_keys.add(key)
            await self.emit_log(
                level="error" if _diagnostic_value(failure, "fatal") is True else "warning",
                source=f"plugin.{instance}" if type(instance) is str and _safe_log_name(instance) else "plugin_host",
                event="plugin.failure",
                message=message if type(message) is str and message else f"Plugin failure during {key[1]}.",
                run_id=public_run_id,
            )

    @asynccontextmanager
    async def application_read(self) -> AsyncIterator[None]:
        """Lease application state while terminal lifecycle work is excluded."""

        async with self._read_condition:
            if self._read_barriers:
                raise ApiError(
                    503,
                    "application_reads_quiescing",
                    "application reads are quiescing for a lifecycle transition",
                )
            self._active_application_reads += 1
        try:
            yield
        finally:
            async with self._read_condition:
                self._active_application_reads -= 1
                if self._active_application_reads == 0:
                    self._read_condition.notify_all()

    def require_data_plane_readable(self) -> None:
        """Reject provider reads unless the Run is stable and simulation-ready."""

        if self._application is None:
            raise ApiError(409, "run_not_configured", "no FastSim Run is configured in this Server")
        if (
            not self.data_plane_lifecycle_stable
            or self._lifecycle_transition is not None
            or not self.application_opened
            or not self.ready
            or self._draining
            or self._application_closed
            or self._open_failed
        ):
            raise ApiError(
                503,
                "data_plane_unavailable",
                "data-plane reads require a stable prepared, running, or paused Run",
            )

    @asynccontextmanager
    async def data_plane_read(self) -> AsyncIterator[None]:
        """Atomically admit one read without ever opening the application."""

        # Cold and terminal Runs must fail immediately. In particular, do not
        # wait for a prepare request that may currently own ``_mutation_lock``
        # while entering the simulator's ApplicationEventLoop.
        self.require_data_plane_readable()
        async with self._mutation_lock:
            self.require_data_plane_readable()
            async with self._read_condition:
                if self._read_barriers:
                    raise ApiError(
                        503,
                        "data_plane_unavailable",
                        "data-plane reads require a stable prepared, running, or paused Run",
                    )
                self._active_application_reads += 1
        try:
            yield
        finally:
            async with self._read_condition:
                self._active_application_reads -= 1
                if self._active_application_reads == 0:
                    self._read_condition.notify_all()

    async def begin_read_barrier(self) -> None:
        async with self._read_condition:
            self._read_barriers += 1

    async def end_read_barrier(self) -> None:
        async with self._read_condition:
            if self._read_barriers <= 0:
                raise RuntimeError("application read barrier underflow")
            self._read_barriers -= 1
            if self._read_barriers == 0:
                self._read_condition.notify_all()

    async def wait_for_application_reads(self) -> None:
        async with asyncio.timeout(self.settings.shutdown_timeout_s):
            async with self._read_condition:
                await self._read_condition.wait_for(lambda: self._active_application_reads == 0)

    async def ensure_application_open(self, *, allow_draining: bool = False) -> None:
        if not self.live or self._draining and not allow_draining:
            raise ApiError(503, "application_not_ready", "the FastSim application is not ready")
        application = self.application
        if not self.settings.manage_application:
            return
        if self._entered:
            if not self.ready and not allow_draining:
                raise ApiError(503, "application_not_ready", "the FastSim application is not ready")
            return
        try:
            async with asyncio.timeout(self.settings.application_open_timeout_s):
                async with self._application_open_lock:
                    if self._entered:
                        if not self.ready and not allow_draining:
                            raise ApiError(503, "application_not_ready", "the FastSim application is not ready")
                        return
                    entered = await application.__aenter__()
                    if entered is not None:
                        self._application = entered
                    self._entered = True
                    self._dynamic_lazy_attached = False
                    self.ready = True
                    self._open_failed = False
        except TimeoutError:
            self.ready = False
            self._open_failed = True
            raise ApiError(
                504,
                "application_open_timeout",
                "the FastSim application did not open before the configured deadline",
            ) from None
        except ApiError:
            raise
        except Exception as error:
            self.ready = False
            self._open_failed = True
            message, details = _sanitized_launch_failure(
                error,
                phase="open",
                material=self._active_launch_material,
            )
            public_error = ApiError(
                503,
                "application_not_ready",
                "the FastSim application could not be opened",
            )
            public_error.operation_error_result = {"message": message, "details": details}
            raise public_error from None

    async def close(self) -> None:
        async with self._shutdown_lock:
            if not self.live:
                return
            await self.realtime.close()
            await self.performance_observation.close()
            await self.process_metrics.close()
            await self.begin_read_barrier()
            async with self._mutation_lock:
                self.ready = False
                self._draining = True
            primary: BaseException | None = None
            try:
                await self.operations.shutdown(timeout_s=self.settings.shutdown_timeout_s)
                await self._wait_for_abandoned_compiles()
                await self.wait_for_application_reads()
                if (
                    self.settings.manage_application
                    and self._application is not None
                    and (self._entered or self._dynamic_lazy_attached)
                    and not self._application_closed
                ):
                    async with self._lifecycle_lock:
                        primary = await self._close_application()
            except OperationDrainTimeoutError:
                self.lifecycle_state = "failed"
                raise
            except TimeoutError as exc:
                self.lifecycle_state = "failed"
                raise OperationDrainTimeoutError("application reads did not drain during shutdown") from exc
            finally:
                self.live = False
                if self._pending_compile_tasks:
                    self._quarantined = True
                else:
                    await asyncio.to_thread(self._launch_sources.close)
                await asyncio.to_thread(self.artifacts.close)
                output_policy = self._active_output_policy
                self._active_output_policy = None
                if output_policy is not None:
                    await asyncio.to_thread(output_policy.close)
                await self.logs.close()
            if primary is not None:
                raise primary

    async def _close_application(self) -> BaseException | None:
        """Stop and close the one public application without closing HTTP history."""

        await self.performance_observation.release()
        if self._application_closed:
            self.lifecycle_state = "closed"
            return None
        application = self.application
        primary: BaseException | None = None
        if not self._dynamic_lazy_attached:
            try:
                await _call_cleanup(application.stop, self.settings.shutdown_timeout_s)
            except BaseException as error:
                primary = error
        close = getattr(application, "close", None)
        try:
            if callable(close):
                await _call_cleanup(close, self.settings.shutdown_timeout_s)
            else:
                await application.__aexit__(None, None, None)
        except BaseException as error:
            if primary is None:
                primary = error
            else:
                with suppress(Exception):
                    primary.add_note(f"additional application cleanup failure: {type(error).__name__}")
        # FastSimApplication.close is terminal even when cleanup reports a
        # failure. Never attempt to reopen or double-own the same Run.
        self._application_closed = True
        material = self._active_launch_material
        if material is not None and material.model_credentials is not None:
            material.model_credentials.close()
        if material is not None and material.result_upload is not None:
            material.result_upload.finish()
        output_policy = self._active_output_policy
        self._active_output_policy = None
        if output_policy is not None:
            with suppress(Exception):
                output_policy.close()
        self.ready = False
        self.lifecycle_state = "closed"
        if primary is None and self._application_factory is not None:
            material = self._active_launch_material
            try:
                await asyncio.to_thread(self._launch_sources.release, material)
            except BaseException as error:
                primary = error
            else:
                self._active_launch_material = None
                self._application = None
                self._entered = False
                self._dynamic_lazy_attached = False
                self._application_closed = False
                self._open_failed = False
                self._draining = False
                self.lifecycle_state = "idle"
        if primary is not None:
            self._draining = True
            self._quarantined = True
        return primary

    def require_ready(self) -> None:
        if self._application is None:
            raise ApiError(409, "run_not_configured", "no FastSim Run is configured in this Server")
        if not self.ready:
            raise ApiError(503, "application_not_ready", "the FastSim application is not ready")

    def require_slot_generation(self, expected_generation: int | None) -> None:
        """Reject stale replaceable-slot writes before they touch an application."""

        if self._application_factory is None:
            return
        if expected_generation is None:
            raise ApiError(
                409,
                "slot_generation_required",
                "replaceable Run mutations require X-FastSim-Slot-Generation",
            )
        if expected_generation != self._slot_generation:
            raise ApiError(
                409,
                "stale_slot_generation",
                "the request targets a stale Run-slot generation",
            )

    async def submit_launch(
        self,
        *,
        payload: RunLaunchRequest,
        idempotency_key: str,
    ) -> tuple[dict[str, object], bool]:
        from fastsim.config.model_services import normalize_model_services

        defaults = self._model_service_defaults
        requested = normalize_model_services(payload.model_services)
        if defaults and requested and ("*" in defaults or "*" in requested) and set(defaults) != set(requested):
            raise ApiError(422, "model_bindings_ambiguous", "use named model bindings when overriding server defaults")
        model_services = {**defaults, **requested}
        body = payload.model_dump(mode="json", by_alias=True, exclude_none=True)
        body["model_services"] = model_services
        if set(payload.model_credentials) - set(model_services):
            raise ApiError(422, "model_credentials_unbound", "model credentials require a matching model service binding")
        body["model_credentials_fingerprint"] = request_fingerprint(
            "launch.model.credentials",
            {name: value.get_secret_value() for name, value in payload.model_credentials.items()},
        )
        for identifier, item in payload.input_artifacts.items():
            body["input_artifacts"][identifier]["transfer_fingerprint"] = request_fingerprint(
                "launch.input.transfer", {"url": item.url, "headers": item.headers}
            )
        fingerprint = request_fingerprint("lifecycle.launch", body)
        async with self._mutation_lock:
            replay = await self.operations.replay_idempotent(
                idempotency_key=idempotency_key,
                fingerprint=fingerprint,
            )
            if replay is not None:
                return replay, True
            if self._application_factory is None:
                raise ApiError(501, "dynamic_launch_unavailable", "dynamic Run launch is unavailable")
            if self._quarantined:
                raise ApiError(503, "run_slot_quarantined", "the Run slot requires process-owner recovery")
            if self._lifecycle_transition is not None:
                raise ApiError(
                    409,
                    "lifecycle_transition_in_progress",
                    f"lifecycle transition '{self._lifecycle_transition}' is still running",
                )
            if self._application is not None:
                raise ApiError(409, "run_slot_occupied", "terminally close the current Run before launching another")
            if self._upload_registry is not None and not self._upload_registry.backlog()["available"]:
                raise ApiError(409, "result_upload_backlog", "Result upload capacity is full; wait for pending uploads")
            await self.performance_observation.release()
            slot_generation = self._slot_generation + 1
            output_root = None
            if self.artifacts.enabled:
                try:
                    output_root = await asyncio.to_thread(self.artifacts.begin_generation, slot_generation)
                except ArtifactStoreError as error:
                    _raise_artifact_error(error)
                except OSError:
                    raise ApiError(
                        503,
                        "artifact_generation_failed",
                        "the next Run artifact generation could not be created",
                    ) from None
            self._slot_generation = slot_generation
            await self.realtime.generation_changed(slot_generation)
            self._lifecycle_transition = "launch"
            self.lifecycle_state = "launching"
            self.ready = False
            self._draining = False
            self._open_failed = False
            await self.begin_read_barrier()

            async def run(_: OperationContext) -> dict[str, object]:
                material: LaunchMaterial | None = None
                ownership_abandoned = False
                phase = "source"
                try:
                    self._plugin_log_cursor = 0
                    self._plugin_log_run_id = None
                    self._plugin_host_log_state = None
                    self._plugin_failure_log_keys.clear()
                    await self.emit_log(
                        level="info",
                        source="launch",
                        event="launch.source.started",
                        message=f"Reading {payload.source.kind} Run configuration.",
                        generation=slot_generation,
                    )
                    source_task = asyncio.create_task(
                        asyncio.to_thread(self._launch_sources.prepare, payload.source),
                        name=f"fastsim-http:launch-source:{slot_generation}",
                    )
                    self._pending_compile_tasks.add(source_task)
                    try:
                        prepared = await asyncio.shield(source_task)
                    except asyncio.CancelledError:
                        ownership_abandoned = True
                        self._quarantined = True
                        self._draining = True
                        self.lifecycle_state = "failed"
                        cleanup = asyncio.create_task(
                            self._dispose_abandoned_source(source_task),
                            name=f"fastsim-http:abandoned-source:{slot_generation}",
                        )
                        self._abandoned_cleanup_tasks.add(cleanup)
                        cleanup.add_done_callback(self._abandoned_cleanup_tasks.discard)
                        raise
                    finally:
                        if source_task.done() and not ownership_abandoned:
                            self._pending_compile_tasks.discard(source_task)
                    material = prepared.material
                    if payload.source_sha256 is not None and source_sha256(material) != payload.source_sha256:
                        raise LaunchSourceError(
                            "source_changed",
                            "configuration changed since inspection; check it again",
                            status_code=409,
                        )
                    material = replace(
                        material, launch_profile=payload.launch_profile, model_services=model_services
                    )
                    from .model_credentials import bind_model_credentials
                    material = bind_model_credentials(material, payload.model_credentials)
                    if payload.data_binding is not None:
                        from .assets import bind_launch_assets
                        material = await asyncio.to_thread(bind_launch_assets, material, payload.data_binding)
                    from .inputs import bind_launch_inputs
                    material = await bind_launch_inputs(material, payload.input_artifacts)
                    material = replace(
                        material,
                        planning_reads_enabled=(
                            payload.planning_reads
                            if payload.planning_reads is not None
                            else self.settings.planning_reads_enabled is not False
                        ),
                    )
                    await self.emit_log(
                        level="info",
                        source="launch",
                        event="launch.source.completed",
                        message="Run configuration source was admitted.",
                        generation=slot_generation,
                    )
                    if output_root is not None:
                        if payload.data_binding is None and payload.results_prefix:
                            output_root_for_run = output_root / payload.results_prefix
                            output_root_for_run.mkdir(parents=True, exist_ok=True)
                        else:
                            output_root_for_run = output_root
                        artifact_limit = self.settings.max_run_artifact_bytes
                        output_policy = RunOutputPolicy(
                            output_root_for_run,
                            max_primary_bytes=artifact_limit,
                            max_derived_bytes=artifact_limit,
                            max_total_bytes=artifact_limit,
                        )
                        material = replace(
                            material,
                            run_output_root=output_root_for_run,
                            output_policy=output_policy,
                        )
                    if material.result_library is not None:
                        from .assets import start_result_upload
                        material = await asyncio.to_thread(start_result_upload, material, self._upload_registry, slot_generation)
                    phase = "compile"
                    await self.emit_log(
                        level="info",
                        source="fastsim.config",
                        event="launch.compile.started",
                        message="Compiling the FastSim Run configuration.",
                        generation=slot_generation,
                    )
                    factory = self._application_factory
                    if factory is None:
                        raise _LaunchOperationError(
                            "dynamic_launch_unavailable",
                            message="Dynamic Run launch is unavailable.",
                            details={"phase": "compile"},
                        )
                    factory_task = asyncio.create_task(
                        asyncio.to_thread(factory, material),
                        name=f"fastsim-http:compile:{slot_generation}",
                    )
                    self._pending_compile_tasks.add(factory_task)
                    try:
                        application = await asyncio.shield(factory_task)
                    except asyncio.CancelledError:
                        ownership_abandoned = True
                        self._quarantined = True
                        self._draining = True
                        self.lifecycle_state = "failed"
                        cleanup = asyncio.create_task(
                            self._dispose_abandoned_compile(factory_task, material),
                            name=f"fastsim-http:abandoned-compile:{slot_generation}",
                        )
                        self._abandoned_cleanup_tasks.add(cleanup)
                        cleanup.add_done_callback(self._abandoned_cleanup_tasks.discard)
                        material = None
                        raise
                    except LaunchSourceError:
                        raise
                    except Exception as error:
                        diagnostics = _sanitized_launch_diagnostics(error, material)
                        message, details = _sanitized_launch_failure(error, phase="compile", material=material)
                        if diagnostics:
                            message = str(diagnostics[0]["message"])
                        raise _LaunchOperationError(
                            "launch_configuration_invalid",
                            message=message,
                            details=details,
                            diagnostics=diagnostics,
                        ) from None
                    finally:
                        if factory_task.done() and not ownership_abandoned:
                            self._pending_compile_tasks.discard(factory_task)
                    if not isinstance(application, FastSimApplicationProtocol):
                        raise _LaunchOperationError(
                            "launch_application_invalid",
                            message="The Run factory returned an invalid FastSim application.",
                            details={"phase": "compile"},
                        )
                    plan_digest = _safe_plan_digest(application)
                    compile_message = "FastSim Run configuration compiled successfully."
                    if plan_digest is not None:
                        compile_message = f"FastSim Run configuration compiled; plan digest {plan_digest}."
                    await self.emit_log(
                        level="info",
                        source="fastsim.config",
                        event="launch.compile.completed",
                        message=compile_message,
                        generation=slot_generation,
                    )
                    self._application = application
                    self._active_launch_material = material
                    self._last_result_upload = material.result_upload
                    self._active_output_policy = (
                        material.output_policy if isinstance(material.output_policy, RunOutputPolicy) else None
                    )
                    self._application_closed = False
                    self._entered = False
                    self._dynamic_lazy_attached = payload.target_state == "open"
                    if payload.target_state in {"prepared", "running"}:
                        phase = "open"
                        await self.emit_log(
                            level="info",
                            source="fastsim.application",
                            event="launch.open.started",
                            message="Opening the FastSim application and simulator backend.",
                            generation=slot_generation,
                        )
                        await self.ensure_application_open()
                        if material.result_upload is not None:
                            material.result_upload.associate_run(application.run_id, plan_digest=_safe_plan_digest(application))
                        await self._emit_run_identity(application, slot_generation)
                        await self.emit_log(
                            level="info",
                            source="fastsim.application",
                            event="launch.open.completed",
                            message="FastSim application opened successfully.",
                            run_id=_safe_run_id(application),
                            generation=slot_generation,
                        )
                        phase = "prepare"
                        await self.emit_log(
                            level="info",
                            source="fastsim.application",
                            event="launch.prepare.started",
                            message="Preparing the FastSim Run.",
                            run_id=_safe_run_id(application),
                            generation=slot_generation,
                        )
                        await _call_with_optional_timeout(application.prepare, self.settings.control_timeout_s)
                        self.lifecycle_state = "prepared"
                        await self.emit_log(
                            level="info",
                            source="fastsim.application",
                            event="launch.prepare.completed",
                            message="FastSim Run prepared successfully.",
                            run_id=_safe_run_id(application),
                            generation=slot_generation,
                        )
                    if payload.target_state == "running":
                        phase = "start"
                        await self.emit_log(
                            level="info",
                            source="fastsim.application",
                            event="launch.start.started",
                            message="Starting the FastSim Run.",
                            run_id=_safe_run_id(application),
                            generation=slot_generation,
                        )
                        await _call_with_optional_timeout(application.start, self.settings.control_timeout_s)
                        self.lifecycle_state = "running"
                        await self.emit_log(
                            level="info",
                            source="fastsim.application",
                            event="launch.start.completed",
                            message="FastSim Run is running.",
                            run_id=_safe_run_id(application),
                            generation=slot_generation,
                        )
                    elif payload.target_state == "open":
                        self.lifecycle_state = "open"
                    self.ready = payload.target_state != "open"
                    run_id: object | None = None
                    if self._entered:
                        with suppress(Exception):
                            run_id = getattr(application, "run_id", None)
                    result: dict[str, object] = {
                        "generation": slot_generation,
                        "source_kind": prepared.source_kind,
                        "target_state": payload.target_state,
                        "lifecycle_state": self.lifecycle_state,
                    }
                    if type(run_id) is str and 1 <= len(run_id) <= 256:
                        result["run_id"] = run_id
                    if material.assets_report is not None:
                        result["assets"] = material.assets_report
                    if material.result_upload is not None:
                        result["result_upload"] = self._upload_registry.get(material.result_upload.run_id) if self._upload_registry is not None else {key: value for key, value in material.result_upload.status().items() if key != "journal"}
                    return result
                except BaseException as error:
                    if ownership_abandoned:
                        if isinstance(error, asyncio.CancelledError):
                            raise
                        raise _LaunchOperationError(
                            "launch_compile_abandoned",
                            message="Run compilation was abandoned during Server shutdown.",
                            details={"phase": "compile"},
                        ) from None
                    public_failure: tuple[str, dict[str, object]] | None = None
                    if isinstance(error, Exception):
                        public_failure = _sanitized_launch_failure(error, phase=phase, material=material)
                        await self.emit_log(
                            level="error",
                            source="launch",
                            event=f"launch.{phase}.failed",
                            message=public_failure[0],
                            run_id=_safe_run_id(self._application),
                            generation=slot_generation,
                        )
                    cleanup_error = await self._rollback_failed_launch(material)
                    await self.realtime.end_run_scoped(reason="launch_failed")
                    if cleanup_error is not None:
                        if isinstance(cleanup_error, Exception):
                            cleanup_message, cleanup_details = _sanitized_launch_failure(
                                cleanup_error,
                                phase="cleanup",
                                material=material,
                            )
                        else:
                            cleanup_message = "Run launch rollback failed."
                            cleanup_details = {"phase": "cleanup"}
                        raise _LaunchOperationError(
                            "launch_cleanup_failed",
                            message=cleanup_message,
                            details=cleanup_details,
                        ) from None
                    if isinstance(error, asyncio.CancelledError):
                        raise
                    if isinstance(error, LaunchSourceError):
                        raise error
                    if isinstance(error, _LaunchOperationError):
                        raise error
                    if public_failure is None:
                        public_failure = ("Run launch failed.", {"phase": phase})
                    raise _LaunchOperationError(
                        f"launch_{phase}_failed",
                        message=public_failure[0],
                        details=public_failure[1],
                    ) from None
                finally:
                    async with self._mutation_lock:
                        if self._lifecycle_transition == "launch":
                            self._lifecycle_transition = None
                    await self.end_read_barrier()

            try:
                return await self.operations.submit(
                    kind="lifecycle.launch",
                    runner=run,
                    idempotency_key=idempotency_key,
                    fingerprint=fingerprint,
                    cancellable=False,
                )
            except BaseException:
                self._lifecycle_transition = None
                self.lifecycle_state = "idle"
                await self.end_read_barrier()
                raise

    async def _dispose_abandoned_source(
        self,
        source_task: asyncio.Task[Any],
    ) -> None:
        """Finish an admitted source worker before releasing any resulting material."""

        pending_cancellation = await _drain_owned_task(source_task, None)
        try:
            prepared = source_task.result()
        except BaseException:
            prepared = None
        cleanup_failed = False
        if prepared is not None:
            material = getattr(prepared, "material", None)
            release_task = asyncio.create_task(asyncio.to_thread(self._launch_sources.release, material))
            pending_cancellation = await _drain_owned_task(release_task, pending_cancellation)
            try:
                release_task.result()
            except BaseException:
                cleanup_failed = True
        self._pending_compile_tasks.discard(source_task)
        if cleanup_failed:
            self._quarantined = True
            self.lifecycle_state = "failed"
        if pending_cancellation is not None:
            raise pending_cancellation

    async def _dispose_abandoned_compile(
        self,
        factory_task: asyncio.Task[FastSimApplicationProtocol],
        material: LaunchMaterial,
    ) -> None:
        """Own a non-cancellable worker result until it is safe to release its source."""

        pending_cancellation: asyncio.CancelledError | None = None
        try:
            pending_cancellation = await _drain_owned_task(factory_task, pending_cancellation)
            try:
                application = factory_task.result()
            except BaseException:
                application = None

            cleanup_failed = False
            if application is not None:
                close = getattr(application, "close", None)
                try:
                    cleanup_awaitable = (
                        _call_cleanup(close, self.settings.shutdown_timeout_s)
                        if callable(close)
                        else application.__aexit__(None, None, None)
                    )
                    cleanup_task = asyncio.create_task(cleanup_awaitable)
                    pending_cancellation = await _drain_owned_task(cleanup_task, pending_cancellation)
                    cleanup_task.result()
                except BaseException:
                    cleanup_failed = True

            if not cleanup_failed:
                release_task = asyncio.create_task(asyncio.to_thread(self._launch_sources.release, material))
                pending_cancellation = await _drain_owned_task(release_task, pending_cancellation)
                try:
                    release_task.result()
                except BaseException:
                    cleanup_failed = True
            _close_material_output_policy(material)
            if cleanup_failed:
                self._quarantined = True
                self.lifecycle_state = "failed"
        finally:
            self._pending_compile_tasks.discard(factory_task)
        if pending_cancellation is not None:
            raise pending_cancellation

    async def _wait_for_abandoned_compiles(self) -> None:
        """Keep the event loop alive until every non-interruptible factory is owned."""

        pending_cancellation: asyncio.CancelledError | None = None
        while self._abandoned_cleanup_tasks:
            tasks = tuple(self._abandoned_cleanup_tasks)
            try:
                await asyncio.shield(asyncio.gather(*tasks, return_exceptions=True))
            except asyncio.CancelledError as error:
                # Factory work already running in a thread cannot be killed.
                # Delay propagation until its result has been closed and its
                # private staging has been released.
                pending_cancellation = error
                await asyncio.gather(*tasks, return_exceptions=True)
        if pending_cancellation is not None:
            raise pending_cancellation

    async def _rollback_failed_launch(self, material: LaunchMaterial | None) -> BaseException | None:
        application = self._application
        cleanup_error: BaseException | None = None
        if application is not None:
            if self._entered:
                cleanup_error = await self._close_application()
                material = None
            else:
                close = getattr(application, "close", None)
                try:
                    if callable(close):
                        await _call_cleanup(close, self.settings.shutdown_timeout_s)
                    else:
                        await application.__aexit__(None, None, None)
                except BaseException as error:
                    cleanup_error = error
        if cleanup_error is None and material is not None:
            try:
                await asyncio.to_thread(self._launch_sources.release, material)
            except BaseException as error:
                cleanup_error = error
        if material is not None:
            _close_material_output_policy(material)
        if cleanup_error is None:
            self._application = None
            self._active_launch_material = None
            self._active_output_policy = None
            self._entered = False
            self._dynamic_lazy_attached = False
            self._application_closed = False
            self._open_failed = False
            self._draining = False
            self._quarantined = False
            self.ready = False
            self.lifecycle_state = "idle"
        else:
            self.ready = False
            self._draining = True
            self._quarantined = True
            self.lifecycle_state = "failed"
        return cleanup_error

    async def submit_lifecycle(
        self,
        *,
        action: str,
        count: int = 1,
        idempotency_key: str | None,
        expected_generation: int | None,
    ) -> tuple[dict[str, object], bool]:
        prior_lifecycle_state = self.lifecycle_state
        prior_ready = self.ready
        prior_draining = self._draining

        async def run(_context: OperationContext) -> dict[str, object]:
            terminal_action = action in {"stop", "close"}
            quiescing_action = action in {"reset", "stop", "close"}
            lifecycle_invoked = False
            try:
                await self.emit_log(
                    level="info",
                    source="fastsim.lifecycle",
                    event=f"lifecycle.{action}.started",
                    message=f"FastSim lifecycle action '{action}' started.",
                    run_id=_safe_run_id(self._application),
                )
                if action != "close" or not self._dynamic_lazy_attached:
                    await self.ensure_application_open(allow_draining=terminal_action)
                if quiescing_action:
                    await self.operations.cancel_and_drain_kind(
                        "control.",
                        timeout_s=self.settings.shutdown_timeout_s,
                    )
                await self.wait_for_application_reads()
                if quiescing_action:
                    await self.performance_observation.release()
                async with self._lifecycle_lock:
                    if action not in {"stop", "close"}:
                        self.require_ready()
                    if action == "close":
                        lifecycle_invoked = True
                        await self.realtime.end_run_scoped(reason="run_terminal")
                        error = await self._close_application()
                        if error is not None:
                            raise error
                        await self.emit_log(
                            level="info",
                            source="fastsim.lifecycle",
                            event="lifecycle.close.completed",
                            message="FastSim Run closed successfully.",
                        )
                        result = {"action": action, "count": 1}
                        if self._upload_registry is not None and self._last_result_upload is not None:
                            result["result_upload"] = self._upload_registry.get(self._last_result_upload.run_id)
                        return result
                    method_name = "single_step" if action == "step" else action
                    method = getattr(self.application, method_name, None)
                    if method is None or not callable(method):
                        raise ApiError(
                            501,
                            "capability_unavailable",
                            f"lifecycle action '{action}' is unavailable",
                        )
                    for _index in range(count):
                        lifecycle_invoked = True
                        await _call_with_optional_timeout(method, self.settings.control_timeout_s)
                    if action == "stop":
                        await self.realtime.end_run_scoped(reason="run_terminal")
                    self.lifecycle_state = {
                        "prepare": "prepared",
                        "start": "running",
                        "pause": "paused",
                        "resume": "running",
                        "step": "paused",
                        "reset": "prepared",
                        "stop": "stopped",
                        "close": "closed",
                    }[action]
                    if action == "stop":
                        self.ready = False
                        self._draining = True
                    else:
                        self.ready = True
                await self.emit_log(
                    level="info",
                    source="fastsim.lifecycle",
                    event=f"lifecycle.{action}.completed",
                    message=f"FastSim lifecycle action '{action}' completed.",
                    run_id=_safe_run_id(self._application),
                )
                return {"action": action, "count": count}
            except BaseException as error:
                if isinstance(error, Exception):
                    failure_message, _ = _sanitized_launch_failure(
                        error,
                        phase="cleanup" if action == "close" else "open",
                        material=self._active_launch_material,
                    )
                else:
                    failure_message = f"FastSim lifecycle action '{action}' failed."
                await self.emit_log(
                    level="error",
                    source="fastsim.lifecycle",
                    event=f"lifecycle.{action}.failed",
                    message=failure_message,
                    run_id=_safe_run_id(self._application),
                )
                if action == "stop" or not lifecycle_invoked:
                    # Stop remains retryable on failure. A quiescence failure
                    # before any lifecycle method also has not touched the
                    # application. Restore admission so callers can inspect and
                    # retry instead of stranding the Run.
                    self.lifecycle_state = prior_lifecycle_state
                    self.ready = prior_ready
                    self._draining = prior_draining
                elif action != "close":
                    self.lifecycle_state = "failed"
                    self.ready = False
                    self._draining = True
                raise
            finally:
                async with self._mutation_lock:
                    if self._lifecycle_transition == action:
                        self._lifecycle_transition = None
                await self.end_read_barrier()

        fingerprint_generation = expected_generation if self._application_factory is not None else self._slot_generation
        body = {"count": count, "slot_generation": fingerprint_generation}
        fingerprint = request_fingerprint(f"lifecycle.{action}", body)
        async with self._mutation_lock:
            terminal_action = action in {"stop", "close"}
            if idempotency_key is not None:
                replay = await self.operations.replay_idempotent(
                    idempotency_key=idempotency_key,
                    fingerprint=fingerprint,
                )
                if replay is not None:
                    return replay, True
            if self._lifecycle_transition is not None:
                allowed = self._LIFECYCLE_ACTIONS.get(self.lifecycle_state, ())
                raise ApiError(
                    409,
                    "lifecycle_transition_in_progress",
                    (
                        f"lifecycle transition '{self._lifecycle_transition}' is still running while "
                        f"the Run state is '{self.lifecycle_state}'"
                    ),
                    choices=allowed,
                    details={
                        "current_state": self.lifecycle_state,
                        "allowed_actions": list(allowed),
                        "transition": self._lifecycle_transition,
                    },
                )
            if self._application is None:
                raise ApiError(409, "run_not_configured", "no FastSim Run is configured in this Server")
            self.require_slot_generation(expected_generation)
            allowed = self._LIFECYCLE_ACTIONS.get(self.lifecycle_state, ())
            if action not in allowed:
                raise ApiError(
                    409,
                    "lifecycle_action_invalid",
                    f"lifecycle action '{action}' is not allowed while the Run state is '{self.lifecycle_state}'",
                    choices=allowed,
                    details={
                        "current_state": self.lifecycle_state,
                        "allowed_actions": list(allowed),
                    },
                )
            if action != "close" or not self._dynamic_lazy_attached:
                await self.ensure_application_open(allow_draining=terminal_action)
            closing_terminal_run = action == "close" and (
                not self._entered or self._application_closed or self.lifecycle_state in {"stopped", "failed"}
            )
            if not closing_terminal_run:
                self.require_ready()
            prior_lifecycle_state = self.lifecycle_state
            prior_ready = self.ready
            prior_draining = self._draining
            self._lifecycle_transition = action
            await self.begin_read_barrier()
            if terminal_action:
                self._draining = True
                self.ready = False
            try:
                return await self.operations.submit(
                    kind=f"lifecycle.{action}",
                    runner=run,
                    idempotency_key=idempotency_key,
                    fingerprint=fingerprint,
                    cancellable=False,
                )
            except BaseException:
                if terminal_action:
                    self._draining = prior_draining
                    self.ready = prior_ready
                self._lifecycle_transition = None
                await self.end_read_barrier()
                raise

    async def submit_control(
        self,
        *,
        kind: str,
        runner: Callable[[OperationContext], Awaitable[dict[str, object] | None]],
        idempotency_key: str,
        fingerprint: str,
        expected_generation: int | None,
    ) -> tuple[dict[str, object], bool]:
        async with self._mutation_lock:
            fingerprint_generation = (
                expected_generation if self._application_factory is not None else self._slot_generation
            )
            scoped_fingerprint = request_fingerprint(
                kind,
                {"slot_generation": fingerprint_generation, "request_fingerprint": fingerprint},
            )
            replay = await self.operations.replay_idempotent(
                idempotency_key=idempotency_key,
                fingerprint=scoped_fingerprint,
            )
            if replay is not None:
                return replay, True
            if self._lifecycle_transition is not None:
                raise ApiError(
                    409,
                    "lifecycle_transition_in_progress",
                    f"lifecycle transition '{self._lifecycle_transition}' is still running",
                )
            if self._application is None:
                raise ApiError(409, "run_not_configured", "no FastSim Run is configured in this Server")
            self.require_slot_generation(expected_generation)
            await self.ensure_application_open()
            self.require_ready()
            await self.emit_log(
                level="info",
                source="control",
                event=f"{kind}.accepted",
                message=f"FastSim accepted a {kind} request.",
                run_id=_safe_run_id(self._application),
            )
            return await self.operations.submit(
                kind=kind,
                runner=runner,
                idempotency_key=idempotency_key,
                fingerprint=scoped_fingerprint,
                defer_cancel_until_attached=True,
            )


def create_http_app(
    application: FastSimApplicationProtocol | None = None,
    *,
    settings: ServerSettings | None = None,
    application_factory: RunApplicationFactory | None = None,
    initial_output_policy: RunOutputPolicy | None = None,
    model_service_defaults: dict[str, str | dict[str, str]] | None = None,
) -> FastAPI:
    """Create a persistent HTTP v1 Server with one replaceable Run slot."""

    actual_settings = settings or ServerSettings()
    controller = _ServerController(
        application, actual_settings, application_factory, initial_output_policy, model_service_defaults
    )
    host_metrics_sampler = HostMetricsSampler()
    installation_sampler = InstallationSampler()

    @asynccontextmanager
    async def lifespan(_: FastAPI) -> AsyncIterator[None]:
        await controller.open()
        try:
            yield
        finally:
            await controller.close()

    api = FastAPI(
        title="FastSim HTTP Server",
        version="1",
        docs_url="/api/v1/docs",
        redoc_url=None,
        openapi_url="/api/v1/openapi.json",
        debug=False,
        lifespan=lifespan,
        responses=_COMMON_ERROR_RESPONSES,
    )
    api.state.fastsim_controller = controller
    api.add_middleware(
        HttpGateway,
        settings=actual_settings,
        realtime=controller.realtime,
        performance=controller.performance,
    )

    async def data_plane_read_lease() -> AsyncIterator[None]:
        async with controller.data_plane_read():
            yield

    @api.exception_handler(ApiError)
    async def api_error_handler(request: Request, exc: ApiError) -> JSONResponse:
        return _error_response(
            request,
            exc.status_code,
            exc.code,
            exc.message,
            choices=exc.choices,
            details=exc.details,
            headers=exc.headers,
        )

    @api.exception_handler(TimeoutError)
    async def timeout_error_handler(request: Request, _: TimeoutError) -> JSONResponse:
        return _error_response(
            request,
            504,
            "query_timeout",
            "the query did not complete before its configured deadline",
        )

    @api.exception_handler(RequestValidationError)
    async def validation_error_handler(request: Request, _: RequestValidationError) -> JSONResponse:
        return _error_response(
            request,
            422,
            "invalid_request",
            "the request does not match the fastsim-http/1 schema",
        )

    @api.exception_handler(SceneQueryError)
    @api.exception_handler(FrameQueryError)
    @api.exception_handler(SceneGeometryError)
    @api.exception_handler(SimulationQueryError)
    async def public_query_error_handler(
        request: Request,
        exc: SceneQueryError | FrameQueryError | SceneGeometryError | SimulationQueryError,
    ) -> JSONResponse:
        status, code, message = _public_query_error(exc)
        return _error_response(request, status, code, message)

    @api.exception_handler(SceneCommandError)
    async def public_scene_command_error_handler(request: Request, exc: SceneCommandError) -> JSONResponse:
        status = {
            "backend_error": 500,
            "closed": 503,
            "integrity": 500,
            "invalid_request": 422,
            "stale_generation": 409,
            "timeout": 504,
            "unavailable": 503,
        }.get(exc.code.value, 500)
        details: dict[str, JsonValue] = {"service_id": exc.service_id}
        if exc.command_id is not None:
            details["command_id"] = exc.command_id
        if exc.entity_id is not None:
            details["entity_id"] = exc.entity_id
        if exc.generation is not None:
            details["generation"] = exc.generation
        return _error_response(
            request,
            status,
            exc.code.value,
            exc.message,
            details=details,
        )

    @api.exception_handler(VisualizationError)
    async def public_visualization_error_handler(request: Request, exc: VisualizationError) -> JSONResponse:
        status = {
            "backend_error": 500,
            "closed": 503,
            "integrity": 500,
            "invalid_request": 422,
            "stale_generation": 409,
            "timeout": 504,
            "unavailable": 503,
            "unsupported": 501,
        }.get(exc.code.value, 500)
        details: dict[str, JsonValue] = {"service_id": exc.service_id}
        if exc.run_id is not None:
            details["run_id"] = exc.run_id
        if exc.generation is not None:
            details["generation"] = exc.generation
        return _error_response(request, status, exc.code.value, exc.message, details=details)

    @api.exception_handler(StarletteHttpException)
    async def http_error_handler(request: Request, exc: StarletteHttpException) -> JSONResponse:
        if exc.status_code == 404:
            return _error_response(request, 404, "route_not_found", "the requested route does not exist")
        if exc.status_code == 405:
            return _error_response(request, 405, "method_not_allowed", "the HTTP method is not allowed")
        return _error_response(request, exc.status_code, "http_error", "the HTTP request failed")

    @api.exception_handler(Exception)
    async def unexpected_error_handler(request: Request, _: Exception) -> JSONResponse:
        return _error_response(
            request,
            500,
            "internal_error",
            "the server could not complete the request",
        )

    @api.get("/health/live", response_model=dict[str, object])
    async def health_live() -> JSONResponse:
        status = 200 if controller.live else 503
        return _json_response({"status": "live" if controller.live else "stopping"}, status=status)

    @api.get("/health/ready", response_model=dict[str, object])
    async def health_ready() -> JSONResponse:
        accepting = controller.accepting_work
        status = 200 if accepting else 503
        return _json_response(
            {
                "status": "ready" if accepting else "not_ready",
                "application_opened": controller.application_opened,
                "accepting_work": accepting,
            },
            status=status,
        )

    @api.get("/api/v1", response_model=dict[str, object])
    async def discovery() -> JSONResponse:
        return _json_response(
            {
                "api_version": API_VERSION,
                "openapi": "/api/v1/openapi.json",
                "docs": "/api/v1/docs",
                "capabilities": "/api/v1/capabilities",
                "process_metrics": "/api/v1/metrics/process",
                "host_metrics": "/api/v1/host/metrics",
                "installation": "/api/v1/service/installation",
                "performance_metrics": "/api/v1/metrics/performance",
                "realtime_ticket": "/api/v1/realtime/tickets",
                "realtime_websocket": "/api/v1/realtime",
                "launch": "/api/v1/launch",
                "run_artifacts": "/api/v1/run/artifacts",
                "kinematics_descriptor": "/api/v1/kinematics/descriptor",
                "kinematics_ik": "/api/v1/kinematics/ik",
                "control_idempotency_key_required": True,
                "launch_idempotency_key_required": True,
                "lifecycle_idempotency_key_required": False,
                "replaceable_mutation_generation_header": "X-FastSim-Slot-Generation",
                "replaceable_mutation_generation_required": controller._application_factory is not None,
                "browser_access": {
                    "cross_origin_enabled": bool(controller.settings.browser_origins),
                    "allowed_origin_count": len(controller.settings.browser_origins),
                    "credentials": False,
                    "authentication_header": "Authorization",
                },
                "binary_formats": {
                    "camera_rgb": "application/vnd.fastsim.rgb24",
                    "camera_png": "image/png",
                    "deformable": "application/vnd.fastsim.deformable-f64",
                    "particle_fluid": "application/vnd.fastsim.particle-fluid-f64",
                    "geometry_resource": "application/octet-stream",
                    "run_artifact": "allowlisted artifact media type",
                },
                "limits": {
                    "request_body_bytes": controller.settings.max_body_bytes,
                    "json_response_bytes": MAX_PORTABLE_JSON_BYTES,
                    "json_string_bytes": MAX_PORTABLE_STRING_BYTES,
                    "in_flight_requests": controller.settings.max_in_flight_requests,
                    "buffered_request_body_bytes": controller.settings.max_buffered_body_bytes,
                    "binary_requests": controller.settings.max_binary_requests,
                    "retained_operations": controller.settings.max_operations,
                    "operation_page_size": 200,
                    "query_items_per_field": _QUERY_ITEM_LIMIT,
                    "geometry_range_bytes": _GEOMETRY_RANGE_LIMIT_BYTES,
                    "run_artifacts": controller.settings.max_run_artifacts,
                    "run_artifact_bytes": controller.settings.max_run_artifact_bytes,
                    "run_artifact_preview_bytes": controller.settings.max_run_artifact_preview_bytes,
                    "application_open_timeout_seconds": controller.settings.application_open_timeout_s,
                },
            }
        )

    @api.get(
        "/api/v1/capabilities",
        response_model=dict[str, object],
    )
    async def capabilities() -> JSONResponse:
        from .models import MAX_INPUT_ARTIFACTS, MAX_INPUT_ARTIFACT_BYTES, MAX_INPUT_TOTAL_BYTES
        document = _capability_document(controller)
        if controller._upload_registry is not None:
            document["result_uploads"] = controller._upload_registry.capability()
        if controller._application_factory is not None:
            document["launch_model_services"] = {
                "schema": "fastsim-launch-model-services/1",
                "named_bindings": True,
                "runtime_credentials": True,
                "max_bindings": 64,
            }
            document["launch_input_artifacts"] = {
                "schema": "fastsim-launch-input-artifacts/1",
                "uri_scheme": "input",
                "max_items": MAX_INPUT_ARTIFACTS,
                "max_artifact_bytes": MAX_INPUT_ARTIFACT_BYTES,
                "max_total_bytes": MAX_INPUT_TOTAL_BYTES,
            }
        return _json_response(document)

    @api.get(
        "/api/v1/metrics/process",
        response_model=dict[str, object],
    )
    async def process_metrics() -> JSONResponse:
        return _json_response(await controller.process_metrics.sample())

    @api.get("/api/v1/metrics/performance", response_model=dict[str, object])
    async def performance_metrics(observe: bool = Query(default=False)) -> JSONResponse:
        return _json_response(await controller.performance_document(observe=observe))

    @api.get("/api/v1/host/metrics", response_model=dict[str, object])
    async def host_metrics() -> JSONResponse:
        return _json_response(await host_metrics_sampler.sample())

    @api.get("/api/v1/service/installation", response_model=dict[str, object])
    async def installation(refresh: bool = False) -> JSONResponse:
        return _json_response(await installation_sampler.sample(refresh=refresh))

    @api.post("/api/v1/realtime/tickets", status_code=201, response_model=dict[str, object])
    async def realtime_ticket(
        request: Request,
        payload: _RealtimeTicketBody,
        origin: str | None = Header(default=None, alias="Origin"),
    ) -> JSONResponse:
        if origin is None:
            raise ApiError(403, "browser_origin_forbidden", "realtime tickets require one exact allowed Origin")
        try:
            normalized_origin = normalize_browser_origin(origin)
        except (TypeError, ValueError):
            raise ApiError(
                403,
                "browser_origin_forbidden",
                "realtime tickets require one exact allowed Origin",
            ) from None
        if payload.get("schema") != TICKET_SCHEMA or payload.get("protocol") != REALTIME_SCHEMA:
            raise ApiError(422, "invalid_request", "the request does not match fastsim-realtime-ticket/1")
        client_id = payload.get("client_id")
        if type(client_id) is not str or not 1 <= len(client_id.encode("utf-8")) <= 256:
            raise ApiError(422, "invalid_request", "client_id must contain 1 to 256 UTF-8 bytes")
        principal = getattr(request.state, "auth_principal", "loopback")
        studio_binding = getattr(request.state, "studio_grant_binding", None)
        if studio_binding is not None and client_id != studio_binding.identity[4]:
            raise ApiError(403, "client_binding_mismatch", "ticket client_id must match the Studio grant")
        ticket = await controller.realtime.tickets.mint(
            TicketPrincipal(
                client_id=client_id,
                origin=normalized_origin,
                protocol=REALTIME_SCHEMA,
                principal=principal,
                studio_binding=studio_binding,
            )
        )
        return _json_response(
            {
                "schema": TICKET_SCHEMA,
                "ticket": ticket,
                "expires_in_s": int(controller.realtime.tickets.ttl_s),
                "websocket_endpoint": "/api/v1/realtime",
            },
            status=201,
        )

    @api.websocket("/api/v1/realtime")
    async def realtime_session(websocket: WebSocket) -> None:
        origin = websocket.scope.get("state", {}).get("fastsim_realtime_origin")
        if type(origin) is not str:
            await websocket.close(code=4403, reason="forbidden Origin")
            return
        await controller.realtime.serve(websocket, origin=origin)

    @api.get("/api/v1/result-uploads", response_model=dict[str, object])
    async def result_upload_backlog() -> JSONResponse:
        if controller._upload_registry is None:
            raise ApiError(503, "result_upload_registry_unavailable", "Durable result uploads are not configured")
        return _json_response(await asyncio.to_thread(controller._upload_registry.backlog))

    @api.get("/api/v1/result-uploads/{job_id}", response_model=dict[str, object])
    async def result_upload_status(job_id: str, simulation_run_id: str | None = None) -> JSONResponse:
        if controller._upload_registry is None:
            raise ApiError(503, "result_upload_registry_unavailable", "Durable result uploads are not configured")
        try:
            result = await asyncio.to_thread(controller._upload_registry.get, job_id)
        except KeyError:
            raise ApiError(404, "upload_job_unknown", "Upload job is not registered on this service") from None
        if simulation_run_id is not None and result["simulation_run_id"] != simulation_run_id:
            raise ApiError(409, "upload_run_mismatch", "Upload job belongs to a different simulation Run")
        return _json_response(result)

    @api.get(
        "/api/v1/launch",
        response_model=dict[str, object],
    )
    async def launch_status() -> JSONResponse:
        return _json_response(controller.launch_status())

    @api.get(
        "/api/v1/run",
        response_model=dict[str, object],
    )
    async def run_info() -> JSONResponse:
        await controller.refresh_application_terminal_state()
        info = _run_metadata(controller)
        if (
            not controller.data_plane_lifecycle_stable
            or controller._lifecycle_transition is not None
            or not controller.application_opened
            or not controller.ready
        ):
            return _json_response(info)
        try:
            async with controller.data_plane_read():
                provider = getattr(controller.application, "run_info", None)
                if callable(provider):
                    value = await _await_query(controller, provider())
                    portable = _portable_json(value)
                    if isinstance(portable, dict):
                        assert isinstance(portable, dict)
                        for key in ("run_id", "plan_digest", "name", "backend", "generation", "tick"):
                            if key in portable:
                                info[key] = portable[key]
                else:
                    run_id = getattr(controller.application, "run_id", None)
                    plan_digest = getattr(controller.application, "plan_digest", None)
                    if isinstance(run_id, str):
                        info["run_id"] = run_id
                    if isinstance(plan_digest, str):
                        info["plan_digest"] = plan_digest
        except ApiError as exc:
            if exc.code != "data_plane_unavailable":
                raise
            # A transition won the admission race. Metadata still has a
            # side-effect-free answer and must never wait for the provider.
            info = _run_metadata(controller)
        return _json_response(info)

    @api.get(
        "/api/v1/run/artifacts",
        response_model=dict[str, object],
    )
    async def run_artifacts(
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        generation = _required_artifact_generation(slot_generation)
        try:
            value = await asyncio.to_thread(controller.artifacts.list_artifacts, generation)
        except ArtifactStoreError as error:
            _raise_artifact_error(error)
        return _json_response(value)

    @api.get(
        "/api/v1/run/artifacts/{artifact_path:path}",
        responses=_ARTIFACT_RESPONSES,
        response_class=Response,
    )
    async def run_artifact(
        artifact_path: str = Path(min_length=1, max_length=4096),
        slot_generation: _SlotGenerationHeader = None,
        range_header: _RangeHeader = None,
    ) -> Response:
        generation = _required_artifact_generation(slot_generation)
        try:
            artifact = await asyncio.to_thread(controller.artifacts.open, generation, artifact_path)
        except ArtifactStoreError as error:
            _raise_artifact_error(error)
        if not await controller.try_enter_binary():
            artifact.close()
            raise ApiError(429, "binary_capacity_exhausted", "binary read capacity is exhausted")
        try:
            offset, length, partial = _artifact_span(
                artifact.descriptor.size_bytes,
                range_header=range_header,
                max_bytes=controller.settings.max_run_artifact_bytes,
            )
        except BaseException:
            artifact.close()
            await controller.leave_binary()
            raise
        headers = _artifact_headers(artifact, generation, response_length=length)
        if partial:
            headers["Content-Range"] = f"bytes {offset}-{offset + length - 1}/{artifact.descriptor.size_bytes}"

        async def stream() -> AsyncIterator[bytes]:
            position = offset
            remaining = length
            try:
                while remaining:
                    chunk = await asyncio.to_thread(
                        os.pread,
                        artifact.descriptor_fd,
                        min(1024 * 1024, remaining),
                        position,
                    )
                    if not chunk:
                        raise RuntimeError("artifact changed while it was being streamed")
                    yield chunk
                    position += len(chunk)
                    remaining -= len(chunk)
            finally:
                artifact.close()
                await controller.leave_binary()

        return StreamingResponse(
            stream(),
            status_code=206 if partial else 200,
            media_type=artifact.descriptor.media_type,
            headers=headers,
        )

    @api.get(
        "/api/v1/run/snapshot",
        response_model=dict[str, object],
    )
    async def run_snapshot() -> JSONResponse:
        # Terminal diagnostics are immutable control-plane data. Never refresh
        # a failed provider or reopen a closed Run to obtain its failure cause.
        async with controller.application_read():
            cached = controller._terminal_snapshot
            if (
                cached is not None
                and cached[0] == id(controller._application)
                and cached[1] == controller._slot_generation
                and controller.lifecycle_state in {"failed", "stopped"}
                and controller._lifecycle_transition is None
                and not controller._application_closed
            ):
                return _json_response({"snapshot": _portable_json(cached[2])})
        async with controller.data_plane_read():
            application = controller.application
            generation = controller._slot_generation
            value = await _application_snapshot(controller)
        await controller.reconcile_application_snapshot(
            value,
            application=application,
            generation=generation,
        )
        return _json_response({"snapshot": _portable_json(value)})

    @api.get(
        "/api/v1/scenario",
        response_model=dict[str, object],
    )
    async def scenario_summary() -> JSONResponse:
        scenario = await _scenario(controller)
        return _json_response(
            {
                "digest": _scenario_digest(scenario),
                "sections": {
                    "source": True,
                    "scene": True,
                    "behavior": _scenario_value(scenario, "behavior") is not None,
                    "evaluation": _scenario_value(scenario, "evaluation") is not None,
                },
            }
        )

    @api.get(
        "/api/v1/scenario/source",
        response_model=dict[str, object],
    )
    async def scenario_source() -> JSONResponse:
        return await _scenario_section_response(controller, "source")

    @api.get(
        "/api/v1/scenario/scene",
        response_model=dict[str, object],
    )
    async def scenario_scene() -> JSONResponse:
        return await _scenario_section_response(controller, "scene")

    @api.get(
        "/api/v1/scenario/behavior",
        response_model=dict[str, object],
    )
    async def scenario_behavior() -> JSONResponse:
        return await _scenario_section_response(controller, "behavior")

    @api.get(
        "/api/v1/scenario/evaluation",
        response_model=dict[str, object],
    )
    async def scenario_evaluation() -> JSONResponse:
        return await _scenario_section_response(controller, "evaluation")

    @api.get(
        "/api/v1/plugins/status",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def plugin_status() -> JSONResponse:
        value = await _optional_application_call(controller, "plugin_status")
        return _json_response({"status": _portable_json(value)})

    @api.get(
        "/api/v1/plugins/{instance}/status",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def plugin_instance_status(
        instance: str = Path(min_length=1, max_length=128, pattern=_ENTITY_PATTERN),
    ) -> JSONResponse:
        value = await _optional_application_call(controller, "plugin_status")
        if value is None:
            raise ApiError(404, "plugin_host_unavailable", "the Run has no plugin host status")
        encoded = encode_plugin_instance_status(value, instance)
        if encoded is NOT_HANDLED:
            raise ApiError(
                501,
                "portable_codec_unavailable",
                "plugin host status has no fastsim-http/1 codec",
            )
        if encoded is None:
            raise ApiError(404, "plugin_not_found", "the requested plugin instance does not exist")
        assert isinstance(encoded, dict)
        return _json_response(encoded)

    @api.get(
        "/api/v1/plugins/events",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def plugin_events(
        after_sequence: int = Query(default=0, ge=0, le=2**63 - 1),
        limit: int = Query(default=100, ge=1, le=200),
        instance: str | None = Query(default=None, min_length=1, max_length=128, pattern=_ENTITY_PATTERN),
        topic: str | None = Query(default=None, min_length=1, max_length=128, pattern=r"^[A-Za-z0-9_.:-]+$"),
    ) -> JSONResponse:
        values = await _optional_application_call(controller, "plugin_events")
        if not isinstance(values, (list, tuple)):
            raise ApiError(501, "portable_codec_unavailable", "plugin events are not a bounded sequence")
        if len(values) > _PLUGIN_EVENT_HISTORY_LIMIT:
            raise ApiError(413, "payload_too_large", "plugin event history exceeds the response bound")
        sequences = tuple(_event_sequence(value) for value in values)
        if sequences != tuple(sorted(set(sequences))):
            raise ApiError(500, "plugin_event_integrity", "plugin event history is not strictly ordered")
        filtered = [
            value
            for value in values
            if _event_sequence(value) > after_sequence
            and (instance is None or _event_field(value, "instance") == instance)
            and (topic is None or _event_field(value, "topic") == topic)
        ]
        page = filtered[:limit]
        next_sequence = _event_sequence(page[-1]) if page else after_sequence
        return _json_response(
            {
                "events": [_portable_json(value) for value in page],
                "after_sequence": after_sequence,
                "next_after_sequence": next_sequence,
                "limit": limit,
                "has_more": len(filtered) > len(page),
            }
        )

    @api.get("/api/v1/logs", response_model=dict[str, object])
    async def server_logs(
        after_sequence: int = Query(default=0, ge=0, le=2**63 - 1),
        limit: int = Query(default=200, ge=1, le=500),
        wait_s: float = Query(default=0.0, ge=0.0, le=30.0),
    ) -> JSONResponse:
        """Return bounded, redacted operator events without opening a cold Run."""

        await controller.refresh_plugin_logs()
        value = await controller.logs.page(
            after_sequence=after_sequence,
            limit=limit,
            wait_s=wait_s,
        )
        return _json_response(value)

    @api.post("/api/v1/run/inspect", response_model=dict[str, object])
    async def run_inspect(payload: RunInspectRequest) -> JSONResponse:
        if controller._application_factory is None:
            raise ApiError(501, "dynamic_launch_unavailable", "dynamic Run launch is unavailable")
        try:
            inspected = await asyncio.to_thread(controller._launch_sources.inspect, payload.source)
        except LaunchSourceError as exc:
            raise ApiError(exc.status_code, exc.code, exc.message) from None
        return _json_response(inspected)

    @api.post("/api/v1/run/launch", status_code=202, response_model=dict[str, object])
    async def run_launch(
        payload: RunLaunchRequest,
        idempotency_key: _RequiredIdempotencyHeader,
    ) -> JSONResponse:
        key = _idempotency_key(idempotency_key)
        assert key is not None
        try:
            view, duplicate = await controller.submit_launch(payload=payload, idempotency_key=key)
        except Exception as exc:
            _raise_registry_error(exc)
        return _operation_response(view, duplicate=duplicate)

    @api.post("/api/v1/run/prepare", status_code=202, response_model=dict[str, object])
    async def lifecycle_prepare(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "prepare", 1, idempotency_key, slot_generation)

    @api.post("/api/v1/run/start", status_code=202, response_model=dict[str, object])
    async def lifecycle_start(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "start", 1, idempotency_key, slot_generation)

    @api.post("/api/v1/run/pause", status_code=202, response_model=dict[str, object])
    async def lifecycle_pause(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "pause", 1, idempotency_key, slot_generation)

    @api.post("/api/v1/run/resume", status_code=202, response_model=dict[str, object])
    async def lifecycle_resume(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "resume", 1, idempotency_key, slot_generation)

    @api.post("/api/v1/run/step", status_code=202, response_model=dict[str, object])
    async def lifecycle_step(
        payload: _StepBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        return await _lifecycle_response(
            controller,
            "step",
            payload.count if payload is not None else 1,
            idempotency_key,
            slot_generation,
        )

    @api.post("/api/v1/run/reset", status_code=202, response_model=dict[str, object])
    async def lifecycle_reset(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "reset", 1, idempotency_key, slot_generation)

    @api.post("/api/v1/run/stop", status_code=202, response_model=dict[str, object])
    async def lifecycle_stop(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "stop", 1, idempotency_key, slot_generation)

    @api.post("/api/v1/run/close", status_code=202, response_model=dict[str, object])
    async def lifecycle_close(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        """Terminally close the owned Run while preserving operation history."""

        del payload
        return await _lifecycle_response(controller, "close", 1, idempotency_key, slot_generation)

    @api.get(
        "/api/v1/control/targets",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def control_targets() -> JSONResponse:
        await _ensure_query_open(controller)
        value = await _invoke_query(controller, controller.application.control.targets)
        return _json_response({"targets": _portable_json(value)})

    @api.get(
        "/api/v1/control/state",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def control_state(
        timeout_s: _QueryTimeout = None,
    ) -> JSONResponse:
        await _ensure_query_open(controller)
        value = await _read_control_state(controller, timeout_s)
        return _json_response({"state": _portable_json(value)})

    @api.get(
        "/api/v1/state",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def state() -> JSONResponse:
        await _ensure_query_open(controller)
        value = await _invoke_query(controller, controller.application.state)
        return _json_response({"state": _portable_json(value)})

    @api.post("/api/v1/control/joint-paths", status_code=202, response_model=dict[str, object])
    async def submit_joint_path(
        payload: JointPathRequest,
        idempotency_key: _RequiredIdempotencyHeader,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        key = _idempotency_key(idempotency_key)
        assert key is not None

        async def run(context: OperationContext) -> dict[str, object]:
            await controller.ensure_application_open()
            effective_timeout = payload.timeout_s or controller.settings.control_timeout_s
            operation = await controller.application.control.submit_joints(
                actor=payload.actor,
                group=payload.group,
                path=payload.path,
                dt=payload.dt,
                preempt=payload.preempt,
                timeout=effective_timeout,
            )
            return await _run_control_operation(
                controller,
                context,
                operation,
                effective_timeout,
                kind="control.joint_path",
            )

        canonical = payload.model_dump(mode="json", exclude_none=False)
        try:
            view, duplicate = await controller.submit_control(
                kind="control.joint_path",
                runner=run,
                idempotency_key=key,
                fingerprint=request_fingerprint("control.joint_path", canonical),
                expected_generation=slot_generation,
            )
        except Exception as exc:
            _raise_registry_error(exc)
        return _operation_response(view, duplicate=duplicate)

    @api.post("/api/v1/control/tracks", status_code=202, response_model=dict[str, object])
    async def submit_physical_tracks(
        payload: PhysicalTracksRequest,
        idempotency_key: _RequiredIdempotencyHeader,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        key = _idempotency_key(idempotency_key)
        assert key is not None

        async def run(context: OperationContext) -> dict[str, object]:
            await controller.ensure_application_open()
            effective_timeout = payload.timeout_s or controller.settings.control_timeout_s
            operation = await controller.application.control.submit_tracks(
                _control_tracks(payload),
                preempt=payload.preempt,
                timeout=effective_timeout,
            )
            return await _run_control_operation(
                controller,
                context,
                operation,
                effective_timeout,
                kind="control.tracks",
            )

        canonical = payload.model_dump(mode="json", exclude_none=False)
        try:
            view, duplicate = await controller.submit_control(
                kind="control.tracks",
                runner=run,
                idempotency_key=key,
                fingerprint=request_fingerprint("control.tracks", canonical),
                expected_generation=slot_generation,
            )
        except Exception as exc:
            _raise_registry_error(exc)
        return _operation_response(view, duplicate=duplicate)

    @api.get(
        "/api/v1/kinematics/descriptor",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def kinematics_descriptor() -> JSONResponse:
        facade = await _kinematics_facade(controller, "descriptor")
        try:
            value = await _invoke_query(controller, facade)
        except KinematicsSolveError as exc:
            _raise_kinematics_error(exc)
        return _json_response({"descriptor": _portable_json(value)})

    @api.post(
        "/api/v1/kinematics/ik",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def solve_kinematics_ik(payload: KinematicsIkRequest) -> JSONResponse:
        facade = await _kinematics_facade(controller, "solve")
        try:
            async with asyncio.timeout(payload.timeout_s + 1.0):
                value = await facade(
                    payload.robot,
                    payload.base_frame,
                    payload.tip_frame,
                    xyz_m=payload.xyz_m,
                    quat_xyzw=payload.quat_xyzw,
                    reference_frame=payload.reference_frame,
                    request_id=payload.request_id,
                    group=payload.group,
                    position_tolerance_m=payload.position_tolerance_m,
                    orientation_tolerance_rad=payload.orientation_tolerance_rad,
                    max_iterations=payload.max_iterations,
                    timeout_s=payload.timeout_s,
                    collision_mode=payload.collision_mode,
                    seed=payload.seed,
                    max_solutions=payload.max_solutions,
                )
        except KinematicsSolveError as exc:
            _raise_kinematics_error(exc)
        except TimeoutError:
            raise ApiError(504, "kinematics_timeout", "the kinematics request exceeded its deadline") from None
        encoded = _portable_json(value)
        if not isinstance(encoded, dict):
            raise ApiError(500, "kinematics_integrity", "Core returned an invalid kinematics result")
        return _json_response({"schema": "fastsim-ik-solve-result/1", **encoded})

    @api.get("/api/v1/operations", response_model=dict[str, object])
    async def list_operations(
        offset: int = Query(default=0, ge=0, le=100_000),
        limit: int = Query(default=50, ge=1, le=200),
        state: _OperationStateFilter = None,
        kind: str | None = Query(default=None, min_length=1, max_length=128, pattern=r"^[a-z][a-z0-9_.-]*$"),
    ) -> JSONResponse:
        canonical_state = None if state is None else OperationState(state)
        value = await controller.operations.list_operations(
            offset=offset,
            limit=limit,
            state=canonical_state,
            kind=kind,
        )
        return _json_response(value)

    @api.get("/api/v1/operations/{operation_id}", response_model=dict[str, object])
    async def get_operation(
        operation_id: str = Path(min_length=36, max_length=36, pattern=r"^[0-9a-f-]{36}$"),
    ) -> JSONResponse:
        try:
            view = await controller.operations.get(operation_id)
        except Exception as exc:
            _raise_registry_error(exc)
        return _json_response(view)

    @api.delete("/api/v1/operations/{operation_id}", response_model=dict[str, object])
    async def cancel_operation(
        operation_id: str = Path(min_length=36, max_length=36, pattern=r"^[0-9a-f-]{36}$"),
    ) -> JSONResponse:
        try:
            view = await controller.operations.cancel(operation_id)
        except Exception as exc:
            _raise_registry_error(exc)
        return _json_response(view)

    @api.get(
        "/api/v1/cameras/{entity_id}/rgb",
        response_class=Response,
        responses=_RGB_RESPONSES,
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def camera_rgb(
        entity_id: str = Path(min_length=1, max_length=136, pattern=_CAMERA_ENTITY_PATTERN),
        timeout_s: _QueryTimeout = None,
    ) -> Response:
        async with _binary_slot(controller):
            await _ensure_query_open(controller)
            provider = getattr(controller.application, "camera_rgb", None)
            if not callable(provider):
                raise ApiError(501, "capability_unavailable", "camera RGB is unavailable in this Run")
            frame = _rgb_frame(await _call_entity_query(controller, provider, entity_id, timeout_s))
            _require_frame_entity(frame.entity_id, entity_id, "camera")
            return Response(
                content=frame.data,
                status_code=200,
                media_type="application/vnd.fastsim.rgb24",
                headers=_camera_headers(frame, entity_id),
            )

    @api.get(
        "/api/v1/cameras/{entity_id}/png",
        response_class=Response,
        responses=_PNG_RESPONSES,
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def camera_png(
        entity_id: str = Path(min_length=1, max_length=136, pattern=_CAMERA_ENTITY_PATTERN),
        timeout_s: _QueryTimeout = None,
    ) -> Response:
        async with _binary_slot(controller):
            await _ensure_query_open(controller)
            provider = getattr(controller.application, "camera_rgb", None)
            if not callable(provider):
                raise ApiError(501, "capability_unavailable", "camera RGB is unavailable in this Run")
            frame = _rgb_frame(await _call_entity_query(controller, provider, entity_id, timeout_s))
            _require_frame_entity(frame.entity_id, entity_id, "camera")
            try:
                async with asyncio.timeout(controller.settings.query_timeout_s):
                    payload = await asyncio.to_thread(rgb24_to_png, frame)
            except PublicPayloadTooLargeError:
                raise ApiError(413, "payload_too_large", "the encoded PNG exceeds the response size limit") from None
            return Response(
                content=payload,
                status_code=200,
                media_type="image/png",
                headers=_camera_headers(frame, entity_id),
            )

    @api.get(
        "/api/v1/cameras/{entity_id}/jpeg",
        response_class=Response,
        responses=_JPEG_RESPONSES,
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def camera_jpeg(
        entity_id: str = Path(min_length=1, max_length=136, pattern=_CAMERA_ENTITY_PATTERN),
        quality: int = Query(default=85, ge=40, le=95),
        timeout_s: _QueryTimeout = None,
    ) -> Response:
        async with _binary_slot(controller):
            await _ensure_query_open(controller)
            provider = getattr(controller.application, "camera_rgb", None)
            if not callable(provider):
                raise ApiError(501, "capability_unavailable", "camera RGB is unavailable in this Run")
            frame = _rgb_frame(await _call_entity_query(controller, provider, entity_id, timeout_s))
            _require_frame_entity(frame.entity_id, entity_id, "camera")
            try:
                async with asyncio.timeout(controller.settings.query_timeout_s):
                    payload = await asyncio.to_thread(rgb24_to_jpeg, frame, quality)
            except PublicPayloadTooLargeError:
                raise ApiError(413, "payload_too_large", "the encoded JPEG exceeds the response size limit") from None
            headers = _camera_headers(frame, entity_id)
            headers["X-FastSim-Encoding"] = "jpeg"
            headers["X-FastSim-JPEG-Quality"] = str(quality)
            return Response(
                content=payload,
                status_code=200,
                media_type="image/jpeg",
                headers=headers,
            )

    @api.get(
        "/api/v1/fluids/{entity_id}/particles",
        response_class=Response,
        responses=_PARTICLE_RESPONSES,
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def particle_fluid(
        entity_id: str = Path(min_length=1, max_length=135, pattern=_FLUID_ENTITY_PATTERN),
        timeout_s: _QueryTimeout = None,
    ) -> Response:
        async with _binary_slot(controller):
            await _ensure_query_open(controller)
            provider = getattr(controller.application, "particle_fluid", None)
            if not callable(provider):
                raise ApiError(501, "capability_unavailable", "particle-fluid state is unavailable in this Run")
            frame = _particle_fluid_frame(await _call_entity_query(controller, provider, entity_id, timeout_s))
            _require_frame_entity(frame.entity_id, entity_id, "particle_fluid")
            frame_headers = {
                "Cache-Control": "no-store",
                "X-FastSim-Entity-Id": frame.entity_id or entity_id,
                "X-FastSim-Particle-Count": str(frame.particle_count),
                "X-FastSim-Generation": str(frame.generation),
                "X-FastSim-Tick": str(frame.tick),
                "X-FastSim-Sim-Time-S": repr(frame.sim_time_s),
                "X-FastSim-DType": "float64",
                "X-FastSim-Byte-Order": "little",
                "X-FastSim-Shape": f"{frame.particle_count},3",
                "X-FastSim-Layout": "positions_xyz_then_velocities_xyz",
                "X-FastSim-Position-Unit": "m",
                "X-FastSim-Velocity-Unit": "m/s",
            }
            if frame.run_id is not None:
                frame_headers["X-FastSim-Run-Id"] = frame.run_id
            return Response(
                content=frame.data,
                status_code=200,
                media_type="application/vnd.fastsim.particle-fluid-f64",
                headers=frame_headers,
            )

    @api.get(
        "/api/v1/deformables/{entity_id}/nodes",
        response_class=Response,
        responses=_DEFORMABLE_RESPONSES,
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def deformable(
        entity_id: str = Path(min_length=1, max_length=140, pattern=_DEFORMABLE_ENTITY_PATTERN),
        timeout_s: _QueryTimeout = None,
    ) -> Response:
        async with _binary_slot(controller):
            await _ensure_query_open(controller)
            provider = getattr(controller.application, "deformable", None)
            if not callable(provider):
                raise ApiError(501, "capability_unavailable", "deformable state is unavailable in this Run")
            frame = _deformable_frame(await _call_entity_query(controller, provider, entity_id, timeout_s))
            _require_frame_entity(frame.entity_id, entity_id, "deformable")
            frame_headers = {
                "Cache-Control": "no-store",
                "X-FastSim-Entity-Id": frame.entity_id or entity_id,
                "X-FastSim-Node-Count": str(frame.node_count),
                "X-FastSim-Generation": str(frame.generation),
                "X-FastSim-Tick": str(frame.tick),
                "X-FastSim-Sim-Time-S": repr(frame.sim_time_s),
                "X-FastSim-DType": "float64",
                "X-FastSim-Byte-Order": "little",
                "X-FastSim-Shape": f"{frame.node_count},3",
                "X-FastSim-Layout": "positions_xyz_then_velocities_xyz",
                "X-FastSim-Position-Unit": "m",
                "X-FastSim-Velocity-Unit": "m/s",
            }
            if frame.run_id is not None:
                frame_headers["X-FastSim-Run-Id"] = frame.run_id
            return Response(
                content=frame.data,
                status_code=200,
                media_type="application/vnd.fastsim.deformable-f64",
                headers=frame_headers,
            )

    @api.get(
        "/api/v1/scene/catalog",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def scene_catalog(
        entity_id: _FilterValues = None,
        link_id: _FilterValues = None,
        kind: _FilterValues = None,
        enabled: bool | None = Query(default=None),
        offset: int = Query(default=0, ge=0, le=100_000),
        limit: int = Query(default=100, ge=1, le=1000),
    ) -> JSONResponse:
        query = _scene_query(entity_id=entity_id, link_id=link_id, kind=kind, enabled=enabled)
        value = await _optional_read(controller, "scene", "catalog", query)
        return _catalog_response(value, "entities", offset=offset, limit=limit)

    @api.get(
        "/api/v1/scene/state",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def scene_state(
        entity_id: _FilterValues = None,
        link_id: _FilterValues = None,
        kind: _FilterValues = None,
        enabled: bool | None = Query(default=None),
    ) -> JSONResponse:
        query = _scene_query(entity_id=entity_id, link_id=link_id, kind=kind, enabled=enabled)
        value = await _optional_read(controller, "scene", "state", query)
        return _json_response({"state": _portable_json(value)})

    @api.get(
        "/api/v1/visualization",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def visualization_snapshot() -> JSONResponse:
        facade = await _visualization_facade(controller)
        value = await _invoke_query(controller, facade.snapshot)
        return _json_response({"visualization": _portable_json(value)})

    @api.post(
        "/api/v1/visualization/primitives",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def publish_visualization(payload: VisualizationPublishRequest) -> JSONResponse:
        facade = await _visualization_facade(controller)
        primitives = tuple(_visualization_primitive(item) for item in payload.primitives)
        value = await _await_query(
            controller,
            facade.publish(
                primitives,
                event_id=payload.event_id,
                generation=payload.generation,
                timeout=payload.deadline_s,
            ),
        )
        return _json_response({"result": _portable_json(value)})

    @api.delete(
        "/api/v1/visualization/primitives",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def clear_visualization(
        layer: str | None = Query(default=None, min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
        group: str | None = Query(default=None, min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
        primitive_id: str | None = Query(default=None, min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
        generation: int | None = Query(default=None, ge=1, le=2**63 - 1),
        deadline_s: _QueryTimeout = None,
    ) -> JSONResponse:
        facade = await _visualization_facade(controller)
        value = await _await_query(
            controller,
            facade.clear(
                layer=layer,
                group=group,
                primitive_id=primitive_id,
                generation=generation,
                timeout=deadline_s,
            ),
        )
        return _json_response({"result": _portable_json(value)})

    @api.post(
        "/api/v1/visualization/metrics",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def publish_visualization_metric(payload: VisualizationMetricRequest) -> JSONResponse:
        facade = await _visualization_facade(controller)
        value = await _await_query(
            controller,
            facade.metric(payload.series_id, payload.values, units=payload.units, metadata=payload.metadata),
        )
        return _json_response({"metric": _portable_json(value)})

    @api.post(
        "/api/v1/visualization/events",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def publish_visualization_event(payload: VisualizationEventRequest) -> JSONResponse:
        facade = await _visualization_facade(controller)
        value = await _await_query(
            controller,
            facade.event(
                payload.event_id,
                payload.message,
                category=payload.category,
                severity=payload.severity,
                metadata=payload.metadata,
            ),
        )
        return _json_response({"event": _portable_json(value)})

    @api.post(
        "/api/v1/scene/entities/{entity_id}/pose",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def set_entity_pose(
        payload: SetEntityPoseRequest,
        entity_id: str = Path(min_length=8, max_length=142, pattern=_SCENE_ENTITY_PATTERN),
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        command_id = _scene_command_id(payload.command_id, idempotency_key)
        scene = await _scene_command_facade(controller, "set_pose", slot_generation)
        result = await scene(
            entity_id,
            xyz_m=payload.xyz_m,
            quat_xyzw=payload.quat_xyzw,
            generation=payload.generation,
            command_id=command_id,
            deadline_s=payload.deadline_s,
        )
        return _scene_command_response(result)

    @api.post(
        "/api/v1/scene/entities/{entity_id}/attachments",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def attach_entity(
        payload: AttachEntityRequest,
        entity_id: str = Path(min_length=8, max_length=142, pattern=_SCENE_ENTITY_PATTERN),
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        command_id = _scene_command_id(payload.command_id, idempotency_key)
        scene = await _scene_command_facade(controller, "attach", slot_generation)
        result = await scene(
            entity_id,
            parent_entity_id=payload.parent_entity_id,
            parent_link_name=payload.parent_link_name,
            child_link_name=payload.child_link_name,
            parent_T_child_xyz_m=payload.parent_T_child_xyz_m,
            parent_T_child_quat_xyzw=payload.parent_T_child_quat_xyzw,
            generation=payload.generation,
            command_id=command_id,
            attachment_id=payload.attachment_id,
            deadline_s=payload.deadline_s,
        )
        return _scene_command_response(result)

    @api.post(
        "/api/v1/scene/entities/{entity_id}/attachments/{attachment_id:path}/detach",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def detach_entity(
        payload: DetachEntityRequest,
        entity_id: str = Path(min_length=8, max_length=142, pattern=_SCENE_ENTITY_PATTERN),
        attachment_id: str = Path(min_length=1, max_length=128, pattern=_SCENE_COMMAND_ID_PATTERN),
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        command_id = _scene_command_id(payload.command_id, idempotency_key)
        scene = await _scene_command_facade(controller, "detach", slot_generation)
        result = await scene(
            entity_id,
            attachment_id,
            generation=payload.generation,
            command_id=command_id,
            deadline_s=payload.deadline_s,
        )
        return _scene_command_response(result)

    @api.post(
        "/api/v1/scene/entities/{entity_id}/drags",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def begin_entity_drag(
        payload: BeginEntityDragRequest,
        entity_id: str = Path(min_length=8, max_length=142, pattern=_SCENE_ENTITY_PATTERN),
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        command_id = _scene_command_id(payload.command_id, idempotency_key)
        scene = await _scene_command_facade(controller, "begin_drag", slot_generation)
        result = await scene(
            entity_id,
            grab_point_world_m=payload.grab_point_world_m,
            generation=payload.generation,
            command_id=command_id,
            drag_id=payload.drag_id,
            deadline_s=payload.deadline_s,
        )
        return _scene_command_response(result)

    @api.post(
        "/api/v1/scene/entities/{entity_id}/drags/{drag_id:path}/updates",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def update_entity_drag(
        payload: UpdateEntityDragRequest,
        entity_id: str = Path(min_length=8, max_length=142, pattern=_SCENE_ENTITY_PATTERN),
        drag_id: str = Path(min_length=1, max_length=128, pattern=_SCENE_COMMAND_ID_PATTERN),
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        command_id = _scene_command_id(payload.command_id, idempotency_key)
        scene = await _scene_command_facade(controller, "update_drag", slot_generation)
        result = await scene(
            entity_id,
            drag_id,
            xyz_m=payload.xyz_m,
            quat_xyzw=payload.quat_xyzw,
            generation=payload.generation,
            command_id=command_id,
            deadline_s=payload.deadline_s,
        )
        return _scene_command_response(result)

    @api.post(
        "/api/v1/scene/entities/{entity_id}/drags/{drag_id:path}/end",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def end_entity_drag(
        payload: FinishEntityDragRequest,
        entity_id: str = Path(min_length=8, max_length=142, pattern=_SCENE_ENTITY_PATTERN),
        drag_id: str = Path(min_length=1, max_length=128, pattern=_SCENE_COMMAND_ID_PATTERN),
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        command_id = _scene_command_id(payload.command_id, idempotency_key)
        scene = await _scene_command_facade(controller, "end_drag", slot_generation)
        result = await scene(
            entity_id,
            drag_id,
            generation=payload.generation,
            command_id=command_id,
            deadline_s=payload.deadline_s,
        )
        return _scene_command_response(result)

    @api.post(
        "/api/v1/scene/entities/{entity_id}/drags/{drag_id:path}/cancel",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def cancel_entity_drag(
        payload: FinishEntityDragRequest,
        entity_id: str = Path(min_length=8, max_length=142, pattern=_SCENE_ENTITY_PATTERN),
        drag_id: str = Path(min_length=1, max_length=128, pattern=_SCENE_COMMAND_ID_PATTERN),
        idempotency_key: _IdempotencyHeader = None,
        slot_generation: _SlotGenerationHeader = None,
    ) -> JSONResponse:
        command_id = _scene_command_id(payload.command_id, idempotency_key)
        scene = await _scene_command_facade(controller, "cancel_drag", slot_generation)
        result = await scene(
            entity_id,
            drag_id,
            generation=payload.generation,
            command_id=command_id,
            deadline_s=payload.deadline_s,
        )
        return _scene_command_response(result)

    @api.get(
        "/api/v1/frames/catalog",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def frames_catalog(
        frame_id: _FilterValues = None,
        entity_id: _FilterValues = None,
        kind: _FilterValues = None,
        offset: int = Query(default=0, ge=0, le=100_000),
        limit: int = Query(default=100, ge=1, le=1000),
    ) -> JSONResponse:
        query = _frame_query(frame_id=frame_id, entity_id=entity_id, kind=kind)
        value = await _optional_read(controller, "frames", "catalog", query)
        return _catalog_response(value, "frames", offset=offset, limit=limit)

    @api.get(
        "/api/v1/frames/transform",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def frame_transform(
        source: str = Query(min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
        target: str = Query(min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
        generation: int | None = Query(default=None, ge=1, le=2**63 - 1),
    ) -> JSONResponse:
        _require_planning_reads(controller)
        await _ensure_query_open(controller)
        facade = getattr(controller.application, "frames", None)
        lookup = getattr(facade, "lookup", None) if facade is not None else None
        transform = getattr(facade, "transform", None) if facade is not None else None
        if callable(lookup):
            value = await _invoke_frame_transform(
                controller,
                lookup,
                target,
                source,
                generation=generation,
            )
        elif callable(transform):
            value = await _invoke_frame_transform(
                controller,
                transform,
                source,
                target,
                generation=generation,
            )
        else:
            raise ApiError(501, "capability_unavailable", "frames.lookup is unavailable in this Run")
        return _json_response({"transform": _portable_json(value)})

    @api.get(
        "/api/v1/geometry/capabilities",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def geometry_capabilities() -> JSONResponse:
        value = await _optional_read(controller, "geometry", "capabilities")
        return _json_response({"capabilities": _portable_json(value)})

    @api.get(
        "/api/v1/geometry/catalog",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def geometry_catalog(
        entity_id: _FilterValues = None,
        motion_class: _FilterValues = None,
        collision_layer: _FilterValues = None,
        purpose: _FilterValues = None,
        representation: _FilterValues = None,
        offset: int = Query(default=0, ge=0, le=100_000),
        limit: int = Query(default=100, ge=1, le=1000),
    ) -> JSONResponse:
        query = _geometry_query(
            entity_id=entity_id,
            motion_class=motion_class,
            collision_layer=collision_layer,
            purpose=purpose,
            representation=representation,
        )
        value = await _optional_read(controller, "geometry", "catalog", query)
        return _catalog_response(value, "entries", offset=offset, limit=limit)

    @api.get(
        "/api/v1/geometry/transforms",
        response_model=dict[str, object],
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def geometry_transforms(
        entity_id: _FilterValues = None,
        motion_class: _FilterValues = None,
        collision_layer: _FilterValues = None,
        purpose: _FilterValues = None,
        representation: _FilterValues = None,
    ) -> JSONResponse:
        query = _geometry_query(
            entity_id=entity_id,
            motion_class=motion_class,
            collision_layer=collision_layer,
            purpose=purpose,
            representation=representation,
        )
        value = await _optional_read(controller, "geometry", "transforms", query)
        return _json_response({"transforms": _portable_json(value)})

    @api.get(
        "/api/v1/geometry/resources/{geometry_id:path}",
        response_class=Response,
        responses=_GEOMETRY_RESOURCE_RESPONSES,
        dependencies=[Depends(data_plane_read_lease)],
    )
    async def geometry_resource(
        request: Request,
        geometry_id: str = Path(min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
        representation: str | None = Query(default=None, min_length=1, max_length=64),
        offset: int = Query(default=0, ge=0, le=2**63 - 1),
        length: int | None = Query(default=None, ge=1, le=_GEOMETRY_RANGE_LIMIT_BYTES),
        range_header: _RangeHeader = None,
    ) -> Response:
        range_values = request.headers.getlist("range")
        canonical_range = ",".join(range_values) if len(range_values) > 1 else range_header
        if canonical_range is not None and (offset != 0 or length is not None):
            raise ApiError(
                422,
                "conflicting_resource_range",
                "Range cannot be combined with offset or length query parameters",
            )
        async with _binary_slot(controller):
            _require_planning_reads(controller)
            await _ensure_query_open(controller)
            facade = getattr(controller.application, "geometry", None)
            resolve = getattr(facade, "resolve", None) if facade is not None else None
            if not callable(resolve):
                raise ApiError(501, "capability_unavailable", "geometry.resolve is unavailable in this Run")
            canonical_representation = _geometry_representation(representation)
            resource = await _invoke_query(controller, resolve, geometry_id, canonical_representation)
            descriptor_method = getattr(resource, "descriptor", None)
            read = getattr(resource, "read", None)
            close = getattr(resource, "close", None)
            if not callable(descriptor_method) or not callable(read) or not callable(close):
                if callable(close):
                    await _invoke_query(controller, close)
                raise ApiError(501, "portable_codec_unavailable", "geometry resource lease is invalid")
            try:
                descriptor = await _invoke_query(controller, descriptor_method)
                metadata = geometry_resource_metadata(descriptor)
                if metadata is None:
                    raise ApiError(501, "portable_codec_unavailable", "geometry resource metadata is unsupported")
                if metadata.get("geometry_id") != geometry_id:
                    raise ApiError(500, "geometry_integrity", "geometry resource identity does not match the request")
                if (
                    canonical_representation is not None
                    and metadata.get("representation") != canonical_representation.value
                ):
                    raise ApiError(
                        500,
                        "geometry_integrity",
                        "geometry resource representation does not match the request",
                    )
                total = _metadata_integer(metadata, "byte_size")
                span_offset, span_length, explicit_range = _resource_span(
                    total,
                    offset=offset,
                    length=length,
                    range_header=canonical_range,
                )
                payload = await _invoke_query(controller, read, span_offset, span_length)
                if type(payload) is not bytes or len(payload) != span_length:
                    raise ApiError(500, "geometry_integrity", "geometry resource returned an invalid byte span")
                last = span_offset + span_length - 1
                complete = span_offset == 0 and span_length == total and not explicit_range
                status = 200 if complete else 206
                headers = _geometry_headers(metadata)
                headers.update({"Cache-Control": "no-store", "Accept-Ranges": "bytes"})
                if status == 206:
                    headers["Content-Range"] = f"bytes {span_offset}-{last}/{total}"
                return Response(
                    content=payload,
                    status_code=status,
                    media_type="application/octet-stream",
                    headers=headers,
                )
            finally:
                await _invoke_query(controller, close)

    def custom_openapi() -> dict[str, Any]:
        if api.openapi_schema is not None:
            return api.openapi_schema
        schema = get_openapi(
            title=api.title,
            version=api.version,
            description=("Authenticated fastsim-http/1 transport over one immutable FastSimApplication Run."),
            routes=api.routes,
        )
        components = schema.setdefault("components", {})
        assert isinstance(components, dict)
        security_schemes = components.setdefault("securitySchemes", {})
        assert isinstance(security_schemes, dict)
        security_schemes["BearerAuth"] = {
            "type": "http",
            "scheme": "bearer",
            "description": ("RFC 6750 b64token required in Authorization when configured by the process owner."),
        }
        schema["security"] = [{"BearerAuth": []}]
        schema["x-fastsim-application-open-timeout-seconds"] = controller.settings.application_open_timeout_s
        schema["x-fastsim-browser-access"] = {
            "crossOriginEnabled": bool(controller.settings.browser_origins),
            "allowedOriginCount": len(controller.settings.browser_origins),
            "credentials": False,
            "authenticationHeader": "Authorization",
        }
        api.openapi_schema = schema
        return schema

    api.openapi = custom_openapi  # type: ignore[method-assign]
    return api


async def _lifecycle_response(
    controller: _ServerController,
    action: str,
    count: int,
    idempotency_key: str | None,
    slot_generation: int | None,
) -> JSONResponse:
    key = _idempotency_key(idempotency_key)
    try:
        view, duplicate = await controller.submit_lifecycle(
            action=action,
            count=count,
            idempotency_key=key,
            expected_generation=slot_generation,
        )
    except Exception as exc:
        _raise_registry_error(exc)
    return _operation_response(view, duplicate=duplicate)


def _control_state_available(application: object) -> bool:
    # Core's control context needs an actuator session, absent in read-only authority.
    return getattr(application, "authority", None) != "read_only" and callable(
        getattr(getattr(application, "control", None), "state", None)
    )


async def _read_control_state(controller: _ServerController, timeout_s: float | None) -> object:
    if not _control_state_available(controller.application):
        raise ApiError(501, "capability_unavailable", "control state is unavailable in this Run")
    try:
        return await _call_with_query_timeout(controller, controller.application.control.state, timeout_s)
    except ApplicationControlError as error:
        if error.code != "NO_CONTROL_TARGETS":
            raise
        raise ApiError(501, "capability_unavailable", "control state is unavailable in this Run") from None


def _capability_document(controller: _ServerController) -> dict[str, object]:
    """Return a side-effect-free, fail-closed feature declaration."""

    application = controller.current_application
    authority_value = getattr(application, "authority", "unknown") if application is not None else "unknown"
    authority = authority_value.value if isinstance(authority_value, Enum) else str(authority_value)
    control_writable = authority in {"exclusive", "operator", "background"}
    planning = controller.planning_reads_enabled
    scene = getattr(application, "scene", None)
    pose_writable = control_writable and callable(getattr(scene, "set_pose", None))
    drag_writable = control_writable and all(
        callable(getattr(scene, method, None)) for method in ("begin_drag", "update_drag", "end_drag", "cancel_drag")
    )
    attachment_writable = control_writable and all(
        callable(getattr(scene, method, None)) for method in ("attach", "detach")
    )
    kinematics = getattr(application, "kinematics", None)
    kinematics_descriptor = callable(getattr(kinematics, "descriptor", None))
    kinematics_solve = callable(getattr(kinematics, "solve", None))
    visualization = getattr(application, "visualization", None)
    visualization_available = visualization is not None and all(
        callable(getattr(visualization, name, None)) for name in ("publish", "clear", "metric", "event", "snapshot")
    )
    return {
        "api_version": API_VERSION,
        "authority": authority,
        "lifecycle": {
            "prepare": callable(getattr(application, "prepare", None)),
            "start": callable(getattr(application, "start", None)),
            "pause": callable(getattr(application, "pause", None)),
            "resume": callable(getattr(application, "resume", None)),
            "step": callable(getattr(application, "single_step", None)),
            "reset": callable(getattr(application, "reset", None)),
            "stop": callable(getattr(application, "stop", None)),
            "close": callable(getattr(application, "close", None)),
        },
        "reads": {
            "application_snapshot": _application_snapshot_available(application),
            "scenario": getattr(application, "scenario", None) is not None,
            "plugin_status": callable(getattr(application, "plugin_status", None)),
            "plugin_events": callable(getattr(application, "plugin_events", None)),
            "logs": True,
            "run_artifacts": controller.artifacts.enabled,
            "state": callable(getattr(application, "state", None)),
            "control_state": _control_state_available(application),
            "control_applied": callable(
                getattr(getattr(application, "control", None), "subscribe_applied_frames", None)
            ),
            "scene": planning and getattr(application, "scene", None) is not None,
            "frames": planning and getattr(application, "frames", None) is not None,
            "geometry": planning and getattr(application, "geometry", None) is not None,
            "geometry_resource_bytes": planning
            and callable(getattr(getattr(application, "geometry", None), "resolve", None)),
            "camera_rgb24": callable(getattr(application, "camera_rgb", None)),
            "camera_png": callable(getattr(application, "camera_rgb", None)),
            "camera_jpeg": callable(getattr(application, "camera_rgb", None)),
            "particle_fluid": callable(getattr(application, "particle_fluid", None)),
            "deformable": callable(getattr(application, "deformable", None)),
            "process_metrics": True,
            "performance_metrics": True,
            "visualization": visualization_available,
        },
        "writes": {
            "control": control_writable,
            "configuration": controller._application_factory is not None,
            "entity_mutation": pose_writable or drag_writable or attachment_writable,
            "entity_pose": pose_writable,
            "entity_drag": drag_writable,
            "entity_attachment": attachment_writable,
            "visualization": visualization_available,
        },
        "computes": {
            "kinematics_descriptor": kinematics_descriptor,
            "kinematics_ik": kinematics_solve,
        },
        "features": {
            "performance_metrics": True,
            "planning_reads_enabled": controller.planning_reads_mode,
            "application_open_timeout_s": controller.settings.application_open_timeout_s,
            "camera_depth": False,
            "camera_normals": False,
            "camera_segmentation": False,
            "contacts": False,
            "deformable_state": callable(getattr(application, "deformable", None)),
            "entity_mutation": pose_writable or drag_writable,
            "continuous_subscriptions": True,
            "realtime": {
                "enabled": True,
                "protocol": REALTIME_SCHEMA,
                "ticket_endpoint": "/api/v1/realtime/tickets",
                "websocket_endpoint": "/api/v1/realtime",
                "channels": list(CHANNEL_STREAMS),
                "heartbeat_interval_s": controller.settings.realtime_heartbeat_interval_s,
            },
            "media": controller.media.capability_document(
                max_cameras=controller.settings.max_cameras_per_session,
            ),
            "logs": True,
            "log_capacity": controller.settings.max_log_entries,
            "metrics": {
                "enabled": True,
                "schema": PROCESS_METRICS_SCHEMA,
                "scope": "server_process",
                "endpoint": "/api/v1/metrics/process",
                "realtime_channel": "metrics",
                "default_hz": 1.0,
                "max_hz": 5.0,
                "demand_driven": True,
                "gpu_memory_provider": "optional_nvml",
            },
            "control_applied": {
                "enabled": callable(getattr(getattr(application, "control", None), "subscribe_applied_frames", None)),
                "schema": CONTROL_APPLIED_BATCH_SCHEMA,
                "realtime_channel": "control_applied",
                "default_hz": 30.0,
                "max_hz": 30.0,
                "demand_driven": True,
                "subscription_capacity": CONTROL_APPLIED_CAPACITY,
                "max_item_bytes": CONTROL_APPLIED_MAX_ITEM_BYTES,
                "overload": ControlAuditOverloadPolicy.DROP_OLDEST.value,
                "gap_preserving": True,
            },
        },
    }


def _run_metadata(controller: _ServerController) -> dict[str, JsonValue]:
    info: dict[str, JsonValue] = {
        "api_version": API_VERSION,
        "present": controller.run_present,
        "slot_generation": controller._slot_generation,
        "lifecycle_state": controller.lifecycle_state,
        "ready": controller.ready,
        "application_opened": controller.application_opened,
        "accepting_work": controller.accepting_work,
        "allowed_lifecycle_actions": list(controller._LIFECYCLE_ACTIONS.get(controller.lifecycle_state, ())),
    }
    if controller._lifecycle_transition is not None:
        info["lifecycle_transition"] = controller._lifecycle_transition
    return info


async def _realtime_run_document(controller: _ServerController) -> dict[str, JsonValue]:
    """Use the exact portable fields exposed by ``GET /api/v1/run``."""

    await controller.refresh_application_terminal_state()
    info = _run_metadata(controller)
    if (
        not controller.data_plane_lifecycle_stable
        or controller._lifecycle_transition is not None
        or not controller.application_opened
        or not controller.ready
    ):
        return info
    try:
        async with controller.data_plane_read():
            provider = getattr(controller.application, "run_info", None)
            if callable(provider):
                portable = _portable_json(await _await_query(controller, provider()))
                if isinstance(portable, dict):
                    for key in ("run_id", "plan_digest", "name", "backend", "generation", "tick"):
                        if key in portable:
                            info[key] = portable[key]
            else:
                run_id = getattr(controller.application, "run_id", None)
                plan_digest = getattr(controller.application, "plan_digest", None)
                if isinstance(run_id, str):
                    info["run_id"] = run_id
                if isinstance(plan_digest, str):
                    info["plan_digest"] = plan_digest
    except ApiError as exc:
        if exc.code != "data_plane_unavailable":
            raise
    return info


def _realtime_metadata(value: object, generation: int, run_id: str | None) -> dict[str, Any]:
    candidates: list[Mapping[str, object]] = []
    if isinstance(value, Mapping):
        candidates.append(value)
        candidates.extend(item for item in value.values() if isinstance(item, Mapping))

    def first(name: str) -> object | None:
        return next((candidate[name] for candidate in candidates if name in candidate), None)

    tick = first("tick")
    sim_time = first("sim_time_s")
    exact_run_id = first("run_id")
    return {
        "generation": generation,
        "run_id": exact_run_id if type(exact_run_id) is str else run_id,
        "tick": tick if type(tick) is int and tick >= 0 else None,
        "sim_time_s": sim_time if type(sim_time) is float and math.isfinite(sim_time) and sim_time >= 0.0 else None,
    }


def _close_material_output_policy(material: LaunchMaterial) -> None:
    if material.model_credentials is not None:
        material.model_credentials.close()
    policy = material.output_policy
    if isinstance(policy, RunOutputPolicy):
        with suppress(Exception):
            policy.close()


def _sanitized_launch_diagnostics(error: Exception, material: LaunchMaterial) -> list[dict[str, object]]:
    """Detach a small public subset of compiler diagnostics without host paths."""

    raw = getattr(error, "diagnostics", None)
    if not isinstance(raw, (list, tuple)):
        return []
    result: list[dict[str, object]] = []
    for value in raw[:20]:
        code = _diagnostic_value(value, "code")
        message = _diagnostic_value(value, "message")
        path = _diagnostic_value(value, "path")
        if type(code) is not str or re.fullmatch(r"[A-Za-z][A-Za-z0-9_.-]{0,63}", code) is None:
            code = "CONFIG_INVALID"
        if type(message) is not str or not message:
            message = "configuration is invalid"
        message = _bounded_utf8(_scrub_launch_path(message, material), 1024)
        if type(path) is not str or not path:
            path = "$"
        path = _bounded_utf8(_scrub_launch_path(path, material), 512)
        item: dict[str, object] = {"code": code, "message": message, "path": path}
        location = _diagnostic_value(value, "location")
        for field in ("line", "column"):
            candidate = _diagnostic_value(location, field)
            if type(candidate) is int and 1 <= candidate <= 10_000_000:
                item[field] = candidate
        result.append(item)
    return result


def _sanitized_launch_failure(
    error: Exception,
    *,
    phase: str,
    material: LaunchMaterial | None,
) -> tuple[str, dict[str, object]]:
    """Extract one actionable primary failure without retaining the exception."""

    propagated = _exception_attribute(error, "operation_error_result")
    if type(propagated) is dict:
        propagated_message = propagated.get("message")
        propagated_details = propagated.get("details")
        if type(propagated_message) is str and type(propagated_details) is dict:
            copied_details = dict(propagated_details)
            copied_details["phase"] = phase
            return _bounded_utf8(_scrub_launch_path(propagated_message, material), 1024), copied_details

    failures = _exception_attribute(error, "failures")
    primary: object | None = None
    failure_count = 1
    if isinstance(failures, (list, tuple)) and failures:
        primary = failures[0]
        failure_count = min(len(failures), 128)

    raw_message: object
    raw_operation: object | None = None
    raw_cause_type: object
    if primary is not None:
        raw_message = _diagnostic_value(primary, "message")
        raw_operation = _diagnostic_value(primary, "operation")
        raw_cause_type = _diagnostic_value(primary, "error_type")
    else:
        raw_message = _safe_exception_message(error)
        raw_cause_type = _safe_exception_type(error)

    message = raw_message if type(raw_message) is str and raw_message else "Run launch failed."
    message = _bounded_utf8(_scrub_launch_path(message, material), 1024)
    details: dict[str, object] = {"phase": phase, "failure_count": failure_count}
    cause_type = _safe_launch_identifier(raw_cause_type, maximum=128)
    if cause_type is not None:
        details["cause_type"] = cause_type
    operation = _safe_launch_identifier(raw_operation, maximum=128, allow_colon=True)
    if operation is not None:
        details["operation"] = operation
    if primary is not None:
        details["cleanup_failure_count"] = max(0, failure_count - 1)
    return message, details


def _exception_attribute(error: Exception, field: str) -> object:
    try:
        return getattr(error, field, None)
    except BaseException:
        return None


def _safe_exception_message(error: Exception) -> str:
    try:
        rendered = str(error)
        return str.__str__(rendered) if isinstance(rendered, str) else "Run launch failed."
    except BaseException:
        return "Run launch failed."


def _safe_exception_type(error: Exception) -> str:
    try:
        value = type.__getattribute__(type(error), "__name__")
        return str.__str__(value) if isinstance(value, str) else "Exception"
    except BaseException:
        return "Exception"


def _safe_plan_digest(application: object) -> str | None:
    try:
        value = getattr(application, "plan_digest", None)
    except BaseException:
        return None
    return value if type(value) is str and re.fullmatch(r"[0-9a-f]{64}", value) is not None else None


def _application_snapshot_state(snapshot: object) -> str | None:
    value = _diagnostic_value(snapshot, "state")
    if isinstance(value, Enum):
        value = value.value
    return value if type(value) is str else None


def _application_snapshot_available(application: object | None) -> bool:
    if application is None:
        return False
    try:
        return inspect.getattr_static(application, "snapshot", None) is not None
    except (AttributeError, TypeError):
        return False


def _application_failure_identity(snapshot: object) -> tuple[str | None, str | None]:
    failures = _diagnostic_value(snapshot, "failures")
    if not isinstance(failures, (list, tuple)) or not failures:
        return None, None
    failure = next(
        (item for item in failures if _diagnostic_value(item, "fatal") is True),
        failures[0],
    )
    operation = _safe_launch_identifier(
        _diagnostic_value(failure, "operation"),
        maximum=128,
        allow_colon=True,
    )
    error_type = _safe_launch_identifier(
        _diagnostic_value(failure, "error_type"),
        maximum=128,
        allow_colon=True,
    )
    return operation, error_type


def _safe_run_id(application: object | None) -> str | None:
    if application is None:
        return None
    try:
        value = getattr(application, "run_id", None)
    except BaseException:
        return None
    return value if type(value) is str and 1 <= len(value) <= 256 else None


def _safe_launch_identifier(value: object, *, maximum: int, allow_colon: bool = False) -> str | None:
    if type(value) is not str or not 1 <= len(value) <= maximum:
        return None
    pattern = r"[A-Za-z][A-Za-z0-9_.:-]*" if allow_colon else r"[A-Za-z][A-Za-z0-9_.]*"
    return value if re.fullmatch(pattern, value) is not None else None


def _safe_log_name(value: str) -> bool:
    return (
        1 <= len(value) <= 96
        and value[0].isalnum()
        and all(character.isalnum() or character in "_.:-" for character in value)
    )


def _diagnostic_value(value: object, field: str) -> object:
    if isinstance(value, Mapping):
        return value.get(field)
    return getattr(value, field, None)


def _scrub_launch_path(value: str, material: LaunchMaterial | None, *, generic: bool = True) -> str:
    replacements: tuple[tuple[str, str], ...] = ()
    if material is not None and material.model_credentials is not None:
        value = material.model_credentials.redact(value)
    if material is not None:
        replacements = ((str(material.config_path), "<configuration>"),)
    if material is not None and material.staging_dir is not None:
        replacements += ((str(material.staging_dir), "<upload>"),)
    for private, public in replacements:
        value = value.replace(private, public)
    value = re.sub(
        r"(?i)(\b(?:api[_-]?key|access[_-]?token|refresh[_-]?token|token|secret|password|passwd|credential|signature)"
        r"\b\s*(?:=|:)\s*)(?:\"[^\"]*\"|'[^']*'|[^\s,;&]+)",
        r"\1<redacted>",
        value,
    )
    value = re.sub(r"(?i)\b(Bearer|Basic)\s+[A-Za-z0-9._~+/=-]+", r"\1 <redacted>", value)
    value = re.sub(r"(?i)\b([a-z][a-z0-9+.-]*://)[^/@\s]+@", r"\1<redacted>@", value)
    if generic:
        value = re.sub(r"file://(?:localhost)?/[^\s\[\](){}'\";,]+", "<server-path>", value)
        value = re.sub(r"(?<![A-Za-z0-9_.-])/(?:[^\s\[\](){}'\";,]+)", "<server-path>", value)
        value = re.sub(r"\b[A-Za-z]:[\\/][^\s\[\](){}'\";,]+", "<server-path>", value)
    return " ".join(value.split()) or "Run launch failed."


def _bounded_utf8(value: str, maximum: int) -> str:
    payload = value.encode("utf-8", errors="replace")
    if len(payload) <= maximum:
        return value
    return payload[:maximum].decode("utf-8", errors="ignore") or "invalid"


async def _optional_application_call(
    controller: _ServerController,
    method_name: str,
) -> object:
    await _ensure_query_open(controller)
    method = getattr(controller.application, method_name, None)
    if not callable(method):
        raise ApiError(501, "capability_unavailable", f"application.{method_name} is unavailable in this Run")
    return await _invoke_query(controller, method)


async def _application_snapshot(controller: _ServerController) -> object:
    """Read either facade-method or immutable property snapshot contracts."""

    await _ensure_query_open(controller)
    provider = getattr(controller.application, "snapshot", None)
    if provider is None:
        raise ApiError(501, "capability_unavailable", "application.snapshot is unavailable in this Run")
    if callable(provider):
        return await _invoke_query(controller, provider)
    return provider


async def _scenario(controller: _ServerController) -> object:
    scenario = getattr(controller.application, "scenario", None)
    if scenario is None:
        raise ApiError(501, "capability_unavailable", "scenario reads are unavailable in this Run")
    if _scenario_value(scenario, "source") is None or _scenario_value(scenario, "scene") is None:
        raise ApiError(500, "scenario_integrity", "the immutable Scenario is incomplete")
    return scenario


def _scenario_value(scenario: object, section: str) -> object | None:
    if isinstance(scenario, Mapping):
        return scenario.get(section)
    return getattr(scenario, section, None)


def _scenario_digest(scenario: object) -> str:
    digest = _scenario_value(scenario, "digest")
    if type(digest) is not str or not 1 <= len(digest) <= 256:
        raise ApiError(500, "scenario_integrity", "the immutable Scenario digest is invalid")
    return digest


async def _scenario_section_response(controller: _ServerController, section: str) -> JSONResponse:
    scenario = await _scenario(controller)
    value = _scenario_value(scenario, section)
    if value is None:
        raise ApiError(404, "scenario_section_absent", f"Scenario section '{section}' is absent")
    return _json_response({section: _portable_json(value), "digest": _scenario_digest(scenario)})


def _event_field(value: object, name: str) -> object | None:
    return value.get(name) if isinstance(value, Mapping) else getattr(value, name, None)


def _event_sequence(value: object) -> int:
    sequence = _event_field(value, "sequence")
    if type(sequence) is not int or sequence <= 0:
        raise ApiError(501, "portable_codec_unavailable", "plugin event sequence is invalid")
    return sequence


def _scene_command_id(body_value: str | None, header_value: str | None) -> str | None:
    """Resolve the HTTP retry identity into Core's one command identity."""

    header_command_id = header_value
    if header_command_id is not None and re.fullmatch(_SCENE_COMMAND_ID_PATTERN, header_command_id) is None:
        raise ApiError(
            422,
            "invalid_idempotency_key",
            "Idempotency-Key must match the public SceneCommand command_id syntax",
        )
    if body_value is not None and header_command_id is not None and body_value != header_command_id:
        raise ApiError(
            422,
            "command_id_conflict",
            "command_id and Idempotency-Key must be identical when both are supplied",
        )
    return body_value if body_value is not None else header_command_id


async def _scene_command_facade(
    controller: _ServerController,
    method_name: str,
    slot_generation: int | None,
) -> Callable[..., Awaitable[object]]:
    """Return one public scene method after Server-slot and Run checks."""

    controller.require_slot_generation(slot_generation)
    await _ensure_query_open(controller)
    scene = getattr(controller.application, "scene", None)
    method = getattr(scene, method_name, None) if scene is not None else None
    if not callable(method):
        raise ApiError(
            501,
            "capability_unavailable",
            f"scene.{method_name} is unavailable in this Run",
        )
    return cast(Callable[..., Awaitable[object]], method)


class _VisualizationFacade(Protocol):
    async def snapshot(self) -> object: ...

    async def publish(
        self,
        primitives: Sequence[object],
        *,
        event_id: str | None,
        generation: int | None,
        timeout: float | None,
    ) -> object: ...

    async def clear(
        self,
        *,
        layer: str | None,
        group: str | None,
        primitive_id: str | None,
        generation: int | None,
        timeout: float | None,
    ) -> object: ...

    async def metric(
        self,
        series_id: str,
        values: Mapping[str, float],
        *,
        units: Mapping[str, str],
        metadata: Mapping[str, object],
    ) -> object: ...

    async def event(
        self,
        event_id: str,
        message: str,
        *,
        category: str,
        severity: str,
        metadata: Mapping[str, object],
    ) -> object: ...


async def _visualization_facade(controller: _ServerController) -> _VisualizationFacade:
    await _ensure_query_open(controller)
    visualization = getattr(controller.application, "visualization", None)
    required = ("publish", "clear", "metric", "event", "snapshot")
    if visualization is None or any(not callable(getattr(visualization, name, None)) for name in required):
        raise ApiError(501, "capability_unavailable", "visualization is unavailable in this Run")
    return cast(_VisualizationFacade, visualization)


def _visualization_primitive(payload: VisualizationPrimitiveRequest) -> object:
    lifetime = {
        "frame": VisualizationLifetime.frame,
        "steps": lambda: VisualizationLifetime.steps(cast(int, payload.lifetime.step_count)),
        "persistent": VisualizationLifetime.persistent,
        "manual": VisualizationLifetime.manual,
    }[payload.lifetime.mode]()
    common: dict[str, Any] = {
        "layer": payload.layer,
        "group": payload.group,
        "frame_id": payload.frame_id,
        "color_rgba": tuple(payload.color_rgba),
        "size": payload.size,
        "lifetime": lifetime,
        "source": "http",
        "metadata": payload.metadata,
    }
    if payload.kind == "points":
        assert payload.positions_m is not None
        return points(payload.primitive_id, payload.positions_m, **common)
    if payload.kind == "lines":
        assert payload.segments_m is not None
        return lines(payload.primitive_id, payload.segments_m, **common)
    if payload.kind == "poses":
        assert payload.pose_values is not None
        pose_values = tuple((item[:3], item[3:]) for item in payload.pose_values)
        return poses(payload.primitive_id, pose_values, **common)
    if payload.kind == "labels":
        assert payload.positions_m is not None and payload.text is not None
        return labels(payload.primitive_id, payload.positions_m, payload.text, **common)
    if payload.kind == "boxes":
        assert payload.box_values is not None
        box_values = tuple((item[:3], item[3:6], item[6:]) for item in payload.box_values)
        return boxes(payload.primitive_id, box_values, **common)
    assert payload.positions_m is not None
    return trajectory(
        payload.primitive_id,
        payload.positions_m,
        sample_times_s=payload.sample_times_s,
        **common,
    )


def _scene_command_response(value: object) -> JSONResponse:
    encoded = _portable_json(value)
    required = {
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
    if not isinstance(encoded, dict) or set(encoded) != required:
        raise ApiError(500, "scene_command_integrity", "Core returned an invalid scene command settlement")
    payload: dict[str, object] = {"schema": "fastsim-scene-command-result/1", **encoded}
    headers = {
        "X-FastSim-Run-Id": str(encoded["run_id"]),
        "X-FastSim-Generation": str(encoded["generation"]),
        "X-FastSim-Tick": str(encoded["sim_tick"]),
        "X-FastSim-Scene-Sequence": str(encoded["scene_sequence"]),
        "X-FastSim-Command-Id": str(encoded["command_id"]),
    }
    drag_id = encoded["drag_id"]
    if isinstance(drag_id, str):
        headers["X-FastSim-Drag-Id"] = drag_id
    attachment_id = encoded["attachment_id"]
    if isinstance(attachment_id, str):
        headers["X-FastSim-Attachment-Id"] = attachment_id
    return _json_response(payload, headers=headers)


async def _kinematics_facade(
    controller: _ServerController,
    method_name: str,
) -> Callable[..., Awaitable[object]]:
    await _ensure_query_open(controller)
    kinematics = getattr(controller.application, "kinematics", None)
    method = getattr(kinematics, method_name, None) if kinematics is not None else None
    if not callable(method):
        raise ApiError(
            501,
            "kinematics_unavailable",
            f"kinematics.{method_name} is unavailable in this Run",
        )
    return cast(Callable[..., Awaitable[object]], method)


def _raise_kinematics_error(exc: KinematicsSolveError) -> NoReturn:
    code = exc.code.value
    status_by_code = {
        "service_unavailable": 501,
        "solver_not_found": 501,
        "entity_not_found": 404,
        "entity_not_robot": 422,
        "model_unavailable": 422,
        "model_unsupported": 501,
        "stale_generation": 409,
        "state_unavailable": 503,
        "request_conflict": 409,
        "capacity_exhausted": 429,
        "timeout": 504,
        "cancelled": 409,
        "provider_failure": 500,
        "closed": 503,
    }
    details: dict[str, JsonValue] = {}
    if exc.request_id is not None:
        details["request_id"] = exc.request_id
    if exc.run_id is not None:
        details["run_id"] = exc.run_id
    if exc.generation is not None:
        details["generation"] = exc.generation
    if exc.entity_id is not None:
        details["entity_id"] = exc.entity_id
    raise ApiError(
        status_by_code.get(code, 500),
        f"kinematics_{code}",
        exc.message,
        details=details or None,
    ) from None


async def _optional_read(
    controller: _ServerController,
    facade_name: str,
    method_name: str,
    *args: object,
) -> object:
    _require_planning_reads(controller)
    await _ensure_query_open(controller)
    facade = getattr(controller.application, facade_name, None)
    method = getattr(facade, method_name, None) if facade is not None else None
    if not callable(method):
        raise ApiError(
            501,
            "capability_unavailable",
            f"{facade_name}.{method_name} is unavailable in this Run",
        )
    effective_args = () if args == (None,) else args
    return await _invoke_query(controller, method, *effective_args)


async def _call_with_query_timeout(
    controller: _ServerController,
    method: Callable[..., object],
    timeout_s: float | None,
) -> object:
    timeout = _query_timeout(controller, timeout_s)
    async with asyncio.timeout(timeout):
        try:
            inspect.signature(method).bind(timeout)
        except (TypeError, ValueError):
            return await _maybe_await(method())
        return await _maybe_await(method(timeout))


async def _call_entity_query(
    controller: _ServerController,
    method: Callable[..., object],
    entity_id: str,
    timeout_s: float | None,
) -> object:
    timeout = _query_timeout(controller, timeout_s)
    async with asyncio.timeout(timeout):
        try:
            inspect.signature(method).bind(entity_id, timeout)
        except (TypeError, ValueError):
            return await _maybe_await(method(entity_id))
        return await _maybe_await(method(entity_id, timeout))


async def _invoke_frame_transform(
    controller: _ServerController,
    method: Callable[..., object],
    first_frame: str,
    second_frame: str,
    *,
    generation: int | None,
) -> object:
    async with asyncio.timeout(controller.settings.query_timeout_s):
        if generation is None:
            return await _maybe_await(method(first_frame, second_frame))
        try:
            inspect.signature(method).bind(first_frame, second_frame, generation=generation)
        except (TypeError, ValueError):
            raise ApiError(
                501,
                "capability_unavailable",
                "generation-constrained frame lookup is unavailable in this Run",
            ) from None
        return await _maybe_await(method(first_frame, second_frame, generation=generation))


def _query_timeout(controller: _ServerController, value: float | None) -> float:
    if value is None:
        return controller.settings.query_timeout_s
    if not math.isfinite(value) or not 0.0 < value <= 3600.0:
        raise ApiError(422, "invalid_request", "timeout_s must be finite and between 0 and 3600 seconds")
    return min(value, controller.settings.query_timeout_s)


async def _await_query(controller: _ServerController, value: object) -> object:
    async with asyncio.timeout(controller.settings.query_timeout_s):
        return await _maybe_await(value)


async def _invoke_query(
    controller: _ServerController,
    method: Callable[..., object],
    *args: object,
) -> object:
    async with asyncio.timeout(controller.settings.query_timeout_s):
        return await _maybe_await(method(*args))


async def _ensure_query_open(controller: _ServerController, *, allow_draining: bool = False) -> None:
    await _await_query(controller, controller.ensure_application_open(allow_draining=allow_draining))


def _require_planning_reads(controller: _ServerController) -> None:
    if not controller.planning_reads_enabled:
        raise ApiError(
            501,
            "planning_reads_disabled",
            "planning scene, frame, and geometry reads are disabled for this server",
        )


@asynccontextmanager
async def _binary_slot(controller: _ServerController) -> AsyncIterator[None]:
    if not await controller.try_enter_binary():
        raise ApiError(
            429,
            "binary_request_capacity_exhausted",
            "the binary response concurrency limit is exhausted",
        )
    try:
        yield
    finally:
        await controller.leave_binary()


def _filter_identifiers(values: list[str] | None, field_name: str) -> tuple[str, ...]:
    if values is None:
        return ()
    if len(values) > _QUERY_ITEM_LIMIT:
        raise ApiError(422, "invalid_request", f"{field_name} contains more than {_QUERY_ITEM_LIMIT} items")
    canonical: set[str] = set()
    for value in values:
        if type(value) is not str or re.fullmatch(_ENTITY_PATTERN, value) is None:
            raise ApiError(422, "invalid_request", f"{field_name} contains an invalid identifier")
        canonical.add(value)
    return tuple(sorted(canonical))


_EnumT = TypeVar("_EnumT", bound=Enum)


def _filter_enums(
    values: list[str] | None,
    enum_type: type[_EnumT],
    field_name: str,
) -> tuple[_EnumT, ...]:
    if values is None:
        return ()
    if len(values) > _QUERY_ITEM_LIMIT:
        raise ApiError(422, "invalid_request", f"{field_name} contains more than {_QUERY_ITEM_LIMIT} items")
    choices = tuple(str(item.value) for item in enum_type)
    canonical: set[_EnumT] = set()
    for value in values:
        try:
            canonical.add(enum_type(value))
        except (TypeError, ValueError):
            raise ApiError(
                422,
                "invalid_request",
                f"{field_name} contains an unsupported value",
                choices=choices,
            ) from None
    return tuple(sorted(canonical, key=lambda item: str(item.value)))


def _scene_query(
    *,
    entity_id: list[str] | None,
    link_id: list[str] | None,
    kind: list[str] | None,
    enabled: bool | None,
) -> SceneQuery | None:
    try:
        query = SceneQuery(
            entity_ids=_filter_identifiers(entity_id, "entity_id"),
            link_ids=_filter_identifiers(link_id, "link_id"),
            kinds=_filter_identifiers(kind, "kind"),
            enabled=enabled,
        )
    except ApiError:
        raise
    except (TypeError, ValueError):
        raise ApiError(422, "invalid_request", "scene filters are invalid") from None
    return None if query == SceneQuery() else query


def _frame_query(
    *,
    frame_id: list[str] | None,
    entity_id: list[str] | None,
    kind: list[str] | None,
) -> FrameQuery | None:
    try:
        query = FrameQuery(
            frame_ids=_filter_identifiers(frame_id, "frame_id"),
            entity_ids=_filter_identifiers(entity_id, "entity_id"),
            kinds=_filter_enums(kind, FrameKind, "kind"),
        )
    except ApiError:
        raise
    except (TypeError, ValueError):
        raise ApiError(422, "invalid_request", "frame filters are invalid") from None
    return None if query == FrameQuery() else query


def _geometry_query(
    *,
    entity_id: list[str] | None,
    motion_class: list[str] | None,
    collision_layer: list[str] | None,
    purpose: list[str] | None,
    representation: list[str] | None,
) -> GeometryQuery | None:
    try:
        query = GeometryQuery(
            entity_ids=_filter_identifiers(entity_id, "entity_id"),
            motion_classes=_filter_enums(motion_class, GeometryMotionClass, "motion_class"),
            collision_layers=_filter_identifiers(collision_layer, "collision_layer"),
            purposes=_filter_enums(purpose, GeometryPurpose, "purpose"),
            representations=_filter_enums(representation, GeometryRepresentation, "representation"),
        )
    except ApiError:
        raise
    except (TypeError, ValueError):
        raise ApiError(422, "invalid_request", "geometry filters are invalid") from None
    return None if query == GeometryQuery() else query


def _geometry_representation(value: str | None) -> GeometryRepresentation | None:
    if value is None:
        return None
    try:
        return GeometryRepresentation(value)
    except (TypeError, ValueError):
        raise ApiError(
            422,
            "invalid_request",
            "representation is unsupported",
            choices=tuple(item.value for item in GeometryRepresentation),
        ) from None


def _resource_span(
    total: int,
    *,
    offset: int,
    length: int | None,
    range_header: str | None,
) -> tuple[int, int, bool]:
    invalid_headers = {"Content-Range": f"bytes */{total}"}

    def invalid() -> NoReturn:
        raise ApiError(
            416,
            "invalid_resource_range",
            "geometry byte range is outside the resource",
            headers=invalid_headers,
        )

    if total <= 0:
        invalid()
    if range_header is None:
        if offset >= total:
            invalid()
        span_length = min(total - offset, _GEOMETRY_RANGE_LIMIT_BYTES) if length is None else length
        if span_length <= 0 or offset + span_length > total:
            invalid()
        return offset, span_length, False

    match = re.fullmatch(r"bytes=(\d*)-(\d*)", range_header)
    if match is None or "," in range_header:
        invalid()
    raw_start, raw_end = match.groups()
    if not raw_start and not raw_end:
        invalid()
    if raw_start:
        start = int(raw_start)
        if start >= total:
            invalid()
        end = total - 1 if not raw_end else int(raw_end)
        if end < start or end >= total:
            invalid()
    else:
        suffix = int(raw_end)
        if suffix <= 0:
            invalid()
        span = min(suffix, total)
        start = total - span
        end = total - 1
    span_length = end - start + 1
    if span_length > _GEOMETRY_RANGE_LIMIT_BYTES:
        invalid()
    return start, span_length, True


def _required_artifact_generation(value: int | None) -> int:
    if value is None:
        raise ApiError(
            409,
            "slot_generation_required",
            "Run artifact reads require X-FastSim-Slot-Generation",
        )
    return value


def _raise_artifact_error(error: ArtifactStoreError) -> NoReturn:
    raise ApiError(error.status_code, error.code, error.message) from None


def _artifact_span(total: int, *, range_header: str | None, max_bytes: int) -> tuple[int, int, bool]:
    invalid_headers = {"Content-Range": f"bytes */{total}", "Accept-Ranges": "bytes"}

    def invalid() -> NoReturn:
        raise ApiError(
            416,
            "invalid_artifact_range",
            "the requested artifact byte range is unavailable",
            headers=invalid_headers,
        )

    if total <= 0 or total > max_bytes:
        raise ApiError(413, "artifact_too_large", "the requested Run artifact exceeds the byte limit")
    if range_header is None:
        return 0, total, False
    match = re.fullmatch(r"bytes=(\d*)-(\d*)", range_header)
    if match is None or "," in range_header:
        invalid()
    raw_start, raw_end = match.groups()
    if not raw_start and not raw_end:
        invalid()
    if raw_start:
        start = int(raw_start)
        if start >= total:
            invalid()
        end = total - 1 if not raw_end else int(raw_end)
        if end < start or end >= total:
            invalid()
    else:
        suffix = int(raw_end)
        if suffix <= 0:
            invalid()
        span = min(suffix, total)
        start = total - span
        end = total - 1
    length = end - start + 1
    if length > max_bytes:
        invalid()
    return start, length, True


def _artifact_headers(artifact: OpenArtifact, generation: int, *, response_length: int) -> dict[str, str]:
    descriptor = artifact.descriptor
    basename = descriptor.name.rsplit("/", 1)[-1]
    return {
        "Accept-Ranges": "bytes",
        "Cache-Control": "no-store",
        "Content-Disposition": f'attachment; filename="{basename}"',
        "Content-Length": str(response_length),
        "X-Content-Type-Options": "nosniff",
        "X-FastSim-Artifact-Name": descriptor.name,
        "X-FastSim-Slot-Generation": str(generation),
        "X-FastSim-Total-Bytes": str(descriptor.size_bytes),
    }


def _metadata_integer(metadata: Mapping[str, JsonValue], field_name: str) -> int:
    value = metadata.get(field_name)
    if type(value) is not int or value < 0:
        raise ApiError(500, "geometry_integrity", f"geometry resource {field_name} is invalid")
    return value


def _metadata_header(metadata: Mapping[str, JsonValue], field_name: str) -> str:
    value = metadata.get(field_name)
    if type(value) not in {str, int}:
        raise ApiError(500, "geometry_integrity", f"geometry resource {field_name} is invalid")
    text = str(value)
    if not text or len(text) > 1024 or any(ord(character) < 32 or ord(character) >= 127 for character in text):
        raise ApiError(500, "geometry_integrity", f"geometry resource {field_name} is invalid")
    return text


def _geometry_headers(metadata: Mapping[str, JsonValue]) -> dict[str, str]:
    return {
        "X-FastSim-Geometry-Id": _metadata_header(metadata, "geometry_id"),
        "X-FastSim-Resource-Id": _metadata_header(metadata, "resource_id"),
        "X-FastSim-Representation": _metadata_header(metadata, "representation"),
        "X-FastSim-Geometry-Format": _metadata_header(metadata, "format"),
        "X-FastSim-Generation": _metadata_header(metadata, "generation"),
        "X-FastSim-Catalog-Revision": _metadata_header(metadata, "catalog_revision"),
        "X-FastSim-Geometry-Revision": _metadata_header(metadata, "geometry_revision"),
        "X-FastSim-Content-SHA256": _metadata_header(metadata, "sha256"),
        "X-FastSim-Total-Bytes": _metadata_header(metadata, "byte_size"),
    }


def _camera_headers(frame: RgbFrame, requested_entity_id: str) -> dict[str, str]:
    headers = {
        "Cache-Control": "no-store",
        "X-FastSim-Entity-Id": frame.entity_id or requested_entity_id,
        "X-FastSim-Width": str(frame.width),
        "X-FastSim-Height": str(frame.height),
        "X-FastSim-Generation": str(frame.generation),
        "X-FastSim-Tick": str(frame.tick),
        "X-FastSim-DType": "uint8",
        "X-FastSim-Encoding": "rgb24",
        "X-FastSim-Shape": f"{frame.height},{frame.width},3",
    }
    if frame.run_id is not None:
        headers["X-FastSim-Run-Id"] = frame.run_id
    if frame.sim_time_s is not None:
        headers["X-FastSim-Sim-Time-S"] = repr(frame.sim_time_s)
    return headers


def _require_frame_entity(actual: str | None, requested: str, kind: str) -> None:
    if actual is not None and actual != requested:
        raise ApiError(500, f"{kind}_integrity", f"{kind} response identity does not match the request")


def _particle_fluid_frame(value: object) -> ParticleFluidFrame:
    normalized = normalize_particle_fluid(value)
    if normalized is not None:
        frame = normalized
    elif type(value) is dict and {"data", "particle_count", "generation", "tick", "sim_time_s"} <= set(value) <= {
        "data",
        "particle_count",
        "generation",
        "tick",
        "sim_time_s",
        "run_id",
        "entity_id",
    }:
        frame = ParticleFluidFrame(
            data=value["data"],
            particle_count=value["particle_count"],
            generation=value["generation"],
            tick=value["tick"],
            sim_time_s=value["sim_time_s"],
            run_id=value.get("run_id"),
            entity_id=value.get("entity_id"),
        )
    else:
        raise ApiError(501, "portable_codec_unavailable", "particle-fluid state has no float64 codec")
    if type(frame.data) is not bytes:
        raise ApiError(501, "portable_codec_unavailable", "particle-fluid data is not immutable bytes")
    if type(frame.particle_count) is not int or frame.particle_count <= 0:
        raise ApiError(501, "portable_codec_unavailable", "particle-fluid count is invalid")
    if type(frame.generation) is not int or frame.generation <= 0:
        raise ApiError(501, "portable_codec_unavailable", "particle-fluid generation is invalid")
    if type(frame.tick) is not int or frame.tick < 0:
        raise ApiError(501, "portable_codec_unavailable", "particle-fluid tick is invalid")
    if type(frame.sim_time_s) is not float or not math.isfinite(frame.sim_time_s) or frame.sim_time_s < 0.0:
        raise ApiError(501, "portable_codec_unavailable", "particle-fluid simulation time is invalid")
    _validate_frame_identity(frame.run_id, frame.entity_id, "particle-fluid")
    expected = frame.particle_count * 3 * 8 * 2
    if len(frame.data) != expected or expected > _GEOMETRY_RANGE_LIMIT_BYTES:
        raise ApiError(501, "portable_codec_unavailable", "particle-fluid byte count is invalid")
    return frame


def _deformable_frame(value: object) -> DeformableFrame:
    normalized = normalize_deformable(value)
    if normalized is not None:
        frame = normalized
    elif type(value) is dict and {"data", "node_count", "generation", "tick", "sim_time_s"} <= set(value) <= {
        "data",
        "node_count",
        "generation",
        "tick",
        "sim_time_s",
        "run_id",
        "entity_id",
    }:
        frame = DeformableFrame(
            data=value["data"],
            node_count=value["node_count"],
            generation=value["generation"],
            tick=value["tick"],
            sim_time_s=value["sim_time_s"],
            run_id=value.get("run_id"),
            entity_id=value.get("entity_id"),
        )
    else:
        raise ApiError(501, "portable_codec_unavailable", "deformable state has no float64 codec")
    if type(frame.data) is not bytes:
        raise ApiError(501, "portable_codec_unavailable", "deformable data is not immutable bytes")
    if type(frame.node_count) is not int or frame.node_count <= 0:
        raise ApiError(501, "portable_codec_unavailable", "deformable node count is invalid")
    if type(frame.generation) is not int or frame.generation <= 0:
        raise ApiError(501, "portable_codec_unavailable", "deformable generation is invalid")
    if type(frame.tick) is not int or frame.tick < 0:
        raise ApiError(501, "portable_codec_unavailable", "deformable tick is invalid")
    if type(frame.sim_time_s) is not float or not math.isfinite(frame.sim_time_s) or frame.sim_time_s < 0.0:
        raise ApiError(501, "portable_codec_unavailable", "deformable simulation time is invalid")
    _validate_frame_identity(frame.run_id, frame.entity_id, "deformable")
    expected = frame.node_count * 3 * 8 * 2
    if len(frame.data) != expected or expected > _GEOMETRY_RANGE_LIMIT_BYTES:
        raise ApiError(501, "portable_codec_unavailable", "deformable byte count is invalid")
    return frame


async def _maybe_await(value: object) -> object:
    if inspect.isawaitable(value):
        return await value
    return value


async def _drain_owned_task(
    task: asyncio.Task[Any],
    pending_cancellation: asyncio.CancelledError | None,
) -> asyncio.CancelledError | None:
    """Delay caller cancellation until non-interruptible owned work is terminal."""

    while not task.done():
        try:
            await asyncio.shield(task)
        except asyncio.CancelledError as error:
            pending_cancellation = error
        except BaseException:
            break
    return pending_cancellation


async def _call_cleanup(method: Callable[..., object], timeout_s: float) -> object:
    """Call a public bounded cleanup method while retaining injectable fakes."""

    async with asyncio.timeout(timeout_s):
        try:
            inspect.signature(method).bind(timeout_s)
        except (TypeError, ValueError):
            return await _maybe_await(method())
        return await _maybe_await(method(timeout_s))


async def _call_with_optional_timeout(method: Callable[..., object], timeout_s: float) -> object:
    """Use the public deadline parameter while retaining small injectable fakes."""

    async with asyncio.timeout(timeout_s):
        try:
            inspect.signature(method).bind(timeout_s)
        except (TypeError, ValueError):
            return await _maybe_await(method())
        return await _maybe_await(method(timeout_s))


async def _run_control_operation(
    controller: _ServerController,
    context: OperationContext,
    operation: object,
    timeout_s: float,
    *,
    kind: str,
) -> dict[str, object]:
    cancel = getattr(operation, "cancel", None)
    result = getattr(operation, "result", None)
    release = getattr(operation, "release", None)
    status = getattr(operation, "status", None)
    if not callable(cancel) or not callable(result):
        raise RuntimeError("application returned an invalid control operation")

    async def bounded_cancel() -> object:
        return await cancel(controller.settings.shutdown_timeout_s)

    await context.attach_cancel(bounded_cancel)
    if callable(status):

        async def status_view() -> dict[str, object]:
            async with controller.application_read():
                portable = _portable_json(await status())
                return dict(portable) if isinstance(portable, dict) else {"value": portable}

        context.attach_status(status_view)

    try:
        try:
            terminal_result = await result(timeout_s)
        except TimeoutError:
            with suppress(Exception):
                await bounded_cancel()
            with suppress(Exception):
                await result(controller.settings.shutdown_timeout_s)
            raise
        application_operation_id = getattr(operation, "operation_id", None)
        if (
            not isinstance(application_operation_id, str)
            or not 1 <= len(application_operation_id) <= 256
            or not all(character.isalnum() or character in "_.:-" for character in application_operation_id)
        ):
            raise RuntimeError("application returned an invalid operation identity")
        summary = chunk_result_summary(terminal_result)
        if context.cancellation_requested and (context.cancellation_succeeded or summary.get("status") == "cancelled"):
            context.mark_cancelled()
        await controller.emit_log(
            level="info",
            source="control",
            event=f"{kind}.completed",
            message=f"FastSim {kind} operation completed with status '{summary.get('status', 'completed')}'.",
            run_id=_safe_run_id(controller.current_application),
        )
        return {"application_operation_id": application_operation_id, **summary}
    except BaseException as error:
        if isinstance(error, Exception):
            failure_message, _ = _sanitized_launch_failure(
                error,
                phase="open",
                material=controller._active_launch_material,
            )
        else:
            failure_message = f"FastSim {kind} operation failed."
        await controller.emit_log(
            level="error",
            source="control",
            event=f"{kind}.failed",
            message=failure_message,
            run_id=_safe_run_id(controller.current_application),
        )
        raise
    finally:
        if callable(release):
            async with asyncio.timeout(controller.settings.shutdown_timeout_s):
                await _maybe_await(release())


def _control_tracks(payload: PhysicalTracksRequest) -> tuple[ControlTrack, ...]:
    return tuple(
        ControlTrack(
            track_id=f"http-track-{index:02d}",
            resource=ActuatorResource(EntityId(track.entity_id), ResourceGroupId(track.resource_group)),
            controller=ControllerId(track.controller),
            command_space=CommandSpaceId(track.command_space),
            frames=tuple(
                ControlFrame(
                    time_from_start_s=frame.time_from_start_s,
                    axes=tuple(frame.axes),
                    values=tuple(frame.values),
                    units=tuple(frame.units),
                    frame=frame.frame,
                )
                for frame in track.frames
            ),
            interpolation=InterpolationMode(track.interpolation),
            semantics=track.semantics,
        )
        for index, track in enumerate(payload.tracks)
    )


def _operation_response(view: Mapping[str, object], *, duplicate: bool) -> JSONResponse:
    return _json_response(
        {**view, "duplicate": duplicate},
        status=202,
        headers={"Location": f"/api/v1/operations/{view['operation_id']}"},
    )


def _catalog_response(
    value: object,
    collection_key: str,
    *,
    offset: int,
    limit: int,
) -> JSONResponse:
    known_page = encode_catalog_page(value, offset=offset, limit=limit)
    if known_page is not NOT_HANDLED:
        assert isinstance(known_page, dict)
        return _json_response(known_page)

    if isinstance(value, Mapping):
        collection_keys = ("entities", "links", "articulations") if collection_key == "entities" else (collection_key,)
        result: dict[str, object] = {}
        totals: dict[str, int] = {}
        next_offsets: dict[str, int | None] = {}
        for key, item in value.items():
            if key in collection_keys:
                continue
            result[str(key)] = _portable_json(item)
        for key in collection_keys:
            raw = value.get(key, ())
            if not isinstance(raw, (list, tuple)):
                raise ApiError(501, "portable_codec_unavailable", f"catalog field '{key}' is not a sequence")
            page = raw[offset : offset + limit]
            total = len(raw)
            result[key] = [_portable_json(item) for item in page]
            totals[key] = total
            candidate = offset + len(page)
            next_offsets[key] = candidate if candidate < total else None
        result["offset"] = offset
        result["limit"] = limit
        if collection_key == "entities":
            result["pagination"] = {
                "offset": offset,
                "limit": limit,
                "total": totals,
                "next_offset": next_offsets,
            }
            result.pop("offset", None)
            result.pop("limit", None)
        else:
            result["total"] = totals[collection_key]
            result["next_offset"] = next_offsets[collection_key]
        return _json_response(result)

    if not isinstance(value, (list, tuple)):
        raise ApiError(501, "portable_codec_unavailable", "catalog is not a bounded public sequence")
    page = value[offset : offset + limit]
    total = len(value)
    candidate = offset + len(page)
    return _json_response(
        {
            collection_key: [_portable_json(item) for item in page],
            "offset": offset,
            "limit": limit,
            "total": total,
            "next_offset": candidate if candidate < total else None,
        }
    )


def _idempotency_key(value: str | None) -> str | None:
    try:
        return validate_idempotency_key(value)
    except ValueError as exc:
        raise ApiError(422, "invalid_idempotency_key", str(exc)) from None


def _raise_registry_error(exc: Exception) -> NoReturn:
    if isinstance(exc, OperationNotFoundError):
        raise ApiError(404, exc.code, "the operation does not exist or has expired") from None
    if isinstance(exc, OperationNotCancellableError):
        raise ApiError(409, exc.code, "this operation cannot be cancelled safely") from None
    if isinstance(exc, IdempotencyConflictError):
        raise ApiError(409, exc.code, "the idempotency key is already bound to another request") from None
    if isinstance(exc, RegistryFullError):
        raise ApiError(503, exc.code, "the operation registry is at capacity") from None
    if isinstance(exc, RegistryClosedError):
        raise ApiError(503, exc.code, "the server is shutting down") from None
    raise exc


def _public_query_error(
    exc: SceneQueryError | FrameQueryError | SceneGeometryError | SimulationQueryError,
) -> tuple[int, str, str]:
    """Map public query categories without leaking provider diagnostics."""

    raw_code = exc.code.value if type(exc) is SimulationQueryError else exc.code
    code = str(raw_code)
    if type(exc) is SimulationQueryError:
        status_by_code = {
            "closed": 503,
            "integrity": 500,
            "invalid_request": 422,
            "not_found": 404,
            "payload_too_large": 413,
            "stale_generation": 409,
            "timeout": 504,
            "unavailable": 503,
            "unsupported": 501,
        }
        status = status_by_code.get(code, 500)
        return status, f"simulation_{code}", "the simulation query could not be completed"

    status_by_code = {
        "SERVICE_ACCESS_DENIED": 403,
        "SERVICE_REVOKED": 503,
        "STALE_GENERATION": 409,
        "ENTITY_NOT_FOUND": 404,
        "ENTITY_OUT_OF_SCOPE": 403,
        "FRAME_NOT_FOUND": 404,
        "FRAME_DISCONNECTED": 409,
        "GEOMETRY_NOT_FOUND": 404,
        "REPRESENTATION_UNAVAILABLE": 501,
        "GEOMETRY_HASH_MISMATCH": 500,
        "DELTA_RESYNC_REQUIRED": 409,
        "RESOURCE_LEASE_REVOKED": 409,
        "PLANNING_INPUT_STALE": 409,
    }
    if type(exc) is SceneQueryError:
        namespace = "scene"
    elif type(exc) is FrameQueryError:
        namespace = "frame"
    else:
        namespace = "geometry"
    stable_code = code.lower()
    return (
        status_by_code.get(code, 500),
        f"{namespace}_{stable_code}",
        f"the {namespace} query could not be completed",
    )


def _portable_json(
    value: object,
    *,
    _depth: int = 0,
    _budget: list[int] | None = None,
    _byte_budget: list[int] | None = None,
) -> JsonValue:
    """Validate an already-portable value without reflecting backend objects."""

    if _depth > 24:
        raise ApiError(501, "portable_codec_unavailable", "the public value exceeds the codec depth")
    budget = _budget if _budget is not None else [1_000_000]
    byte_budget = _byte_budget if _byte_budget is not None else [MAX_PORTABLE_JSON_BYTES]
    budget[0] -= 1
    if budget[0] < 0:
        raise ApiError(413, "payload_too_large", "the public value exceeds the response size limit")
    try:
        known = encode_known_public(value)
    except PublicPayloadTooLargeError:
        raise ApiError(413, "payload_too_large", "the public value exceeds the response size limit") from None
    except PublicCodecError as exc:
        raise ApiError(501, "portable_codec_unavailable", str(exc)) from None
    if known is not NOT_HANDLED:
        return _portable_json(
            known,
            _depth=_depth + 1,
            _budget=budget,
            _byte_budget=byte_budget,
        )
    if value is None:
        _consume_portable_bytes(byte_budget, 4)
        return None
    if isinstance(value, str):
        _consume_portable_string(byte_budget, value)
        return value
    if isinstance(value, bool):
        _consume_portable_bytes(byte_budget, 4 if value else 5)
        return value
    if isinstance(value, int):
        _consume_portable_bytes(byte_budget, len(str(value).encode("ascii")))
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ApiError(501, "portable_codec_unavailable", "the public value contains a non-finite number")
        _consume_portable_bytes(byte_budget, len(repr(value).encode("ascii")))
        return value
    if isinstance(value, Enum):
        return _portable_json(
            value.value,
            _depth=_depth + 1,
            _budget=budget,
            _byte_budget=byte_budget,
        )
    if type(value) is dict:
        result: dict[str, JsonValue] = {}
        if len(value) > 100_000:
            raise ApiError(413, "payload_too_large", "the public value exceeds the response size limit")
        _consume_portable_bytes(byte_budget, 2 + max(0, len(value) - 1))
        for key, item in value.items():
            if not isinstance(key, str) or not 1 <= len(key) <= 256:
                raise ApiError(501, "portable_codec_unavailable", "the public mapping has an invalid key")
            _consume_portable_string(byte_budget, key)
            _consume_portable_bytes(byte_budget, 1)
            result[key] = _portable_json(
                item,
                _depth=_depth + 1,
                _budget=budget,
                _byte_budget=byte_budget,
            )
        return result
    if isinstance(value, (list, tuple)):
        if len(value) > 100_000:
            raise ApiError(413, "payload_too_large", "the public value exceeds the response size limit")
        _consume_portable_bytes(byte_budget, 2 + max(0, len(value) - 1))
        return [
            _portable_json(
                item,
                _depth=_depth + 1,
                _budget=budget,
                _byte_budget=byte_budget,
            )
            for item in value
        ]
    raise ApiError(
        501,
        "portable_codec_unavailable",
        "this public value has no fastsim-http/1 codec",
    )


def _consume_portable_string(remaining: list[int], value: str) -> None:
    if len(value.encode("utf-8")) > MAX_PORTABLE_STRING_BYTES:
        raise ApiError(413, "payload_too_large", "the public value contains an oversized string")
    _consume_portable_bytes(
        remaining,
        len(json.dumps(value, ensure_ascii=False).encode("utf-8")),
    )


def _consume_portable_bytes(remaining: list[int], amount: int) -> None:
    remaining[0] -= amount
    if remaining[0] < 0:
        raise ApiError(413, "payload_too_large", "the public value exceeds the response size limit")


def _rgb_frame(value: object) -> RgbFrame:
    public_frame = normalize_rgb_frame(value)
    if public_frame is not None:
        frame = public_frame
    elif type(value) is RgbFrame:
        frame = value
    elif type(value) is dict:
        required = {"data", "width", "height", "generation", "tick"}
        allowed = required | {"run_id", "entity_id", "sim_time_s"}
        if not required <= set(value) <= allowed:
            raise ApiError(501, "portable_codec_unavailable", "camera frame fields are invalid")
        frame = RgbFrame(
            data=value["data"],
            width=value["width"],
            height=value["height"],
            generation=value["generation"],
            tick=value["tick"],
            run_id=value.get("run_id"),
            entity_id=value.get("entity_id"),
            sim_time_s=value.get("sim_time_s"),
        )
    else:
        raise ApiError(501, "portable_codec_unavailable", "camera frame has no RGB24 codec") from None
    if not isinstance(frame.data, bytes):
        raise ApiError(501, "portable_codec_unavailable", "camera data is not packed bytes")
    if isinstance(frame.width, bool) or not isinstance(frame.width, int) or not 1 <= frame.width <= 16_384:
        raise ApiError(501, "portable_codec_unavailable", "camera width is invalid")
    if isinstance(frame.height, bool) or not isinstance(frame.height, int) or not 1 <= frame.height <= 16_384:
        raise ApiError(501, "portable_codec_unavailable", "camera height is invalid")
    if type(frame.generation) is not int or frame.generation < 0:
        raise ApiError(501, "portable_codec_unavailable", "camera generation is invalid")
    if type(frame.tick) is not int or frame.tick < 0:
        raise ApiError(501, "portable_codec_unavailable", "camera tick is invalid")
    if frame.sim_time_s is not None and (
        type(frame.sim_time_s) is not float or not math.isfinite(frame.sim_time_s) or frame.sim_time_s < 0.0
    ):
        raise ApiError(501, "portable_codec_unavailable", "camera simulation time is invalid")
    _validate_frame_identity(frame.run_id, frame.entity_id, "camera")
    if len(frame.data) != frame.width * frame.height * 3:
        raise ApiError(501, "portable_codec_unavailable", "camera RGB24 byte count is invalid")
    if len(frame.data) > MAX_PNG_BYTES:
        raise ApiError(501, "portable_codec_unavailable", "camera frame exceeds the response bound")
    return frame


def _validate_frame_identity(run_id: str | None, entity_id: str | None, kind: str) -> None:
    for field_name, value in (("run_id", run_id), ("entity_id", entity_id)):
        if value is not None and (type(value) is not str or re.fullmatch(_ENTITY_PATTERN, value) is None):
            raise ApiError(
                501,
                "portable_codec_unavailable",
                f"{kind} {field_name} is invalid",
            )


def _json_response(
    payload: Mapping[str, object],
    *,
    status: int = 200,
    headers: Mapping[str, str] | None = None,
) -> JSONResponse:
    response_headers = {"Cache-Control": "no-store"}
    if headers:
        response_headers.update(headers)
    performance = current_collector()
    if performance is not None and performance.active:
        with performance.measure("http_serialize"):
            response = JSONResponse(content=dict(payload), status_code=status, headers=response_headers)
    else:
        response = JSONResponse(content=dict(payload), status_code=status, headers=response_headers)
    if len(response.body) > MAX_PORTABLE_JSON_BYTES:
        raise ApiError(413, "payload_too_large", "the JSON response exceeds the hard byte limit")
    return response


def _error_response(
    request: Request,
    status: int,
    code: str,
    message: str,
    *,
    choices: Sequence[str] = (),
    details: Mapping[str, JsonValue] | None = None,
    headers: Mapping[str, str] | None = None,
) -> JSONResponse:
    request_id = getattr(request.state, "request_id", "unknown")
    error: dict[str, object] = {
        "code": code,
        "message": message,
        "retryable": status == 429 or status >= 500 and status != 501,
    }
    if choices:
        error["choices"] = list(choices)
    if details:
        error["details"] = dict(details)
    return _json_response(
        {
            "schema": "fastsim-http-error/1",
            "request_id": request_id,
            "error": error,
        },
        status=status,
        headers=headers,
    )


__all__ = ("API_VERSION", "ApiError", "create_http_app")
