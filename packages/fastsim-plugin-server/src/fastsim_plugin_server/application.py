"""FastAPI transport for the public FastSimApplication contract."""

from __future__ import annotations

import asyncio
import inspect
import json
import math
from collections.abc import AsyncIterator, Awaitable, Callable, Mapping, Sequence
from contextlib import asynccontextmanager, suppress
from enum import Enum
from typing import Annotated, NoReturn

from fastapi import Body, FastAPI, Header, Path, Query, Request
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse, Response
from fastsim.api import FrameQueryError, SceneGeometryError, SceneQueryError, SimulationQueryError
from fastsim.control import (
    ActuatorResource,
    CommandSpaceId,
    ControlFrame,
    ControllerId,
    ControlTrack,
    InterpolationMode,
    ResourceGroupId,
)
from fastsim.runtime import EntityId
from starlette.exceptions import HTTPException as StarletteHttpException

from .codecs import (
    MAX_PORTABLE_JSON_BYTES,
    MAX_PORTABLE_STRING_BYTES,
    NOT_HANDLED,
    PublicCodecError,
    PublicPayloadTooLargeError,
    chunk_result_summary,
    encode_known_public,
    normalize_rgb_frame,
)
from .contract import FastSimApplicationProtocol, JsonValue, RgbFrame, ServerSettings
from .gateway import HttpGateway
from .models import EmptyRequest, JointPathRequest, PhysicalTracksRequest, StepRequest, validate_idempotency_key
from .operations import (
    IdempotencyConflictError,
    OperationContext,
    OperationNotCancellableError,
    OperationNotFoundError,
    OperationRegistry,
    RegistryClosedError,
    RegistryFullError,
    request_fingerprint,
)

API_VERSION = "fastsim-http/1"
_ENTITY_PATTERN = r"^[A-Za-z0-9][A-Za-z0-9_.:/-]{0,255}$"
_CAMERA_ENTITY_PATTERN = r"^sensors\.[A-Za-z][A-Za-z0-9_-]{0,127}$"
_EmptyBody = Annotated[EmptyRequest | None, Body()]
_StepBody = Annotated[StepRequest | None, Body()]
_IdempotencyHeader = Annotated[str | None, Header(alias="Idempotency-Key")]
_RequiredIdempotencyHeader = Annotated[str, Header(alias="Idempotency-Key")]


class ApiError(RuntimeError):
    def __init__(
        self,
        status_code: int,
        code: str,
        message: str,
        *,
        choices: Sequence[str] | None = None,
    ) -> None:
        super().__init__(message)
        self.status_code = status_code
        self.code = code
        self.message = message
        self.choices = tuple(choices) if choices else ()


class _ServerController:
    def __init__(self, application: FastSimApplicationProtocol, settings: ServerSettings) -> None:
        self.application = application
        self.settings = settings
        self.operations = OperationRegistry(
            capacity=settings.max_operations,
            terminal_ttl_s=settings.operation_ttl_s,
            cancel_timeout_s=settings.shutdown_timeout_s,
        )
        self.live = False
        self.ready = False
        self.lifecycle_state = "open"
        self._entered = False
        self._application_open_lock = asyncio.Lock()
        self._lifecycle_lock = asyncio.Lock()
        self._mutation_lock = asyncio.Lock()
        self._draining = False

    async def open(self) -> None:
        # Listening and health checks do not create an application loop or open
        # a simulator.  The first Run/read/control operation enters the public
        # facade under one lock.
        self.live = True
        if not self.settings.manage_application:
            # With external ownership, the caller is responsible for entering
            # the application before serving this ASGI app.
            self.ready = True

    async def ensure_application_open(self, *, allow_draining: bool = False) -> None:
        if not self.live or self._draining and not allow_draining:
            raise ApiError(503, "application_not_ready", "the FastSim application is not ready")
        if not self.settings.manage_application:
            return
        if self._entered:
            if not self.ready and not allow_draining:
                raise ApiError(503, "application_not_ready", "the FastSim application is not ready")
            return
        async with self._application_open_lock:
            if self._entered:
                if not self.ready and not allow_draining:
                    raise ApiError(503, "application_not_ready", "the FastSim application is not ready")
                return
            try:
                entered = await self.application.__aenter__()
            except Exception:
                self.ready = False
                raise ApiError(
                    503,
                    "application_not_ready",
                    "the FastSim application could not be opened",
                ) from None
            if entered is not None:
                self.application = entered
            self._entered = True
            self.ready = True

    async def close(self) -> None:
        self.ready = False
        await self.operations.shutdown(timeout_s=self.settings.shutdown_timeout_s)
        primary: BaseException | None = None
        try:
            if self.settings.manage_application and self._entered:
                # Pass the cleanup budget into the public facade.  Wrapping
                # these calls in asyncio.wait_for would cancel only the caller
                # bridge while the application-owned loop kept running.
                try:
                    await _call_cleanup(self.application.stop, self.settings.shutdown_timeout_s)
                except BaseException as error:
                    primary = error
                close = getattr(self.application, "close", None)
                try:
                    if callable(close):
                        await _call_cleanup(close, self.settings.shutdown_timeout_s)
                    else:
                        await self.application.__aexit__(None, None, None)
                except BaseException as error:
                    if primary is None:
                        primary = error
                    else:
                        with suppress(Exception):
                            primary.add_note(f"additional application cleanup failure: {type(error).__name__}")
        finally:
            self.live = False
        if primary is not None:
            raise primary

    def require_ready(self) -> None:
        if not self.ready:
            raise ApiError(503, "application_not_ready", "the FastSim application is not ready")

    async def submit_lifecycle(
        self,
        *,
        action: str,
        count: int = 1,
        idempotency_key: str | None,
    ) -> tuple[dict[str, object], bool]:
        async def run(_: OperationContext) -> dict[str, object]:
            await self.ensure_application_open(allow_draining=action == "stop")
            if action == "stop":
                with suppress(TimeoutError):
                    await self.operations.cancel_kind(
                        "control.",
                        timeout_s=self.settings.shutdown_timeout_s,
                    )
            async with self._lifecycle_lock:
                if action != "stop":
                    self.require_ready()
                method_name = "single_step" if action == "step" else action
                method = getattr(self.application, method_name, None)
                if method is None or not callable(method):
                    raise ApiError(501, "capability_unavailable", f"lifecycle action '{action}' is unavailable")
                for _index in range(count):
                    await _call_with_optional_timeout(method, self.settings.control_timeout_s)
                self.lifecycle_state = {
                    "prepare": "prepared",
                    "start": "running",
                    "pause": "paused",
                    "resume": "running",
                    "step": "paused",
                    "reset": "prepared",
                    "stop": "stopped",
                }[action]
            return {"action": action, "count": count}

        body = f'{{"count":{count}}}'
        fingerprint = request_fingerprint(f"lifecycle.{action}", body)
        async with self._mutation_lock:
            if action == "stop" and not self.ready and idempotency_key is not None:
                replay = await self.operations.replay_idempotent(
                    idempotency_key=idempotency_key,
                    fingerprint=fingerprint,
                )
                if replay is not None:
                    return replay, True
            await self.ensure_application_open(allow_draining=action == "stop")
            self.require_ready()
            if action == "stop":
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
                if action == "stop":
                    self._draining = False
                    self.ready = True
                raise

    async def submit_control(
        self,
        *,
        kind: str,
        runner: Callable[[OperationContext], Awaitable[dict[str, object] | None]],
        idempotency_key: str,
        fingerprint: str,
    ) -> tuple[dict[str, object], bool]:
        async with self._mutation_lock:
            await self.ensure_application_open()
            self.require_ready()
            return await self.operations.submit(
                kind=kind,
                runner=runner,
                idempotency_key=idempotency_key,
                fingerprint=fingerprint,
                defer_cancel_until_attached=True,
            )


def create_http_app(
    application: FastSimApplicationProtocol,
    *,
    settings: ServerSettings | None = None,
) -> FastAPI:
    """Create an HTTP v1 ASGI application owning exactly one FastSimApplication."""

    actual_settings = settings or ServerSettings()
    controller = _ServerController(application, actual_settings)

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
    )
    api.state.fastsim_controller = controller
    api.add_middleware(HttpGateway, settings=actual_settings)

    @api.exception_handler(ApiError)
    async def api_error_handler(request: Request, exc: ApiError) -> JSONResponse:
        return _error_response(
            request,
            exc.status_code,
            exc.code,
            exc.message,
            choices=exc.choices,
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

    @api.get("/health/live")
    async def health_live() -> JSONResponse:
        status = 200 if controller.live else 503
        return _json_response({"status": "live" if controller.live else "stopping"}, status=status)

    @api.get("/health/ready")
    async def health_ready() -> JSONResponse:
        status = 200 if controller.ready else 503
        return _json_response({"status": "ready" if controller.ready else "not_ready"}, status=status)

    @api.get("/api/v1")
    async def discovery() -> JSONResponse:
        return _json_response(
            {
                "api_version": API_VERSION,
                "openapi": "/api/v1/openapi.json",
                "docs": "/api/v1/docs",
                "control_idempotency_key_required": True,
                "lifecycle_idempotency_key_required": False,
                "binary_formats": {"camera_rgb": "application/vnd.fastsim.rgb24"},
            }
        )

    @api.get("/api/v1/run")
    async def run_info() -> JSONResponse:
        await controller.ensure_application_open()
        info: dict[str, JsonValue] = {
            "api_version": API_VERSION,
            "lifecycle_state": controller.lifecycle_state,
            "ready": controller.ready,
        }
        provider = getattr(controller.application, "run_info", None)
        if callable(provider):
            value = await _maybe_await(provider())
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
        return _json_response(info)

    @api.post("/api/v1/run/prepare", status_code=202)
    async def lifecycle_prepare(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "prepare", 1, idempotency_key)

    @api.post("/api/v1/run/start", status_code=202)
    async def lifecycle_start(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "start", 1, idempotency_key)

    @api.post("/api/v1/run/pause", status_code=202)
    async def lifecycle_pause(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "pause", 1, idempotency_key)

    @api.post("/api/v1/run/resume", status_code=202)
    async def lifecycle_resume(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "resume", 1, idempotency_key)

    @api.post("/api/v1/run/step", status_code=202)
    async def lifecycle_step(
        payload: _StepBody = None,
        idempotency_key: _IdempotencyHeader = None,
    ) -> JSONResponse:
        return await _lifecycle_response(
            controller,
            "step",
            payload.count if payload is not None else 1,
            idempotency_key,
        )

    @api.post("/api/v1/run/reset", status_code=202)
    async def lifecycle_reset(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "reset", 1, idempotency_key)

    @api.post("/api/v1/run/stop", status_code=202)
    async def lifecycle_stop(
        payload: _EmptyBody = None,
        idempotency_key: _IdempotencyHeader = None,
    ) -> JSONResponse:
        del payload
        return await _lifecycle_response(controller, "stop", 1, idempotency_key)

    @api.get("/api/v1/control/targets")
    async def control_targets() -> JSONResponse:
        await controller.ensure_application_open()
        return _json_response({"targets": _portable_json(await controller.application.control.targets())})

    @api.get("/api/v1/state")
    async def state() -> JSONResponse:
        await controller.ensure_application_open()
        return _json_response({"state": _portable_json(await controller.application.state())})

    @api.post("/api/v1/control/joint-paths", status_code=202)
    async def submit_joint_path(
        payload: JointPathRequest,
        idempotency_key: _RequiredIdempotencyHeader,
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
            return await _run_control_operation(controller, context, operation, effective_timeout)

        canonical = payload.model_dump(mode="json", exclude_none=False)
        try:
            view, duplicate = await controller.submit_control(
                kind="control.joint_path",
                runner=run,
                idempotency_key=key,
                fingerprint=request_fingerprint("control.joint_path", canonical),
            )
        except Exception as exc:
            _raise_registry_error(exc)
        return _operation_response(view, duplicate=duplicate)

    @api.post("/api/v1/control/tracks", status_code=202)
    async def submit_physical_tracks(
        payload: PhysicalTracksRequest,
        idempotency_key: _RequiredIdempotencyHeader,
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
            return await _run_control_operation(controller, context, operation, effective_timeout)

        canonical = payload.model_dump(mode="json", exclude_none=False)
        try:
            view, duplicate = await controller.submit_control(
                kind="control.tracks",
                runner=run,
                idempotency_key=key,
                fingerprint=request_fingerprint("control.tracks", canonical),
            )
        except Exception as exc:
            _raise_registry_error(exc)
        return _operation_response(view, duplicate=duplicate)

    @api.get("/api/v1/operations/{operation_id}")
    async def get_operation(
        operation_id: str = Path(min_length=36, max_length=36, pattern=r"^[0-9a-f-]{36}$"),
    ) -> JSONResponse:
        try:
            view = await controller.operations.get(operation_id)
        except Exception as exc:
            _raise_registry_error(exc)
        return _json_response(view)

    @api.delete("/api/v1/operations/{operation_id}")
    async def cancel_operation(
        operation_id: str = Path(min_length=36, max_length=36, pattern=r"^[0-9a-f-]{36}$"),
    ) -> JSONResponse:
        try:
            view = await controller.operations.cancel(operation_id)
        except Exception as exc:
            _raise_registry_error(exc)
        return _json_response(view)

    @api.get("/api/v1/cameras/{entity_id}/rgb")
    async def camera_rgb(
        entity_id: str = Path(min_length=1, max_length=136, pattern=_CAMERA_ENTITY_PATTERN),
    ) -> Response:
        await controller.ensure_application_open()
        provider = getattr(controller.application, "camera_rgb", None)
        if not callable(provider):
            raise ApiError(501, "capability_unavailable", "camera RGB is unavailable in this Run")
        frame = _rgb_frame(await _maybe_await(provider(entity_id)))
        return Response(
            content=frame.data,
            status_code=200,
            media_type="application/vnd.fastsim.rgb24",
            headers={
                "Cache-Control": "no-store",
                "X-FastSim-Width": str(frame.width),
                "X-FastSim-Height": str(frame.height),
                "X-FastSim-Generation": str(frame.generation),
                "X-FastSim-Tick": str(frame.tick),
                "X-FastSim-Color-Space": "srgb",
                "X-FastSim-Pixel-Format": "rgb24",
            },
        )

    @api.get("/api/v1/scene/catalog")
    async def scene_catalog() -> JSONResponse:
        value = await _optional_read(controller, "scene", "catalog")
        return _catalog_response(value, "entities")

    @api.get("/api/v1/scene/state")
    async def scene_state() -> JSONResponse:
        value = await _optional_read(controller, "scene", "state")
        return _json_response({"state": _portable_json(value)})

    @api.get("/api/v1/frames/catalog")
    async def frames_catalog() -> JSONResponse:
        value = await _optional_read(controller, "frames", "catalog")
        return _catalog_response(value, "frames")

    @api.get("/api/v1/frames/transform")
    async def frame_transform(
        source: str = Query(min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
        target: str = Query(min_length=1, max_length=256, pattern=_ENTITY_PATTERN),
    ) -> JSONResponse:
        await controller.ensure_application_open()
        facade = getattr(controller.application, "frames", None)
        lookup = getattr(facade, "lookup", None) if facade is not None else None
        transform = getattr(facade, "transform", None) if facade is not None else None
        if callable(lookup):
            value = await _maybe_await(lookup(target, source))
        elif callable(transform):
            value = await _maybe_await(transform(source, target))
        else:
            raise ApiError(501, "capability_unavailable", "frames.lookup is unavailable in this Run")
        return _json_response({"transform": _portable_json(value)})

    return api


async def _lifecycle_response(
    controller: _ServerController,
    action: str,
    count: int,
    idempotency_key: str | None,
) -> JSONResponse:
    key = _idempotency_key(idempotency_key)
    try:
        view, duplicate = await controller.submit_lifecycle(
            action=action,
            count=count,
            idempotency_key=key,
        )
    except Exception as exc:
        _raise_registry_error(exc)
    return _operation_response(view, duplicate=duplicate)


async def _optional_read(
    controller: _ServerController,
    facade_name: str,
    method_name: str,
    *args: str,
) -> object:
    await controller.ensure_application_open()
    facade = getattr(controller.application, facade_name, None)
    method = getattr(facade, method_name, None) if facade is not None else None
    if not callable(method):
        raise ApiError(
            501,
            "capability_unavailable",
            f"{facade_name}.{method_name} is unavailable in this Run",
        )
    return await _maybe_await(method(*args))


async def _maybe_await(value: object) -> object:
    if inspect.isawaitable(value):
        return await value
    return value


async def _call_cleanup(method: Callable[..., object], timeout_s: float) -> object:
    """Call a public bounded cleanup method while retaining injectable fakes."""

    try:
        inspect.signature(method).bind(timeout_s)
    except (TypeError, ValueError):
        return await _maybe_await(method())
    return await _maybe_await(method(timeout_s))


async def _call_with_optional_timeout(method: Callable[..., object], timeout_s: float) -> object:
    """Use the public deadline parameter while retaining small injectable fakes."""

    try:
        inspect.signature(method).bind(timeout_s)
    except (TypeError, ValueError):
        async with asyncio.timeout(timeout_s):
            return await _maybe_await(method())
    return await _maybe_await(method(timeout_s))


async def _run_control_operation(
    controller: _ServerController,
    context: OperationContext,
    operation: object,
    timeout_s: float,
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
        return {"application_operation_id": application_operation_id, **summary}
    finally:
        if callable(release):
            with suppress(Exception):
                await asyncio.wait_for(
                    asyncio.shield(release()),
                    timeout=controller.settings.shutdown_timeout_s,
                )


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


def _catalog_response(value: object, collection_key: str) -> JSONResponse:
    portable = _portable_json(value)
    if isinstance(portable, dict) and collection_key in portable:
        return _json_response(portable)
    return _json_response({collection_key: portable})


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
        if set(value) != required:
            raise ApiError(501, "portable_codec_unavailable", "camera frame fields are invalid")
        frame = RgbFrame(
            data=value["data"],
            width=value["width"],
            height=value["height"],
            generation=value["generation"],
            tick=value["tick"],
        )
    else:
        raise ApiError(501, "portable_codec_unavailable", "camera frame has no RGB24 codec") from None
    if not isinstance(frame.data, bytes):
        raise ApiError(501, "portable_codec_unavailable", "camera data is not packed bytes")
    if isinstance(frame.width, bool) or not isinstance(frame.width, int) or not 1 <= frame.width <= 16_384:
        raise ApiError(501, "portable_codec_unavailable", "camera width is invalid")
    if isinstance(frame.height, bool) or not isinstance(frame.height, int) or not 1 <= frame.height <= 16_384:
        raise ApiError(501, "portable_codec_unavailable", "camera height is invalid")
    if not isinstance(frame.generation, int) or frame.generation < 0:
        raise ApiError(501, "portable_codec_unavailable", "camera generation is invalid")
    if not isinstance(frame.tick, int) or frame.tick < 0:
        raise ApiError(501, "portable_codec_unavailable", "camera tick is invalid")
    if len(frame.data) != frame.width * frame.height * 3:
        raise ApiError(501, "portable_codec_unavailable", "camera RGB24 byte count is invalid")
    if len(frame.data) > 256 * 1024 * 1024:
        raise ApiError(501, "portable_codec_unavailable", "camera frame exceeds the response bound")
    return frame


def _json_response(
    payload: Mapping[str, object],
    *,
    status: int = 200,
    headers: Mapping[str, str] | None = None,
) -> JSONResponse:
    response_headers = {"Cache-Control": "no-store"}
    if headers:
        response_headers.update(headers)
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
) -> JSONResponse:
    request_id = getattr(request.state, "request_id", "unknown")
    error: dict[str, object] = {
        "code": code,
        "message": message,
        "retryable": status == 429 or status >= 500 and status != 501,
    }
    if choices:
        error["choices"] = list(choices)
    return _json_response(
        {
            "schema": "fastsim-http-error/1",
            "request_id": request_id,
            "error": error,
        },
        status=status,
    )


__all__ = ("API_VERSION", "ApiError", "create_http_app")
