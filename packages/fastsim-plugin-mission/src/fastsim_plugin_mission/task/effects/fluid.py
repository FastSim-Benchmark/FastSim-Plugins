"""Strict visual-only fluid effects for Mission actions.

This module deliberately depends only on FastSim's public contracts.  It does
not assume that an emitter or a developer-visualization overlay proves liquid
containment or a measured receiver volume.
"""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
import re
from collections.abc import Awaitable, Callable, Mapping, Sequence
from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol, cast

from fastsim_plugin_mission._fluid_effect_fastsim import (
    FluidAttachment,
    FluidEmitterRequest,
    FluidEmitterState,
    FluidEmitterStatus,
    FluidTrigger,
)
from fastsim_plugin_mission.task.errors import ConfigurationError

_EFFECT_SCHEMA = "fastsim.mission.visual-fill/1"
_IDENTIFIER = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:/-]{0,127}$")
_FLUID_IDENTIFIER = re.compile(r"^fluids\.[A-Za-z][A-Za-z0-9_-]{0,127}$")
_SHA256 = re.compile(r"^[0-9a-f]{64}$")
_MAX_RATE_ML_S = 100_000.0
_MAX_VOLUME_ML = 1_000_000.0
_MAX_DURATION_S = 3_600.0
_MAX_PARTICLES = 10_000_000
_MAX_SPEED_M_S = 100.0
_MAX_SPREAD_RADIUS_M = 10.0
_MAX_TIMEOUT_S = 3_600.0
_IDENTITY_XYZW = (0.0, 0.0, 0.0, 1.0)


class FluidSourceKind(StrEnum):
    """Frame binding used by a visual fill outlet."""

    WORLD = "world"
    ENTITY = "entity"
    LINK = "link"


class FluidEffectVerification(StrEnum):
    """Evidence level promised by this effect."""

    VISUAL_ONLY = "visual_only"


class FluidEffectRenderer(StrEnum):
    """Explicit public service used to render one visual fill."""

    PARTICLE_EMITTER = "particle_emitter"
    VISUALIZATION_OVERLAY = "visualization_overlay"


class FluidEffectErrorCode(StrEnum):
    """Stable failure categories for the bounded runtime adapter."""

    PLAN_MISMATCH = "plan_mismatch"
    SERVICE_FAILURE = "service_failure"
    IDENTITY_MISMATCH = "identity_mismatch"
    GENERATION_CHANGED = "generation_changed"
    COUNTER_REGRESSION = "counter_regression"
    INVALID_STATUS = "invalid_status"
    TERMINATED_EARLY = "terminated_early"
    TIMEOUT = "timeout"
    CLOCK_FAILURE = "clock_failure"


@dataclass(frozen=True, slots=True)
class FluidSource:
    """A world-, entity-, or authored-link-bound emitter outlet.

    ``position_m`` and ``direction`` are world values for ``WORLD`` and local
    values for ``ENTITY``/``LINK``.  Quaternions use FastSim's XYZW order.
    """

    kind: FluidSourceKind
    entity_alias: str | None = None
    link_name: str | None = None
    position_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    direction: tuple[float, float, float] = (0.0, 0.0, -1.0)
    orientation_xyzw: tuple[float, float, float, float] = _IDENTITY_XYZW
    inherit_velocity: bool = False

    def __post_init__(self) -> None:
        if type(self.kind) is not FluidSourceKind:
            raise TypeError("source.kind must be an exact FluidSourceKind")
        alias = self.entity_alias
        link = self.link_name
        if self.kind is FluidSourceKind.WORLD:
            if alias is not None or link is not None:
                raise ValueError("a world source cannot declare entity_alias or link_name")
            if self.inherit_velocity:
                raise ValueError("a world source cannot inherit entity velocity")
            if self.orientation_xyzw != _IDENTITY_XYZW:
                raise ValueError("a world source cannot declare an unused orientation")
        elif self.kind is FluidSourceKind.ENTITY:
            _require_identifier(alias, "source.entity_alias")
            if link is not None:
                raise ValueError("an entity source cannot declare link_name")
        else:
            _require_identifier(alias, "source.entity_alias")
            _require_identifier(link, "source.link_name")
        if type(self.inherit_velocity) is not bool:
            raise TypeError("source.inherit_velocity must be boolean")
        object.__setattr__(self, "position_m", _vector(self.position_m, 3, "source.position_m"))
        object.__setattr__(self, "direction", _unit_vector(self.direction, "source.direction"))
        object.__setattr__(
            self,
            "orientation_xyzw",
            _unit_quaternion(self.orientation_xyzw, "source.orientation_xyzw"),
        )


@dataclass(frozen=True, slots=True)
class FluidCompletionBudget:
    """Exactly one finite completion budget for a visual emitter."""

    volume_ml: float | None = None
    duration_s: float | None = None
    particle_count: int | None = None

    def __post_init__(self) -> None:
        selected = sum(value is not None for value in (self.volume_ml, self.duration_s, self.particle_count))
        if selected != 1:
            raise ValueError("exactly one of volume_ml, duration_s, or particle_count is required")
        if self.volume_ml is not None:
            object.__setattr__(
                self,
                "volume_ml",
                _bounded_float(self.volume_ml, "volume_ml", minimum=0.0, maximum=_MAX_VOLUME_ML, positive=True),
            )
        if self.duration_s is not None:
            object.__setattr__(
                self,
                "duration_s",
                _bounded_float(
                    self.duration_s,
                    "duration_s",
                    minimum=0.0,
                    maximum=_MAX_DURATION_S,
                    positive=True,
                ),
            )
        if self.particle_count is not None and (
            type(self.particle_count) is not int or not 1 <= self.particle_count <= _MAX_PARTICLES
        ):
            raise ValueError(f"particle_count must be an integer between 1 and {_MAX_PARTICLES}")

    @property
    def expected_stop_reason(self) -> str:
        if self.volume_ml is not None:
            return "volume_limit_reached"
        if self.duration_s is not None:
            return "duration_reached"
        return "particle_limit_reached"


@dataclass(frozen=True, slots=True)
class VisualFillEffect:
    """Typed Mission request for visual filling of a receiver alias."""

    verification: FluidEffectVerification
    renderer: FluidEffectRenderer
    receiver_alias: str
    source: FluidSource
    fluid_id: str
    rate_ml_s: float
    completion: FluidCompletionBudget
    speed_m_s: float = 0.8
    spread_radius_m: float = 0.012
    spray_half_angle_deg: float = 0.0
    seed: int = 0

    def __post_init__(self) -> None:
        if type(self.verification) is not FluidEffectVerification:
            raise TypeError("verification must be an exact FluidEffectVerification")
        if self.verification is not FluidEffectVerification.VISUAL_ONLY:
            raise ValueError("visual fill effects require verification=visual_only")
        if type(self.renderer) is not FluidEffectRenderer:
            raise TypeError("renderer must be an exact FluidEffectRenderer")
        object.__setattr__(self, "receiver_alias", _require_identifier(self.receiver_alias, "receiver_alias"))
        if type(self.source) is not FluidSource:
            raise TypeError("source must be an exact FluidSource")
        if self.renderer is FluidEffectRenderer.VISUALIZATION_OVERLAY and self.source.inherit_velocity:
            raise ValueError("visualization_overlay cannot inherit source velocity")
        object.__setattr__(self, "fluid_id", _fluid_identifier(self.fluid_id))
        object.__setattr__(
            self,
            "rate_ml_s",
            _bounded_float(
                self.rate_ml_s,
                "rate_ml_s",
                minimum=0.0,
                maximum=_MAX_RATE_ML_S,
                positive=True,
            ),
        )
        if type(self.completion) is not FluidCompletionBudget:
            raise TypeError("completion must be an exact FluidCompletionBudget")
        if self.renderer is FluidEffectRenderer.VISUALIZATION_OVERLAY and self.completion.particle_count is not None:
            raise ValueError("visualization_overlay does not admit particle_count")
        object.__setattr__(
            self,
            "speed_m_s",
            _bounded_float(self.speed_m_s, "speed_m_s", minimum=0.0, maximum=_MAX_SPEED_M_S),
        )
        object.__setattr__(
            self,
            "spread_radius_m",
            _bounded_float(
                self.spread_radius_m,
                "spread_radius_m",
                minimum=0.0,
                maximum=_MAX_SPREAD_RADIUS_M,
            ),
        )
        object.__setattr__(
            self,
            "spray_half_angle_deg",
            _bounded_float(self.spray_half_angle_deg, "spray_half_angle_deg", minimum=0.0, maximum=90.0),
        )
        if type(self.seed) is not int or isinstance(self.seed, bool) or not -(2**63) <= self.seed < 2**63:
            raise ValueError("seed must be a signed 64-bit integer")

    @property
    def fluid_label(self) -> str:
        """Return the semantic label without claiming a Scenario fluid entity."""

        return self.fluid_id.removeprefix("fluids.")


@dataclass(frozen=True, slots=True)
class FluidEffectPlan:
    """Digest-pinned public FastSim emitter request."""

    operation_id: str
    digest_sha256: str
    receiver_alias: str
    receiver_entity_id: str
    request: FluidEmitterRequest
    expected_stop_reason: str

    def __post_init__(self) -> None:
        _require_identifier(self.operation_id, "operation_id")
        if not _SHA256.fullmatch(self.digest_sha256):
            raise ValueError("digest_sha256 must be a lowercase SHA-256 digest")
        if self.operation_id != f"mission-fluid-{self.digest_sha256[:32]}":
            raise ValueError("operation_id does not match digest_sha256")
        _require_identifier(self.receiver_alias, "receiver_alias")
        _require_identifier(self.receiver_entity_id, "receiver_entity_id")
        if type(self.request) is not FluidEmitterRequest:
            raise TypeError("request must be an exact FluidEmitterRequest")
        if self.request.emitter_id != self.operation_id:
            raise ValueError("request emitter_id does not match operation_id")
        if self.request.rate_particles_s is not None or self.request.flow_rate_ml_s is None:
            raise ValueError("visual fill plans require the millilitre flow-rate representation")
        if self.request.reservoir_id is not None:
            raise ValueError("visual fill plans cannot bind an implicit reservoir")
        if self.request.enabled or self.request.trigger != FluidTrigger():
            raise ValueError("visual fill plans require a disabled manual trigger for capture-gated activation")
        limits = (
            self.request.volume_ml is not None,
            self.request.duration_s is not None,
            self.request.particle_count is not None,
        )
        if sum(limits) != 1:
            raise ValueError("visual fill plans require exactly one completion budget")
        expected_reason = (
            "volume_limit_reached"
            if self.request.volume_ml is not None
            else "duration_reached"
            if self.request.duration_s is not None
            else "particle_limit_reached"
        )
        if self.expected_stop_reason != expected_reason:
            raise ValueError("expected_stop_reason does not match the request completion budget")


@dataclass(frozen=True, slots=True)
class VisualizationOverlayEffectPlan:
    """Digest-pinned visual overlay request with no physical-fluid claims."""

    operation_id: str
    digest_sha256: str
    receiver_alias: str
    receiver_entity_id: str
    source_entity_id: str | None
    fluid_label: str
    display_duration_s: float

    def __post_init__(self) -> None:
        _require_identifier(self.operation_id, "operation_id")
        if not _SHA256.fullmatch(self.digest_sha256):
            raise ValueError("digest_sha256 must be a lowercase SHA-256 digest")
        if self.operation_id != f"mission-fluid-{self.digest_sha256[:32]}":
            raise ValueError("operation_id does not match digest_sha256")
        _require_identifier(self.receiver_alias, "receiver_alias")
        _require_identifier(self.receiver_entity_id, "receiver_entity_id")
        if self.source_entity_id is not None:
            _require_identifier(self.source_entity_id, "source_entity_id")
        _require_identifier(self.fluid_label, "fluid_label")
        object.__setattr__(
            self,
            "display_duration_s",
            _bounded_float(
                self.display_duration_s,
                "display_duration_s",
                minimum=0.0,
                maximum=_MAX_DURATION_S,
                positive=True,
            ),
        )


@dataclass(frozen=True, slots=True)
class FluidEffectReceipt:
    """Stable terminal evidence for one idempotent visual effect."""

    operation_id: str
    digest_sha256: str
    receiver_alias: str
    receiver_entity_id: str
    generation: int
    started_tick: int
    emitted_particles: int
    emitted_volume_ml: float
    stop_reason: str


@dataclass(frozen=True, slots=True)
class FluidEffectCleanupOutcome:
    """Best available physical settlement evidence after an aborted effect."""

    attempted: bool
    verified: bool
    status: FluidEmitterStatus | None = None
    error_type: str | None = None
    message: str | None = None

    def __post_init__(self) -> None:
        if type(self.attempted) is not bool or type(self.verified) is not bool:
            raise TypeError("cleanup attempted and verified flags must be boolean")
        if self.verified and (not self.attempted or type(self.status) is not FluidEmitterStatus):
            raise ValueError("verified cleanup requires an attempted canonical terminal status")
        if not self.verified and self.status is not None:
            raise ValueError("unverified cleanup cannot carry a trusted terminal status")
        if self.error_type is not None and (type(self.error_type) is not str or not self.error_type):
            raise ValueError("cleanup error_type must be a non-empty string or None")
        if self.message is not None and (type(self.message) is not str or not self.message):
            raise ValueError("cleanup message must be a non-empty string or None")


class FluidEmitterPort(Protocol):
    """Subset of the public ``FluidEmitterService`` consumed by Mission."""

    def start(self, request: FluidEmitterRequest) -> FluidEmitterStatus: ...

    def status(self, emitter_id: str) -> FluidEmitterStatus: ...

    def stop(self, emitter_id: str) -> FluidEmitterStatus: ...

    def set_enabled(self, emitter_id: str, enabled: bool) -> FluidEmitterStatus: ...


class FluidEffectClock(Protocol):
    """Injectable monotonic clock; tests can advance it without sleeping."""

    def monotonic(self) -> float: ...

    async def wait(self, delay_s: float) -> None: ...


class AsyncioFluidEffectClock:
    """Default wall-clock implementation for managed Mission tasks."""

    def monotonic(self) -> float:
        return asyncio.get_running_loop().time()

    async def wait(self, delay_s: float) -> None:
        await asyncio.sleep(delay_s)


class FluidEffectExecutionError(RuntimeError):
    """A visual fluid operation failed its bounded runtime contract."""

    def __init__(self, code: FluidEffectErrorCode, operation_id: str, message: str) -> None:
        self.code = code
        self.operation_id = operation_id
        self.message = message
        super().__init__(f"{operation_id}: {message}")


def decode_visual_fill_effect(value: object, path: str = "special.liquid") -> VisualFillEffect:
    """Decode the closed authoring schema used by a Mission fill action."""

    raw = _mapping(value, path)
    _reject_unknown(
        raw,
        {
            "verification",
            "renderer",
            "receiver",
            "source",
            "fluid",
            "rate_ml_s",
            "volume_ml",
            "duration_s",
            "particle_count",
            "speed_m_s",
            "spread_radius_m",
            "spray_half_angle_deg",
            "seed",
        },
        path,
    )
    _require(raw, {"verification", "renderer", "receiver", "source", "fluid", "rate_ml_s"}, path)
    try:
        verification = FluidEffectVerification(_string(raw["verification"], f"{path}.verification"))
    except ValueError as error:
        raise ConfigurationError(f"{path}.verification", "expected 'visual_only'") from error
    try:
        renderer = FluidEffectRenderer(_string(raw["renderer"], f"{path}.renderer"))
    except ValueError as error:
        raise ConfigurationError(
            f"{path}.renderer",
            "expected 'particle_emitter' or 'visualization_overlay'",
        ) from error
    try:
        return VisualFillEffect(
            verification=verification,
            renderer=renderer,
            receiver_alias=_string(raw["receiver"], f"{path}.receiver"),
            source=_decode_source(raw["source"], f"{path}.source"),
            fluid_id=_string(raw["fluid"], f"{path}.fluid"),
            rate_ml_s=_number(raw["rate_ml_s"], f"{path}.rate_ml_s"),
            completion=FluidCompletionBudget(
                volume_ml=_optional_number(raw, "volume_ml", path),
                duration_s=_optional_number(raw, "duration_s", path),
                particle_count=_optional_integer(raw, "particle_count", path),
            ),
            speed_m_s=_number_or_default(raw, "speed_m_s", path, 0.8),
            spread_radius_m=_number_or_default(raw, "spread_radius_m", path, 0.012),
            spray_half_angle_deg=_number_or_default(raw, "spray_half_angle_deg", path, 0.0),
            seed=_integer_or_default(raw, "seed", path, 0),
        )
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def encode_visual_fill_effect(value: VisualFillEffect) -> dict[str, object]:
    """Encode a typed effect into its canonical authoring representation."""

    if type(value) is not VisualFillEffect:
        raise TypeError("value must be an exact VisualFillEffect")
    source: dict[str, object] = {
        "kind": value.source.kind.value,
        "position_m": list(value.source.position_m),
        "direction": list(value.source.direction),
        "orientation_xyzw": list(value.source.orientation_xyzw),
        "inherit_velocity": value.source.inherit_velocity,
    }
    if value.source.entity_alias is not None:
        source["entity"] = value.source.entity_alias
    if value.source.link_name is not None:
        source["link"] = value.source.link_name
    encoded: dict[str, object] = {
        "verification": value.verification.value,
        "renderer": value.renderer.value,
        "receiver": value.receiver_alias,
        "source": source,
        "fluid": value.fluid_id,
        "rate_ml_s": value.rate_ml_s,
        "speed_m_s": value.speed_m_s,
        "spread_radius_m": value.spread_radius_m,
        "spray_half_angle_deg": value.spray_half_angle_deg,
        "seed": value.seed,
    }
    if value.completion.volume_ml is not None:
        encoded["volume_ml"] = value.completion.volume_ml
    elif value.completion.duration_s is not None:
        encoded["duration_s"] = value.completion.duration_s
    else:
        encoded["particle_count"] = value.completion.particle_count
    return encoded


def compile_visual_fill_effect(
    effect: VisualFillEffect,
    *,
    operation_scope: str,
    entity_aliases: Mapping[str, str],
) -> FluidEffectPlan:
    """Resolve aliases and compile a deterministic public emitter request.

    ``operation_scope`` must identify the logical task/action, not a retry
    attempt.  Recompiling the same scope, effect, and alias resolution therefore
    yields the same operation ID and lets the runner resume or reuse completion.
    """

    if type(effect) is not VisualFillEffect:
        raise TypeError("effect must be an exact VisualFillEffect")
    if effect.renderer is not FluidEffectRenderer.PARTICLE_EMITTER:
        raise ValueError("compile_visual_fill_effect requires renderer=particle_emitter")
    receiver_entity_id, source_entity_id, digest, operation_id = _compile_effect_identity(
        effect,
        operation_scope=operation_scope,
        entity_aliases=entity_aliases,
    )
    attachment = None
    if effect.source.kind is not FluidSourceKind.WORLD:
        assert source_entity_id is not None
        attachment = FluidAttachment(
            parent=source_entity_id,
            position_m=effect.source.position_m,
            orientation_xyzw=effect.source.orientation_xyzw,
            direction_local=effect.source.direction,
            inherit_velocity=effect.source.inherit_velocity,
            link_name=effect.source.link_name,
        )
    request = FluidEmitterRequest(
        fluid_id=effect.fluid_id,
        position_m=effect.source.position_m,
        direction=effect.source.direction,
        attachment=attachment,
        speed_m_s=effect.speed_m_s,
        flow_rate_ml_s=effect.rate_ml_s,
        volume_ml=effect.completion.volume_ml,
        duration_s=effect.completion.duration_s,
        particle_count=effect.completion.particle_count,
        spread_radius_m=effect.spread_radius_m,
        trigger=FluidTrigger(),
        enabled=False,
        seed=effect.seed,
        emitter_id=operation_id,
        spray_half_angle_rad=math.radians(effect.spray_half_angle_deg),
    )
    return FluidEffectPlan(
        operation_id=operation_id,
        digest_sha256=digest,
        receiver_alias=effect.receiver_alias,
        receiver_entity_id=receiver_entity_id,
        request=request,
        expected_stop_reason=effect.completion.expected_stop_reason,
    )


def compile_visualization_overlay_effect(
    effect: VisualFillEffect,
    *,
    operation_scope: str,
    entity_aliases: Mapping[str, str],
) -> VisualizationOverlayEffectPlan:
    """Compile a deterministic overlay without resolving a Scenario fluid."""

    if type(effect) is not VisualFillEffect:
        raise TypeError("effect must be an exact VisualFillEffect")
    if effect.renderer is not FluidEffectRenderer.VISUALIZATION_OVERLAY:
        raise ValueError("compile_visualization_overlay_effect requires renderer=visualization_overlay")
    receiver_entity_id, source_entity_id, digest, operation_id = _compile_effect_identity(
        effect,
        operation_scope=operation_scope,
        entity_aliases=entity_aliases,
    )
    if effect.completion.duration_s is not None:
        display_duration_s = effect.completion.duration_s
    elif effect.completion.volume_ml is not None:
        display_duration_s = effect.completion.volume_ml / effect.rate_ml_s
    else:  # guarded by VisualFillEffect, retained as a fail-closed boundary
        raise ValueError("visualization_overlay does not admit particle_count")
    return VisualizationOverlayEffectPlan(
        operation_id=operation_id,
        digest_sha256=digest,
        receiver_alias=effect.receiver_alias,
        receiver_entity_id=receiver_entity_id,
        source_entity_id=source_entity_id,
        fluid_label=effect.fluid_label,
        display_duration_s=display_duration_s,
    )


def _compile_effect_identity(
    effect: VisualFillEffect,
    *,
    operation_scope: str,
    entity_aliases: Mapping[str, str],
) -> tuple[str, str | None, str, str]:
    scope = _require_identifier(operation_scope, "operation_scope")
    if not isinstance(entity_aliases, Mapping):
        raise TypeError("entity_aliases must be a mapping")
    receiver_entity_id = _resolve_alias(effect.receiver_alias, entity_aliases)
    source_entity_id = (
        None if effect.source.entity_alias is None else _resolve_alias(effect.source.entity_alias, entity_aliases)
    )
    digest_payload = {
        "schema": _EFFECT_SCHEMA,
        "operation_scope": scope,
        "effect": encode_visual_fill_effect(effect),
        "resolved": {
            "receiver_entity_id": receiver_entity_id,
            "source_entity_id": source_entity_id,
        },
    }
    canonical = json.dumps(
        digest_payload,
        ensure_ascii=True,
        allow_nan=False,
        separators=(",", ":"),
        sort_keys=True,
    ).encode("utf-8")
    digest = hashlib.sha256(canonical).hexdigest()
    return receiver_entity_id, source_entity_id, digest, f"mission-fluid-{digest[:32]}"


class FluidEffectRunner:
    """Start/resume and settle one digest-pinned visual fluid operation."""

    def __init__(
        self,
        service: FluidEmitterPort,
        *,
        clock: FluidEffectClock | None = None,
        poll_interval_s: float = 0.05,
    ) -> None:
        self._service = service
        self._clock = AsyncioFluidEffectClock() if clock is None else clock
        self._poll_interval_s = _bounded_float(
            poll_interval_s,
            "poll_interval_s",
            minimum=0.0,
            maximum=1.0,
            positive=True,
        )
        self._receipts: dict[str, FluidEffectReceipt] = {}
        self._owned: dict[str, tuple[str, _StatusTracker]] = {}

    async def execute(
        self,
        plan: FluidEffectPlan,
        *,
        timeout_s: float,
        authorize: Callable[
            [FluidEmitterStatus, Callable[[int], FluidEmitterStatus]],
            Awaitable[FluidEmitterStatus],
        ],
        on_started: Callable[[FluidEmitterStatus], None] | None = None,
        on_cleanup: Callable[[FluidEffectCleanupOutcome], None] | None = None,
    ) -> FluidEffectReceipt:
        """Run to verified completion behind a fresh external authorization gate.

        A new deterministic emitter is first reserved in ``PAUSED``. Existing
        emitters are accepted only when this runner created and continuously
        tracked their physical identity. A locally owned active emitter is
        synchronously paused before ``authorize`` is awaited. The authorizer
        must keep its evidence lease open while synchronously invoking the
        supplied activation callable.
        """

        if type(plan) is not FluidEffectPlan:
            raise TypeError("plan must be an exact FluidEffectPlan")
        if not callable(authorize):
            raise TypeError("authorize must be callable")
        if on_started is not None and not callable(on_started):
            raise TypeError("on_started must be callable or None")
        if on_cleanup is not None and not callable(on_cleanup):
            raise TypeError("on_cleanup must be callable or None")
        timeout = _bounded_float(
            timeout_s,
            "timeout_s",
            minimum=0.0,
            maximum=_MAX_TIMEOUT_S,
            positive=True,
        )
        cached = self._receipts.get(plan.operation_id)
        if cached is not None and cached.digest_sha256 != plan.digest_sha256:
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.PLAN_MISMATCH,
                plan.operation_id,
                "a cached receipt has a different effect digest",
            )

        start_time = self._clock_now(plan.operation_id)
        deadline = start_time + timeout
        last_clock = start_time
        should_stop = False
        tracker: _StatusTracker | None = None
        try:
            try:
                status = self._service.status(plan.operation_id)
            except KeyError:
                # A physical checkpoint restore may legitimately remove a
                # post-checkpoint emitter while this process retains lexical
                # ownership and receipt state. The service remains authoritative.
                self._receipts.pop(plan.operation_id, None)
                self._owned.pop(plan.operation_id, None)
                cached = None
                should_stop = True
                try:
                    status = self._service.start(plan.request)
                except Exception as error:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.SERVICE_FAILURE,
                        plan.operation_id,
                        f"fluid emitter start failed: {error}",
                    ) from error
                tracker = _StatusTracker.from_initial(plan, status)
                _validate_initial_paused_reservation(plan, status)
                self._owned[plan.operation_id] = (plan.digest_sha256, tracker)
            except Exception as error:
                raise FluidEffectExecutionError(
                    FluidEffectErrorCode.SERVICE_FAILURE,
                    plan.operation_id,
                    f"fluid emitter status lookup failed: {error}",
                ) from error
            else:
                owned = self._owned.get(plan.operation_id)
                if owned is None:
                    should_stop = type(status) is FluidEmitterStatus and status.state in {
                        FluidEmitterState.ACTIVE,
                        FluidEmitterState.ARMED,
                        FluidEmitterState.PAUSED,
                    }
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.IDENTITY_MISMATCH,
                        plan.operation_id,
                        "an existing fluid emitter is not owned by this Mission runner",
                    )
                owned_digest, tracker = owned
                if owned_digest != plan.digest_sha256:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.PLAN_MISMATCH,
                        plan.operation_id,
                        "the locally owned emitter has a different effect digest",
                    )
                should_stop = True
                tracker.observe(plan, status)

                if status.state is FluidEmitterState.ACTIVE:
                    try:
                        paused = self._service.set_enabled(plan.operation_id, False)
                    except Exception as error:
                        raise FluidEffectExecutionError(
                            FluidEffectErrorCode.SERVICE_FAILURE,
                            plan.operation_id,
                            f"fluid emitter pause failed: {error}",
                        ) from error
                    tracker.observe(plan, paused)
                    _validate_pause_transition(plan, status, paused)
                    status = paused
                elif status.state is FluidEmitterState.PAUSED:
                    _validate_paused_status(plan, status)
                elif status.state is FluidEmitterState.ARMED:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.INVALID_STATUS,
                        plan.operation_id,
                        "a manual visual fill emitter cannot be armed",
                    )

            assert tracker is not None
            prepared = status
            activation_called = False
            activated_status: FluidEmitterStatus | None = None

            def activate(expected_generation: int) -> FluidEmitterStatus:
                nonlocal activation_called, activated_status
                if activation_called:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.INVALID_STATUS,
                        plan.operation_id,
                        "the capture authorization attempted to activate the emitter more than once",
                    )
                activation_called = True
                if prepared.state is not FluidEmitterState.PAUSED:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.INVALID_STATUS,
                        plan.operation_id,
                        "only a paused visual fill emitter can be capture-gated",
                    )
                if type(expected_generation) is not int or expected_generation < 0:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.INVALID_STATUS,
                        plan.operation_id,
                        "the capture authorization supplied an invalid generation",
                    )
                if expected_generation != prepared.generation:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.GENERATION_CHANGED,
                        plan.operation_id,
                        "the capture generation differs from the paused fluid emitter",
                    )
                try:
                    activated = self._service.set_enabled(plan.operation_id, True)
                except Exception as error:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.SERVICE_FAILURE,
                        plan.operation_id,
                        f"fluid emitter activation failed: {error}",
                    ) from error
                tracker.observe(plan, activated)
                _validate_activation_transition(plan, prepared, activated)
                activated_status = activated
                return activated

            authorized = await authorize(prepared, activate)
            if type(authorized) is not FluidEmitterStatus:
                raise FluidEffectExecutionError(
                    FluidEffectErrorCode.INVALID_STATUS,
                    plan.operation_id,
                    "the capture authorization returned a non-canonical fluid status",
                )
            tracker.observe(plan, authorized)
            if prepared.state is FluidEmitterState.PAUSED:
                if not activation_called or activated_status is None or authorized != activated_status:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.INVALID_STATUS,
                        plan.operation_id,
                        "the capture authorization did not return its synchronous active transition",
                    )
            elif activation_called:
                raise FluidEffectExecutionError(
                    FluidEffectErrorCode.INVALID_STATUS,
                    plan.operation_id,
                    "the capture authorization activated a non-paused emitter",
                )
            status = authorized

            observed_at = self._clock_now(plan.operation_id)
            if observed_at < last_clock:
                raise FluidEffectExecutionError(
                    FluidEffectErrorCode.CLOCK_FAILURE,
                    plan.operation_id,
                    "the monotonic clock moved backwards",
                )
            last_clock = observed_at
            if observed_at >= deadline:
                raise FluidEffectExecutionError(
                    FluidEffectErrorCode.TIMEOUT,
                    plan.operation_id,
                    f"visual fluid authorization did not complete within {timeout:.6g} seconds",
                )
            if on_started is not None:
                on_started(status)
            receipt = tracker.receipt_if_complete(plan, status)
            if receipt is not None:
                if cached is not None and receipt != cached:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.IDENTITY_MISMATCH,
                        plan.operation_id,
                        "cached receipt differs from the physical terminal emitter",
                    )
                self._receipts[plan.operation_id] = receipt
                should_stop = False
                return receipt
            if cached is not None:
                # A previously terminal emitter cannot become non-terminal
                # without losing its stable physical identity.
                raise FluidEffectExecutionError(
                    FluidEffectErrorCode.IDENTITY_MISMATCH,
                    plan.operation_id,
                    "a cached terminal emitter returned to a non-terminal state",
                )

            while True:
                now = self._clock_now(plan.operation_id)
                if now < last_clock:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.CLOCK_FAILURE,
                        plan.operation_id,
                        "the monotonic clock moved backwards",
                    )
                last_clock = now
                remaining = deadline - now
                if remaining <= 0.0:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.TIMEOUT,
                        plan.operation_id,
                        f"visual fluid effect did not settle within {timeout:.6g} seconds",
                    )
                try:
                    await self._clock.wait(min(self._poll_interval_s, remaining))
                except asyncio.CancelledError:
                    raise
                except Exception as error:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.CLOCK_FAILURE,
                        plan.operation_id,
                        f"clock wait failed: {error}",
                    ) from error
                observed_at = self._clock_now(plan.operation_id)
                if observed_at < last_clock:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.CLOCK_FAILURE,
                        plan.operation_id,
                        "the monotonic clock moved backwards",
                    )
                last_clock = observed_at
                try:
                    status = self._service.status(plan.operation_id)
                except Exception as error:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.SERVICE_FAILURE,
                        plan.operation_id,
                        f"fluid emitter status polling failed: {error}",
                    ) from error
                tracker.observe(plan, status)
                receipt = tracker.receipt_if_complete(plan, status)
                if receipt is not None:
                    self._receipts[plan.operation_id] = receipt
                    should_stop = False
                    return receipt
                if observed_at >= deadline:
                    raise FluidEffectExecutionError(
                        FluidEffectErrorCode.TIMEOUT,
                        plan.operation_id,
                        f"visual fluid effect did not settle within {timeout:.6g} seconds",
                    )
        except BaseException as error:
            outcome = (
                self._stop_after_failure(plan, tracker, error)
                if should_stop
                else FluidEffectCleanupOutcome(
                    attempted=False,
                    verified=False,
                    error_type="not_locally_owned",
                    message="Mission did not stop an emitter without local ownership",
                )
            )
            if on_cleanup is not None:
                try:
                    on_cleanup(outcome)
                except BaseException as callback_error:
                    error.add_note(
                        "fluid cleanup evidence callback also failed: "
                        f"{type(callback_error).__name__}: {callback_error}"
                    )
            raise

    def _clock_now(self, operation_id: str) -> float:
        try:
            value = self._clock.monotonic()
        except Exception as error:
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.CLOCK_FAILURE,
                operation_id,
                f"monotonic clock failed: {error}",
            ) from error
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.CLOCK_FAILURE,
                operation_id,
                "monotonic clock returned a non-finite number",
            )
        return float(value)

    def _stop_after_failure(
        self,
        plan: FluidEffectPlan,
        tracker: _StatusTracker | None,
        original: BaseException,
    ) -> FluidEffectCleanupOutcome:
        try:
            status = self._service.stop(plan.operation_id)
            _validate_status_shape(plan, status)
            if tracker is not None:
                tracker.observe(plan, status)
            if status.state not in {FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED} or status.flowing:
                raise FluidEffectExecutionError(
                    FluidEffectErrorCode.INVALID_STATUS,
                    plan.operation_id,
                    "fluid emitter stop did not return a terminal non-flowing status",
                )
        except BaseException as stop_error:
            original.add_note(f"fluid emitter stop also failed: {stop_error}")
            return FluidEffectCleanupOutcome(
                attempted=True,
                verified=False,
                error_type=type(stop_error).__name__,
                message=(str(stop_error) or type(stop_error).__name__).replace("\x00", "\\0")[:1024],
            )
        return FluidEffectCleanupOutcome(
            attempted=True,
            verified=True,
            status=status,
        )


@dataclass(slots=True)
class _StatusTracker:
    generation: int
    started_tick: int
    reserved_particles: int
    emitted_particles: int
    emitted_volume_ml: float

    @classmethod
    def from_initial(cls, plan: FluidEffectPlan, status: FluidEmitterStatus) -> _StatusTracker:
        _validate_status_shape(plan, status)
        return cls(
            generation=status.generation,
            started_tick=status.started_tick,
            reserved_particles=status.reserved_particles,
            emitted_particles=status.emitted_particles,
            emitted_volume_ml=status.emitted_volume_ml,
        )

    def observe(self, plan: FluidEffectPlan, status: FluidEmitterStatus) -> None:
        _validate_status_shape(plan, status)
        if status.generation != self.generation:
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.GENERATION_CHANGED,
                plan.operation_id,
                f"emitter generation changed from {self.generation} to {status.generation}",
            )
        if status.started_tick != self.started_tick or status.reserved_particles != self.reserved_particles:
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.IDENTITY_MISMATCH,
                plan.operation_id,
                "emitter started_tick or reserved-particle identity changed",
            )
        if status.emitted_particles < self.emitted_particles or status.emitted_volume_ml < self.emitted_volume_ml:
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.COUNTER_REGRESSION,
                plan.operation_id,
                "emitter cumulative counters regressed",
            )
        self.emitted_particles = status.emitted_particles
        self.emitted_volume_ml = status.emitted_volume_ml

    def receipt_if_complete(
        self,
        plan: FluidEffectPlan,
        status: FluidEmitterStatus,
    ) -> FluidEffectReceipt | None:
        if status.state is FluidEmitterState.STOPPED:
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.TERMINATED_EARLY,
                plan.operation_id,
                f"fluid emitter stopped before completion: {status.stop_reason or 'unknown reason'}",
            )
        if status.state is not FluidEmitterState.COMPLETED:
            return None
        if status.stop_reason != plan.expected_stop_reason:
            raise FluidEffectExecutionError(
                FluidEffectErrorCode.TERMINATED_EARLY,
                plan.operation_id,
                "fluid emitter completed for a different limit "
                f"({status.stop_reason!r}, expected {plan.expected_stop_reason!r})",
            )
        _validate_terminal_budget(plan, status)
        return FluidEffectReceipt(
            operation_id=plan.operation_id,
            digest_sha256=plan.digest_sha256,
            receiver_alias=plan.receiver_alias,
            receiver_entity_id=plan.receiver_entity_id,
            generation=status.generation,
            started_tick=status.started_tick,
            emitted_particles=status.emitted_particles,
            emitted_volume_ml=status.emitted_volume_ml,
            stop_reason=status.stop_reason,
        )


def _validate_status_shape(plan: FluidEffectPlan, status: FluidEmitterStatus) -> None:
    if type(status) is not FluidEmitterStatus:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "fluid service returned a non-canonical FluidEmitterStatus",
        )
    if status.emitter_id != plan.operation_id or status.fluid_id != plan.request.fluid_id:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.IDENTITY_MISMATCH,
            plan.operation_id,
            "fluid emitter ID or fluid identity does not match the compiled plan",
        )
    if status.reservoir_id is not None or status.reservoir_remaining_ml is not None:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.IDENTITY_MISMATCH,
            plan.operation_id,
            "visual fill effects do not admit a reservoir-bound status",
        )
    integers = (status.generation, status.started_tick, status.emitted_particles, status.reserved_particles)
    if any(type(item) is not int or item < 0 for item in integers) or status.reserved_particles == 0:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "fluid status generations, ticks, and particle counters must be non-negative integers",
        )
    if status.emitted_particles > status.reserved_particles:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "emitted_particles exceeds reserved_particles",
        )
    if (
        isinstance(status.emitted_volume_ml, bool)
        or not isinstance(status.emitted_volume_ml, (int, float))
        or not math.isfinite(float(status.emitted_volume_ml))
        or status.emitted_volume_ml < 0.0
    ):
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "emitted_volume_ml must be a finite non-negative number",
        )
    if type(status.flowing) is not bool or type(status.state) is not FluidEmitterState:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "fluid state and flowing fields are not canonical",
        )
    if status.state is FluidEmitterState.ACTIVE and not status.flowing:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "an active manual emitter must report flowing=true",
        )
    non_flowing_states = {
        FluidEmitterState.PAUSED,
        FluidEmitterState.COMPLETED,
        FluidEmitterState.STOPPED,
    }
    if status.state in non_flowing_states and status.flowing:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            f"a {status.state.value} emitter cannot report flowing=true",
        )
    if status.state is FluidEmitterState.ARMED:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "a manual visual fill emitter unexpectedly entered the armed state",
        )
    if status.stop_reason is not None and (type(status.stop_reason) is not str or not status.stop_reason):
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "stop_reason must be a non-empty string or None",
        )
    if status.state in {FluidEmitterState.ACTIVE, FluidEmitterState.PAUSED} and status.stop_reason is not None:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "a non-terminal manual emitter cannot report a stop reason",
        )


def _validate_paused_status(plan: FluidEffectPlan, status: FluidEmitterStatus) -> None:
    if status.state is not FluidEmitterState.PAUSED or status.flowing:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "capture authorization requires a paused non-flowing emitter",
        )


def _validate_initial_paused_reservation(plan: FluidEffectPlan, status: FluidEmitterStatus) -> None:
    _validate_paused_status(plan, status)
    if status.emitted_particles != 0 or status.emitted_volume_ml != 0.0:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "a newly reserved paused emitter must have zero cumulative counters",
        )


def _validate_pause_transition(
    plan: FluidEffectPlan,
    active: FluidEmitterStatus,
    paused: FluidEmitterStatus,
) -> None:
    _validate_paused_status(plan, paused)
    before_identity = (
        active.generation,
        active.started_tick,
        active.reserved_particles,
        active.emitted_particles,
        active.emitted_volume_ml,
    )
    after_identity = (
        paused.generation,
        paused.started_tick,
        paused.reserved_particles,
        paused.emitted_particles,
        paused.emitted_volume_ml,
    )
    if after_identity != before_identity:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.IDENTITY_MISMATCH,
            plan.operation_id,
            "synchronous pause changed emitter identity or cumulative counters",
        )


def _validate_activation_transition(
    plan: FluidEffectPlan,
    paused: FluidEmitterStatus,
    activated: FluidEmitterStatus,
) -> None:
    if activated.state is not FluidEmitterState.ACTIVE or not activated.flowing:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "capture-gated activation did not return an active flowing emitter",
        )
    before_identity = (
        paused.generation,
        paused.started_tick,
        paused.reserved_particles,
        paused.emitted_particles,
        paused.emitted_volume_ml,
    )
    after_identity = (
        activated.generation,
        activated.started_tick,
        activated.reserved_particles,
        activated.emitted_particles,
        activated.emitted_volume_ml,
    )
    if after_identity != before_identity:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.IDENTITY_MISMATCH,
            plan.operation_id,
            "synchronous activation changed emitter identity or cumulative counters",
        )


def _validate_terminal_budget(plan: FluidEffectPlan, status: FluidEmitterStatus) -> None:
    if status.emitted_particles != status.reserved_particles:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "completed emitter did not consume its complete reserved particle budget",
        )
    requested_particles = plan.request.particle_count
    if requested_particles is not None and status.emitted_particles != requested_particles:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.IDENTITY_MISMATCH,
            plan.operation_id,
            "completed emitter particle count differs from its requested budget",
        )
    requested_volume = plan.request.volume_ml
    if requested_volume is None:
        return
    if status.emitted_particles <= 0 or status.emitted_volume_ml <= 0.0:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.INVALID_STATUS,
            plan.operation_id,
            "completed volume-limited emitter reported no emitted liquid",
        )
    particle_volume_ml = status.emitted_volume_ml / status.emitted_particles
    tolerance_ml = max(1.0e-9, particle_volume_ml + 1.0e-9)
    if not requested_volume - tolerance_ml <= status.emitted_volume_ml <= requested_volume + 1.0e-9:
        raise FluidEffectExecutionError(
            FluidEffectErrorCode.IDENTITY_MISMATCH,
            plan.operation_id,
            "completed emitter volume is outside its one-particle budget tolerance",
        )


def _decode_source(value: object, path: str) -> FluidSource:
    raw = _mapping(value, path)
    _reject_unknown(
        raw,
        {"kind", "entity", "link", "position_m", "direction", "orientation_xyzw", "inherit_velocity"},
        path,
    )
    _require(raw, {"kind"}, path)
    try:
        kind = FluidSourceKind(_string(raw["kind"], f"{path}.kind"))
    except ValueError as error:
        raise ConfigurationError(f"{path}.kind", "expected 'world', 'entity', or 'link'") from error
    default_inherit_velocity = kind is not FluidSourceKind.WORLD
    try:
        return FluidSource(
            kind=kind,
            entity_alias=_optional_string(raw, "entity", path),
            link_name=_optional_string(raw, "link", path),
            position_m=cast(
                tuple[float, float, float],
                _vector_value(raw.get("position_m", (0.0, 0.0, 0.0)), 3, f"{path}.position_m"),
            ),
            direction=cast(
                tuple[float, float, float],
                _vector_value(raw.get("direction", (0.0, 0.0, -1.0)), 3, f"{path}.direction"),
            ),
            orientation_xyzw=cast(
                tuple[float, float, float, float],
                _vector_value(
                    raw.get("orientation_xyzw", _IDENTITY_XYZW),
                    4,
                    f"{path}.orientation_xyzw",
                ),
            ),
            inherit_velocity=_boolean(
                raw.get("inherit_velocity", default_inherit_velocity),
                f"{path}.inherit_velocity",
            ),
        )
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def _mapping(value: object, path: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping) or any(not isinstance(key, str) for key in value):
        raise ConfigurationError(path, "expected an object with string keys")
    return value


def _reject_unknown(value: Mapping[str, object], allowed: set[str], path: str) -> None:
    unknown = sorted(set(value) - allowed)
    if unknown:
        raise ConfigurationError(path, f"unknown field(s): {', '.join(repr(item) for item in unknown)}")


def _require(value: Mapping[str, object], required: set[str], path: str) -> None:
    missing = sorted(required - set(value))
    if missing:
        raise ConfigurationError(path, f"missing required field(s): {', '.join(repr(item) for item in missing)}")


def _string(value: object, path: str) -> str:
    if type(value) is not str or not value:
        raise ConfigurationError(path, "expected a non-empty string")
    return value


def _optional_string(value: Mapping[str, object], key: str, path: str) -> str | None:
    if key not in value:
        return None
    return _string(value[key], f"{path}.{key}")


def _number(value: object, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ConfigurationError(path, "expected a finite number")
    return float(value)


def _optional_number(
    value: Mapping[str, object],
    key: str,
    path: str,
    default: float | None = None,
) -> float | None:
    if key not in value:
        return default
    return _number(value[key], f"{path}.{key}")


def _number_or_default(value: Mapping[str, object], key: str, path: str, default: float) -> float:
    if key not in value:
        return default
    return _number(value[key], f"{path}.{key}")


def _optional_integer(
    value: Mapping[str, object],
    key: str,
    path: str,
    default: int | None = None,
) -> int | None:
    if key not in value:
        return default
    item = value[key]
    if type(item) is not int:
        raise ConfigurationError(f"{path}.{key}", "expected an integer")
    return item


def _integer_or_default(value: Mapping[str, object], key: str, path: str, default: int) -> int:
    if key not in value:
        return default
    item = value[key]
    if type(item) is not int:
        raise ConfigurationError(f"{path}.{key}", "expected an integer")
    return item


def _boolean(value: object, path: str) -> bool:
    if type(value) is not bool:
        raise ConfigurationError(path, "expected a boolean")
    return value


def _vector_value(value: object, width: int, path: str) -> tuple[float, ...]:
    if isinstance(value, (str, bytes, bytearray)) or not isinstance(value, Sequence) or len(value) != width:
        raise ConfigurationError(path, f"expected an array of {width} finite numbers")
    return tuple(_number(item, f"{path}[{index}]") for index, item in enumerate(value))


def _vector(value: object, width: int, path: str) -> tuple[float, ...]:
    if type(value) is not tuple or len(value) != width:
        raise TypeError(f"{path} must be a tuple of {width} numbers")
    result = tuple(_plain_finite_float(item, f"{path}[{index}]") for index, item in enumerate(value))
    return result


def _unit_vector(value: object, path: str) -> tuple[float, float, float]:
    vector = _vector(value, 3, path)
    norm = math.sqrt(sum(item * item for item in vector))
    if norm <= 1.0e-12:
        raise ValueError(f"{path} must be non-zero")
    return (vector[0] / norm, vector[1] / norm, vector[2] / norm)


def _unit_quaternion(value: object, path: str) -> tuple[float, float, float, float]:
    quaternion = _vector(value, 4, path)
    norm = math.sqrt(sum(item * item for item in quaternion))
    if norm <= 1.0e-12 or abs(norm - 1.0) > 1.0e-5:
        raise ValueError(f"{path} must be a unit XYZW quaternion")
    return (
        quaternion[0] / norm,
        quaternion[1] / norm,
        quaternion[2] / norm,
        quaternion[3] / norm,
    )


def _bounded_float(
    value: object,
    path: str,
    *,
    minimum: float,
    maximum: float,
    positive: bool = False,
) -> float:
    result = _plain_finite_float(value, path)
    if result < minimum or result > maximum or (positive and result == 0.0):
        comparator = ">" if positive and minimum == 0.0 else ">="
        raise ValueError(f"{path} must be {comparator} {minimum:g} and <= {maximum:g}")
    return result


def _plain_finite_float(value: object, path: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{path} must be a number")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{path} must be finite")
    return result


def _fluid_identifier(value: object) -> str:
    if type(value) is not str or not value:
        raise TypeError("fluid_id must be a non-empty string")
    normalized = value if value.startswith("fluids.") else f"fluids.{value}"
    if not _FLUID_IDENTIFIER.fullmatch(normalized):
        raise ValueError("fluid_id is not a valid FastSim fluid identifier")
    return normalized


def _require_identifier(value: object, path: str) -> str:
    if type(value) is not str or not _IDENTIFIER.fullmatch(value):
        raise ValueError(f"{path} must be a valid non-empty identifier")
    return value


def _resolve_alias(alias: str, entity_aliases: Mapping[str, str]) -> str:
    try:
        entity_id = entity_aliases[alias]
    except KeyError as error:
        raise ValueError(f"scene entity alias {alias!r} is not resolved") from error
    return _require_identifier(entity_id, f"entity_aliases[{alias!r}]")


__all__ = [
    "AsyncioFluidEffectClock",
    "FluidCompletionBudget",
    "FluidEffectCleanupOutcome",
    "FluidEffectClock",
    "FluidEffectErrorCode",
    "FluidEffectExecutionError",
    "FluidEffectPlan",
    "FluidEffectReceipt",
    "FluidEffectRenderer",
    "FluidEffectRunner",
    "FluidEffectVerification",
    "FluidEmitterPort",
    "FluidSource",
    "FluidSourceKind",
    "VisualFillEffect",
    "VisualizationOverlayEffectPlan",
    "compile_visual_fill_effect",
    "compile_visualization_overlay_effect",
    "decode_visual_fill_effect",
    "encode_visual_fill_effect",
]
