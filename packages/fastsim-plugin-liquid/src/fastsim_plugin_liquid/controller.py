"""Bounded operations for declaratively registered liquid emitters."""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable
from typing import Protocol, cast

from fastsim.runtime import (
    FluidEmitterRequest,
    FluidEmitterState,
    FluidEmitterStatus,
    FluidReservoirSpec,
    FluidReservoirStatus,
    FluidTriggerMode,
)


class _FluidServicePort(Protocol):
    def start(self, request: FluidEmitterRequest) -> FluidEmitterStatus: ...

    def stop(self, emitter_id: str) -> FluidEmitterStatus: ...

    def status(self, emitter_id: str) -> FluidEmitterStatus: ...

    def set_enabled(self, emitter_id: str, enabled: bool) -> FluidEmitterStatus: ...

    def reservoir_status(self, reservoir_id: str) -> FluidReservoirStatus: ...


class LiquidEmitterController:
    """Own a fixed set of emitter requests and expose one-call operations.

    ``register_all`` reserves every configured emitter with Core. A request with
    ``enabled=False`` is registered in the paused state, so it can be activated
    later without creating another schedule or changing its deterministic ID.
    """

    def __init__(
        self,
        service: _FluidServicePort,
        requests: Iterable[FluidEmitterRequest],
        *,
        reservoirs: Iterable[FluidReservoirSpec] = (),
        generation: int | None = None,
    ) -> None:
        for name in ("start", "stop", "status", "set_enabled", "reservoir_status"):
            if not callable(getattr(service, name, None)):
                raise TypeError(f"fluid emitter service requires a callable {name} port")
        declared_reservoirs: dict[str, FluidReservoirSpec] = {}
        for reservoir in reservoirs:
            if type(reservoir) is not FluidReservoirSpec:
                raise TypeError("reservoir specs must be exact FluidReservoirSpec values")
            if reservoir.reservoir_id in declared_reservoirs:
                raise ValueError(f"duplicate configured fluid reservoir ID: {reservoir.reservoir_id}")
            declared_reservoirs[reservoir.reservoir_id] = reservoir
        if generation is not None and (type(generation) is not int or generation <= 0):
            raise ValueError("fluid emitter generation must be a positive exact integer")
        declared: dict[str, FluidEmitterRequest] = {}
        for request in requests:
            if type(request) is not FluidEmitterRequest:
                raise TypeError("emitter requests must be exact FluidEmitterRequest values")
            emitter_id = request.emitter_id
            if emitter_id is None:
                raise RuntimeError("FluidEmitterRequest must provide its resolved emitter_id")
            if emitter_id in declared:
                raise ValueError(f"duplicate configured fluid emitter ID: {emitter_id}")
            if request.reservoir_id is not None and request.reservoir_id not in declared_reservoirs:
                raise ValueError(
                    f"configured fluid emitter {emitter_id!r} references an undeclared reservoir "
                    f"{request.reservoir_id!r}"
                )
            declared[emitter_id] = request
        self._service = service
        self._declared = declared
        self._reservoirs = declared_reservoirs
        self._registered: list[str] = []
        self._statuses: dict[str, FluidEmitterStatus] = {}
        self._generation = generation
        self._registration_attempted = False
        self._closed = False

    @property
    def emitter_ids(self) -> tuple[str, ...]:
        """Return configured IDs in deterministic declaration order."""

        return tuple(self._declared)

    def register_all(self) -> tuple[FluidEmitterStatus, ...]:
        """Register all requests once; a failed, rolled-back attempt is still consumed."""

        self._require_open()
        if self._registration_attempted:
            raise RuntimeError("configured fluid emitters may be registered exactly once")
        self._registration_attempted = True
        return self._register_declared(operation="start", minimum_generation=None)

    def _register_declared(
        self,
        *,
        operation: str,
        minimum_generation: int | None,
    ) -> tuple[FluidEmitterStatus, ...]:
        statuses: list[FluidEmitterStatus] = []
        for emitter_id, request in self._declared.items():
            self._registered.append(emitter_id)
            try:
                raw_status = self._service.start(request)
                status = self._validate_status(
                    raw_status,
                    request,
                    operation=operation,
                    minimum_generation=minimum_generation,
                )
                self._validate_enabled_transition(
                    status,
                    request=request,
                    enabled=request.enabled,
                    operation=operation,
                )
            except Exception as primary:
                cleanup_errors = self._cleanup_partial(operation=f"{operation}.rollback")
                if cleanup_errors:
                    raise ExceptionGroup(
                        "fluid emitter registration failed and rollback was incomplete",
                        [primary, *cleanup_errors],
                    ) from None
                raise
            self._statuses[emitter_id] = status
            statuses.append(status)
        return tuple(statuses)

    def start_emitter(self, emitter_id: str) -> FluidEmitterStatus:
        """Activate one registered emitter without polling or wall-clock waits."""

        return self._operate(
            emitter_id,
            operation="set_enabled(true)",
            invoke=lambda: self._service.set_enabled(emitter_id, True),
            enabled=True,
        )

    def pause_emitter(self, emitter_id: str) -> FluidEmitterStatus:
        """Pause one non-terminal emitter so it can be resumed later."""

        return self._operate(
            emitter_id,
            operation="set_enabled(false)",
            invoke=lambda: self._service.set_enabled(emitter_id, False),
            enabled=False,
        )

    def stop_emitter(self, emitter_id: str) -> FluidEmitterStatus:
        """Permanently stop this generation's schedule.

        A later Core reset may recreate the authored request as a new schedule in
        a strictly newer generation; this terminal schedule itself never resumes.
        """

        return self._operate(
            emitter_id,
            operation="stop",
            invoke=lambda: self._service.stop(emitter_id),
            terminal=True,
        )

    def emitter_status(self, emitter_id: str) -> FluidEmitterStatus:
        """Query one registered emitter exactly once."""

        return self._operate(
            emitter_id,
            operation="status",
            invoke=lambda: self._service.status(emitter_id),
        )

    def close(self) -> None:
        """Stop every registered emitter, retaining failures for a later retry."""

        if self._closed:
            return
        errors: list[Exception] = []
        for emitter_id in reversed(tuple(self._registered)):
            try:
                self._stop_or_confirm_absent(emitter_id, operation="close.stop")
            except Exception as exc:
                errors.append(exc)
            else:
                self._discard_registered(emitter_id)
        if errors:
            raise ExceptionGroup("one or more configured fluid emitters failed to stop", errors)
        self._closed = True
        self._statuses.clear()

    def _operate(
        self,
        emitter_id: str,
        *,
        operation: str,
        invoke: Callable[[], FluidEmitterStatus],
        enabled: bool | None = None,
        terminal: bool = False,
    ) -> FluidEmitterStatus:
        request = self._registered_request(emitter_id)

        def execute() -> FluidEmitterStatus:
            status = self._validate_status(invoke(), request, operation=operation)
            if enabled is not None:
                self._validate_enabled_transition(
                    status,
                    request=request,
                    enabled=enabled,
                    operation=operation,
                )
            if terminal:
                self._validate_terminal(status, operation=operation)
            self._statuses[emitter_id] = status
            return status

        try:
            return execute()
        except KeyError as missing:
            self._recover_generation(missing)
        try:
            return execute()
        except Exception as retry_error:
            cleanup_errors = self._cleanup_partial(operation=f"{operation}.retry_rollback")
            if cleanup_errors:
                raise ExceptionGroup(
                    f"fluid emitter {operation} failed after generation recovery and rollback was incomplete",
                    [retry_error, *cleanup_errors],
                ) from None
            raise

    def _recover_generation(self, missing: KeyError) -> None:
        if tuple(self._registered) != tuple(self._declared):
            raise RuntimeError("cannot recover a partial configured fluid emitter batch") from missing
        old_generation = self._generation
        if old_generation is None:
            raise RuntimeError("cannot recover configured fluid emitters without a captured generation") from missing

        present: list[str] = []
        confirmation_errors: list[Exception] = []
        for emitter_id in self._registered:
            request = self._declared[emitter_id]
            try:
                raw_status = self._service.status(emitter_id)
            except KeyError:
                continue
            except Exception as exc:
                confirmation_errors.append(exc)
                continue
            try:
                status = self._validate_status(raw_status, request, operation="recovery.status")
            except Exception as exc:
                confirmation_errors.append(exc)
                continue
            self._statuses[emitter_id] = status
            present.append(emitter_id)
        if confirmation_errors:
            raise ExceptionGroup(
                "configured fluid emitter generation recovery could not prove the old batch absent",
                confirmation_errors,
            ) from missing
        if present:
            raise RuntimeError(
                "configured fluid emitter generation recovery found a mixed present/missing old batch: "
                + ", ".join(present)
            ) from missing

        reservoir_generation = self._current_reservoir_generation(minimum_generation=old_generation)
        self._registered.clear()
        self._statuses.clear()
        self._generation = reservoir_generation
        self._register_declared(
            operation="generation_recovery.start",
            minimum_generation=old_generation,
        )

    def _current_reservoir_generation(self, *, minimum_generation: int) -> int | None:
        generation: int | None = None
        for reservoir_id, spec in self._reservoirs.items():
            status = _validate_reservoir_status(
                self._service.reservoir_status(reservoir_id),
                spec,
                require_initial_volume=False,
            )
            if status.generation <= minimum_generation:
                raise RuntimeError(
                    f"fluid reservoir {reservoir_id!r} remained in generation {status.generation}; "
                    f"expected a generation newer than {minimum_generation}"
                )
            if generation is None:
                generation = status.generation
            elif status.generation != generation:
                raise RuntimeError("configured fluid reservoirs returned mixed runtime generations")
        return generation

    def _registered_request(self, emitter_id: str) -> FluidEmitterRequest:
        self._require_open()
        if type(emitter_id) is not str or not emitter_id:
            raise TypeError("emitter_id must be a non-empty string")
        request = self._declared.get(emitter_id)
        if request is None:
            raise KeyError(f"unknown configured fluid emitter: {emitter_id}")
        if emitter_id not in self._registered:
            raise RuntimeError(f"configured fluid emitter {emitter_id!r} is not registered")
        return request

    def _validate_status(
        self,
        status: object,
        request: FluidEmitterRequest,
        *,
        operation: str,
        minimum_generation: int | None = None,
        enforce_generation: bool = True,
        enforce_history: bool = True,
    ) -> FluidEmitterStatus:
        emitter_id = request.emitter_id
        assert emitter_id is not None
        if type(status) is not FluidEmitterStatus:
            raise TypeError(f"fluid emitter {operation} must return an exact FluidEmitterStatus")
        if status.emitter_id != emitter_id:
            raise RuntimeError(f"fluid emitter {operation} returned ID {status.emitter_id!r}; expected {emitter_id!r}")
        if status.fluid_id != request.fluid_id:
            raise RuntimeError(
                f"fluid emitter {emitter_id!r} returned fluid {status.fluid_id!r}; expected {request.fluid_id!r}"
            )
        if status.reservoir_id != request.reservoir_id:
            raise RuntimeError(
                f"fluid emitter {emitter_id!r} returned reservoir {status.reservoir_id!r}; "
                f"expected {request.reservoir_id!r}"
            )
        if type(status.state) is not FluidEmitterState:
            raise TypeError(f"fluid emitter {emitter_id!r} returned an invalid state")
        for name in ("generation", "started_tick", "emitted_particles", "reserved_particles"):
            value = getattr(status, name)
            if type(value) is not int or value < 0:
                raise RuntimeError(f"fluid emitter {emitter_id!r} returned invalid {name}")
        if status.generation <= 0:
            raise RuntimeError(f"fluid emitter {emitter_id!r} returned a non-positive generation")
        if status.reserved_particles <= 0:
            raise RuntimeError(f"fluid emitter {emitter_id!r} returned an empty particle reservation")
        if status.emitted_particles > status.reserved_particles:
            raise RuntimeError(f"fluid emitter {emitter_id!r} emitted more particles than it reserved")
        if not _is_non_negative_finite(status.emitted_volume_ml):
            raise RuntimeError(f"fluid emitter {emitter_id!r} returned invalid emitted_volume_ml")
        if request.reservoir_id is None:
            if status.reservoir_remaining_ml is not None:
                raise RuntimeError(f"fluid emitter {emitter_id!r} returned volume for an absent reservoir")
        else:
            if not _is_non_negative_finite(status.reservoir_remaining_ml):
                raise RuntimeError(f"fluid emitter {emitter_id!r} omitted or invalidated reservoir_remaining_ml")
            reservoir = self._reservoirs[request.reservoir_id]
            assert status.reservoir_remaining_ml is not None
            if status.reservoir_remaining_ml > reservoir.capacity_ml:
                raise RuntimeError(f"fluid emitter {emitter_id!r} returned reservoir volume above capacity")
        if type(status.flowing) is not bool:
            raise TypeError(f"fluid emitter {emitter_id!r} returned a non-boolean flowing flag")
        if status.stop_reason is not None and (type(status.stop_reason) is not str or not status.stop_reason):
            raise TypeError(f"fluid emitter {emitter_id!r} returned an invalid stop_reason")
        if status.state in {FluidEmitterState.PAUSED, FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED}:
            if status.flowing:
                raise RuntimeError(f"fluid emitter {emitter_id!r} cannot flow in state {status.state.value}")
        elif status.state is FluidEmitterState.ACTIVE and not status.flowing:
            raise RuntimeError(f"fluid emitter {emitter_id!r} must flow in the active state")
        elif status.state is FluidEmitterState.ARMED and status.flowing:
            raise RuntimeError(f"fluid emitter {emitter_id!r} cannot flow in the armed state")
        if enforce_generation:
            if self._generation is None:
                if minimum_generation is not None and status.generation <= minimum_generation:
                    raise RuntimeError(
                        f"fluid emitter {emitter_id!r} remained in generation {status.generation}; "
                        f"expected a generation newer than {minimum_generation}"
                    )
                self._generation = status.generation
            elif status.generation != self._generation:
                raise RuntimeError(
                    f"fluid emitter {emitter_id!r} returned generation {status.generation}; expected {self._generation}"
                )
        if enforce_history:
            self._validate_history(status, request)
        return status

    def _validate_history(self, status: FluidEmitterStatus, request: FluidEmitterRequest) -> None:
        emitter_id = request.emitter_id
        assert emitter_id is not None
        previous = self._statuses.get(emitter_id)
        if previous is None:
            return
        if status.started_tick != previous.started_tick:
            raise RuntimeError(f"fluid emitter {emitter_id!r} changed started_tick within one schedule")
        if status.reserved_particles != previous.reserved_particles:
            raise RuntimeError(f"fluid emitter {emitter_id!r} changed reserved_particles within one schedule")
        if status.emitted_particles < previous.emitted_particles:
            raise RuntimeError(f"fluid emitter {emitter_id!r} emitted_particles moved backwards")
        if status.emitted_volume_ml < previous.emitted_volume_ml:
            raise RuntimeError(f"fluid emitter {emitter_id!r} emitted_volume_ml moved backwards")
        if (
            status.reservoir_remaining_ml is not None
            and previous.reservoir_remaining_ml is not None
            and status.reservoir_remaining_ml > previous.reservoir_remaining_ml
        ):
            raise RuntimeError(f"fluid emitter {emitter_id!r} reservoir_remaining_ml increased within one schedule")
        if previous.state in {FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED}:
            if status.state is not previous.state:
                raise RuntimeError(f"fluid emitter {emitter_id!r} left terminal state {previous.state.value}")
            if (
                status.emitted_particles != previous.emitted_particles
                or status.emitted_volume_ml != previous.emitted_volume_ml
            ):
                raise RuntimeError(f"fluid emitter {emitter_id!r} changed counters after becoming terminal")

    @staticmethod
    def _validate_enabled_transition(
        status: FluidEmitterStatus,
        *,
        request: FluidEmitterRequest,
        enabled: bool,
        operation: str,
    ) -> None:
        if not enabled:
            if status.state is not FluidEmitterState.PAUSED or status.flowing:
                raise RuntimeError(f"fluid emitter {operation} did not return a paused status")
            return
        if request.trigger.mode is FluidTriggerMode.MANUAL:
            if status.state is not FluidEmitterState.ACTIVE or not status.flowing:
                raise RuntimeError(f"fluid emitter {operation} did not activate its manual schedule")
            return
        if status.state not in {FluidEmitterState.ARMED, FluidEmitterState.ACTIVE}:
            raise RuntimeError(f"fluid emitter {operation} returned terminal state {status.state.value}")

    @staticmethod
    def _validate_terminal(status: FluidEmitterStatus, *, operation: str) -> None:
        if status.state not in {FluidEmitterState.COMPLETED, FluidEmitterState.STOPPED} or status.flowing:
            raise RuntimeError(f"fluid emitter {operation} returned a non-terminal stop status")

    def _cleanup_partial(self, *, operation: str) -> tuple[Exception, ...]:
        errors: list[Exception] = []
        for emitter_id in reversed(tuple(self._registered)):
            try:
                self._stop_or_confirm_absent(emitter_id, operation=operation)
            except Exception as exc:
                errors.append(exc)
            else:
                self._discard_registered(emitter_id)
        return tuple(errors)

    def _stop_or_confirm_absent(self, emitter_id: str, *, operation: str) -> None:
        request = self._declared[emitter_id]
        try:
            raw_status = self._service.stop(emitter_id)
        except KeyError as stop_missing:
            try:
                self._service.status(emitter_id)
            except KeyError:
                return
            except Exception as status_error:
                raise ExceptionGroup(
                    f"fluid emitter {emitter_id!r} stop failed and absence could not be confirmed",
                    [stop_missing, status_error],
                ) from None
            raise RuntimeError(
                f"fluid emitter {emitter_id!r} stop reported an unknown ID but status still found it"
            ) from stop_missing
        # Reset may advance again while a failed batch is being registered.
        # Cleanup proves this exact ID terminal without adopting its generation
        # or comparing counters with a schedule from an older generation.
        status = self._validate_status(
            raw_status,
            request,
            operation=operation,
            enforce_generation=False,
            enforce_history=False,
        )
        self._statuses[emitter_id] = status
        self._validate_terminal(status, operation=operation)

    def _discard_registered(self, emitter_id: str) -> None:
        if emitter_id in self._registered:
            self._registered.remove(emitter_id)
        self._statuses.pop(emitter_id, None)

    def _require_open(self) -> None:
        if self._closed:
            raise RuntimeError("liquid emitter controller is closed")


def _is_non_negative_finite(value: object) -> bool:
    if type(value) not in {float, int}:
        return False
    number = cast(float | int, value)
    return math.isfinite(number) and number >= 0.0


def _validate_reservoir_status(
    status: object,
    spec: FluidReservoirSpec,
    *,
    require_initial_volume: bool,
) -> FluidReservoirStatus:
    if type(status) is not FluidReservoirStatus:
        raise TypeError("fluid reservoir operation must return an exact FluidReservoirStatus")
    if (status.reservoir_id, status.fluid_id) != (spec.reservoir_id, spec.fluid_id):
        raise RuntimeError("fluid reservoir operation returned a mismatched identity")
    if type(status.generation) is not int or status.generation <= 0:
        raise RuntimeError("fluid reservoir operation returned an invalid generation")
    if not _is_non_negative_finite(status.capacity_ml) or not _is_non_negative_finite(status.initial_volume_ml):
        raise RuntimeError("fluid reservoir operation returned invalid capacity accounting")
    if (status.capacity_ml, status.initial_volume_ml) != (spec.capacity_ml, spec.initial_volume_ml):
        raise RuntimeError("fluid reservoir operation returned mismatched capacity accounting")
    if not _is_non_negative_finite(status.remaining_volume_ml) or not (
        0.0 <= status.remaining_volume_ml <= status.capacity_ml
    ):
        raise RuntimeError("fluid reservoir operation returned invalid remaining volume")
    if require_initial_volume and status.remaining_volume_ml != spec.initial_volume_ml:
        raise RuntimeError("fluid reservoir creation did not preserve initial_volume_ml")
    return status


__all__ = ("LiquidEmitterController",)
