"""Core-neutral orchestration for safe authored-command replay."""

from __future__ import annotations

import asyncio
import hashlib
import inspect
import math
import re
import time
from collections import deque
from collections.abc import Coroutine, Mapping, Sequence
from contextlib import suppress
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING, Any, Protocol

if TYPE_CHECKING:
    from fastsim.control import (
        ChunkResult,
        ControlChunk,
        ControlFrame,
        ControlObservationRef,
        ControlSubmission,
        ControlTrack,
        WorldDependencyStamp,
    )

from ._contract import (
    APPLIED_KIND,
    APPLIED_SCHEMA_ID,
    AUTHORED_KIND,
    AUTHORED_MEDIA_TYPE,
    AUTHORED_PAYLOAD_CODEC,
    AUTHORED_SCHEMA_ID,
    AUTHORED_STREAM_ID,
    LIFECYCLE_KIND,
    LIFECYCLE_MEDIA_TYPE,
    LIFECYCLE_PAYLOAD_CODEC,
    LIFECYCLE_SCHEMA_ID,
    LIFECYCLE_STREAM_ID,
    PLUGIN_VERSION,
    TERMINAL_SEMANTIC_CUT,
)
from .errors import ReplayCancelled, ReplayCompatibilityError, ReplayControlError, ReplayInputError
from .offline import ReplayReader

_HEARTBEAT_INTERVAL_S = 0.25
_HEARTBEAT_OPERATION_TIMEOUT_S = 0.5


class ControlSessionPort(Protocol):
    session_id: str
    run_id: str
    closed: bool

    async def observe(self, timeout: float | None = None) -> ControlContextPort: ...

    async def submit(
        self,
        chunk: ControlChunk,
        *,
        planning_submission: object | None = None,
    ) -> ControlSubmission: ...

    async def cancel(self, chunk_id: str, timeout: float | None = None) -> object: ...

    async def heartbeat(self, timeout: float | None = None) -> object: ...

    async def close(self, timeout: float | None = None) -> None: ...


class ControlServicePort(Protocol):
    async def open_session(self, timeout: float | None = None) -> ControlSessionPort: ...


class ControlContextPort(Protocol):
    generation: int
    dependency: WorldDependencyStamp
    observation_ref: ControlObservationRef


class AxisDescriptorPort(Protocol):
    name: str
    units: tuple[str, ...]


class CommandSpaceDescriptorPort(Protocol):
    command_space_id: str
    controller_ids: tuple[str, ...]
    axes: tuple[AxisDescriptorPort, ...]
    frame_requirement: str
    allowed_frames: tuple[str, ...] | None
    required_semantics: Mapping[str, tuple[str, ...]]
    unit_rule: str
    supports_linear: bool


class ControllerExecutionDescriptorPort(Protocol):
    controller_id: str
    terminal_policies: tuple[str, ...]
    supports_convergence: bool


class TargetDescriptorPort(Protocol):
    entity_id: str
    resource_group: str
    command_spaces: tuple[CommandSpaceDescriptorPort, ...]
    controller_executions: tuple[ControllerExecutionDescriptorPort, ...]


@dataclass(frozen=True, slots=True)
class ReplayExecutionConfig:
    timing_mode: str
    speed: float
    execution_mode: str
    chunk_timeout_s: float
    max_in_flight: int = 32

    def __post_init__(self) -> None:
        if self.timing_mode not in {"recorded_sim_time", "as_fast_as_valid"}:
            raise ReplayInputError("timing.mode is unsupported")
        if self.execution_mode not in {"sequential", "recorded_preemption"}:
            raise ReplayInputError("execution.mode is unsupported")
        if type(self.speed) not in {int, float} or not math.isfinite(self.speed) or not (0.0 < self.speed <= 1000.0):
            raise ReplayInputError("timing.speed must be in (0,1000]")
        if (
            type(self.chunk_timeout_s) not in {int, float}
            or not math.isfinite(self.chunk_timeout_s)
            or not (0.0 < self.chunk_timeout_s <= 3600.0)
        ):
            raise ReplayInputError("execution.chunk_timeout_s must be in (0,3600]")
        if type(self.max_in_flight) is not int or not (1 <= self.max_in_flight <= 1024):
            raise ReplayInputError("execution.max_in_flight must be an integer in [1,1024]")


@dataclass(frozen=True, slots=True)
class AuthoredCommand:
    record_sequence: int
    source_sim_time_s: float
    source_chunk_id: str
    source_digest: str
    chunk: ControlChunk
    source_generation: int = 0


@dataclass(frozen=True, slots=True)
class ReplayRunSummary:
    submitted: int
    terminal: int
    source_first_sequence: int
    source_last_sequence: int


def load_authored_commands(reader: ReplayReader) -> tuple[AuthoredCommand, ...]:
    """Decode every authored Chunk only after FSRReader validated the full file."""

    if not reader.footer.command_replayable:
        raise ReplayInputError("FSR footer declares command_replayable=false")
    streams = {stream.stream_id: stream for stream in reader.streams}
    stream = streams.get(AUTHORED_STREAM_ID)
    if stream is None:
        applied = tuple(
            item
            for item in streams.values()
            if item.record_schema_id == APPLIED_SCHEMA_ID or item.attributes.get("kind") == APPLIED_KIND
        )
        if applied:
            raise ReplayInputError("recording contains applied frames but no portable authored command stream")
        raise ReplayInputError(f"recording has no required {AUTHORED_STREAM_ID!r} stream")
    expected = (
        stream.record_schema_id == AUTHORED_SCHEMA_ID,
        stream.media_type == AUTHORED_MEDIA_TYPE,
        stream.payload_codec == AUTHORED_PAYLOAD_CODEC,
        stream.attributes.get("kind") == AUTHORED_KIND,
        stream.required,
    )
    if expected != (True, True, True, True, True):
        raise ReplayInputError("authored control stream definition differs from the frozen Replay v1 contract")

    try:
        from fastsim.control import chunk_digest, decode_chunk
    except ImportError as error:
        message = "command Replay requires FastSim Core; offline ReplayReader remains available"
        raise ReplayInputError(message) from error

    commands: list[AuthoredCommand] = []
    seen_ids: set[str] = set()
    for record in reader.iter_records(AUTHORED_STREAM_ID):
        try:
            chunk = decode_chunk(record.payload)
            digest = chunk_digest(chunk)
        except Exception as error:
            raise ReplayInputError(f"invalid authored ControlChunk at sequence {record.ref.record_sequence}") from error
        chunk_id = chunk.chunk_id
        if chunk_id in seen_ids:
            raise ReplayInputError(f"duplicate authored chunk_id {chunk_id!r}")
        seen_ids.add(chunk_id)
        sim_time_s = record.ref.sim_time_s
        if sim_time_s is None:
            raise ReplayInputError("authored ControlChunk has no source simulation timestamp")
        commands.append(
            AuthoredCommand(
                record_sequence=record.ref.record_sequence,
                source_sim_time_s=sim_time_s,
                source_chunk_id=chunk_id,
                source_digest=digest,
                chunk=chunk,
                source_generation=record.ref.generation,
            )
        )
    if not commands:
        raise ReplayInputError("authored control stream is empty")
    if tuple(item.record_sequence for item in commands) != tuple(
        sorted(item.record_sequence for item in commands)
    ):
        raise ReplayInputError("authored chunks are not in accepted global order")
    _validate_source_clock(commands)
    return tuple(commands)


def load_source_terminal_sim_time(
    reader: ReplayReader,
    commands: Sequence[AuthoredCommand],
) -> float | None:
    """Read the authoritative terminal cut without requiring it from older FSR files."""

    if not commands:
        raise ReplayInputError("source terminal lookup requires authored commands")
    stream = next((item for item in reader.streams if item.stream_id == LIFECYCLE_STREAM_ID), None)
    if stream is None:
        return None
    contract = (
        stream.record_schema_id,
        stream.media_type,
        stream.payload_codec,
        stream.attributes.get("kind"),
        stream.required,
    )
    expected = (
        LIFECYCLE_SCHEMA_ID,
        LIFECYCLE_MEDIA_TYPE,
        LIFECYCLE_PAYLOAD_CODEC,
        LIFECYCLE_KIND,
        True,
    )
    if contract != expected:
        return None

    terminal_times: list[float] = []
    for record in reader.iter_records(LIFECYCLE_STREAM_ID):
        payload = record.decoded
        if not isinstance(payload, Mapping) or payload.get("event_kind") != TERMINAL_SEMANTIC_CUT:
            continue
        if payload.get("schema") != LIFECYCLE_SCHEMA_ID:
            raise ReplayInputError("terminal lifecycle record has an incompatible schema")
        committed = payload.get("committed")
        if not isinstance(committed, Mapping):
            raise ReplayInputError("terminal lifecycle record has no committed simulation stamp")
        if record.ref.generation != commands[0].source_generation:
            raise ReplayInputError("source terminal semantic cut crosses a generation boundary")
        ref_time = _source_sim_time(record.ref.sim_time_s, "terminal lifecycle record")
        committed_time = _source_sim_time(committed.get("sim_time_s"), "terminal committed stamp")
        if not math.isclose(ref_time, committed_time, rel_tol=1e-12, abs_tol=1e-12):
            raise ReplayInputError("terminal lifecycle record and committed stamp disagree")
        terminal_times.append(ref_time)

    if not terminal_times:
        return None
    if len(terminal_times) != 1:
        raise ReplayInputError("source FSR contains multiple terminal semantic cuts")
    terminal_time = terminal_times[0]
    if terminal_time < commands[-1].source_sim_time_s:
        raise ReplayInputError("source terminal semantic cut precedes the final authored command")
    return terminal_time


def verify_simulation_contract(source_manifest: Mapping[str, Any], target_manifest: object) -> None:
    verify_physics_integration_contract(source_manifest, target_manifest)
    source_replay_digest = source_manifest.get("replay_contract_digest")
    if isinstance(target_manifest, Mapping):
        target_replay_digest = target_manifest.get("replay_contract_digest")
    else:
        target_replay_digest = getattr(target_manifest, "replay_contract_digest", None)
    if source_replay_digest is not None or target_replay_digest is not None:
        if not _is_lowercase_sha256(source_replay_digest):
            raise ReplayCompatibilityError("source FSR manifest has no valid replay_contract_digest")
        if not _is_lowercase_sha256(target_replay_digest):
            raise ReplayCompatibilityError("target run manifest has no valid replay_contract_digest")
        if source_replay_digest != target_replay_digest:
            raise ReplayCompatibilityError("source and target replay contracts differ")
        return

    source_digest = source_manifest.get("simulation_contract_digest")
    if not _is_lowercase_sha256(source_digest):
        raise ReplayCompatibilityError("source FSR manifest has no valid simulation_contract_digest")
    if isinstance(target_manifest, Mapping):
        target_digest = target_manifest.get("simulation_contract_digest")
    else:
        target_digest = getattr(target_manifest, "simulation_contract_digest", None)
    if not _is_lowercase_sha256(target_digest):
        raise ReplayCompatibilityError("target run manifest has no valid simulation_contract_digest")
    if source_digest != target_digest:
        raise ReplayCompatibilityError("source and target simulation contracts differ")


def verify_physics_integration_contract(
    source_manifest: Mapping[str, Any],
    target_manifest: object,
) -> None:
    """Require matching native integration semantics for recordings that declare them.

    Historical recordings predate this contract and remain replayable.  Once a
    source recording declares the contract, however, the target must declare the
    same canonical digest so an outer 60 Hz clock cannot silently replay against
    a different native substep policy.
    """

    source_rates = source_manifest.get("rates")
    if not isinstance(source_rates, Mapping):
        return
    source_digest = source_rates.get("physics_integration_contract_digest")
    if source_digest is None:
        return
    if not _is_lowercase_sha256(source_digest):
        raise ReplayCompatibilityError(
            "source FSR manifest has no valid physics integration contract digest"
        )

    if isinstance(target_manifest, Mapping):
        target_rates = target_manifest.get("rates")
    else:
        target_rates = getattr(target_manifest, "rates", None)
    if not isinstance(target_rates, Mapping):
        raise ReplayCompatibilityError(
            "target run manifest has no valid physics integration contract digest"
        )
    target_digest = target_rates.get("physics_integration_contract_digest")
    if not _is_lowercase_sha256(target_digest):
        raise ReplayCompatibilityError(
            "target run manifest has no valid physics integration contract digest"
        )
    if source_digest != target_digest:
        raise ReplayCompatibilityError("source and target physics integration contracts differ")


def _is_lowercase_sha256(value: object) -> bool:
    return type(value) is str and re.fullmatch(r"[0-9a-f]{64}", value) is not None


def validate_target_contract(
    commands: Sequence[AuthoredCommand],
    descriptors: Sequence[TargetDescriptorPort],
) -> None:
    """Prove every source track can be rebound before opening a control session."""

    if not descriptors:
        raise ReplayCompatibilityError("target control grant exposes no bound resources")
    for command in commands:
        for track in command.chunk.tracks:
            descriptor = _target_for_track(track, descriptors)
            space = _target_space(descriptor, track.command_space.value, track.controller.value)
            target_axes = tuple(axis.name for axis in space.axes)
            for frame in track.frames:
                _validate_frame_contract(track, frame, descriptor, space, target_axes)
            _validate_execution_contract(command.chunk, track, descriptor)


def _validate_source_clock(commands: Sequence[AuthoredCommand]) -> None:
    generations = {command.source_generation for command in commands}
    if len(generations) != 1:
        raise ReplayInputError("authored commands span multiple source generations")
    previous = commands[0].source_sim_time_s
    for command in commands[1:]:
        if command.source_sim_time_s < previous:
            raise ReplayInputError("authored command simulation time moves backwards")
        previous = command.source_sim_time_s


class CommandReplayRunner:
    """Open one fresh session, rebind every command, and await fresh results."""

    def __init__(
        self,
        *,
        control: ControlServicePort,
        target_descriptors: Sequence[TargetDescriptorPort],
        commands: Sequence[AuthoredCommand],
        config: ReplayExecutionConfig,
        source_terminal_sim_time_s: float | None = None,
    ) -> None:
        if not commands:
            raise ReplayInputError("CommandReplayRunner requires authored commands")
        self._control = control
        self._descriptors = tuple(target_descriptors)
        if not self._descriptors:
            raise ReplayCompatibilityError("target control grant exposes no bound resources")
        self._commands = tuple(commands)
        _validate_source_clock(self._commands)
        self._config = config
        if source_terminal_sim_time_s is not None:
            terminal_time = _source_sim_time(source_terminal_sim_time_s, "source terminal semantic cut")
            if terminal_time < self._commands[-1].source_sim_time_s:
                raise ReplayInputError("source terminal semantic cut precedes the final authored command")
            self._source_terminal_sim_time_s: float | None = terminal_time
        else:
            self._source_terminal_sim_time_s = None
        self._session: ControlSessionPort | None = None
        self._submitted: dict[str, object] = {}
        self._submitted_count = 0
        self._cancelled = asyncio.Event()
        self._cancel_lock = asyncio.Lock()
        self._close_lock = asyncio.Lock()
        self._keepalive_stop = asyncio.Event()
        self._opening_task: asyncio.Task[ControlSessionPort] | None = None
        self._keepalive_task: asyncio.Task[None] | None = None
        self._operation_task: asyncio.Task[int] | None = None
        self._session_close_task: asyncio.Task[None] | None = None
        self._cleanup_tasks: set[asyncio.Task[Any]] = set()

    async def run(self) -> ReplayRunSummary:
        if self._cancelled.is_set():
            raise ReplayCancelled("Replay was cancelled before session opening")
        opening = asyncio.create_task(
            self._control.open_session(self._config.chunk_timeout_s),
            name="fastsim-replay-open-session",
        )
        self._opening_task = opening
        try:
            session = await asyncio.shield(opening)
        finally:
            if opening.done() and self._opening_task is opening:
                self._opening_task = None
        self._session = session
        if self._cancelled.is_set():
            try:
                raise ReplayCancelled("Replay was cancelled while opening its control session")
            finally:
                await self._close_session(time.monotonic() + self._config.chunk_timeout_s)
        operation = asyncio.create_task(self._run_commands(session), name="fastsim-replay-commands")
        self._operation_task = operation
        keepalive = asyncio.create_task(self._keep_session_alive(session), name="fastsim-replay-heartbeat")
        self._keepalive_task = keepalive
        terminal = 0
        try:
            done, _ = await asyncio.wait((operation, keepalive), return_when=asyncio.FIRST_COMPLETED)
            if keepalive in done and not operation.done():
                if self._cancelled.is_set():
                    raise ReplayCancelled("Replay was cancelled while a command was active")
                await keepalive
                raise ReplayControlError("control session heartbeat stopped before Replay completed")
            terminal = await operation
            return ReplayRunSummary(
                submitted=self._submitted_count,
                terminal=terminal,
                source_first_sequence=self._commands[0].record_sequence,
                source_last_sequence=self._commands[-1].record_sequence,
            )
        finally:
            teardown_deadline = time.monotonic() + self._config.chunk_timeout_s
            try:
                operation_deadline = _phase_deadline(
                    teardown_deadline,
                    fraction=0.5,
                    operation="stopping Replay command operation",
                )
                await self._stop_operation(operation, operation_deadline)
            finally:
                try:
                    keepalive_deadline = _phase_deadline(
                        teardown_deadline,
                        fraction=0.5,
                        operation="stopping Replay keepalive",
                    )
                    await self._stop_keepalive(keepalive_deadline)
                finally:
                    await self._close_session(teardown_deadline)

    async def cancel(self, timeout_s: float | None = None) -> None:
        self._cancelled.set()
        timeout = self._config.chunk_timeout_s if timeout_s is None else timeout_s
        if type(timeout) not in {int, float} or not math.isfinite(timeout) or timeout <= 0.0:
            raise ReplayInputError("Replay cancellation timeout must be finite and positive")
        deadline = time.monotonic() + float(timeout)
        await _acquire_before(self._cancel_lock, deadline, operation="Replay cancellation")
        try:
            try:
                keepalive_deadline = _phase_deadline(
                    deadline,
                    fraction=0.25,
                    operation="stopping Replay keepalive",
                )
                await self._stop_keepalive(keepalive_deadline)
            finally:
                try:
                    operation = self._operation_task
                    if operation is not None:
                        operation_deadline = _phase_deadline(
                            deadline,
                            fraction=0.5,
                            operation="stopping Replay command operation",
                        )
                        await self._stop_operation(operation, operation_deadline)
                finally:
                    try:
                        opening = self._opening_task
                        if opening is not None:
                            opening_deadline = _phase_deadline(
                                deadline,
                                fraction=0.5,
                                operation="stopping Replay session opening",
                            )
                            await self._stop_opening(opening, opening_deadline)
                    finally:
                        session = self._session
                        if session is not None:
                            if session.closed:
                                close_task = self._session_close_task
                                if close_task is not None and not close_task.done():
                                    close_task.cancel()
                                    self._track_cleanup_task(close_task)
                                self._session_close_task = None
                                self._session = None
                                self._submitted.clear()
                            else:
                                try:
                                    await self._cancel_submissions(session, deadline)
                                finally:
                                    await self._close_session(deadline)
        finally:
            self._cancel_lock.release()

    async def _run_commands(self, session: ControlSessionPort) -> int:
        if self._config.execution_mode == "sequential":
            terminal, target_start_time = await self._run_sequential(session)
        else:
            terminal, target_start_time = await self._run_recorded_preemption(session)
        await self._wait_for_source_terminal(session, target_start_time)
        return terminal

    async def _keep_session_alive(self, session: ControlSessionPort) -> None:
        try:
            while not self._keepalive_stop.is_set():
                timeout = min(self._config.chunk_timeout_s, _HEARTBEAT_OPERATION_TIMEOUT_S)
                ticket = await session.heartbeat(timeout)
                await _await_ticket(ticket, timeout)
                try:
                    await asyncio.wait_for(self._keepalive_stop.wait(), timeout=_HEARTBEAT_INTERVAL_S)
                except TimeoutError:
                    continue
        except asyncio.CancelledError:
            raise
        except Exception as error:
            raise ReplayControlError("control session heartbeat failed") from error

    async def _stop_keepalive(self, deadline: float | None = None) -> None:
        self._keepalive_stop.set()
        task = self._keepalive_task
        if task is None:
            return
        if not task.done():
            task.cancel()
        if deadline is None:
            deadline = time.monotonic() + self._config.chunk_timeout_s
        remaining = _remaining_seconds(deadline, operation="stopping Replay keepalive")
        done, _ = await asyncio.wait((task,), timeout=remaining)
        if task not in done:
            raise TimeoutError("timed out stopping Replay keepalive")
        try:
            with suppress(asyncio.CancelledError):
                await task
        finally:
            if self._keepalive_task is task:
                self._keepalive_task = None

    async def _stop_operation(self, task: asyncio.Task[int], deadline: float) -> None:
        if not task.done():
            task.cancel()
        remaining = _remaining_seconds(deadline, operation="stopping Replay command operation")
        done, _ = await asyncio.wait((task,), timeout=remaining)
        if task not in done:
            raise TimeoutError("timed out stopping Replay command operation")
        try:
            with suppress(asyncio.CancelledError):
                await task
        finally:
            if self._operation_task is task:
                self._operation_task = None

    async def _stop_opening(self, task: asyncio.Task[ControlSessionPort], deadline: float) -> None:
        if not task.done():
            task.cancel()
        remaining = _remaining_seconds(deadline, operation="stopping Replay session opening")
        done, _ = await asyncio.wait((task,), timeout=remaining)
        if task not in done:
            raise TimeoutError("timed out stopping Replay session opening")
        try:
            with suppress(asyncio.CancelledError):
                session = await task
                if self._session is None:
                    self._session = session
        finally:
            if self._opening_task is task:
                self._opening_task = None

    async def _run_sequential(self, session: ControlSessionPort) -> tuple[int, float]:
        first_source_time = self._commands[0].source_sim_time_s
        initial_context = await session.observe(self._config.chunk_timeout_s)
        target_start_time = _context_sim_time(initial_context)
        terminal = 0
        for ordinal, command in enumerate(self._commands, 1):
            self._raise_if_cancelled()
            context = initial_context if ordinal == 1 else await session.observe(self._config.chunk_timeout_s)
            if self._config.timing_mode == "recorded_sim_time":
                due = target_start_time + (command.source_sim_time_s - first_source_time) / self._config.speed
                context = await self._wait_until_sim_time(session, due)
            fresh = rebind_chunk(
                command,
                context=context,
                session=session,
                descriptors=self._descriptors,
                ordinal=ordinal,
                absolute_start_sim_time_s=None,
            )
            result = await self._submit_and_wait(session, fresh)
            _require_terminal_success(result, allow_preempted=False, final=True)
            terminal += 1
        return terminal, target_start_time

    async def _run_recorded_preemption(self, session: ControlSessionPort) -> tuple[int, float]:
        submissions: deque[tuple[str, ControlSubmission]] = deque()
        first_source_time = self._commands[0].source_sim_time_s
        initial_context = await session.observe(self._config.chunk_timeout_s)
        target_start_time = _context_sim_time(initial_context)
        terminal = 0
        for ordinal, command in enumerate(self._commands, 1):
            if len(submissions) >= self._config.max_in_flight:
                chunk_id, oldest = submissions.popleft()
                result = await _wait_result(oldest, self._config.chunk_timeout_s)
                _require_terminal_success(result, allow_preempted=bool(submissions), final=False)
                self._submitted.pop(chunk_id, None)
                terminal += 1
            self._raise_if_cancelled()
            context = initial_context if ordinal == 1 else await session.observe(self._config.chunk_timeout_s)
            absolute: float | None = None
            if self._config.timing_mode == "recorded_sim_time":
                absolute = target_start_time + (command.source_sim_time_s - first_source_time) / self._config.speed
                if absolute <= _context_sim_time(context):
                    absolute = None
            fresh = rebind_chunk(
                command,
                context=context,
                session=session,
                descriptors=self._descriptors,
                ordinal=ordinal,
                absolute_start_sim_time_s=absolute,
            )
            submission = await session.submit(fresh)
            await _wait_admitted(submission, self._config.chunk_timeout_s)
            self._submitted[fresh.chunk_id] = submission
            self._submitted_count += 1
            submissions.append((fresh.chunk_id, submission))

        while submissions:
            self._raise_if_cancelled()
            chunk_id, submission = submissions.popleft()
            result = await _wait_result(submission, self._config.chunk_timeout_s)
            _require_terminal_success(
                result,
                allow_preempted=bool(submissions),
                final=not submissions,
            )
            self._submitted.pop(chunk_id, None)
            terminal += 1
        return terminal, target_start_time

    async def _wait_for_source_terminal(self, session: ControlSessionPort, target_start_time: float) -> None:
        source_terminal_time = self._source_terminal_sim_time_s
        if self._config.timing_mode != "recorded_sim_time" or source_terminal_time is None:
            return
        first_source_time = self._commands[0].source_sim_time_s
        target_terminal_time = target_start_time + (source_terminal_time - first_source_time) / self._config.speed
        await self._wait_until_sim_time(session, target_terminal_time)

    async def _submit_and_wait(self, session: ControlSessionPort, chunk: ControlChunk) -> ChunkResult:
        submission = await session.submit(chunk)
        await _wait_admitted(submission, self._config.chunk_timeout_s)
        self._submitted[chunk.chunk_id] = submission
        self._submitted_count += 1
        result = await _wait_result(submission, self._config.chunk_timeout_s)
        self._submitted.pop(chunk.chunk_id, None)
        return result

    async def _wait_until_sim_time(self, session: ControlSessionPort, due: float) -> ControlContextPort:
        deadline = time.monotonic() + self._config.chunk_timeout_s
        while True:
            self._raise_if_cancelled()
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise ReplayControlError("timed out waiting for recorded simulation time")
            context = await session.observe(remaining)
            if _context_sim_time(context) >= due:
                return context
            await asyncio.sleep(min(0.001, remaining))

    async def _cancel_submissions(self, session: ControlSessionPort, deadline: float) -> None:
        pending = deque(self._submitted)
        if not pending:
            return
        remaining = _remaining_seconds(deadline, operation="cancelling Replay commands")
        phase_deadline = time.monotonic() + remaining * 0.5

        async def worker() -> None:
            while pending:
                chunk_id = pending.popleft()
                try:
                    operation_timeout = _remaining_seconds(phase_deadline, operation="cancelling Replay command")
                    ticket = await self._await_cleanup_coroutine(
                        session.cancel(chunk_id, operation_timeout),
                        timeout=operation_timeout,
                        operation="cancelling Replay command",
                    )
                    operation_timeout = _remaining_seconds(phase_deadline, operation="awaiting Replay cancellation")
                    await self._await_cleanup_coroutine(
                        _await_ticket(ticket, operation_timeout),
                        timeout=operation_timeout,
                        operation="awaiting Replay cancellation",
                    )
                except Exception:
                    continue

        worker_count = min(8, self._config.max_in_flight, len(pending))
        await asyncio.gather(*(worker() for _ in range(worker_count)))

    async def _close_session(self, deadline: float | None = None) -> None:
        if deadline is None:
            deadline = time.monotonic() + self._config.chunk_timeout_s
        await _acquire_before(self._close_lock, deadline, operation="closing Replay control session")
        try:
            session = self._session
            if session is None:
                return
            if session.closed:
                close_task = self._session_close_task
                if close_task is not None and not close_task.done():
                    close_task.cancel()
                    self._track_cleanup_task(close_task)
                self._session_close_task = None
                self._session = None
                self._submitted.clear()
                return
            timeout = _remaining_seconds(deadline, operation="closing Replay control session")
            close_task = self._session_close_task
            if close_task is not None and close_task.cancelled():
                self._session_close_task = None
                close_task = None
            if close_task is None:
                close_task = asyncio.create_task(
                    session.close(timeout),
                    name="fastsim-replay-close-session",
                )
                close_task.add_done_callback(_consume_task_result)
                self._session_close_task = close_task
            try:
                done, _ = await asyncio.wait((close_task,), timeout=timeout)
            except BaseException:
                if not close_task.done():
                    close_task.cancel()
                raise
            if close_task not in done:
                close_task.cancel()
                raise TimeoutError("timed out closing Replay control session")
            try:
                await close_task
            finally:
                if self._session_close_task is close_task:
                    self._session_close_task = None
            if self._session is session:
                self._session = None
                self._submitted.clear()
        finally:
            self._close_lock.release()

    async def _await_cleanup_coroutine(
        self,
        coroutine: Coroutine[Any, Any, Any],
        *,
        timeout: float,
        operation: str,
    ) -> Any:
        task = asyncio.create_task(coroutine)
        try:
            done, _ = await asyncio.wait((task,), timeout=timeout)
        except BaseException:
            if not task.done():
                task.cancel()
                self._track_cleanup_task(task)
            raise
        if task not in done:
            task.cancel()
            self._track_cleanup_task(task)
            raise TimeoutError(f"timed out while {operation}")
        return await task

    def _track_cleanup_task(self, task: asyncio.Task[Any]) -> None:
        if task in self._cleanup_tasks:
            return
        self._cleanup_tasks.add(task)
        task.add_done_callback(self._cleanup_task_done)

    def _cleanup_task_done(self, task: asyncio.Task[Any]) -> None:
        self._cleanup_tasks.discard(task)
        _consume_task_result(task)

    def _raise_if_cancelled(self) -> None:
        if self._cancelled.is_set():
            raise ReplayCancelled("Replay was cancelled")


def rebind_chunk(
    command: AuthoredCommand,
    *,
    context: ControlContextPort,
    session: ControlSessionPort,
    descriptors: Sequence[TargetDescriptorPort],
    ordinal: int,
    absolute_start_sim_time_s: float | None,
) -> ControlChunk:
    """Replace stale authority and target identities while preserving authored intent."""

    from fastsim.control import (
        ActuatorResource,
        ChunkStartMode,
        ChunkTiming,
        ControlChunk,
        ControlFrame,
        ControlProvenance,
        ControlTrack,
        ResourceGroupId,
    )
    from fastsim.runtime import EntityId

    original = command.chunk
    rebound_tracks: list[ControlTrack] = []
    for track in original.tracks:
        descriptor = _target_for_track(track, descriptors)
        space = _target_space(descriptor, track.command_space.value, track.controller.value)
        target_axes = tuple(axis.name for axis in space.axes)
        rebound_frames: list[ControlFrame] = []
        for frame in track.frames:
            _validate_frame_contract(track, frame, descriptor, space, target_axes)
            index = {axis: position for position, axis in enumerate(frame.axes)}
            rebound_frames.append(
                ControlFrame(
                    time_from_start_s=frame.time_from_start_s,
                    axes=target_axes,
                    values=tuple(frame.values[index[axis]] for axis in target_axes),
                    units=tuple(frame.units[index[axis]] for axis in target_axes),
                    frame=frame.frame,
                    dtype=frame.dtype,
                )
            )
        rebound_tracks.append(
            ControlTrack(
                track_id=track.track_id,
                resource=ActuatorResource(EntityId(descriptor.entity_id), ResourceGroupId(descriptor.resource_group)),
                controller=track.controller,
                command_space=track.command_space,
                frames=tuple(rebound_frames),
                interpolation=track.interpolation,
                semantics=track.semantics,
            )
        )

    chunk_id = f"replay-{ordinal:08d}-{command.source_digest[:16]}"
    timing = (
        ChunkTiming(start_mode=ChunkStartMode.NEXT_CONTROL_TICK)
        if absolute_start_sim_time_s is None
        else ChunkTiming(
            start_mode=ChunkStartMode.ABSOLUTE_SIM_TIME,
            start_sim_time_s=absolute_start_sim_time_s,
        )
    )
    provenance = ControlProvenance(
        producer="fastsim.replay",
        producer_version=PLUGIN_VERSION,
        trace_id=chunk_id,
        details={
            "original_chunk_digest": command.source_digest,
            "original_chunk_id": command.source_chunk_id,
            "original_generation": original.generation,
            "original_run_id": original.run_id,
            "original_session_id": original.session_id,
            "source_record_sequence": command.record_sequence,
        },
    )
    dependency = context.dependency
    observation = context.observation_ref
    generation = context.generation
    return ControlChunk(
        run_id=session.run_id,
        chunk_id=chunk_id,
        session_id=session.session_id,
        generation=generation,
        dependency=dependency,
        observation=observation,
        tracks=tuple(rebound_tracks),
        timing=timing,
        execution=replace(original.execution),
        provenance=provenance,
        produced_at_monotonic_ns=time.monotonic_ns(),
    )


def _target_for_track(
    track: ControlTrack,
    descriptors: Sequence[TargetDescriptorPort],
) -> TargetDescriptorPort:
    entity_id = track.resource.entity_id.value
    group = track.resource.group.value
    exact = tuple(
        item
        for item in descriptors
        if item.entity_id == entity_id and item.resource_group == group
    )
    if len(exact) == 1:
        return exact[0]
    by_group = tuple(item for item in descriptors if item.resource_group == group)
    if len(by_group) == 1:
        return by_group[0]
    raise ReplayCompatibilityError(f"cannot uniquely rebind authored resource {entity_id}/{group}")


def _target_space(
    descriptor: TargetDescriptorPort,
    command_space: str,
    controller: str,
) -> CommandSpaceDescriptorPort:
    spaces = descriptor.command_spaces
    matches = tuple(
        item
        for item in spaces
        if item.command_space_id == command_space and controller in item.controller_ids
    )
    if len(matches) != 1:
        raise ReplayCompatibilityError(
            f"target has no exact {controller}/{command_space} command contract"
        )
    axes = tuple(axis.name for axis in matches[0].axes)
    if not axes or any(type(axis) is not str for axis in axes) or len(set(axes)) != len(axes):
        raise ReplayCompatibilityError("target command space exposes invalid axes")
    return matches[0]


def _validate_frame_contract(
    track: ControlTrack,
    frame: ControlFrame,
    descriptor: TargetDescriptorPort,
    space: CommandSpaceDescriptorPort,
    target_axes: tuple[str, ...],
) -> None:
    if set(frame.axes) != set(target_axes):
        raise ReplayCompatibilityError(
            f"target axes differ for {descriptor.entity_id}/{descriptor.resource_group}"
        )
    target_axis_map = {axis.name: axis for axis in space.axes}
    for axis, unit in zip(frame.axes, frame.units, strict=True):
        allowed = target_axis_map[axis].units
        if unit not in allowed:
            raise ReplayCompatibilityError(f"unit {unit!r} is unsupported for target axis {axis!r}")
    if space.unit_rule == "uniform" and len(set(frame.units)) != 1:
        raise ReplayCompatibilityError("target command space requires one uniform unit")
    requirement = space.frame_requirement
    allowed_frames = space.allowed_frames
    if requirement == "required" and frame.frame is None:
        raise ReplayCompatibilityError("target command space requires an authored frame")
    if requirement == "forbidden" and frame.frame is not None:
        raise ReplayCompatibilityError("target command space forbids authored frames")
    if frame.frame is not None and (allowed_frames is None or frame.frame not in allowed_frames):
        raise ReplayCompatibilityError(f"target command space does not allow frame {frame.frame!r}")
    interpolation = track.interpolation.value
    if interpolation == "linear" and not space.supports_linear:
        raise ReplayCompatibilityError("target command space does not support linear interpolation")
    semantics = track.semantics
    for key, choices in space.required_semantics.items():
        if semantics.get(key) not in choices:
            raise ReplayCompatibilityError(f"target command space requires semantic {key!r}")


def _validate_execution_contract(
    chunk: ControlChunk,
    track: ControlTrack,
    descriptor: TargetDescriptorPort,
) -> None:
    controller = track.controller.value
    matches = tuple(
        item
        for item in descriptor.controller_executions
        if item.controller_id == controller
    )
    if len(matches) != 1:
        raise ReplayCompatibilityError(f"target has no execution contract for controller {controller!r}")
    execution = matches[0]
    terminal = chunk.execution.terminal.value
    if terminal not in execution.terminal_policies:
        raise ReplayCompatibilityError(f"target controller does not support terminal policy {terminal!r}")
    if chunk.execution.completion.value == "controller_done" and not execution.supports_convergence:
        raise ReplayCompatibilityError("target controller does not support convergence completion")


async def _wait_admitted(submission: ControlSubmission, timeout: float) -> object:
    return await submission.wait_admitted_async(timeout)


async def _wait_result(submission: ControlSubmission, timeout: float) -> ChunkResult:
    return await submission.wait_result_async(timeout)


async def _await_ticket(ticket: object, timeout: float) -> object:
    method = getattr(ticket, "async_result", None)
    if method is not None:
        return await method(timeout)
    if inspect.isawaitable(ticket):
        return await ticket
    return ticket


def _consume_task_result(task: asyncio.Future[Any]) -> None:
    with suppress(asyncio.CancelledError, Exception):
        task.result()


def _remaining_seconds(deadline: float, *, operation: str) -> float:
    remaining = deadline - time.monotonic()
    if remaining <= 0.0:
        raise TimeoutError(f"timed out while {operation}")
    return remaining


def _phase_deadline(deadline: float, *, fraction: float, operation: str) -> float:
    remaining = _remaining_seconds(deadline, operation=operation)
    return time.monotonic() + remaining * fraction


async def _acquire_before(lock: asyncio.Lock, deadline: float, *, operation: str) -> None:
    timeout = _remaining_seconds(deadline, operation=operation)
    try:
        await asyncio.wait_for(lock.acquire(), timeout=timeout)
    except TimeoutError as error:
        raise TimeoutError(f"timed out while {operation}") from error


def _require_terminal_success(result: ChunkResult, *, allow_preempted: bool, final: bool) -> None:
    raw = getattr(result, "status", None)
    status = getattr(raw, "value", raw)
    allowed = {"succeeded"}
    if allow_preempted:
        allowed.add("preempted")
    if status not in allowed or (final and status != "succeeded"):
        reason = getattr(result, "reason_code", None)
        raise ReplayControlError(f"fresh ChunkResult failed: status={status!r}, reason={reason!r}")


def _context_sim_time(context: ControlContextPort) -> float:
    value = context.observation_ref.sim_time_s
    if type(value) not in {int, float} or not math.isfinite(value) or value < 0.0:
        raise ReplayControlError("fresh control context has no simulation timestamp")
    return float(value)


def _source_sim_time(value: object, label: str) -> float:
    if type(value) is int:
        numeric = float(value)
    elif type(value) is float:
        numeric = value
    else:
        raise ReplayInputError(f"{label} has no finite nonnegative simulation timestamp")
    if not math.isfinite(numeric) or numeric < 0.0:
        raise ReplayInputError(f"{label} has no finite nonnegative simulation timestamp")
    return numeric


def source_manifest_digest(manifest: Mapping[str, Any]) -> str:
    """Small diagnostic helper used without importing FastSim Core."""

    value = manifest.get("simulation_contract_digest", "")
    return hashlib.sha256(str(value).encode("utf-8")).hexdigest()


__all__ = (
    "AuthoredCommand",
    "CommandReplayRunner",
    "ReplayExecutionConfig",
    "ReplayRunSummary",
    "load_authored_commands",
    "load_source_terminal_sim_time",
    "rebind_chunk",
    "validate_target_contract",
    "verify_physics_integration_contract",
    "verify_simulation_contract",
)
