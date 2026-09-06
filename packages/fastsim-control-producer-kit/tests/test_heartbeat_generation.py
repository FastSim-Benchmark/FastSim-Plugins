from __future__ import annotations

import asyncio

import pytest
from fastsim.control import (
    ControlBackendError,
    ControlGenerationError,
    ControlLeaseError,
    ControlSessionError,
    ControlSessionState,
    ControlTicketTimeoutError,
)
from fastsim_control_producer import HeartbeatSupervisor


class _Session:
    """Standalone public protocol fixture, also collectible in importlib mode."""

    session_id = "session-1"
    run_id = "run-1"
    source_id = "source-1"

    def __init__(self):
        self.closed = False
        self.heartbeats = 0

    @property
    def state(self):
        return ControlSessionState.CLOSED if self.closed else ControlSessionState.OPEN

    async def heartbeat(self, timeout=None):
        raise NotImplementedError

    async def submit(self, chunk):
        raise AssertionError("heartbeat supervisor must not submit chunks")

    async def cancel(self, chunk_id, timeout=None):
        raise AssertionError("heartbeat supervisor must not cancel chunks")

    async def observe(self, timeout=None):
        raise AssertionError("heartbeat supervisor must not observe")

    async def query(self, chunk_id, timeout=None):
        raise AssertionError("heartbeat supervisor must not query chunks")

    async def close(self, timeout=None):
        self.closed = True


class OutcomeTicket:
    def __init__(self, outcome):
        self.outcome = outcome

    async def async_result(self, timeout=None):
        return await self.outcome()


async def _success():
    return None


@pytest.mark.parametrize("phase", ["submission", "result"])
def test_generation_rejections_recover_on_bounded_cadence_without_replacing_task(phase):
    async def scenario():
        calls, ends = [], []
        recovered = asyncio.Event()

        class Session(_Session):
            async def heartbeat(self, timeout=None):
                calls.append(asyncio.get_running_loop().time())

                async def outcome():
                    if len(calls) <= 3:
                        if len(calls) == 1:
                            # A reset longer than several heartbeat intervals
                            # must not trigger an immediate catch-up retry burst.
                            await asyncio.sleep(0.08)
                        ends.append(asyncio.get_running_loop().time())
                        raise ControlGenerationError("old accepted generation")
                    recovered.set()

                if phase == "submission":
                    await outcome()
                    return OutcomeTicket(_success)
                return OutcomeTicket(outcome)

        supervisor = HeartbeatSupervisor(interval_s=0.02, operation_timeout_s=0.5)
        supervisor.start(Session(), task_name="generation-cadence")
        task = supervisor.task
        try:
            await asyncio.wait_for(recovered.wait(), 1.0)
            supervisor.raise_if_failed()
            assert supervisor.running and supervisor.task is task
            assert len(calls) == 4
            assert all(calls[index + 1] - end >= 0.018 for index, end in enumerate(ends))
        finally:
            await supervisor.stop(timeout_s=0.5)
        assert supervisor.task is None and supervisor.failure is None

    asyncio.run(scenario())


@pytest.mark.parametrize("phase", ["submission", "result"])
def test_stop_during_generation_rejection_does_not_restart_or_latch_failure(phase):
    async def scenario():
        called = asyncio.Event()

        class Session(_Session):
            async def heartbeat(self, timeout=None):
                self.heartbeats += 1

                async def outcome():
                    called.set()
                    raise ControlGenerationError("old accepted generation")

                if phase == "submission":
                    await outcome()
                return OutcomeTicket(outcome)

        session = Session()
        supervisor = HeartbeatSupervisor(interval_s=0.02, operation_timeout_s=0.1)
        supervisor.start(session, task_name="generation-stop")
        await asyncio.wait_for(called.wait(), 0.5)
        await supervisor.stop(timeout_s=0.5)
        await asyncio.sleep(0.04)
        assert session.heartbeats == 1
        assert supervisor.task is None and supervisor.failure is None

    asyncio.run(scenario())


@pytest.mark.parametrize("phase", ["submission", "result"])
@pytest.mark.parametrize(
    "error_type",
    [
        ControlSessionError,
        ControlLeaseError,
        ControlTicketTimeoutError,
        ControlBackendError,
        TimeoutError,
        RuntimeError,
        asyncio.CancelledError,
    ],
)
def test_non_generation_heartbeat_failures_remain_terminal(phase, error_type):
    async def scenario():
        source = error_type("fatal heartbeat")

        class Session(_Session):
            async def heartbeat(self, timeout=None):
                self.heartbeats += 1

                async def outcome():
                    raise source

                if phase == "submission":
                    await outcome()
                return OutcomeTicket(outcome)

        session = Session()
        supervisor = HeartbeatSupervisor(interval_s=0.001, operation_timeout_s=0.1)
        supervisor.start(session, task_name="fatal-control")
        task = supervisor.task
        assert task is not None
        await asyncio.wait((task,), timeout=0.5)
        expected = RuntimeError if error_type is asyncio.CancelledError else error_type
        with pytest.raises(expected):
            supervisor.raise_if_failed()
        await supervisor.stop(timeout_s=0.5)
        with pytest.raises(expected):
            supervisor.raise_if_failed()
        assert session.heartbeats == 1 and supervisor.task is None

    asyncio.run(scenario())
