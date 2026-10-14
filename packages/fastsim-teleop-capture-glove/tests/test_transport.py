from __future__ import annotations

import asyncio
import errno
import fcntl
import os
import pty
import termios
from collections.abc import Callable, Iterator
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pytest

from fastsim_teleop_capture_glove.transport import (
    PosixSerialTransport,
    SerialDisconnectedError,
    SerialTransportClosedError,
)


@dataclass
class _Terminal:
    master: int | None
    slave: int
    port: str

    def send(self, value: bytes) -> None:
        assert self.master is not None
        assert os.write(self.master, value) == len(value)

    def disconnect(self) -> None:
        assert self.master is not None
        os.close(self.master)
        self.master = None


@pytest.fixture
def terminal() -> Iterator[_Terminal]:
    master, slave = pty.openpty()
    device = _Terminal(master, slave, os.ttyname(slave))
    try:
        yield device
    finally:
        if device.master is not None:
            os.close(device.master)
        os.close(device.slave)


def _observe_readers(
    monkeypatch: pytest.MonkeyPatch, loop: asyncio.AbstractEventLoop
) -> tuple[asyncio.Event, set[int]]:
    installed = asyncio.Event()
    active: set[int] = set()
    original_add = loop.add_reader
    original_remove = loop.remove_reader

    def add_reader(fd: int, callback: Callable[..., object], *args: object) -> None:
        original_add(fd, callback, *args)
        active.add(fd)
        installed.set()

    def remove_reader(fd: int) -> bool:
        active.discard(fd)
        return original_remove(fd)

    monkeypatch.setattr(loop, "add_reader", add_reader)
    monkeypatch.setattr(loop, "remove_reader", remove_reader)
    return installed, active


def test_real_pty_read_is_raw_bounded_and_read_only(terminal: _Terminal) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 115_200)
        original = termios.tcgetattr(terminal.slave)
        await transport.open()
        try:
            fd = transport._fd
            assert fd is not None
            flags = fcntl.fcntl(fd, fcntl.F_GETFL)
            assert flags & os.O_ACCMODE == os.O_RDONLY
            assert flags & os.O_NONBLOCK
            configured = termios.tcgetattr(terminal.slave)
            assert configured[0] == configured[1] == configured[3] == 0
            assert configured[2] & termios.CSIZE == termios.CS8
            assert not configured[2] & (termios.PARENB | termios.CSTOPB)
            assert configured[4] == configured[5] == termios.B115200
            terminal.send(b"MAG,1,2\r\n\x03")
            assert await transport.read(1.0, 4) == b"MAG,"
            assert await transport.read(1.0, 64) == b"1,2\r\n\x03"
        finally:
            await transport.close()
        assert termios.tcgetattr(terminal.slave) == original

    asyncio.run(scenario())


def test_read_waits_on_fd_readiness(terminal: _Terminal, monkeypatch: pytest.MonkeyPatch) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        await transport.open()
        installed, active = _observe_readers(monkeypatch, asyncio.get_running_loop())
        try:
            pending = asyncio.create_task(transport.read(1.0))
            await installed.wait()
            assert not pending.done()
            terminal.send(b"frame\n")
            assert await pending == b"frame\n"
            assert not active
        finally:
            await transport.close()

    asyncio.run(scenario())


def test_timeout_removes_reader_and_next_read_succeeds(terminal: _Terminal, monkeypatch: pytest.MonkeyPatch) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        await transport.open()
        _, active = _observe_readers(monkeypatch, asyncio.get_running_loop())
        try:
            with pytest.raises(TimeoutError):
                await transport.read(0.001)
            assert not active
            terminal.send(b"next")
            assert await transport.read(1.0) == b"next"
            assert not active
        finally:
            await transport.close()

    asyncio.run(scenario())


def test_cancelled_read_removes_reader_and_keeps_port_usable(
    terminal: _Terminal, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        await transport.open()
        installed, active = _observe_readers(monkeypatch, asyncio.get_running_loop())
        try:
            pending = asyncio.create_task(transport.read(10.0))
            await installed.wait()
            pending.cancel()
            with pytest.raises(asyncio.CancelledError):
                await pending
            assert not active
            terminal.send(b"after-cancel")
            assert await transport.read(1.0) == b"after-cancel"
        finally:
            await transport.close()

    asyncio.run(scenario())


def test_close_wakes_pending_read_restores_termios_and_is_idempotent(
    terminal: _Terminal, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def scenario() -> None:
        original = termios.tcgetattr(terminal.slave)
        transport = PosixSerialTransport(terminal.port, 9_600)
        await transport.open()
        installed, active = _observe_readers(monkeypatch, asyncio.get_running_loop())
        pending = asyncio.create_task(transport.read(10.0))
        await installed.wait()
        fd = transport._fd
        assert fd is not None
        await transport.close()
        with pytest.raises(SerialTransportClosedError, match="closed during a read"):
            await pending
        assert not active
        assert termios.tcgetattr(terminal.slave) == original
        with pytest.raises(OSError) as closed:
            os.fstat(fd)
        assert closed.value.errno == errno.EBADF
        await transport.close()
        await transport.open()
        await transport.close()

    asyncio.run(scenario())


def test_disconnect_is_explicit_and_cleanup_closes_fd(terminal: _Terminal, monkeypatch: pytest.MonkeyPatch) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        await transport.open()
        installed, active = _observe_readers(monkeypatch, asyncio.get_running_loop())
        pending = asyncio.create_task(transport.read(1.0))
        await installed.wait()
        fd = transport._fd
        assert fd is not None
        terminal.disconnect()
        with pytest.raises(SerialDisconnectedError):
            await pending
        assert not active
        # A disappeared terminal cannot restore termios or release TIOCEXCL.
        # These device-loss diagnostics remain available after bounded cleanup.
        await transport.close()
        assert transport.cleanup_errors
        assert all(error.errno == errno.EIO for error in transport.cleanup_errors)
        with pytest.raises(OSError) as closed:
            os.fstat(fd)
        assert closed.value.errno == errno.EBADF
        await transport.close()

    asyncio.run(scenario())


def test_port_exclusivity_is_released_on_close(terminal: _Terminal) -> None:
    async def scenario() -> None:
        first = PosixSerialTransport(terminal.port, 9_600)
        second = PosixSerialTransport(terminal.port, 9_600)
        await first.open()
        try:
            with pytest.raises(OSError):
                await second.open()
        finally:
            await first.close()
        await second.open()
        await second.close()

    asyncio.run(scenario())


def test_configuration_failure_restores_terminal_and_closes_fd(
    terminal: _Terminal, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        original = termios.tcgetattr(terminal.slave)
        original_set = termios.tcsetattr
        opened: list[int] = []

        def fail_first_configuration(fd: int, when: int, attributes: list[Any]) -> None:
            original_set(fd, when, attributes)
            if not opened:
                opened.append(fd)
                raise termios.error(errno.EIO, "configuration failed")

        monkeypatch.setattr(termios, "tcsetattr", fail_first_configuration)
        with pytest.raises(termios.error, match="configuration failed"):
            await transport.open()
        assert termios.tcgetattr(terminal.slave) == original
        with pytest.raises(OSError) as closed:
            os.fstat(opened[0])
        assert closed.value.errno == errno.EBADF
        await transport.open()
        await transport.close()

    asyncio.run(scenario())


def test_unexpected_restore_failure_is_reported_after_closing_fd(
    terminal: _Terminal, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        original = termios.tcgetattr(terminal.slave)
        original_set = termios.tcsetattr
        await transport.open()
        fd = transport._fd
        assert fd is not None

        def refuse_restore(fd: int, when: int, attributes: list[Any]) -> None:
            raise termios.error(errno.EPERM, "restore refused")

        monkeypatch.setattr(termios, "tcsetattr", refuse_restore)
        with pytest.raises(OSError, match="restore refused"):
            await transport.close()
        assert len(transport.cleanup_errors) == 1
        assert transport.cleanup_errors[0].errno == errno.EPERM
        with pytest.raises(OSError) as closed:
            os.fstat(fd)
        assert closed.value.errno == errno.EBADF
        await transport.close()
        original_set(terminal.slave, termios.TCSANOW, original)

    asyncio.run(scenario())


def test_event_loop_without_add_reader_is_explicitly_rejected(
    terminal: _Terminal, monkeypatch: pytest.MonkeyPatch
) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        await transport.open()

        def unsupported_add_reader(fd: int, callback: Callable[..., object], *args: object) -> None:
            raise NotImplementedError

        monkeypatch.setattr(asyncio.get_running_loop(), "add_reader", unsupported_add_reader)
        try:
            with pytest.raises(NotImplementedError, match="event loop with add_reader"):
                await transport.read(1.0)
            assert transport._pending is None
        finally:
            await transport.close()

    asyncio.run(scenario())


def test_non_terminal_path_is_rejected_without_fd_leak(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "ordinary-file"
    path.write_bytes(b"MAG,1,2\n")
    original_open = os.open
    opened: list[int] = []

    def capture_open(path: str, flags: int) -> int:
        fd = original_open(path, flags)
        opened.append(fd)
        return fd

    monkeypatch.setattr(os, "open", capture_open)

    async def scenario() -> None:
        transport = PosixSerialTransport(str(path), 9_600)
        with pytest.raises(ValueError, match="terminal device"):
            await transport.open()
        with pytest.raises(OSError) as closed:
            os.fstat(opened[0])
        assert closed.value.errno == errno.EBADF
        await transport.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("baud_rate", (0, -1, True, 12345, "115200"))
def test_invalid_baud_rate_is_rejected(terminal: _Terminal, baud_rate: object) -> None:
    with pytest.raises(ValueError, match="baud_rate"):
        PosixSerialTransport(terminal.port, baud_rate)  # type: ignore[arg-type]


@pytest.mark.parametrize("timeout_s", (0, -1, float("inf"), float("nan"), True))
def test_invalid_read_timeout_is_rejected(terminal: _Terminal, timeout_s: float) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        with pytest.raises(ValueError, match="timeout_s"):
            await transport.read(timeout_s)

    asyncio.run(scenario())


@pytest.mark.parametrize("max_bytes", (0, -1, True, 1_048_577))
def test_invalid_read_size_is_rejected(terminal: _Terminal, max_bytes: int) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        with pytest.raises(ValueError, match="max_bytes"):
            await transport.read(1.0, max_bytes)

    asyncio.run(scenario())


def test_concurrent_reads_are_rejected(terminal: _Terminal, monkeypatch: pytest.MonkeyPatch) -> None:
    async def scenario() -> None:
        transport = PosixSerialTransport(terminal.port, 9_600)
        await transport.open()
        installed, _ = _observe_readers(monkeypatch, asyncio.get_running_loop())
        try:
            pending = asyncio.create_task(transport.read(1.0))
            await installed.wait()
            with pytest.raises(RuntimeError, match="one pending read"):
                await transport.read(1.0)
            terminal.send(b"first-reader")
            assert await pending == b"first-reader"
        finally:
            await transport.close()

    asyncio.run(scenario())
