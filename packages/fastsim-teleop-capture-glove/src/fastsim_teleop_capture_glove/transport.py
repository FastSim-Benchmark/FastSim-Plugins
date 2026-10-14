"""Read-only, cancellable POSIX serial transport without a device SDK."""

from __future__ import annotations

import asyncio
import errno
import math
import os
from typing import Any

if os.name == "posix":
    import fcntl
    import termios

_DISCONNECT_ERRNOS = frozenset({errno.EIO, errno.ENXIO, errno.ENODEV})
_MAX_READ_BYTES = 1_048_576


class SerialDisconnectedError(OSError):
    """The serial device reached EOF or disappeared during a read."""


class SerialTransportClosedError(RuntimeError):
    """The transport is closed, including while a read was pending."""


class _DeviceCleanupError(OSError):
    """A terminal configuration or terminal-exclusive ioctl failed during cleanup."""


class PosixSerialTransport:
    """Own one nonblocking, read-only terminal in raw 8N1 mode.

    Both an advisory flock and TIOCEXCL are required. TIOCEXCL prevents subsequent
    ordinary opens; it cannot evict a process that already owns a descriptor.
    One read may be pending, and all operations belong to the opening event loop.
    """

    def __init__(self, port: str, baud_rate: int) -> None:
        if os.name != "posix":
            raise NotImplementedError("capture-glove serial input requires POSIX termios and add_reader")
        if type(port) is not str or not port or "\x00" in port:
            raise ValueError("serial port must be a non-empty path without NUL bytes")
        if type(baud_rate) is not int or baud_rate <= 0:
            raise ValueError("serial baud_rate must be a positive supported integer")
        speed = getattr(termios, f"B{baud_rate}", None)
        if type(speed) is not int:
            raise ValueError(f"serial baud_rate {baud_rate} is not supported by POSIX termios")
        if not hasattr(termios, "TIOCEXCL") or not hasattr(termios, "TIOCNXCL"):
            raise NotImplementedError("POSIX serial input requires TIOCEXCL and TIOCNXCL exclusive-open support")
        self.port = port
        self.baud_rate = baud_rate
        self._speed = speed
        self._fd: int | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._original_attributes: list[Any] | None = None
        self._pending: asyncio.Future[bytes] | None = None
        self._disconnected = False
        self._cleanup_errors: tuple[OSError, ...] = ()

    @property
    def cleanup_errors(self) -> tuple[OSError, ...]:
        """Errors from the latest cleanup, including an unplugged terminal's EIO.

        A terminal that has disappeared cannot restore termios or release its
        kernel-exclusive flag. Those specific device-loss errors are recorded
        here after closing the descriptor; other cleanup errors are also raised.
        """
        return self._cleanup_errors

    async def open(self) -> None:
        if self._fd is not None:
            raise RuntimeError("serial transport is already open")
        loop = asyncio.get_running_loop()
        flags = os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK | getattr(os, "O_CLOEXEC", 0)
        fd = os.open(self.port, flags)
        original: list[Any] | None = None
        locked = False
        exclusive = False
        try:
            if not os.isatty(fd):
                raise ValueError("serial port must refer to a POSIX terminal device")
            try:
                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except OSError as error:
                raise OSError(error.errno, "serial port exclusive advisory lock could not be acquired") from error
            locked = True
            try:
                fcntl.ioctl(fd, termios.TIOCEXCL)
            except OSError as error:
                raise OSError(error.errno, "serial port does not permit required TIOCEXCL ownership") from error
            exclusive = True
            original = termios.tcgetattr(fd)
            attributes = list(original)
            attributes[0] = 0
            attributes[1] = 0
            attributes[2] &= ~(termios.CSIZE | termios.PARENB | termios.PARODD | termios.CSTOPB)
            attributes[2] &= ~getattr(termios, "CRTSCTS", 0)
            attributes[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
            attributes[3] = 0
            attributes[4] = self._speed
            attributes[5] = self._speed
            attributes[6] = list(original[6])
            attributes[6][termios.VMIN] = 1
            attributes[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, attributes)
        except BaseException as error:
            failures = _release_descriptor(fd, original, exclusive=exclusive, locked=locked)
            self._cleanup_errors = tuple(failures)
            for failure in failures:
                error.add_note(f"serial open cleanup failed: {failure}")
            raise
        self._fd = fd
        self._loop = loop
        self._original_attributes = original
        self._disconnected = False
        self._cleanup_errors = ()

    async def read(self, timeout_s: float, max_bytes: int = 65_536) -> bytes:
        if type(timeout_s) not in {int, float} or not math.isfinite(timeout_s) or timeout_s <= 0.0:
            raise ValueError("serial read timeout_s must be a finite positive number")
        if type(max_bytes) is not int or not 1 <= max_bytes <= _MAX_READ_BYTES:
            raise ValueError(f"serial read max_bytes must be an integer in [1,{_MAX_READ_BYTES}]")
        fd, loop = self._required_open()
        if self._pending is not None:
            raise RuntimeError("serial transport permits only one pending read")
        future: asyncio.Future[bytes] = loop.create_future()
        self._pending = future

        def ready() -> None:
            if future.done():
                return
            try:
                data = os.read(fd, max_bytes)
            except BlockingIOError:
                return
            except OSError as error:
                if error.errno in _DISCONNECT_ERRNOS:
                    self._disconnected = True
                    future.set_exception(SerialDisconnectedError(error.errno, "serial device disconnected"))
                else:
                    future.set_exception(error)
            else:
                if data:
                    future.set_result(data)
                else:
                    self._disconnected = True
                    future.set_exception(SerialDisconnectedError(errno.ENODEV, "serial device reached EOF"))

        try:
            try:
                loop.add_reader(fd, ready)
            except NotImplementedError as error:
                raise NotImplementedError(
                    "POSIX serial input requires an event loop with add_reader support"
                ) from error
            async with asyncio.timeout(timeout_s):
                return await future
        finally:
            if self._pending is future:
                loop.remove_reader(fd)
                self._pending = None
            if not future.done():
                future.cancel()

    async def close(self) -> None:
        if self._fd is None:
            return
        fd, loop = self._required_open()
        loop.remove_reader(fd)
        pending, self._pending = self._pending, None
        if pending is not None and not pending.done():
            pending.set_exception(SerialTransportClosedError("serial transport was closed during a read"))
        original, self._original_attributes = self._original_attributes, None
        disconnected = self._disconnected or not os.isatty(fd)
        self._fd = None
        self._loop = None
        failures = _release_descriptor(fd, original, exclusive=True, locked=True)
        self._cleanup_errors = tuple(failures)
        unexpected = [
            error
            for error in failures
            if not (disconnected and isinstance(error, _DeviceCleanupError) and error.errno in _DISCONNECT_ERRNOS)
        ]
        if len(unexpected) == 1:
            raise unexpected[0]
        if unexpected:
            raise ExceptionGroup("POSIX serial port cleanup failed", unexpected)

    def _required_open(self) -> tuple[int, asyncio.AbstractEventLoop]:
        if self._fd is None or self._loop is None:
            raise SerialTransportClosedError("serial transport is not open")
        if asyncio.get_running_loop() is not self._loop:
            raise RuntimeError("serial transport must be used on its opening event loop")
        return self._fd, self._loop


def _release_descriptor(
    fd: int,
    original: list[Any] | None,
    *,
    exclusive: bool,
    locked: bool,
) -> list[OSError]:
    failures: list[OSError] = []
    if original is not None:
        try:
            termios.tcsetattr(fd, termios.TCSANOW, original)
        except termios.error as error:
            failure = _DeviceCleanupError(*error.args)
            failure.add_note("could not restore original serial termios attributes")
            failures.append(failure)
    if exclusive:
        try:
            fcntl.ioctl(fd, termios.TIOCNXCL)
        except OSError as error:
            failure = _DeviceCleanupError(*error.args)
            failure.add_note("could not release serial TIOCEXCL ownership")
            failures.append(failure)
    if locked:
        try:
            fcntl.flock(fd, fcntl.LOCK_UN)
        except OSError as error:
            error.add_note("could not release serial advisory lock")
            failures.append(error)
    try:
        os.close(fd)
    except OSError as error:
        failures.append(error)
    return failures


__all__ = ("PosixSerialTransport", "SerialDisconnectedError", "SerialTransportClosedError")
