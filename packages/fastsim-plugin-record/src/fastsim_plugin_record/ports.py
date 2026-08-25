"""Opaque output lease adapters used only by the dedicated Record worker."""

from __future__ import annotations

import io
from typing import Protocol


class WorkerWriteLease(Protocol):
    @property
    def closed(self) -> bool: ...

    @property
    def bytes_written(self) -> int: ...

    def handoff_to_worker(self, worker_identity: int) -> None: ...

    def write(self, data: memoryview) -> int: ...

    def flush(self) -> None: ...

    def close(self) -> None: ...


class WorkerReadbackLease(Protocol):
    @property
    def size_bytes(self) -> int: ...

    def handoff_to_worker(self, worker_identity: int) -> None: ...

    def readinto(self, buffer: memoryview) -> int: ...

    def seek(self, offset: int, whence: int = 0) -> int: ...

    def tell(self) -> int: ...

    def close(self) -> None: ...


class BoundedReadbackLeasePort:
    """Adapt Core's bounded ``readinto`` lease to FSRReader's binary port.

    Negative or unbounded reads are intentionally unavailable. FSRReader always
    supplies an explicit structural bound, so one hostile frame cannot turn a read
    request into an unbounded allocation.
    """

    __slots__ = ("_lease", "_max_read_bytes")

    def __init__(self, lease: WorkerReadbackLease, *, max_read_bytes: int = 256 << 20) -> None:
        if type(max_read_bytes) is not int or max_read_bytes <= 0:
            raise ValueError("max_read_bytes must be a positive exact integer")
        self._lease = lease
        self._max_read_bytes = max_read_bytes

    def read(self, size: int = -1, /) -> bytes:
        if type(size) is not int or size < 0:
            raise ValueError("readback requires an explicit non-negative read size")
        if size > self._max_read_bytes:
            raise ValueError("readback request exceeds the worker read bound")
        position = self.tell()
        remaining = self._lease.size_bytes - position
        if remaining < 0:
            raise OSError("readback lease position exceeds its sealed size")
        target = min(size, remaining)
        if target == 0:
            return b""
        buffer = bytearray(target)
        view = memoryview(buffer)
        written = 0
        while written < target:
            count = self._lease.readinto(view[written:])
            if type(count) is not int or count < 0 or count > target - written:
                raise OSError("readback lease returned an invalid read count")
            if count == 0:
                break
            written += count
        return bytes(view[:written])

    def seek(self, offset: int, whence: int = 0, /) -> int:
        position = self._lease.seek(offset, whence)
        if type(position) is not int or not 0 <= position <= self._lease.size_bytes:
            raise OSError("readback lease returned an invalid seek position")
        return position

    def tell(self) -> int:
        position = self._lease.tell()
        if type(position) is not int or not 0 <= position <= self._lease.size_bytes:
            raise OSError("readback lease returned an invalid position")
        return position


class AppendOnlyLeasePort:
    """Give FSRWriter its initialization seek/tell shape without leaking a file."""

    __slots__ = ("_lease", "_position", "_started")

    def __init__(self, lease: WorkerWriteLease) -> None:
        self._lease = lease
        self._position = 0
        self._started = False

    def write(self, data: bytes | bytearray | memoryview, /) -> int:
        view = memoryview(data)
        if not view.c_contiguous:
            raise ValueError("record output must be contiguous")
        count = self._lease.write(view.cast("B"))
        if type(count) is not int or count < 0 or count > view.nbytes:
            raise OSError("output lease returned an invalid write count")
        self._position += count
        self._started = self._started or count > 0
        return count

    def seek(self, offset: int, whence: int = 0, /) -> int:
        if self._started:
            if whence == io.SEEK_CUR and offset == 0:
                return self._position
            if whence == io.SEEK_END and offset == 0:
                return self._position
            if whence == io.SEEK_SET and offset == self._position:
                return self._position
            raise OSError("append-only output cannot seek after the first write")
        if (whence, offset) not in {
            (io.SEEK_SET, 0),
            (io.SEEK_CUR, 0),
            (io.SEEK_END, 0),
        }:
            raise OSError("empty append-only output supports only offset zero")
        return 0

    def tell(self) -> int:
        return self._position

    def flush(self) -> None:
        self._lease.flush()


__all__ = (
    "AppendOnlyLeasePort",
    "BoundedReadbackLeasePort",
    "WorkerReadbackLease",
    "WorkerWriteLease",
)
