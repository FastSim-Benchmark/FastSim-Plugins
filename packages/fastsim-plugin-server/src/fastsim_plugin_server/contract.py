"""Narrow public boundary between the HTTP transport and FastSimApplication."""

from __future__ import annotations

import ipaddress
import os
import stat
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol, runtime_checkable

JsonScalar = str | int | float | bool | None
JsonValue = JsonScalar | list["JsonValue"] | dict[str, "JsonValue"]


@runtime_checkable
class ApplicationControlOperationProtocol(Protocol):
    """Portable control operation returned by FastSimApplication."""

    @property
    def operation_id(self) -> str: ...

    async def status(self) -> object: ...

    async def result(self, timeout: float | None = None) -> object: ...

    async def cancel(self, timeout: float | None = None) -> object: ...

    async def release(self) -> bool: ...


@runtime_checkable
class ApplicationControlProtocol(Protocol):
    """Control subset used by HTTP v1."""

    async def targets(self) -> object: ...

    async def state(self, timeout: float | None = None) -> object: ...

    async def submit_joints(
        self,
        *,
        actor: str,
        group: str,
        path: Sequence[Sequence[float]],
        dt: float,
        preempt: bool = False,
        timeout: float | None = None,
    ) -> ApplicationControlOperationProtocol: ...

    async def submit_tracks(
        self,
        tracks: Sequence[object],
        *,
        preempt: bool = False,
        timeout: float | None = None,
    ) -> ApplicationControlOperationProtocol: ...


@runtime_checkable
class FastSimApplicationProtocol(Protocol):
    """Required public application surface; optional reads are capability-tested."""

    @property
    def control(self) -> ApplicationControlProtocol: ...

    @property
    def authority(self) -> object: ...

    @property
    def scenario(self) -> object: ...

    async def __aenter__(self) -> FastSimApplicationProtocol: ...

    async def __aexit__(self, exc_type: object, exc: object, tb: object) -> None: ...

    async def prepare(self, timeout: float | None = None) -> object: ...

    async def start(self, timeout: float | None = None) -> object: ...

    async def pause(self, timeout: float | None = None) -> object: ...

    async def resume(self, timeout: float | None = None) -> object: ...

    async def single_step(self, timeout: float | None = None) -> object: ...

    async def reset(self, timeout: float | None = None) -> object: ...

    async def stop(self, timeout: float | None = None) -> object: ...

    async def close(self, timeout: float | None = None) -> object: ...

    async def state(self) -> object: ...

    async def snapshot(self) -> object: ...

    async def plugin_status(self) -> object: ...

    async def plugin_events(self) -> object: ...

    async def camera_rgb(self, entity_id: str, timeout: float | None = None) -> object: ...

    async def particle_fluid(self, entity_id: str, timeout: float | None = None) -> object: ...


@dataclass(frozen=True, slots=True)
class RgbFrame:
    """Packed, row-major RGB24 camera frame."""

    data: bytes
    width: int
    height: int
    generation: int
    tick: int
    run_id: str | None = None
    entity_id: str | None = None
    sim_time_s: float | None = None


@dataclass(frozen=True, slots=True)
class ParticleFluidFrame:
    """Packed little-endian float64 positions followed by velocities."""

    data: bytes
    particle_count: int
    generation: int
    tick: int
    sim_time_s: float
    run_id: str | None = None
    entity_id: str | None = None


@dataclass(frozen=True, slots=True)
class ServerSettings:
    """HTTP transport limits and security settings."""

    host: str = "127.0.0.1"
    port: int = 8000
    bearer_token: str | None = None
    max_body_bytes: int = 4 * 1024 * 1024
    max_buffered_body_bytes: int = 32 * 1024 * 1024
    max_in_flight_requests: int = 256
    max_binary_requests: int = 4
    max_operations: int = 1024
    operation_ttl_s: float = 300.0
    control_timeout_s: float = 3600.0
    query_timeout_s: float = 30.0
    body_read_timeout_s: float = 10.0
    shutdown_timeout_s: float = 10.0
    manage_application: bool = True
    planning_reads_enabled: bool | None = None
    application_open_timeout_s: float = 120.0

    def __post_init__(self) -> None:
        if not self.host or len(self.host) > 253:
            raise ValueError("host must contain 1 to 253 characters")
        if not 1 <= self.port <= 65535:
            raise ValueError("port must be between 1 and 65535")
        if not 1 <= self.max_body_bytes <= 16 * 1024 * 1024:
            raise ValueError("max_body_bytes must be between 1 byte and the hard 16 MiB limit")
        if not self.max_body_bytes <= self.max_buffered_body_bytes <= 256 * 1024 * 1024:
            raise ValueError("max_buffered_body_bytes must be between max_body_bytes and 256 MiB")
        if not 1 <= self.max_in_flight_requests <= 10_000:
            raise ValueError("max_in_flight_requests must be between 1 and 10000")
        if not 1 <= self.max_binary_requests <= 64:
            raise ValueError("max_binary_requests must be between 1 and 64")
        if not 1 <= self.max_operations <= 100_000:
            raise ValueError("max_operations must be between 1 and 100000")
        if not 1.0 <= self.operation_ttl_s <= 86_400.0:
            raise ValueError("operation_ttl_s must be between 1 and 86400 seconds")
        if not 0.1 <= self.application_open_timeout_s <= 3600.0:
            raise ValueError("application_open_timeout_s must be between 0.1 and 3600 seconds")
        if not 0.1 <= self.control_timeout_s <= 86_400.0:
            raise ValueError("control_timeout_s must be between 0.1 and 86400 seconds")
        if not 0.1 <= self.query_timeout_s <= 3600.0:
            raise ValueError("query_timeout_s must be between 0.1 and 3600 seconds")
        if not 0.1 <= self.body_read_timeout_s <= 300.0:
            raise ValueError("body_read_timeout_s must be between 0.1 and 300 seconds")
        if not 0.1 <= self.shutdown_timeout_s <= 300.0:
            raise ValueError("shutdown_timeout_s must be between 0.1 and 300 seconds")
        if type(self.manage_application) is not bool:
            raise TypeError("manage_application must be boolean")
        if self.planning_reads_enabled is not None and type(self.planning_reads_enabled) is not bool:
            raise TypeError("planning_reads_enabled must be boolean or None")
        if self.bearer_token is not None:
            if not 32 <= len(self.bearer_token) <= 4096:
                raise ValueError("bearer token must contain 32 to 4096 characters")
            if any(character.isspace() for character in self.bearer_token):
                raise ValueError("bearer token must not contain whitespace")
        if not is_loopback_host(self.host) and self.bearer_token is None:
            raise ValueError("a non-loopback bind requires a bearer token")


def is_loopback_host(host: str) -> bool:
    normalized = host.strip().strip("[]").lower()
    if normalized == "localhost":
        return True
    try:
        return ipaddress.ip_address(normalized).is_loopback
    except ValueError:
        return False


def read_token_file(path: str | Path) -> str:
    """Read a bounded token file without accepting secrets as CLI arguments."""

    token_path = Path(path)
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(token_path, flags)
    try:
        metadata = os.fstat(descriptor)
        if not stat.S_ISREG(metadata.st_mode):
            raise ValueError("token file must be a regular file")
        if metadata.st_size > 4096:
            raise ValueError("token file exceeds 4096 bytes")
        if metadata.st_mode & 0o077:
            raise ValueError("token file must not be accessible by group or other users")
        with os.fdopen(descriptor, "r", encoding="utf-8") as stream:
            descriptor = -1
            token = stream.read(4097).strip()
    finally:
        if descriptor >= 0:
            os.close(descriptor)
    if not token:
        raise ValueError("token file is empty")
    return token


def validate_private_key_file(path: str | Path) -> Path:
    """Validate a bounded owner-only regular TLS private-key file."""

    key_path = Path(path)
    flags = os.O_RDONLY | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(key_path, flags)
    try:
        metadata = os.fstat(descriptor)
        if not stat.S_ISREG(metadata.st_mode):
            raise ValueError("TLS key file must be a regular file")
        if metadata.st_size <= 0 or metadata.st_size > 1024 * 1024:
            raise ValueError("TLS key file must contain between 1 byte and 1 MiB")
        if metadata.st_mode & 0o077:
            raise ValueError("TLS key file must not be accessible by group or other users")
    finally:
        os.close(descriptor)
    return key_path


__all__ = (
    "ApplicationControlOperationProtocol",
    "ApplicationControlProtocol",
    "FastSimApplicationProtocol",
    "JsonScalar",
    "JsonValue",
    "ParticleFluidFrame",
    "RgbFrame",
    "ServerSettings",
    "is_loopback_host",
    "read_token_file",
    "validate_private_key_file",
)
