"""Small fail-closed audit trail for MCP-triggered mutations."""

from __future__ import annotations

import hashlib
import json
import os
import sys
import threading
import uuid
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import TextIO


class AuditWriteError(RuntimeError):
    """A mutation was refused because its audit record could not be written."""


@dataclass(frozen=True, slots=True)
class MutationAudit:
    audit_id: str
    tool: str
    target: str
    reason: str
    idempotency_key_sha256: str | None
    expected_generation: int | None

    def public(self) -> dict[str, object]:
        value: dict[str, object] = {
            "audit_id": self.audit_id,
            "tool": self.tool,
            "target": self.target,
        }
        if self.expected_generation is not None:
            value["expected_generation"] = self.expected_generation
        return value


class AuditTrail:
    """Write one JSON Lines record before and after every network mutation.

    The default destination is stderr, which does not share the MCP stdio wire.
    An operator may instead choose an existing-parent file path.  Failure to
    persist the pre-mutation record prevents the HTTP request.
    """

    def __init__(self, path: Path | None = None, *, stream: TextIO | None = None) -> None:
        self._path: Path | None
        if path is not None:
            if not path.is_absolute():
                raise ValueError("audit path must be absolute")
            parent = path.parent.resolve(strict=True)
            if not parent.is_dir():
                raise ValueError("audit path parent must be an existing directory")
            self._path = parent / path.name
        else:
            self._path = None
        self._stream = stream if stream is not None else sys.stderr
        self._lock = threading.Lock()

    def begin(
        self,
        *,
        tool: str,
        target: str,
        reason: str,
        idempotency_key: str | None = None,
        expected_generation: int | None = None,
    ) -> MutationAudit:
        record = MutationAudit(
            audit_id=str(uuid.uuid4()),
            tool=tool,
            target=target,
            reason=reason,
            idempotency_key_sha256=(
                hashlib.sha256(idempotency_key.encode("utf-8")).hexdigest() if idempotency_key is not None else None
            ),
            expected_generation=expected_generation,
        )
        self._emit(record, outcome="requested")
        return record

    def accepted(self, record: MutationAudit, *, operation_id: str | None = None) -> None:
        self._emit(record, outcome="accepted", operation_id=operation_id)

    def rejected(self, record: MutationAudit, *, error_code: str) -> None:
        self._emit(record, outcome="rejected", error_code=error_code[:128])

    def _emit(
        self,
        record: MutationAudit,
        *,
        outcome: str,
        operation_id: str | None = None,
        error_code: str | None = None,
    ) -> None:
        value: dict[str, object] = {
            "schema": "fastsim-mcp-audit/1",
            "timestamp": datetime.now(UTC).isoformat(),
            "audit_id": record.audit_id,
            "tool": record.tool,
            "target": record.target,
            "reason": record.reason,
            "outcome": outcome,
        }
        if record.idempotency_key_sha256 is not None:
            value["idempotency_key_sha256"] = record.idempotency_key_sha256
        if record.expected_generation is not None:
            value["expected_generation"] = record.expected_generation
        if operation_id is not None:
            value["operation_id"] = operation_id
        if error_code is not None:
            value["error_code"] = error_code
        encoded = json.dumps(value, ensure_ascii=True, separators=(",", ":")) + "\n"
        try:
            with self._lock:
                if self._path is None:
                    self._stream.write(encoded)
                    self._stream.flush()
                else:
                    descriptor = os.open(
                        self._path,
                        os.O_APPEND | os.O_CREAT | os.O_WRONLY,
                        0o600,
                    )
                    try:
                        remaining = memoryview(encoded.encode("utf-8"))
                        while remaining:
                            written = os.write(descriptor, remaining)
                            if written <= 0:
                                raise OSError("audit write made no progress")
                            remaining = remaining[written:]
                    finally:
                        os.close(descriptor)
        except (OSError, UnicodeError, ValueError) as exc:
            raise AuditWriteError("the mutation audit record could not be persisted") from exc


__all__ = ("AuditTrail", "AuditWriteError", "MutationAudit")
