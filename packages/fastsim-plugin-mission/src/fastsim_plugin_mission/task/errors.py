"""Typed errors shared by configuration and runtime layers."""

from __future__ import annotations


class TaskExecutionError(Exception):
    """Legacy boundary signal carrying structured error context."""

    code: str
    message: str
    path: str | None
    origin: str | None
    retry_hint: str | None
    state_revision: int | str | None
    operation: str | None

    def with_context(
        self,
        *,
        operation: str | None = None,
        origin: str | None = None,
        state_revision: int | str | None = None,
    ) -> TaskExecutionError:
        """Return a new error with additional boundary context."""

        return TaskExecutionError(
            self.message,
            code=self.code,
            path=self.path,
            origin=origin if origin is not None else self.origin,
            retry_hint=self.retry_hint,
            state_revision=(
                state_revision if state_revision is not None else self.state_revision
            ),
            operation=operation if operation is not None else self.operation,
        )

    def __init__(
        self,
        message: str,
        *,
        code: str = "TASK_EXECUTION_ERROR",
        path: str | None = None,
        origin: str | None = None,
        retry_hint: str | None = None,
        state_revision: int | str | None = None,
        operation: str | None = None,
    ) -> None:
        self.code = code
        self.message = message
        self.path = path
        self.origin = origin
        self.retry_hint = retry_hint
        self.state_revision = state_revision
        self.operation = operation
        super().__init__(message)


class ConfigurationError(TaskExecutionError, ValueError):
    """Raised when a canonical configuration is invalid."""

    def __init__(self, path: str, message: str) -> None:
        self.path = path
        self.detail = message
        super().__init__(
            f"{path}: {message}",
            code="CONFIGURATION_ERROR",
            path=path,
            origin="configuration",
            retry_hint="do_not_retry",
        )


class AdmissionError(TaskExecutionError):
    """External pose data could not be frozen at Task admission."""

    def __init__(self, message: str) -> None:
        super().__init__(
            message,
            code="ADMISSION_ERROR",
            origin="admission",
            retry_hint="do_not_retry",
        )


class PortContractError(TaskExecutionError):
    """A runtime adapter violated its port contract."""

    def __init__(self, message: str) -> None:
        super().__init__(
            message,
            code="PORT_CONTRACT_ERROR",
            origin="port",
            retry_hint="do_not_retry",
        )
