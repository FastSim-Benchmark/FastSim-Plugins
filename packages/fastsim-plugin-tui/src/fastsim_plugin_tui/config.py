"""Strict client-side configuration for the terminal control plane."""

from __future__ import annotations

from typing import Literal, Self
from urllib.parse import urlsplit, urlunsplit

from pydantic import BaseModel, ConfigDict, Field, SecretStr, field_validator, model_validator


class ClientConfig(BaseModel):
    """Network and memory limits owned by one TUI process."""

    model_config = ConfigDict(extra="forbid", frozen=True, strict=True)

    base_url: str = "http://127.0.0.1:8000"
    token: SecretStr | None = None
    request_timeout_s: float = Field(default=3.0, gt=0.0, le=120.0)
    connect_timeout_s: float = Field(default=2.0, gt=0.0, le=30.0)
    poll_interval_s: float = Field(default=0.5, ge=0.1, le=30.0)
    camera_interval_s: float = Field(default=0.2, ge=0.05, le=30.0)
    transport_mode: Literal["realtime", "compatibility_poll"] = "realtime"
    realtime_origin: str | None = None
    reconnect_initial_s: float = Field(default=0.25, ge=0.05, le=10.0)
    reconnect_max_s: float = Field(default=8.0, ge=0.1, le=60.0)
    realtime_open_timeout_s: float = Field(default=5.0, gt=0.0, le=30.0)
    camera_format: Literal["jpeg", "png"] = "jpeg"
    max_json_bytes: int = Field(default=2 * 1024 * 1024, ge=1024, le=32 * 1024 * 1024)
    max_binary_bytes: int = Field(default=16 * 1024 * 1024, ge=1024, le=256 * 1024 * 1024)
    get_retry_attempts: int = Field(default=3, ge=1, le=6)
    retry_initial_s: float = Field(default=0.15, ge=0.01, le=5.0)
    event_history_limit: int = Field(default=500, ge=10, le=10_000)
    operation_limit: int = Field(default=100, ge=1, le=200)
    scene_limit: int = Field(default=500, ge=1, le=1000)
    log_history_limit: int = Field(default=1000, ge=10, le=20_000)
    applied_history_limit: int = Field(default=500, ge=10, le=10_000)

    @field_validator("base_url")
    @classmethod
    def canonical_base_url(cls, value: str) -> str:
        if any(character.isspace() for character in value):
            raise ValueError("base_url must not contain whitespace")
        parsed = urlsplit(value)
        if parsed.scheme not in {"http", "https"}:
            raise ValueError("base_url must use http or https")
        if not parsed.hostname:
            raise ValueError("base_url must include a host")
        if parsed.username is not None or parsed.password is not None:
            raise ValueError("credentials must be provided as a token, not in base_url")
        if parsed.query or parsed.fragment:
            raise ValueError("base_url must not include a query or fragment")
        path = parsed.path.rstrip("/")
        return urlunsplit((parsed.scheme, parsed.netloc, path, "", ""))

    @model_validator(mode="after")
    def coherent_timeouts(self) -> Self:
        if self.connect_timeout_s > self.request_timeout_s:
            raise ValueError("connect_timeout_s cannot exceed request_timeout_s")
        if self.reconnect_initial_s > self.reconnect_max_s:
            raise ValueError("reconnect_initial_s cannot exceed reconnect_max_s")
        if self.realtime_origin is not None:
            origin = urlsplit(self.realtime_origin)
            if origin.scheme not in {"http", "https"} or not origin.hostname or origin.path not in {"", "/"}:
                raise ValueError("realtime_origin must be one exact HTTP(S) origin")
            if origin.username is not None or origin.password is not None or origin.query or origin.fragment:
                raise ValueError("realtime_origin must not contain credentials, query, or fragment")
        return self

    def origin(self) -> str:
        if self.realtime_origin is not None:
            return self.realtime_origin.rstrip("/")
        parsed = urlsplit(self.base_url)
        return urlunsplit((parsed.scheme, parsed.netloc, "", "", ""))

    def token_value(self) -> str | None:
        return None if self.token is None else self.token.get_secret_value()


__all__ = ("ClientConfig",)
