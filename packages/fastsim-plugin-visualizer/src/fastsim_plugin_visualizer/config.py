"""Strict, human-sized configuration for the Visualizer plugin."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any, cast


@dataclass(frozen=True, slots=True)
class NativeOverlayConfig:
    enabled: bool = True
    planning_geometry: bool = False
    geometry_update_hz: float = 2.0
    max_geometry_items: int = 2_000
    geometry_color_rgba: tuple[float, float, float, float] = (0.12, 0.72, 1.0, 0.35)


@dataclass(frozen=True, slots=True)
class TelemetryConfig:
    enabled: bool = True
    sample_hz: float = 10.0
    history_seconds: float = 600.0
    max_series: int = 256


@dataclass(frozen=True, slots=True)
class WebConfig:
    enabled: bool = False
    host: str = "127.0.0.1"
    port: int = 8030
    update_hz: float = 10.0
    cameras: Mapping[str, str] = field(default_factory=lambda: MappingProxyType({}))
    camera_mode: str = "explicit"
    jpeg_quality: int = 88
    operator_url: str | None = None


@dataclass(frozen=True, slots=True)
class VisualizerConfig:
    enabled: bool = False
    native: NativeOverlayConfig = NativeOverlayConfig()
    telemetry: TelemetryConfig = TelemetryConfig()
    web: WebConfig = WebConfig()


def parse_config(value: Mapping[str, Any]) -> VisualizerConfig:
    root = _mapping(value, "config")
    _fields(root, {"enabled", "native", "telemetry", "web"}, "config")
    native = _mapping(root.get("native", {}), "config.native")
    telemetry = _mapping(root.get("telemetry", {}), "config.telemetry")
    web = _mapping(root.get("web", {}), "config.web")
    _fields(
        native,
        {"enabled", "planning_geometry", "geometry_update_hz", "max_geometry_items", "geometry_color_rgba"},
        "config.native",
    )
    _fields(
        telemetry,
        {"enabled", "sample_hz", "history_seconds", "max_series"},
        "config.telemetry",
    )
    _fields(
        web,
        {
            "enabled",
            "host",
            "port",
            "update_hz",
            "cameras",
            "camera_mode",
            "jpeg_quality",
            "operator_url",
        },
        "config.web",
    )
    return VisualizerConfig(
        enabled=_boolean(root.get("enabled", False), "config.enabled"),
        native=NativeOverlayConfig(
            enabled=_boolean(native.get("enabled", True), "config.native.enabled"),
            planning_geometry=_boolean(
                native.get("planning_geometry", False),
                "config.native.planning_geometry",
            ),
            geometry_update_hz=_rate(
                native.get("geometry_update_hz", 2.0),
                "config.native.geometry_update_hz",
                maximum=60.0,
            ),
            max_geometry_items=_integer(
                native.get("max_geometry_items", 2_000),
                "config.native.max_geometry_items",
                minimum=1,
                maximum=100_000,
            ),
            geometry_color_rgba=_color(
                native.get("geometry_color_rgba", (0.12, 0.72, 1.0, 0.35)),
                "config.native.geometry_color_rgba",
            ),
        ),
        telemetry=TelemetryConfig(
            enabled=_boolean(telemetry.get("enabled", True), "config.telemetry.enabled"),
            sample_hz=_rate(telemetry.get("sample_hz", 10.0), "config.telemetry.sample_hz", maximum=120.0),
            history_seconds=_rate(
                telemetry.get("history_seconds", 600.0),
                "config.telemetry.history_seconds",
                maximum=86_400.0,
            ),
            max_series=_integer(
                telemetry.get("max_series", 256),
                "config.telemetry.max_series",
                minimum=1,
                maximum=4_096,
            ),
        ),
        web=WebConfig(
            enabled=_boolean(web.get("enabled", False), "config.web.enabled"),
            host=_host(web.get("host", "127.0.0.1"), "config.web.host"),
            port=_integer(web.get("port", 8030), "config.web.port", minimum=1, maximum=65535),
            update_hz=_rate(web.get("update_hz", 10.0), "config.web.update_hz", maximum=60.0),
            cameras=MappingProxyType(_camera_channels(web.get("cameras", {}), "config.web.cameras")),
            camera_mode=_literal(web.get("camera_mode", "explicit"), {"explicit"}, "config.web.camera_mode"),
            jpeg_quality=_integer(
                web.get("jpeg_quality", 88),
                "config.web.jpeg_quality",
                minimum=40,
                maximum=95,
            ),
            operator_url=_operator_url(web.get("operator_url"), "config.web.operator_url"),
        ),
    )


def _mapping(value: object, path: str) -> dict[str, Any]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{path} must be a mapping")
    result = dict(value)
    if any(type(key) is not str for key in result):
        raise TypeError(f"{path} keys must be strings")
    return result


def _fields(value: Mapping[str, Any], allowed: set[str], path: str) -> None:
    unexpected = sorted(set(value) - allowed)
    if unexpected:
        raise ValueError(f"{path} contains unsupported fields: {', '.join(unexpected)}")


def _boolean(value: object, path: str) -> bool:
    if type(value) is not bool:
        raise TypeError(f"{path} must be true or false")
    return value


def _rate(value: object, path: str, *, maximum: float) -> float:
    if type(value) not in (int, float):
        raise ValueError(f"{path} must be between 0.1 and {maximum}")
    normalized = float(cast(int | float, value))
    if not 0.1 <= normalized <= maximum:
        raise ValueError(f"{path} must be between 0.1 and {maximum}")
    return normalized


def _integer(value: object, path: str, *, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{path} must be an integer between {minimum} and {maximum}")
    return value


def _color(value: object, path: str) -> tuple[float, float, float, float]:
    if not isinstance(value, (tuple, list)) or len(value) != 4:
        raise TypeError(f"{path} must contain four RGBA values")
    result = tuple(float(item) for item in value)
    if any(item < 0.0 or item > 1.0 for item in result):
        raise ValueError(f"{path} values must be between 0 and 1")
    return result  # type: ignore[return-value]


def _host(value: object, path: str) -> str:
    if type(value) is not str or not value or len(value) > 255 or "\x00" in value:
        raise TypeError(f"{path} must be a non-empty host name or address")
    return value


def _literal(value: object, allowed: set[str], path: str) -> str:
    if type(value) is not str or value not in allowed:
        raise ValueError(f"{path} must be one of {', '.join(sorted(allowed))}")
    return value


def _operator_url(value: object, path: str) -> str | None:
    if value is None:
        return None
    if type(value) is not str or len(value) > 2048 or "\x00" in value:
        raise TypeError(f"{path} must be an HTTP URL or null")
    normalized = value.rstrip("/")
    if not normalized.startswith(("http://", "https://")):
        raise ValueError(f"{path} must start with http:// or https://")
    return normalized


def _camera_channels(value: object, path: str) -> dict[str, str]:
    values = _mapping(value, path)
    result: dict[str, str] = {}
    for name, channel in values.items():
        if not name or len(name) > 128 or any(character.isspace() for character in name):
            raise ValueError(f"{path} camera names must be compact non-empty text")
        if type(channel) is not str or not channel or len(channel) > 512 or "\x00" in channel:
            raise TypeError(f"{path}.{name} must be an observation channel")
        result[name] = channel
    return dict(sorted(result.items()))


__all__ = ("NativeOverlayConfig", "TelemetryConfig", "VisualizerConfig", "WebConfig", "parse_config")
