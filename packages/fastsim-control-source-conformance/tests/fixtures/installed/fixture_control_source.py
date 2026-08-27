"""Minimal installed control source used by public conformance tests."""

from __future__ import annotations

from fastsim.plugins import (
    PLUGIN_API_VERSION,
    PluginBinding,
    PluginFactoryDescriptor,
    PluginRuntimeContext,
    PluginStopReason,
)

PLUGIN_ID = "plugin://fixture/control-source"
PLUGIN_VERSION = "1.0.0"


class FixtureControlSource:
    """A native-async lifecycle with no backend or service dependencies."""

    def __init__(self, binding: PluginBinding) -> None:
        self.binding = binding
        self.context: PluginRuntimeContext | None = None
        self.stop_reason: PluginStopReason | None = None

    async def prepare(self, context: PluginRuntimeContext) -> None:
        self.context = context

    async def start(self) -> None:
        return None

    async def stop(self, reason: PluginStopReason) -> None:
        self.stop_reason = reason

    async def close(self) -> None:
        self.context = None


class FixtureControlSourceFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> FixtureControlSource:
        return FixtureControlSource(binding)


def plugin_factory() -> FixtureControlSourceFactory:
    return FixtureControlSourceFactory()
