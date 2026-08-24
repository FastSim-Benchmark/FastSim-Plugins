"""Plan-locked installed factory for FastSim Mission."""

from __future__ import annotations

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import MissionPlugin


class MissionPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> MissionPlugin:
        return MissionPlugin(binding)


def plugin_factory() -> MissionPluginFactory:
    return MissionPluginFactory()

__all__ = ("MissionPluginFactory", "plugin_factory")
