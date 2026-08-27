"""Plan-locked factory for the official Interactive Debug plugin."""

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import InteractiveDebugPlugin


class InteractiveDebugPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> InteractiveDebugPlugin:
        return InteractiveDebugPlugin(binding)


def plugin_factory() -> InteractiveDebugPluginFactory:
    return InteractiveDebugPluginFactory()


__all__ = ("InteractiveDebugPluginFactory", "plugin_factory")
