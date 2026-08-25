"""Plan-locked Record runtime factory."""

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import RecordPlugin


class RecordPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> RecordPlugin:
        return RecordPlugin(binding)


def plugin_factory() -> RecordPluginFactory:
    return RecordPluginFactory()


__all__ = ("RecordPluginFactory", "plugin_factory")
