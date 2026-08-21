"""Plan-locked Model runtime factory."""

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import ModelPlugin


class ModelPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> ModelPlugin:
        return ModelPlugin(binding)


def plugin_factory() -> ModelPluginFactory:
    return ModelPluginFactory()


__all__ = ("ModelPluginFactory", "plugin_factory")
