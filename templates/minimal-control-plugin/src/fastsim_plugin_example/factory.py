"""Runtime factory for the minimal example plugin."""

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import ExamplePlugin


class ExamplePluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> ExamplePlugin:
        return ExamplePlugin(binding)


def plugin_factory() -> ExamplePluginFactory:
    return ExamplePluginFactory()


__all__ = ("ExamplePluginFactory", "plugin_factory")
