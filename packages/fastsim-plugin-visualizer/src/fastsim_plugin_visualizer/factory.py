"""Plan-locked factory for the official Visualizer plugin."""

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import VisualizerPlugin


class VisualizerPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> VisualizerPlugin:
        return VisualizerPlugin(binding)


def plugin_factory() -> VisualizerPluginFactory:
    return VisualizerPluginFactory()


__all__ = ("VisualizerPluginFactory", "plugin_factory")
