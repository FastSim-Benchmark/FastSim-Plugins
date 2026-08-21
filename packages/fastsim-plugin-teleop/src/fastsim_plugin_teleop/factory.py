"""Plan-locked Teleop runtime factory."""

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import TeleopPlugin


class TeleopPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> TeleopPlugin:
        return TeleopPlugin(binding)


def plugin_factory() -> TeleopPluginFactory:
    return TeleopPluginFactory()


__all__ = ("TeleopPluginFactory", "plugin_factory")
