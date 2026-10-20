"""Optional factory; importing the default factory does not select this Host."""

from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from .paused_contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .paused_plugin import PausedModelPlugin


class PausedModelPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> PausedModelPlugin:
        return PausedModelPlugin(binding)


def plugin_factory() -> PausedModelPluginFactory:
    return PausedModelPluginFactory()
