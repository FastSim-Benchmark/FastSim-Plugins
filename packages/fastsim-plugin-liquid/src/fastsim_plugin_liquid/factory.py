from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from fastsim.plugins import PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import LiquidPlugin


class LiquidPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        from fastsim.plugins import PluginFactoryDescriptor

        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: object) -> LiquidPlugin:
        return LiquidPlugin(binding)


def plugin_factory() -> LiquidPluginFactory:
    return LiquidPluginFactory()


__all__ = ("LiquidPluginFactory", "plugin_factory")
