"""FastSim-loaded factory; importing the offline package does not import Core."""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from fastsim.plugins import PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import ReplayPlugin


class ReplayPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        from fastsim.plugins import PluginFactoryDescriptor

        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: object) -> ReplayPlugin:
        return ReplayPlugin(binding)


def plugin_factory() -> ReplayPluginFactory:
    return ReplayPluginFactory()


__all__ = ("ReplayPluginFactory", "plugin_factory")
