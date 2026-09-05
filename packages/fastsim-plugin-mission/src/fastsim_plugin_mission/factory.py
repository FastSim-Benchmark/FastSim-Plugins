"""Plan-locked installed factory for FastSim Mission."""

from __future__ import annotations

from fastsim.plugins import PluginBinding, PluginContractError, PluginFactoryDescriptor

from ._contract import EVALUATION_PLUGIN_ID, PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import MissionPlugin


class MissionPluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> MissionPlugin:
        if binding.plugin_id != self.descriptor.plugin_id:
            raise PluginContractError("Mission factory binding differs from its component identity")
        return MissionPlugin(binding)


class MissionEvaluationPluginFactory(MissionPluginFactory):
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(EVALUATION_PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)


def plugin_factory() -> MissionPluginFactory:
    return MissionPluginFactory()


def evaluation_plugin_factory() -> MissionEvaluationPluginFactory:
    return MissionEvaluationPluginFactory()


__all__ = ("MissionEvaluationPluginFactory", "MissionPluginFactory", "evaluation_plugin_factory", "plugin_factory")
