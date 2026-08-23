"""Managed lifecycle shell for the minimal example plugin."""

from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason
from fastsim_control_producer import ProducerLifecycle, ProducerState

from ._contract import PLUGIN_ID, PLUGIN_VERSION


class ExamplePlugin:
    """Conformant lifecycle shell; add real control production before release."""

    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("Example plugin requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "control_producer",
        ):
            raise PluginContractError("Example plugin binding does not match its component contract")
        self._binding = binding
        self._lifecycle = ProducerLifecycle()

    @property
    def state(self) -> ProducerState:
        return self._lifecycle.snapshot.state

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if not isinstance(context, PluginRuntimeContext) or context.binding != self._binding:
            raise PluginContractError("Example runtime context differs from the factory binding")
        self._lifecycle.prepared()

    async def start(self) -> None:
        self._lifecycle.started()

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("Example stop reason is invalid")
        self._lifecycle.stopped()

    async def close(self) -> None:
        self._lifecycle.closed()


__all__ = ("ExamplePlugin",)
