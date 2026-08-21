"""Minimal managed lifecycle for the Teleop component."""

from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason
from fastsim_control_producer import ProducerLifecycle, ProducerState

from ._contract import PLUGIN_ID, PLUGIN_VERSION


class TeleopPlugin:
    """Conformant shell; device behavior is delivered in a later checkpoint."""

    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("Teleop plugin requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "control_producer",
        ):
            raise PluginContractError("Teleop plugin binding does not match its component contract")
        self._binding = binding
        self._lifecycle = ProducerLifecycle()

    @property
    def state(self) -> ProducerState:
        return self._lifecycle.snapshot.state

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if not isinstance(context, PluginRuntimeContext) or context.binding != self._binding:
            raise PluginContractError("Teleop runtime context differs from the factory binding")
        self._lifecycle.prepared()

    async def start(self) -> None:
        self._lifecycle.started()

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("Teleop stop reason is invalid")
        self._lifecycle.stopped()

    async def close(self) -> None:
        self._lifecycle.closed()


__all__ = ("TeleopPlugin",)
