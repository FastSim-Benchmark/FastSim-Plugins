"""Mission state restoration through the public, atomic FastSim checkpoint service."""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, TypeVar

from fastsim.api.checkpoint import CheckpointError, CheckpointHandle
from fastsim.api.services import ScopedControlTargetService
from fastsim.plugins.easy import PluginClient

from .blueprint.runtime import BlueprintExecutionError
from .task.unisolver.backends.curobo.capture import CuroboAttachmentSelection

if TYPE_CHECKING:
    from .blueprint.model import BlueprintNode
    from .plugin import MissionPlugin

_T = TypeVar("_T")


@dataclass(frozen=True, slots=True)
class MissionCheckpoint:
    handle: CheckpointHandle
    attachments: tuple[tuple[str, CuroboAttachmentSelection], ...]
    used_emitters: frozenset[str]


async def _settle(operation: Awaitable[_T]) -> _T:
    """Never leave an atomic physical capture/restore running after cancellation."""
    task = asyncio.ensure_future(operation)
    try:
        return await asyncio.shield(task)
    except asyncio.CancelledError as cancellation:
        while not task.done():
            try:
                await asyncio.shield(task)
            except asyncio.CancelledError:
                continue
            except BaseException:
                break
        if not task.cancelled():
            try:
                task.result()
            except BaseException as error:
                cancellation.add_note(f"checkpoint settlement failed: {type(error).__name__}: {error}")
        raise


async def execute_checkpoint(
    plugin: MissionPlugin,
    node: BlueprintNode,
    config: Mapping[str, object],
) -> Mapping[str, object]:
    service = plugin._checkpoint
    context = plugin._checkpoint_context
    if service is None or context is None or plugin._task is None:
        raise BlueprintExecutionError("CHECKPOINT_UNAVAILABLE", "checkpoint service was not prepared")
    if plugin._blueprint_unsettled or plugin._retained_thread_tasks:
        raise BlueprintExecutionError("RESOURCE_SETTLEMENT_UNKNOWN", "checkpoint requires settled Mission work")
    root = plugin._task.blueprint
    graph = root if root.nodes.get(node.id) is node else root.subgraphs[node.scope[0]]
    key = (node.scope[0], graph.digest, str(config["checkpoint"]))
    if config["operation"] == "save":
        if key in plugin._blueprint_checkpoints:
            raise BlueprintExecutionError("CHECKPOINT_EXISTS", "checkpoint save cannot overwrite an existing value")
        try:
            handle = await _settle(service.create())
        except CheckpointError as error:
            raise BlueprintExecutionError("CHECKPOINT_SAVE_FAILED", str(error)) from error
        plugin._blueprint_checkpoints[key] = MissionCheckpoint(
            handle,
            tuple(plugin._curobo_attachment_selections.items()),
            frozenset(plugin._blueprint_used_emitters),
        )
        plugin._publish("mission.checkpoint.saved", {"node_id": node.id, "checkpoint_id": handle.checkpoint_id})
        return {"checkpoint_id": handle.checkpoint_id, "generation": handle.source_generation}
    saved = plugin._blueprint_checkpoints.get(key)
    if saved is None:
        raise BlueprintExecutionError("CHECKPOINT_NOT_AVAILABLE", "checkpoint has not been saved in this execution")
    had_client = plugin._client is not None
    try:
        await plugin._close_control_session()
        await plugin._close_plugin_client()
        await plugin._close_solver_session_async()
        restored = await _settle(service.restore(saved.handle))
        if restored.checkpoint_id != saved.handle.checkpoint_id:
            raise BlueprintExecutionError("GENERATION_CHANGED", "restore returned a different checkpoint identity")
        plugin._curobo_attachment_selections = dict(saved.attachments)
        plugin._blueprint_used_emitters = set(saved.used_emitters)
        plugin._geometry_sample_identity = None
        plugin._geometry_sample_refs = ()
        plugin._curobo_alignment_alarms.clear()
        plugin._curobo_mesh_store = None
        plugin._navigation_world_builder = type(plugin._navigation_world_builder)(
            plugin._entity_scales, mesh_cache=plugin._curobo_resource_mesh_cache,
        )
        plugin._solver_session = plugin._prepare_solver_session(plugin._task)
        if plugin._solver_session is not None:
            targets = context.services.require("control.targets")
            if not isinstance(targets, ScopedControlTargetService):
                raise BlueprintExecutionError("CONTROL_UNAVAILABLE", "restore lost the public control target service")
            plugin._validate_arm_solver_targets(plugin._task, plugin._solver_session, targets)
        if had_client:
            plugin._client = PluginClient(context)
        if plugin._task.units:
            if plugin._control is None:
                raise BlueprintExecutionError("CONTROL_UNAVAILABLE", "restore lost its control service")
            session = await plugin._control.open_session(plugin._motion_timeout_s)
            plugin._session = session
            plugin._heartbeat = asyncio.create_task(plugin._heartbeat_session(session))
            observed = await session.observe(plugin._motion_timeout_s)
            if observed.generation != restored.generation:
                raise BlueprintExecutionError("GENERATION_CHANGED", "world changed again after checkpoint restoration")
        plugin._blueprint_generation = restored.generation
        evaluation = plugin._evaluation
        if evaluation is not None:
            plugin._evaluation = evaluation.after_restore(restored.generation)
            if plugin._blueprint is not None:
                plugin._blueprint.evaluation = plugin._evaluation
    except asyncio.CancelledError:
        if plugin._blueprint is not None:
            plugin._blueprint._mark_fatal(
                BlueprintExecutionError(
                    "RESOURCE_SETTLEMENT_UNKNOWN",
                    "checkpoint recovery was interrupted before Mission state was rebound",
                ),
                cancel_root=False,
            )
        raise
    except Exception as error:
        # The old session is closed and physical restore may already have happened.
        raise BlueprintExecutionError(
            "RESOURCE_SETTLEMENT_UNKNOWN",
            f"checkpoint recovery could not settle: {error}",
        ) from error
    plugin._publish(
        "mission.checkpoint.restored",
        {
            "node_id": node.id,
            "checkpoint_id": restored.checkpoint_id,
            "generation": restored.generation,
        },
    )
    return {"checkpoint_id": restored.checkpoint_id, "generation": restored.generation}
