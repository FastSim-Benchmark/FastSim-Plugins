"""Settled Blueprint recovery through the public FastSim checkpoint interface."""

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.checkpoint import CheckpointHandle, CheckpointRestoreResult, CheckpointService
from fastsim.plugins import PluginContractError, PluginServiceUnavailableError

from fastsim_plugin_mission._checkpoint_fastsim import _settle, execute_checkpoint
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import CuroboAttachmentSelection

from .test_blueprint_plugin import _context, _motion, _OwnedSession


def document(*, physical=False):
    return {
        "schema": "mission-blueprint/3",
        "name": "checkpoint",
        "entry": "save",
        "save": {
            "kind": "checkpoint",
            "operation": "save",
            "checkpoint": "before_action",
            "next": {"success": ["restore"]},
        },
        "restore": {
            "kind": "checkpoint",
            "operation": "restore",
            "checkpoint": "before_action",
            "max_restores": 3,
            "next": {"success": ["done"]},
        },
        "done": _motion() if physical else {"kind": "success"},
    }


class Checkpoints:
    def __init__(self):
        self.calls = []
        self.handle = CheckpointHandle("origin", "run-mission", "a" * 64, "provider", "world", 1, 0, 0.0)
        self.result = CheckpointRestoreResult("origin", 2, 0, 0.0, 1)
        self.error = None
        self.service = CheckpointService(create=self.create, restore=self.restore, save=self.unused, load=self.unused)

    async def create(self):
        self.calls.append("create")
        return self.handle

    async def restore(self, handle):
        assert handle is self.handle
        self.calls.append("restore")
        if self.error:
            raise self.error
        return self.result

    async def unused(self, *_args):
        raise AssertionError("in-run checkpoints must not read or write a checkpoint file")


def test_checkpoint_nodes_prepare_and_execute_without_legacy_plugin_configuration(tmp_path):
    async def scenario():
        service = Checkpoints()
        harness = _context(document(), tmp_path, extra_services={"checkpoint": service.service})
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        await asyncio.wait_for(harness.plugin._worker, timeout=2)
        assert service.calls == ["create", "restore"]
        assert harness.plugin._blueprint_generation == 2
        assert harness.plugin._blueprint._evidence_generation == 2
        assert harness.control.opens == 0
        assert harness.lifecycle.requests[0].outcome.value == "succeeded"
        await harness.plugin.close()

    asyncio.run(scenario())


def test_checkpoint_nodes_require_the_public_service_before_execution(tmp_path):
    async def scenario():
        harness = _context(document(), tmp_path)
        with pytest.raises(PluginServiceUnavailableError):
            await harness.plugin.prepare(harness.context)
        assert harness.control.opens == 0

    asyncio.run(scenario())


def test_checkpoint_nodes_reject_a_service_without_restore(tmp_path):
    async def scenario():
        checkpoints = Checkpoints()
        old = SimpleNamespace(
            service_id=checkpoints.service.service_id,
            create=checkpoints.create,
            save=checkpoints.unused,
            load=checkpoints.unused,
        )
        harness = _context(document(), tmp_path, extra_services={"checkpoint": old})
        with pytest.raises(PluginContractError, match="restore"):
            await harness.plugin.prepare(harness.context)
        assert not checkpoints.calls

    asyncio.run(scenario())


def test_restore_rebuilds_sessions_and_invalidates_mission_state(tmp_path, monkeypatch):
    async def scenario():
        checkpoints = Checkpoints()
        harness = _context(document(physical=True), tmp_path, extra_services={"checkpoint": checkpoints.service})
        plugin = harness.plugin
        await plugin.prepare(harness.context)
        graph = plugin._task.blueprint
        payload = CuroboAttachmentSelection("objects.mug")
        plugin._curobo_attachment_selections = {"curobo": payload}
        plugin._blueprint_used_emitters = {"before"}
        save = graph.nodes["save"]
        await execute_checkpoint(plugin, save, save.config)
        plugin._curobo_attachment_selections.clear()
        plugin._blueprint_used_emitters.add("after")
        plugin._curobo_projection_cache._entries["obsolete"] = (object(), 1024)
        plugin._curobo_resource_mesh_cache._entries["obsolete"] = (object(), 1024)
        plugin._geometry_sample_identity = "old"
        plugin._geometry_sample_refs = ("old",)
        plugin._curobo_alignment_alarms["old"] = object()
        plugin._curobo_mesh_store = object()
        previous_builder = plugin._navigation_world_builder
        closed = []
        plugin._solver_session = SimpleNamespace(close=lambda: (closed.append("solver"), SolverOk(None))[1])
        old_session = harness.session
        plugin._session = old_session

        class NewSession(_OwnedSession):
            async def observe(self, timeout=None):
                observed = await super().observe(timeout)
                return SimpleNamespace(generation=2, source=observed)

        new_session = NewSession()
        async def open_session(_timeout):
            assert old_session.closed
            assert checkpoints.calls[-1] == "restore"
            return new_session

        plugin._control = SimpleNamespace(open_session=open_session)

        class Client:
            closed = False

            def __init__(self, context):
                self.context = context

            async def close(self):
                self.closed = True

        client = Client(harness.context)
        plugin._client = client
        monkeypatch.setattr("fastsim_plugin_mission._checkpoint_fastsim.PluginClient", Client)
        restore = graph.nodes["restore"]
        result = await execute_checkpoint(plugin, restore, restore.config)
        assert result == {"checkpoint_id": "origin", "generation": 2}
        assert closed == ["solver"] and old_session.closed and client.closed
        assert plugin._session is new_session and plugin._client is not client
        assert plugin._curobo_attachment_selections == {"curobo": payload}
        assert plugin._blueprint_used_emitters == {"before"}
        assert not plugin._curobo_projection_cache._entries and not plugin._curobo_resource_mesh_cache._entries
        assert plugin._geometry_sample_identity is None and plugin._geometry_sample_refs == ()
        assert not plugin._curobo_alignment_alarms and plugin._curobo_mesh_store is None
        assert plugin._navigation_world_builder is not previous_builder
        assert plugin._navigation_world_builder._resource_payloads.mesh_cache is plugin._curobo_resource_mesh_cache
        await plugin.close()

    asyncio.run(scenario())


def test_unknown_restore_settlement_stops_recovery(tmp_path):
    async def scenario():
        checkpoints = Checkpoints()
        harness = _context(document(), tmp_path, extra_services={"checkpoint": checkpoints.service})
        plugin = harness.plugin
        await plugin.prepare(harness.context)
        graph = plugin._task.blueprint
        save = graph.nodes["save"]
        await execute_checkpoint(plugin, save, save.config)
        checkpoints.error = RuntimeError("restore settlement unknown")
        restore = graph.nodes["restore"]
        with pytest.raises(BlueprintExecutionError) as error:
            await execute_checkpoint(plugin, restore, restore.config)
        assert error.value.code == "RESOURCE_SETTLEMENT_UNKNOWN"
        assert plugin._session is None
        await plugin.close()

    asyncio.run(scenario())


def test_cancellation_drains_an_atomic_checkpoint_operation_before_returning():
    async def scenario():
        started, release, cancelling = asyncio.Event(), asyncio.Event(), asyncio.Event()
        settled = []

        async def operation():
            started.set()
            await release.wait()
            settled.append(True)

        async def caller():
            try:
                await _settle(operation())
            finally:
                assert settled == [True]

        async def release_after_cancel():
            await cancelling.wait()
            assert not task.done()
            release.set()

        task = asyncio.create_task(caller())
        releaser = asyncio.create_task(release_after_cancel())
        await started.wait()
        task.cancel()
        cancelling.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(task, timeout=1)
        await releaser

    asyncio.run(scenario())


def test_evaluation_after_restore_uses_the_new_public_generation(tmp_path):
    async def scenario():
        graph = document()
        graph["done"] = {"kind": "evaluation", "metric_id": "position", "mode": "check"}
        evaluation = {
            "schema": "mission-evaluation/1",
            "metrics": {"position": {"kind": "joint_error", "entity_id": "robots.arm",
                                     "joint_id": "joint1", "unit": "rad", "target": 0.4, "tolerance": 0.01}},
            "aggregate": {"weights": {}, "require_pass": ["position"], "missing": "error"},
        }
        checkpoints = Checkpoints()
        original_restore = checkpoints.service.restore

        async def restore(handle):
            result = await original_restore(handle)
            harness.scene.static = replace(harness.scene.static, generation=result.generation)
            harness.scene.dynamic = replace(harness.scene.dynamic, generation=result.generation)
            return result

        checkpoints.service = CheckpointService(create=checkpoints.create, restore=restore,
                                               save=checkpoints.unused, load=checkpoints.unused)
        harness = _context(graph, tmp_path, evaluation=evaluation, extra_services={"checkpoint": checkpoints.service})
        await harness.plugin.prepare(harness.context)
        previous = harness.plugin._evaluation
        await harness.plugin.start()
        await asyncio.wait_for(harness.plugin._worker, timeout=2)
        assert harness.plugin._evaluation is not previous
        assert harness.plugin._blueprint.evaluation is harness.plugin._evaluation
        assert harness.plugin._blueprint._evidence_generation == 2
        assert harness.lifecycle.requests[0].outcome.value == "succeeded"
        await harness.plugin.close()

    asyncio.run(scenario())


def test_interrupted_restore_is_drained_and_prevents_failure_continuation(tmp_path):
    async def scenario():
        checkpoints = Checkpoints()
        started, release = asyncio.Event(), asyncio.Event()

        async def restore(handle):
            started.set()
            await release.wait()
            return await checkpoints.restore(handle)

        service = CheckpointService(create=checkpoints.create, restore=restore,
                                    save=checkpoints.unused, load=checkpoints.unused)
        harness = _context(document(), tmp_path, extra_services={"checkpoint": service})
        plugin = harness.plugin
        await plugin.prepare(harness.context)
        graph = plugin._task.blueprint
        save = graph.nodes["save"]
        await execute_checkpoint(plugin, save, save.config)
        restore_node = graph.nodes["restore"]
        worker = asyncio.create_task(execute_checkpoint(plugin, restore_node, restore_node.config))
        await started.wait()
        worker.cancel()
        release.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(worker, timeout=1)
        assert checkpoints.calls == ["create", "restore"]
        assert plugin._blueprint._fatal_error.code == "RESOURCE_SETTLEMENT_UNKNOWN"
        await plugin.close()

    asyncio.run(scenario())
