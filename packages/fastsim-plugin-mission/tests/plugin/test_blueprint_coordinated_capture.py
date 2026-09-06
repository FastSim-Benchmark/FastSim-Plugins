from __future__ import annotations

import asyncio
from types import SimpleNamespace

import pytest
from fastsim.control import ChunkResult, ChunkStatus, ControlObservationRef, TrackResult
from fastsim.plugins.easy import ControlResult, PluginControlStatus, RawControlResult

from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError

from .test_blueprint_plugin import _context, _document, _finish_run, _motion


class _BatchCapture:
    """Public capture service double; control receipts below use canonical DTOs."""

    def __init__(self, targets, generation, tick):
        self.targets = targets
        self.view = SimpleNamespace(
            planning=SimpleNamespace(
                generation=generation, profile="static", capture_id=f"capture-{tick}",
                publication=SimpleNamespace(sim_tick=tick),
            ),
            target=lambda actor, group: targets[actor, group],
        )
        self.closed = False
        self.close_calls = 0

    async def close(self):
        self.close_calls += 1
        self.closed = True


class _CapturedGroups:
    def __init__(self, descriptors, statuses, *, generation=1, chunk_id=None):
        self.control = self
        self.statuses = list(statuses)
        self.generation = generation
        self.chunk_id = chunk_id
        self.targets = {}
        for descriptor in descriptors:
            axes = descriptor.command_spaces[0].axes
            self.targets[descriptor.binding_role, descriptor.resource_group] = SimpleNamespace(
                actor=descriptor.binding_role, entity_id=descriptor.entity_id, group=descriptor.resource_group,
                joint_ids=tuple(axis.name for axis in axes), position_units=("rad",) * len(axes),
                positions=(0.4,) * len(axes),
            )
        self.captures = []
        self.submissions = []
        self.close_calls = 0
        self.closed = False

    def _capture(self, keys):
        assert all(capture.closed for capture in self.captures), "previous attempt retained its capture"
        capture = _BatchCapture({key: self.targets[key] for key in keys}, self.generation, len(self.captures) + 1)
        self.captures.append(capture)
        return capture

    async def capture_many(self, targets, *, geometry, timeout):
        assert geometry is False and timeout == 1.0
        return self._capture(tuple((target.actor, target.group) for target in targets))

    async def capture(self, actor, group, *, geometry, timeout):
        assert geometry is False and timeout == 1.0
        # The admission capture is consumed before public control returns.
        return self._capture(((actor, group),))

    async def physical_tracks(self, tracks, *, source, expected_motion_entities, timeout):
        assert not source.closed and timeout == 1.0
        assert len(tracks) == 2
        assert expected_motion_entities == ("robots.arm", "robots.other")
        self.submissions.append(tracks)
        status = self.statuses.pop(0)
        if status is not PluginControlStatus.SUCCEEDED:
            return ControlResult(
                False, status, "public coordinated control refusal", self.chunk_id, (),
                RawControlResult("fastsim-plugin-control-raw/1", None, None),
            )
        chunk_id = f"captured-group-{len(self.submissions)}"
        observation = ControlObservationRef(
            run_id="run-mission", generation=self.generation, sim_tick=1, sim_time_s=0.01,
            sequence=1, captured_monotonic_ns=1, schema_version="fastsim.observation/1",
        )
        for track in tracks:
            target = next(value for value in self.targets.values() if (
                value.entity_id, value.group
            ) == (str(track.resource.entity_id), str(track.resource.group)))
            target.positions = track.frames[-1].values
        terminal = ChunkResult(
            chunk_id, "session-00000001", ChunkStatus.SUCCEEDED, 1, 1, 1, 2, 4, 2, 4,
            tuple(TrackResult(track.track_id, 2, 2, 2, 1) for track in tracks),
            observation, "control.controller_converged",
        )
        source.closed = True
        return ControlResult(
            True, status, "public coordinated control succeeded", chunk_id, (),
            RawControlResult("fastsim-plugin-control-raw/1", None, terminal),
        )

    async def close(self):
        assert all(capture.closed for capture in self.captures)
        self.close_calls += 1
        self.closed = True


def _retry_graph(retry_on):
    first, second = _motion(value=0.1), _motion("other", value=0.2, joint="right_joint")
    return _document({
        "node_entry": {"kind": "retry", "body": "together", "recover": "recover", "max_attempts": 2,
                  "retry_on": retry_on},
        "together": {"kind": "coordinated_motion", "timeout_s": 1.0, "motions": [
            {"id": "first", "robot": first["robot"], "motion": first["motion"]},
            {"id": "second", "robot": second["robot"], "motion": second["motion"]},
        ]},
        "recover": {"kind": "success"},
    })


@pytest.mark.parametrize("status,chunk_id,expected", [
    (PluginControlStatus.RESET_DURING_PLAN, None, "GENERATION_CHANGED"),
    (PluginControlStatus.CONTROL_TIMEOUT, "accepted-group", "CONTROL_SETTLEMENT_UNKNOWN"),
])
def test_captured_coordinated_fatal_result_never_enters_recovery_or_retry(tmp_path, status, chunk_id, expected):
    async def scenario():
        harness = _context(_retry_graph([status.value, expected]), tmp_path)
        await harness.plugin.prepare(harness.context)
        client = _CapturedGroups(
            harness.context.services.require("control.targets").descriptors, [status, status], chunk_id=chunk_id,
        )
        harness.plugin._client = client
        await harness.plugin.start()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == expected
        assert len(client.submissions) == len(client.captures) == 1
        assert client.captures[0].closed and client.captures[0].close_calls == 1
        records = harness.plugin._blueprint.snapshot()["nodes"]
        assert sum(record["node_id"] == "together" for record in records) == 1
        assert not any(record["node_id"] == "recover" for record in records)
        assert harness.plugin._blueprint.export_execution()["resources"] == {"held": {}, "waiting": []}
        assert client.close_calls == harness.session.close_calls == 1
        await harness.plugin.close()

    asyncio.run(scenario())


def test_captured_coordinated_generation_change_closes_capture_before_any_submission(tmp_path):
    async def scenario():
        harness = _context(_retry_graph(["GENERATION_CHANGED", "CONTROL_REJECTED"]), tmp_path)
        await harness.plugin.prepare(harness.context)
        client = _CapturedGroups(
            harness.context.services.require("control.targets").descriptors,
            [PluginControlStatus.CONTROL_REJECTED] * 2, generation=2,
        )
        harness.plugin._client = client
        await harness.plugin.start()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == "GENERATION_CHANGED"
        assert harness.plugin._blueprint_generation == 1, "baseline comes from the owned control session"
        assert client.submissions == []
        assert len(client.captures) == 1 and client.captures[0].close_calls == 1
        assert not any(record["node_id"] == "recover" for record in harness.plugin._blueprint.snapshot()["nodes"])
        assert client.close_calls == harness.session.close_calls == 1
        await harness.plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("status,retry_on,attempts", [
    (PluginControlStatus.CAPTURE_STALE, "CAPTURE_STALE", 2),
    (PluginControlStatus.CONTROL_REJECTED, "CONTROL_REJECTED", 2),
    (PluginControlStatus.CAPTURE_STALE, "CONTROL_REJECTED", 1),
])
def test_captured_coordinated_retry_preserves_public_failure_code(tmp_path, status, retry_on, attempts):
    async def scenario():
        harness = _context(_retry_graph([retry_on]), tmp_path)
        await harness.plugin.prepare(harness.context)
        client = _CapturedGroups(harness.context.services.require("control.targets").descriptors, [status] * 2)
        harness.plugin._client = client
        await harness.plugin.start()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == status.value
        assert len(client.submissions) == len(client.captures) == attempts
        assert all(capture.close_calls == 1 for capture in client.captures)
        records = harness.plugin._blueprint.snapshot()["nodes"]
        assert sum(record["node_id"] == "together" for record in records) == attempts
        assert sum(record["node_id"] == "recover" for record in records) == attempts - 1
        assert client.close_calls == harness.session.close_calls == 1
        await harness.plugin.close()

    asyncio.run(scenario())


def test_captured_coordinated_success_keeps_two_tracks_and_postprocesses_both_targets(tmp_path):
    async def scenario():
        harness = _context(_retry_graph(["CAPTURE_STALE"]), tmp_path)
        await harness.plugin.prepare(harness.context)
        client = _CapturedGroups(
            harness.context.services.require("control.targets").descriptors, [PluginControlStatus.SUCCEEDED],
        )
        harness.plugin._client = client
        await harness.plugin.start()
        await _finish_run(harness)
        assert len(client.submissions) == 1
        tracks = client.submissions[0]
        assert len({track.track_id for track in tracks}) == 2
        assert {tuple(frame.time_from_start_s for frame in track.frames) for track in tracks} == {(0.0, 0.1)}
        assert harness.plugin.summary.motion_count == 2
        assert len(client.captures) == 3
        assert all(capture.close_calls == 1 for capture in client.captures)
        assert client.close_calls == 1

    asyncio.run(scenario())
