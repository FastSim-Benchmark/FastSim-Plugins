"""Cross-layer contracts with scripted public DTOs, not simulator/physics acceptance."""

from __future__ import annotations

import asyncio
import hashlib
import json
import time
from dataclasses import replace
from pathlib import Path

import pytest

from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError

from .test_blueprint_plugin import _context, _document, _JointScene, _motion, _OwnedSession
from .test_fastsim_contract import _Targets


class _PublishedScene(_JointScene):
    """Scripted committed values; each read publishes a fresh synthetic sequence."""

    def __init__(self, trace, *, stale_reads=()):
        super().__init__(_Targets().descriptors)
        self.trace = trace
        self.stale_reads = frozenset(stale_reads)
        descriptor = self.static.articulations[0]
        self.joint_ids = {joint.authored_name: f"physical.{joint.authored_name}" for joint in descriptor.joints}
        self.static = replace(
            self.static,
            articulations=(replace(
                descriptor, joints=tuple(replace(joint, joint_id=self.joint_ids[joint.authored_name])
                                         for joint in descriptor.joints),
            ),),
        )
        state = self.dynamic.articulation_states[0]
        self.dynamic = replace(
            self.dynamic,
            articulation_states=(replace(state, joint_ids=tuple(self.joint_ids[name] for name in state.joint_ids)),),
        )
        self.samples = []

    def state(self, query=None):
        self.dynamic = replace(
            self.dynamic, sequence=self.dynamic.sequence + 1,
            captured_monotonic_ns=1 if self.reads + 1 in self.stale_reads else time.monotonic_ns(),
        )
        snapshot = super().state(query)
        self.samples.append(snapshot)
        self.trace.append(("read", snapshot.sequence, snapshot.articulation_states[0].positions[0]))
        return snapshot


class _PublishedSubmission:
    def __init__(self, submission, publish):
        self.execution = submission.execution
        self.submission = submission
        self.publish = publish
        self.published = False

    async def wait_admitted_async(self, timeout=None):
        return await self.submission.wait_admitted_async(timeout)

    async def wait_result_async(self, timeout=None):
        result = await self.submission.wait_result_async(timeout)
        if not self.published:
            self.published = True
            self.publish()
        return result


class _PublishingSession(_OwnedSession):
    """Complete admitted chunks, then expose the explicitly scripted observation."""

    def __init__(self, scene, values, trace, *, change_generation=False):
        super().__init__()
        self.scene, self.values, self.trace = scene, values, trace
        self.change_generation = change_generation

    async def submit(self, chunk):
        submission = await super().submit(chunk)
        ordinal = len(self.chunks)
        assert ordinal <= len(self.values), "execution exceeded the scripted attempt/recovery budget"
        self.trace.append(("submit", chunk.chunk_id, chunk.tracks[0].frames[-1].values[0]))

        def publish():
            self.scene.set_positions("robots.arm", {self.scene.joint_ids["joint1"]: self.values[ordinal - 1]})
            if self.change_generation and ordinal == 1:
                self.scene.static = replace(self.scene.static, generation=2)
                self.scene.dynamic = replace(self.scene.dynamic, generation=2)
            self.trace.append(("settled", chunk.chunk_id, self.values[ordinal - 1]))

        return _PublishedSubmission(submission, publish)


def _evaluation():
    def metric(joint, target, tolerance):
        return {
            "kind": "joint_error", "entity_id": "robots.arm", "joint_id": f"physical.{joint}", "unit": "rad",
            "target": target, "tolerance": tolerance, "score": {"kind": "linear", "full_at": 0, "zero_at": 0.2},
        }

    return {
        "schema": "mission-evaluation/1",
        "metrics": {"target": metric("joint1", 0.2, 0.025), "unchanged": metric("joint2", 0.4, 0.001)},
        "aggregate": {
            "weights": {"target": 3, "unchanged": 1}, "require_pass": ["target", "unchanged"], "missing": "error",
        },
    }


def _flow(*, max_attempts=2, stale_retry=False):
    document = _document({
        "node_entry": {
            "kind": "retry", "body": "attempt", "recover": "recover", "max_attempts": max_attempts,
            "retry_on": ["TARGET_NOT_REACHED", "GENERATION_CHANGED", *(["EVIDENCE_STALE"] if stale_retry else [])],
        },
        "attempt": {"kind": "sequence", "children": ["move", "measure", "choose"]},
        "move": _motion(value=0.2),
        "measure": {"kind": "evaluate", "metric_id": "target"},
        "choose": {
            "kind": "branch", "condition": {"from": {"node": "measure", "output": "passed"}},
            "if_true": "accepted", "if_false": "rejected",
        },
        "accepted": {"kind": "success"},
        "rejected": {"kind": "fail", "code": "TARGET_NOT_REACHED"},
        "recover": _motion(value=0.4),
    })
    document["limits"] = {"timeout_s": 1, "max_activations": 40}
    return document


def _harness(tmp_path, values, *, max_attempts=2, stale_retry=False, generation=False):
    trace = []
    scene = _PublishedScene(trace, stale_reads=(2,) if stale_retry else ())
    session = _PublishingSession(scene, values, trace, change_generation=generation)
    harness = _context(
        _flow(max_attempts=max_attempts, stale_retry=stale_retry), tmp_path,
        include_second=False, session=session, evaluation=_evaluation(), extra_services={"scene.query": scene},
        config_changes={"blueprint": {
            "artifact_directory": str(tmp_path), "control_enabled": False, "require_evaluation_pass": True,
        }},
    )
    return harness, scene, trace


def _value(artifact, reference):
    return reference["value"] if reference["representation"] == "inline" else artifact["values"][reference["value_id"]]


def _outputs(artifact, node_id):
    return [_value(artifact, node["outputs"]) for node in artifact["nodes"]
            if node["node_id"] == node_id and "outputs" in node]


async def _execute(harness, tmp_path, *, failure=None):
    await harness.plugin.prepare(harness.context)
    try:
        await harness.plugin.start()
        if failure is None:
            await asyncio.wait_for(harness.plugin._worker, timeout=2)
        else:
            with pytest.raises(BlueprintExecutionError) as caught:
                await asyncio.wait_for(harness.plugin._worker, timeout=2)
            assert caught.value.code == failure
    finally:
        await asyncio.wait_for(harness.plugin.close(), timeout=2)

    reports = [payload for topic, payload in harness.events.events if topic == "mission.blueprint.report"]
    assert len(reports) == 1
    report = reports[0]
    path = Path(report["path"])
    assert path.is_relative_to(tmp_path)
    raw = path.read_bytes()
    assert report["byte_size"] == len(raw)
    assert report["sha256"] == hashlib.sha256(raw).hexdigest()
    artifact = json.loads(raw)
    assert artifact["identity"]["run_id"] == "run-mission"
    assert artifact["resources"]["held"] == {}
    assert artifact["resources"]["waiting"] == []
    assert harness.session.closed and harness.session.close_calls == harness.control.opens == 1
    assert all(submission.execution.done for submission in harness.session.submissions)
    assert len(harness.lifecycle.requests) == 1
    return artifact


def test_motion_metric_branch_failure_recovery_and_final_score_use_fresh_public_snapshots(tmp_path):
    async def scenario():
        harness, scene, trace = _harness(tmp_path, [0.1, 0.4, 0.19])
        artifact = await _execute(harness, tmp_path)
        assert artifact["state"] == artifact["mission_outcome"] == "succeeded"
        assert harness.lifecycle.requests[0].outcome.value == "succeeded"
        assert len(harness.session.chunks) == 3
        assert len({chunk.chunk_id for chunk in harness.session.chunks}) == 3
        assert [chunk.tracks[0].frames[0].values[0] for chunk in harness.session.chunks] == [0.4, 0.1, 0.4]
        assert all(chunk.tracks[0].frames[0].axes == ("joint1", "joint2") for chunk in harness.session.chunks)
        assert len(_outputs(artifact, "recover")) == 1
        recovery = next(node for node in artifact["nodes"] if node["node_id"] == "recover")
        recovery_locals = _value(artifact, recovery["locals"])
        assert recovery_locals["attempt"] == 1
        assert recovery_locals["error"]["code"] == "TARGET_NOT_REACHED"
        assert len(_outputs(artifact, "rejected")) == len(_outputs(artifact, "accepted")) == 1
        assert [item[0] for item in trace] == [
            "read", "submit", "settled", "read", "read", "submit", "settled",
            "read", "submit", "settled", "read", "read",
        ]
        assert [item[2] for item in trace if item[0] == "submit"] == [0.2, 0.4, 0.2]
        measurements = _outputs(artifact, "measure")
        assert [item["passed"] for item in measurements] == [False, True]
        assert [item["value"] for item in measurements] == pytest.approx([0.1, 0.01])
        assert [item["score"] for item in measurements] == pytest.approx([0.5, 0.95])
        assert [item["evidence"]["sequence"] for item in measurements] == [4, 9]
        assert [item["evidence"]["sim_tick"] for item in measurements] == [2, 4]
        assert all(item["validity"] == "valid" for item in measurements)
        report = _value(artifact, artifact["evaluation"])
        assert report["score"] == pytest.approx(0.9625)
        assert report["passed"] is True and report["validity"] == "valid"
        assert report["evidence"]["sequence"] == 10
        assert {item["evidence"]["sequence"] for item in report["metrics"].values()} == {10}
        assert report["metrics"]["target"]["value"] == pytest.approx(0.01)
        assert report["metrics"]["unchanged"]["value"] == 0
        assert scene.reads == 6  # Three motion starts, two Evaluate nodes, one all-metric report.
        assert [state.sequence for state in scene.samples] == [2, 4, 5, 7, 9, 10]
        assert artifact["evaluation_definition"] == _evaluation()

    asyncio.run(scenario())


@pytest.mark.parametrize("max_attempts", [1, 2])
def test_failed_observations_exhaust_the_declared_attempt_budget_and_keep_a_valid_nonpassing_score(
    tmp_path, max_attempts,
):
    async def scenario():
        values = [0.1, 0.4] * (max_attempts - 1) + [0.1]
        harness, scene, _trace = _harness(tmp_path, values, max_attempts=max_attempts)
        artifact = await _execute(harness, tmp_path, failure="TARGET_NOT_REACHED")
        assert artifact["state"] == artifact["mission_outcome"] == "failed"
        assert len(harness.session.chunks) == 2 * max_attempts - 1
        assert len(_outputs(artifact, "measure")) == max_attempts
        assert len(_outputs(artifact, "recover")) == max_attempts - 1
        assert len(_outputs(artifact, "rejected")) == max_attempts
        assert _outputs(artifact, "accepted") == []
        report = _value(artifact, artifact["evaluation"])
        assert report["score"] == pytest.approx(0.625)
        assert report["validity"] == "valid" and report["passed"] is False
        assert report["evidence"]["sequence"] == scene.samples[-1].sequence
        assert harness.lifecycle.requests[0].outcome.value == "failed"

    asyncio.run(scenario())


def test_generation_change_after_motion_is_fatal_even_when_retry_lists_its_code(tmp_path):
    async def scenario():
        harness, scene, _trace = _harness(tmp_path, [0.1], generation=True)
        artifact = await _execute(harness, tmp_path, failure="GENERATION_CHANGED")
        assert artifact["state"] == artifact["mission_outcome"] == "failed"
        assert artifact["generation"] == 1
        assert scene.samples[-1].generation == 2
        assert len(harness.session.chunks) == 1
        assert _outputs(artifact, "recover") == _outputs(artifact, "accepted") == _outputs(artifact, "rejected") == []
        assert artifact["evaluation"] is None or _value(artifact, artifact["evaluation"])["validity"] != "valid"
        assert harness.lifecycle.requests[0].outcome.value == "failed"

    asyncio.run(scenario())


def test_explicit_stale_retry_samples_again_and_never_uses_the_stale_metric_value(tmp_path):
    async def scenario():
        harness, scene, _trace = _harness(tmp_path, [0.1, 0.4, 0.19], stale_retry=True)
        artifact = await _execute(harness, tmp_path)
        measurements = _outputs(artifact, "measure")
        assert measurements[0]["status"] == "failed"
        assert measurements[0]["error"]["code"] == "EVIDENCE_STALE"
        assert measurements[0]["result"] == {}
        assert "value" not in measurements[0] and "score" not in measurements[0]
        assert measurements[1]["value"] == pytest.approx(0.01)
        assert measurements[1]["passed"] is True
        assert measurements[1]["evidence"]["sequence"] > scene.samples[1].sequence
        assert scene.samples[1].captured_monotonic_ns == 1
        assert scene.samples[1].articulation_states[0].positions[0] == 0.1
        assert len(_outputs(artifact, "recover")) == 1
        assert len(harness.session.chunks) == 3
        report = _value(artifact, artifact["evaluation"])
        assert report["validity"] == "valid" and report["passed"] is True
        assert report["score"] == pytest.approx(0.9625)
        assert report["evidence"]["sequence"] > measurements[1]["evidence"]["sequence"]
        assert scene.reads == 6

    asyncio.run(scenario())
