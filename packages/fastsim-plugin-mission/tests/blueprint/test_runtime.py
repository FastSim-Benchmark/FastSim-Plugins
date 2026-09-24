from __future__ import annotations

import asyncio
import base64
import json
from dataclasses import replace

import pytest
from fastsim_plugin_mission_test_support.graphs import action_node, task_graph
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph as compile_blueprint

from fastsim_plugin_mission.blueprint.control import (
    ControlIdentity,
    MissionControlClient,
    MissionControlError,
    MissionControlServer,
)
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError, BlueprintRuntime
from fastsim_plugin_mission.evaluation.models import (
    EvaluationError,
    EvaluationReadError,
    EvaluationReport,
    EvidenceStamp,
    MetricResult,
)


def motion(arm="left", robot="robot_a", **extra):
    return action_node(
        {"kind": "joints", "robot": "robot", "joints": {"joint_1" if arm == "left" else "joint_2": 0.1}},
        robot=robot,
        **extra,
    )


def source(node, output="passed"):
    return {"from": {"node": node, "output": output}}


def metric(tick=1, passed=True, **extra):
    evidence = EvidenceStamp("run-1", 1, tick, tick * 0.01, tick + 1, 1, 1, "c" * 64, 1, 1)
    return MetricResult(
        "distance", 0.0 if passed else 1.0, "m", "lower", 1.0 if passed else 0.0, passed, evidence, "valid", **extra
    )


class Evaluator:
    def __init__(self, results=(), *, report=None, next_error=None):
        self.results = list(results)
        self.reads = 0
        self.next_calls = []
        self.next_error = next_error
        self.final_report = report or EvaluationReport((), None, None, None, "valid")

    async def evaluate(self, metric_id):
        self.reads += 1
        result = self.results.pop(0)
        if isinstance(result, Exception):
            raise result
        return result

    async def next_evidence(self, after, timeout_s, *, on_ready=None):
        if on_ready is not None:
            on_ready()
        self.next_calls.append(after.sim_tick)
        if self.next_error is not None:
            raise self.next_error

    async def report(self):
        return self.final_report


class Driver:
    def __init__(self, *, results=None, blocked=(), cleanup_blocked=()):
        self.results = dict(results or {})
        self.calls = []
        self.started = asyncio.Queue()
        self.cancelled = asyncio.Queue()
        self.release = {node: asyncio.Event() for node in blocked}
        self.cleanup = {node: asyncio.Event() for node in cleanup_blocked}
        self.cleaned = []

    def resources(self, node, config):
        action = node.action
        return tuple(f"{action.robot}/{joint}" for motion in action.motion_list for joint in motion.joints)

    async def execute(self, node, config, invocation_id):
        self.calls.append((node.id, config, invocation_id))
        self.started.put_nowait(node.id)
        try:
            if node.id in self.release:
                await self.release[node.id].wait()
        except asyncio.CancelledError:
            self.cancelled.put_nowait(node.id)
            if node.id in self.cleanup:
                await self.cleanup[node.id].wait()
            self.cleaned.append(node.id)
            raise
        result = self.results.get(node.id, {"completed": node.id})
        if isinstance(result, list):
            result = result.pop(0)
        if isinstance(result, Exception):
            raise result
        return result


def runtime(
    nodes, *, driver=None, entry="node_entry", evaluation=None, event_queue=None, runtime_options=None, **fields
):
    blueprint = compile_blueprint(task_graph(name="runtime", entry=entry, nodes=nodes, **fields))
    identity = ControlIdentity("run-1", "mission", "a" * 64, blueprint.digest, "execution-1")
    return BlueprintRuntime(
        blueprint,
        driver or Driver(),
        identity,
        evaluation=evaluation,
        on_event=None if event_queue is None else event_queue.put_nowait,
        **(runtime_options or {}),
    )


async def event(queue, predicate):
    async with asyncio.timeout(1):
        while True:
            value = await queue.get()
            if predicate(value):
                return value


async def command(run, kind, args=None, command_id="command"):
    return await run.command(command_id, run.revision, kind, args or {})


def test_sequence_branch_action_motion_and_output_scope() -> None:
    async def scenario() -> None:
        evaluator = Evaluator([metric(passed=True)])
        driver = Driver()
        action = {
            "name": "move",
            "type": "move_to_joint_state",
            "robot": "robot_a",
            "motions": {"move": motion()["action"]["motions"]["move"]},
        }
        run = runtime(
            {
                "node_entry": {"kind": "sequence", "children": ["read", "choose", "move"], "on_success": "finish"},
                "read": {"kind": "evaluate", "metric_id": "distance"},
                "choose": {"kind": "branch", "condition": source("read"), "if_true": "action", "if_false": "fail"},
                "action": {"kind": "action", "action": action},
                "fail": {"kind": "fail", "code": "NOT_READY"},
                "move": motion(),
                "finish": {"kind": "branch", "condition": source("read"), "if_true": "ok", "if_false": "bad"},
                "ok": {"kind": "success"},
                "bad": {"kind": "fail", "code": "WRONG"},
            },
            driver=driver,
            evaluation=evaluator,
            outputs={"measured": source("read", "value")},
        )
        outcome = await run.run()
        assert outcome.status == "succeeded"
        assert outcome.outputs["measured"] == 0
        assert [call[0] for call in driver.calls] == ["action", "move"]
        assert all(node["state"] in {"succeeded", "failed", "cancelled"} for node in run.snapshot()["nodes"])
        with pytest.raises(BlueprintExecutionError, match="single-use"):
            await run.run()

    asyncio.run(scenario())


@pytest.mark.parametrize("condition", [True, False])
def test_branch_executes_only_selected_path(condition) -> None:
    async def scenario() -> None:
        driver = Driver()
        run = runtime(
            {
                "node_entry": {"kind": "branch", "condition": condition, "if_true": "yes", "if_false": "no"},
                "yes": motion(),
                "no": motion(),
            },
            driver=driver,
        )
        assert (await run.run()).status == "succeeded"
        assert [call[0] for call in driver.calls] == ["yes" if condition else "no"]

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "join,expected", [("all", "failed"), ("all_settled", "succeeded"), ("any_success", "succeeded")]
)
def test_parallel_join_policies(join, expected) -> None:
    async def scenario() -> None:
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["fail", "ok"], "join": join},
                "fail": {"kind": "fail", "code": "FAILED"},
                "ok": {"kind": "success"},
            }
        )
        assert (await run.run()).status == expected

    asyncio.run(scenario())


def test_parallel_all_merges_observation_outputs_to_successor() -> None:
    async def scenario() -> None:
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["read", "ok"], "join": "all", "on_success": "check"},
                "read": {"kind": "evaluate", "metric_id": "distance"},
                "ok": {"kind": "success"},
                "check": {"kind": "branch", "condition": source("read"), "if_true": "done", "if_false": "bad"},
                "done": {"kind": "success"},
                "bad": {"kind": "fail", "code": "FAILED"},
            },
            evaluation=Evaluator([metric()]),
        )
        assert (await run.run()).status == "succeeded"

    asyncio.run(scenario())


def test_overlapping_waiters_do_not_consume_independent_execution_slots() -> None:
    async def scenario() -> None:
        driver = Driver(blocked=("first", "independent"))
        events = asyncio.Queue()
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["group", "independent"], "join": "all"},
                "group": {"kind": "parallel", "branches": ["first", "overlap"], "join": "all"},
                "first": motion(),
                "overlap": motion(),
                "independent": motion(arm="right"),
            },
            driver=driver,
            event_queue=events,
            limits={"max_parallel": 2},
        )
        task = asyncio.create_task(run.run())
        await event(events, lambda item: item.get("node_id") == "overlap" and item.get("state") == "waiting_resources")
        assert {call[0] for call in driver.calls} == {"first", "independent"}
        driver.release["first"].set()
        driver.release["independent"].set()
        assert (await asyncio.wait_for(task, 1)).status == "succeeded"
        assert run.snapshot()["resources"]["value"] == {"held": {}, "waiting": []}

    asyncio.run(scenario())


def test_cancel_one_parallel_scope_leaves_sibling_running() -> None:
    async def scenario() -> None:
        driver = Driver(blocked=("first", "second"))
        events = asyncio.Queue()
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["first", "second"], "join": "all_settled"},
                "first": motion(),
                "second": motion(arm="right"),
            },
            driver=driver,
            event_queue=events,
        )
        task = asyncio.create_task(run.run())
        first = await event(events, lambda item: item.get("node_id") == "first" and item.get("state") == "running")
        await event(events, lambda item: item.get("node_id") == "second" and item.get("state") == "running")
        await command(run, "cancel_scope", {"invocation_id": first["invocation_id"]})
        assert await asyncio.wait_for(driver.cancelled.get(), 1) == "first"
        assert not task.done()
        assert "second" not in driver.cleaned
        driver.release["second"].set()
        assert (await asyncio.wait_for(task, 1)).status == "succeeded"

    asyncio.run(scenario())


def test_repeated_root_cancellation_drains_physical_cleanup_before_settling() -> None:
    async def scenario() -> None:
        driver = Driver(blocked=("node_entry",), cleanup_blocked=("node_entry",))
        run = runtime({"node_entry": motion()}, driver=driver)
        task = asyncio.create_task(run.run())
        assert await asyncio.wait_for(driver.started.get(), 1) == "node_entry"
        await command(run, "cancel_scope", command_id="first")
        assert await asyncio.wait_for(driver.cancelled.get(), 1) == "node_entry"
        await command(run, "cancel_scope", command_id="second")
        assert not task.done()
        assert driver.cleaned == []
        driver.cleanup["node_entry"].set()
        assert (await asyncio.wait_for(task, 1)).status == "cancelled"
        assert driver.cleaned == ["node_entry"]
        assert run.snapshot()["resources"]["value"] == {"held": {}, "waiting": []}

    asyncio.run(scenario())


def test_any_success_waits_for_cancelled_loser_cleanup() -> None:
    async def scenario() -> None:
        driver = Driver(blocked=("winner", "loser"), cleanup_blocked=("loser",))
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["winner", "loser"], "join": "any_success"},
                "winner": motion(),
                "loser": motion(arm="right"),
            },
            driver=driver,
        )
        task = asyncio.create_task(run.run())
        started = {await asyncio.wait_for(driver.started.get(), 1), await asyncio.wait_for(driver.started.get(), 1)}
        assert started == {"winner", "loser"}
        driver.release["winner"].set()
        assert await asyncio.wait_for(driver.cancelled.get(), 1) == "loser"
        assert not task.done()
        driver.cleanup["loser"].set()
        assert (await asyncio.wait_for(task, 1)).status == "succeeded"

    asyncio.run(scenario())


def test_failure_back_edge_recaptures_each_visit_and_passes_error_to_recovery() -> None:
    async def scenario() -> None:
        driver = Driver(results={"work": [BlueprintExecutionError("RETRYABLE", "retry"), {"ok": True}]})
        evaluator = Evaluator([metric(1), metric(2)])
        run = runtime(
            {
                "node_entry": {"kind": "sequence", "children": ["attempt"], "on_failure": "recover"},
                "attempt": {"kind": "sequence", "children": ["read", "work"]},
                "read": {"kind": "evaluate", "metric_id": "distance"},
                "work": motion(),
                "recover": {
                    "kind": "subgraph",
                    "graph": "recovery",
                    "inputs": {"error": source("attempt", "error")},
                    "on_success": "node_entry",
                },
            },
            driver=driver,
            evaluation=evaluator,
            subgraphs={
                "recovery": {
                    "entry": "ok",
                    "inputs": {"error": {"type": "object"}},
                    "nodes": {"ok": {"kind": "success"}},
                    "outputs": {"received": {"input": "error"}},
                }
            },
        )
        assert (await run.run()).status == "succeeded"
        assert evaluator.reads == 2
        assert [call[0] for call in driver.calls] == ["work", "work"]
        reads = [node for node in run.snapshot()["nodes"] if node["node_id"] == "read"]
        assert [node["outputs"]["value"]["evidence"]["sim_tick"] for node in reads] == [1, 2]
        recovery = next(node for node in run.snapshot()["nodes"] if node["node_id"] == "recover")
        assert recovery["outputs"]["value"]["received"]["code"] == "RETRYABLE"

    asyncio.run(scenario())




@pytest.mark.parametrize(
    "failure",
    [
        BlueprintExecutionError("CONTROL_SETTLEMENT_UNKNOWN", "control ownership unresolved"),
        BlueprintExecutionError("RESOURCE_SETTLEMENT_UNKNOWN", "effects ownership unresolved"),
        BlueprintExecutionError("GENERATION_CHANGED", "world changed"),
        RuntimeError("unexpected adapter"),
    ],
)
def test_unknown_control_settlement_and_adapter_bugs_are_unretryable_execution_failures(failure) -> None:
    async def scenario() -> None:
        driver = Driver(results={"work": failure})
        run = runtime(
            {
                "node_entry": {"kind": "sequence", "children": ['work'],
                               "on_failure": 'node_entry'},
                "work": motion(),
            },
            driver=driver,
        )
        outcome = await run.run()
        assert outcome.status == "failed"
        assert outcome.error_code in {
            "CONTROL_SETTLEMENT_UNKNOWN",
            "RESOURCE_SETTLEMENT_UNKNOWN",
            "ADAPTER_ERROR",
            "GENERATION_CHANGED",
        }
        assert len(driver.calls) == 1
        if not isinstance(failure, BlueprintExecutionError):
            assert "unexpected adapter" in outcome.outputs["error"]["message"]

    asyncio.run(scenario())


def test_loop_foreach_subgraph_and_literal_values_preserve_data_semantics() -> None:
    async def scenario() -> None:
        driver = Driver()
        evaluator = Evaluator([metric(1, True), metric(2, False)])
        run = runtime(
            {
                "node_entry": {"kind": "sequence", "children": ["loop", "each", "call"]},
                "loop": {"kind": "sequence", "children": ["read"], "on_success": "loop_condition"},
                "read": {"kind": "evaluate", "metric_id": "distance"},
                "each": {
                    "kind": "foreach",
                    "body": "work",
                    "items": {"input": "items"},
                    "max_items": 3,
                    "item_type": "number",
                },
                "work": motion(
                    bindings=[{"path": ["motions", "move", "joints", "joint_1"],
                        "type": "number", "value": {"local": "item"}}]
                ),
                "call": {
                    "kind": "subgraph",
                    "graph": "inspect",
                    "inputs": {"metadata": {"literal": {"input": "literal", "from": "person"}}},
                },
                "loop_condition": {
                    "kind": "branch",
                    "condition": source("read"),
                    "if_true": "loop",
                    "if_false": "loop_finished",
                },
                "loop_finished": {"kind": "success"},
            },
            driver=driver,
            evaluation=evaluator,
            inputs={"items": {"type": "array", "default": [0.2, 0.4]}},
            subgraphs={
                "inspect": {
                    "entry": "ok",
                    "inputs": {"metadata": {"type": "object"}},
                    "nodes": {"ok": {"kind": "success"}},
                    "outputs": {"metadata": {"input": "metadata"}},
                }
            },
            outputs={"metadata": source("call", "metadata")},
        )
        outcome = await run.run()
        assert outcome.status == "succeeded"
        assert outcome.outputs["metadata"] == {"input": "literal", "from": "person"}
        assert [call[1]["action"]["joints"]["joint_1"] for call in driver.calls] == [0.2, 0.4]
        assert evaluator.reads == 2

    asyncio.run(scenario())


@pytest.mark.parametrize("items,code", [(["wrong"], "ITEM_TYPE"), ([1, 2], "ITEM_BUDGET"), ([], None)])
def test_dynamic_foreach_item_budget_and_type(items, code) -> None:
    async def scenario() -> None:
        run = runtime(
            {
                "node_entry": {
                    "kind": "foreach",
                    "body": "work",
                    "items": {"input": "items"},
                    "max_items": 1,
                    "item_type": "number",
                },
                "work": motion(),
            },
            inputs={"items": {"type": "array"}},
            runtime_options={"inputs": {"items": items}},
        )
        outcome = await run.run()
        assert outcome.status == ("succeeded" if code is None else "failed")
        if code is not None:
            assert outcome.error_code == code

    asyncio.run(scenario())


@pytest.mark.parametrize("condition,expected", [(False, "succeeded"), (True, "failed")])
def test_before_loop_zero_iterations_and_budget(condition, expected) -> None:
    async def scenario() -> None:
        driver = Driver()
        run = runtime(
            {
                "node_entry": {
                    "kind": "branch",
                    "condition": condition,
                    "if_true": "work",
                    "if_false": "node_entry_finished",
                },
                "work": {**motion(), "on_success": "node_entry"},
                "node_entry_finished": {"kind": "success"},
            },
            driver=driver,
            limits={"max_activations": 5},
        )
        outcome = await run.run()
        assert outcome.status == expected
        assert len(driver.calls) == (2 if condition else 0)
        if condition:
            assert outcome.error_code == "ACTIVATION_BUDGET"

    asyncio.run(scenario())


def test_wait_requires_consecutive_ticks_and_propagates_read_errors() -> None:
    async def scenario() -> None:
        evaluator = Evaluator([metric(1), metric(4), metric(5)])
        run = runtime(
            {"node_entry": {"kind": "wait", "metric_id": "distance", "stable_ticks": 2, "timeout_s": 1}},
            evaluation=evaluator,
        )
        assert (await run.run()).status == "succeeded"
        assert evaluator.reads == 3
        assert evaluator.next_calls == [1, 4]
        failing = Evaluator(
            [metric(1, False)],
            next_error=EvaluationReadError(EvaluationError("EVIDENCE_STREAM_GAP", "lost publication")),
        )
        run = runtime({"node_entry": {"kind": "wait", "metric_id": "distance", "timeout_s": 1}}, evaluation=failing)
        assert (await run.run()).error_code == "EVIDENCE_STREAM_GAP"

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "results,code",
    [
        ([metric(1), metric(1)], "WAIT_EVIDENCE_INVALID"),
        ([replace(metric(), validity="invalid", error=EvaluationError("BAD_SAMPLE", "invalid"))], "BAD_SAMPLE"),
    ],
)
def test_wait_rejects_duplicate_ticks_and_invalid_samples(results, code) -> None:
    async def scenario() -> None:
        run = runtime(
            {"node_entry": {"kind": "wait", "metric_id": "distance", "stable_ticks": 2, "timeout_s": 1}},
            evaluation=Evaluator(results),
        )
        assert (await run.run()).error_code == code

    asyncio.run(scenario())


@pytest.mark.parametrize("transient_code", ["EVIDENCE_STALE", "STATE_UNAVAILABLE"])
def test_wait_retries_only_transient_invalid_read_until_fresh_metric(transient_code: str) -> None:
    async def scenario() -> None:
        transient = replace(
            metric(1), value=None, score=None, passed=None, validity="unavailable",
            error=EvaluationError(transient_code, "temporary scene read failure"),
        )
        evaluator = Evaluator([transient, metric(2)])
        run = runtime(
            {"node_entry": {"kind": "wait", "metric_id": "distance", "timeout_s": 1}},
            evaluation=evaluator,
        )
        outcome = await run.run()
        assert outcome.status == "succeeded"
        assert evaluator.reads == 2
        assert evaluator.next_calls == []
        assert outcome.outputs["evidence"]["sim_tick"] == 2

    asyncio.run(scenario())


def test_coordinated_motion_is_rejected_before_driver_submission() -> None:
    from fastsim_plugin_mission.blueprint.model import BlueprintCompileError

    driver = Driver()
    with pytest.raises(BlueprintCompileError) as captured:
        runtime({"node_entry": {"kind": "coordinated_motion", "timeout_s": 1, "motions": [
            {"id": "left", "robot": "robot_a", "motion": motion()["action"]["motions"]["move"]},
            {"id": "right", "robot": "robot_b", "motion": motion(arm="right")["action"]["motions"]["move"]},
        ]}}, driver=driver)
    assert captured.value.code == "ACTION_REQUIRED"
    assert driver.calls == []


def test_pause_breakpoint_single_step_and_resume() -> None:
    async def scenario() -> None:
        driver = Driver()
        events = asyncio.Queue()
        run = runtime(
            {
                "node_entry": {"kind": "sequence", "children": ["first", "second"]},
                "first": motion(),
                "second": motion(),
            },
            driver=driver,
            event_queue=events,
        )
        await command(run, "set_breakpoints", {"nodes": ["first"]}, "breakpoint")
        task = asyncio.create_task(run.run())
        stopped = await event(events, lambda item: item["kind"] == "breakpoint.reached")
        assert run.state == "paused"
        assert driver.calls == []
        await command(run, "step_node", {"invocation_id": stopped["invocation_id"]}, "step")
        with pytest.raises(MissionControlError) as concurrent_step:
            await command(run, "step_node", {"invocation_id": stopped["invocation_id"]}, "step-again")
        assert concurrent_step.value.code == "NODE_NOT_READY"
        second = await event(events, lambda item: item["kind"] == "node.created" and item["node_id"] == "second")
        assert run.state == "paused"
        assert [call[0] for call in driver.calls] == ["first"]
        assert second["state"] == "ready"
        await command(run, "resume_dispatch", command_id="resume")
        assert (await asyncio.wait_for(task, 1)).status == "succeeded"
        assert [call[0] for call in driver.calls] == ["first", "second"]

    asyncio.run(scenario())


def test_journal_pagination_idempotency_and_budgets() -> None:
    async def scenario() -> None:
        run = runtime({"node_entry": {"kind": "success"}}, runtime_options={"event_capacity": 3, "command_capacity": 2})
        accepted = await command(run, "pause_dispatch", command_id="pause")
        assert await run.command("pause", 0, "pause_dispatch", {}) == accepted
        with pytest.raises(MissionControlError) as conflict:
            await run.command("pause", run.revision, "resume_dispatch", {})
        assert conflict.value.code == "COMMAND_CONFLICT"
        await command(run, "resume_dispatch", command_id="resume")
        with pytest.raises(MissionControlError) as full:
            await command(run, "pause_dispatch", command_id="overflow")
        assert full.value.code == "COMMAND_BUDGET_EXHAUSTED"
        assert (await run.run()).status == "succeeded"
        with pytest.raises(MissionControlError) as evicted:
            run.events(0, 10)
        assert evicted.value.code == "CURSOR_EVICTED"
        page = run.events(run.revision - 2, 1)
        assert len(page["events"]) == 1 and page["has_more"]
        assert run.events(page["cursor"], 1)["has_more"] is False
        with pytest.raises(MissionControlError):
            run.snapshot(expected_revision=0)
        assert run.command_status("pause") == accepted

    asyncio.run(scenario())


@pytest.mark.parametrize("node_timeout,mission_timeout,code", [(0.02, 1, "NODE_TIMEOUT"), (1, 0.02, "MISSION_TIMEOUT")])
def test_time_budgets_cancel_and_drain(node_timeout, mission_timeout, code) -> None:
    async def scenario() -> None:
        driver = Driver(blocked=("node_entry",))
        run = runtime(
            {"node_entry": motion(timeout_s=min(node_timeout, mission_timeout))},
            driver=driver,
            limits={"timeout_s": mission_timeout},
        )
        outcome = await asyncio.wait_for(run.run(), 1)
        assert outcome.error_code == code
        assert driver.cleaned == ["node_entry"]

    asyncio.run(scenario())


def test_activation_budget_and_invalid_output_produce_terminal_failures() -> None:
    async def scenario() -> None:
        run = runtime(
            {
                "node_entry": {"kind": "sequence", "children": ["first", "second"]},
                "first": motion(),
                "second": motion(),
            },
            limits={"max_activations": 2},
        )
        assert (await run.run()).error_code == "ACTIVATION_BUDGET"
        assert run.state == "failed"
        driver = Driver(results={"node_entry": {"invalid": float("nan")}})
        run = runtime({"node_entry": motion()}, driver=driver)
        assert (await run.run()).error_code == "OUTPUT_INVALID"
        assert run.snapshot()["nodes"][0]["state"] == "failed"

    asyncio.run(scenario())


def test_large_values_are_fully_recoverable_from_bounded_pages() -> None:
    async def scenario() -> None:
        large = "机器人" * 12_000
        driver = Driver(results={"node_entry": {"text": large}})
        run = runtime({"node_entry": motion()}, driver=driver)
        outcome = await run.run()
        assert outcome.status == "succeeded"
        snapshot = run.snapshot()
        assert len(json.dumps(snapshot).encode()) < 65_536
        reference = snapshot["nodes"][0]["outputs"]
        assert reference["representation"] == "reference"
        raw = b""
        offset = 0
        while True:
            page = run.value(reference["value_id"], offset=offset, limit=101, content_digest=reference["sha256"])
            raw += base64.b64decode(page["data"])
            if not page["has_more"]:
                break
            offset = page["next_offset"]
        assert json.loads(raw)["result"]["text"] == large
        assert len(raw) == reference["byte_size"]
        with pytest.raises(MissionControlError) as changed:
            run.value(reference["value_id"], content_digest="wrong")
        assert changed.value.code == "VALUE_CHANGED"

    asyncio.run(scenario())


def test_final_evaluation_requirement_is_separate_from_execution_result() -> None:
    async def scenario() -> None:
        report = EvaluationReport((metric(passed=False),), 0, False, metric().evidence, "valid")
        run = runtime(
            {"node_entry": {"kind": "success"}},
            evaluation=Evaluator(report=report),
            runtime_options={"require_evaluation_pass": True},
        )
        assert (await run.run()).error_code == "EVALUATION_FAILED"
        assert run.evaluation_report is report
        run = runtime({"node_entry": {"kind": "success"}}, runtime_options={"require_evaluation_pass": True})
        assert (await run.run()).error_code == "EVALUATION_REQUIRED"

    asyncio.run(scenario())


def test_execution_export_contains_full_values_after_terminal_drain() -> None:
    async def scenario() -> None:
        large = "机器人" * 1000
        run = runtime(
            {"node_entry": motion()},
            driver=Driver(results={"node_entry": {"text": large}}),
            runtime_options={"event_capacity": 2},
        )
        with pytest.raises(MissionControlError) as unsettled:
            run.export_execution()
        assert unsettled.value.code == "EXECUTION_NOT_SETTLED"
        assert (await run.run()).status == "succeeded"
        document = run.export_execution()
        assert document["schema"] == "mission-execution/1"
        output_id = document["nodes"][0]["outputs"]["value_id"]
        result_id = document["result"]["value_id"]
        assert document["values"][output_id]["result"]["text"] == large
        assert document["values"][result_id]["result"]["text"] == large
        assert document["events"]["complete"] is False
        document["values"][output_id]["result"]["text"] = "modified"
        assert run.export_execution()["values"][output_id]["result"]["text"] == large

    asyncio.run(scenario())


def test_complete_runtime_values_are_readable_through_real_ipc(tmp_path) -> None:
    async def scenario() -> None:
        expected = "机器人" * 5000
        run = runtime({"node_entry": motion()}, driver=Driver(results={"node_entry": {"text": expected}}))
        assert (await run.run()).status == "succeeded"
        path = tmp_path / "control" / "mission.sock"
        server = MissionControlServer(run, path)
        await server.start()
        client = MissionControlClient(path, run.identity)
        try:
            snapshot = await client.request("snapshot", {}, request_id="snapshot")
            reference = snapshot["nodes"][0]["outputs"]
            content = b""
            while True:
                page = await client.request(
                    "value",
                    {
                        "value_id": reference["value_id"],
                        "offset": len(content),
                        "limit": 1001,
                        "content_digest": reference["sha256"],
                    },
                    request_id=f"page-{len(content)}",
                )
                content += base64.b64decode(page["data"])
                if not page["has_more"]:
                    break
            assert json.loads(content)["result"]["text"] == expected
            for invalid in (
                {"value_id": reference["value_id"], "limit": 0},
                {"value_id": reference["value_id"], "content_digest": "bad"},
            ):
                with pytest.raises(MissionControlError) as error:
                    await client.request("value", invalid, request_id="invalid")
                assert error.value.code == "INVALID_REQUEST"
        finally:
            await server.close()

    asyncio.run(scenario())


def test_cancel_before_start_is_terminal_and_does_not_dispatch() -> None:
    async def scenario() -> None:
        driver = Driver()
        run = runtime({"node_entry": motion()}, driver=driver)
        await command(run, "cancel_scope")
        assert run.export_execution()["state"] == "cancelled"
        assert (await run.run()).status == "cancelled"
        assert driver.calls == []
        with pytest.raises(BlueprintExecutionError) as repeated:
            await run.run()
        assert repeated.value.code == "ALREADY_RUN"

    asyncio.run(scenario())


def test_repeated_targeted_cancellation_preserves_cleanup_and_sibling() -> None:
    async def scenario() -> None:
        driver = Driver(blocked=("first", "second"), cleanup_blocked=("first",))
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["first", "second"], "join": "all_settled"},
                "first": motion(),
                "second": motion(arm="right"),
            },
            driver=driver,
        )
        task = asyncio.create_task(run.run())
        assert {await asyncio.wait_for(driver.started.get(), 1), await asyncio.wait_for(driver.started.get(), 1)} == {
            "first",
            "second",
        }
        invocation = next(node["invocation_id"] for node in run.snapshot()["nodes"] if node["node_id"] == "first")
        await command(run, "cancel_scope", {"invocation_id": invocation}, "cancel-1")
        assert await asyncio.wait_for(driver.cancelled.get(), 1) == "first"
        await command(run, "cancel_scope", {"invocation_id": invocation}, "cancel-2")
        assert driver.cleaned == [] and not task.done()
        driver.cleanup["first"].set()
        driver.release["second"].set()
        assert (await asyncio.wait_for(task, 1)).status == "succeeded"
        assert driver.cleaned == ["first"]

    asyncio.run(scenario())


@pytest.mark.parametrize("invalid", [None, {1: "numeric key"}, {"item": object()}])
def test_physical_result_contract_failures_are_terminal(invalid) -> None:
    async def scenario() -> None:
        run = runtime({"node_entry": motion()}, driver=Driver(results={"node_entry": invalid}))
        assert (await run.run()).error_code == "OUTPUT_INVALID"
        assert run.snapshot()["nodes"][0]["state"] == "failed"

    asyncio.run(scenario())


def test_public_outcomes_do_not_allow_mutating_runtime_authority() -> None:
    async def scenario() -> None:
        run = runtime({"node_entry": motion()})
        outcome = await run.run()
        with pytest.raises(TypeError):
            outcome.outputs["result"]["completed"] = "modified"
        assert run.snapshot()["result"]["value"]["result"]["completed"] == "node_entry"

    asyncio.run(scenario())


@pytest.mark.parametrize("kind", ["evaluate", "wait", "report", "read_error"])
def test_generation_fence_rejects_metrics_and_reports_without_retry(kind) -> None:
    async def scenario() -> None:
        changed = replace(metric(), evidence=replace(metric().evidence, generation=2))
        if kind == "report":
            report = EvaluationReport((changed,), 1, True, changed.evidence, "valid")
            run = runtime({"node_entry": {"kind": "success"}}, evaluation=Evaluator(report=report))
        else:
            evaluator = Evaluator(
                [EvaluationReadError(EvaluationError("GENERATION_CHANGED", "world changed"))]
                if kind == "read_error"
                else [changed]
            )
            run = runtime(
                {
                    "node_entry": {"kind": "sequence", "children": ['read'],
                                   "on_failure": 'node_entry'},
                    "read": {"kind": "wait" if kind == "wait" else "evaluate", "metric_id": "distance", "timeout_s": 1},
                },
                evaluation=evaluator,
            )
        run.bind_generation(1)
        run.bind_generation(1)
        assert (await run.run()).error_code == "GENERATION_CHANGED"
        assert run.evaluation_report is None
        assert run.snapshot()["generation"] == 1
        if kind != "report":
            assert evaluator.reads == 1
        with pytest.raises(BlueprintExecutionError) as late:
            run.bind_generation(1)
        assert late.value.code == "ALREADY_RUN"

    asyncio.run(scenario())


def test_snapshot_and_events_paginate_by_byte_and_structure_budgets_over_real_ipc(tmp_path) -> None:
    async def scenario() -> None:
        run = runtime(
            {
                "node_entry": {
                    "kind": "foreach",
                    "items": list(range(120)),
                    "item_type": "integer",
                    "max_items": 120,
                    "body": "work",
                },
                "work": motion(),
            },
            driver=Driver(results={"work": {f"field_{number}": number for number in range(80)}}),
        )
        assert (await run.run()).status == "succeeded"
        server = MissionControlServer(run, tmp_path / "paged" / "mission.sock")
        await server.start()
        client = MissionControlClient(server.socket_path, run.identity)
        try:
            nodes = []
            pages = 0
            while True:
                page = await client.request(
                    "snapshot",
                    {"offset": len(nodes), "limit": 200, "expected_revision": run.revision},
                    request_id=f"snapshot-{pages}",
                )
                nodes.extend(page["nodes"])
                pages += 1
                if not page["has_more"]:
                    break
            assert len(nodes) == page["total"] == 121 and pages > 1
            events = []
            cursor = 0
            while True:
                page = await client.request("events", {"after": cursor, "limit": 200}, request_id=f"events-{cursor}")
                events.extend(page["events"])
                cursor = page["cursor"]
                if not page["has_more"]:
                    break
            assert [item["sequence"] for item in events] == list(range(1, run.revision + 1))
        finally:
            await server.close()

    asyncio.run(scenario())


def test_query_values_do_not_consume_execution_output_budget_and_expire_explicitly(monkeypatch) -> None:
    async def scenario() -> None:
        import fastsim_plugin_mission.blueprint.runtime as runtime_module

        monkeypatch.setattr(runtime_module, "_QUERY_VALUE_BYTES", 64)
        run = runtime(
            {
                "node_entry": {"kind": "sequence", "children": ["first", "second"]},
                "first": motion(),
                "second": motion(),
            }
        )
        snapshots = []
        retained_before_query = run._output_bytes
        for index, nodes in enumerate((["node_entry"], ["first"], ["second"], ["node_entry", "first", "second"])):
            await command(run, "set_breakpoints", {"nodes": nodes}, f"breakpoints-{index}")
            snapshots.append(run.snapshot())
        assert run._output_bytes == retained_before_query
        with pytest.raises(MissionControlError) as expired:
            run.value(snapshots[0]["breakpoints"]["value_id"])
        assert expired.value.code == "VALUE_NOT_FOUND"
        assert run.value(snapshots[-1]["breakpoints"]["value_id"])["has_more"] is False
        await command(run, "set_breakpoints", {"nodes": []}, "clear")
        assert (await run.run()).status == "succeeded"

    asyncio.run(scenario())


@pytest.mark.parametrize("generation", [0, -1, True, 1.0])
def test_generation_binding_rejects_invalid_public_generation(generation) -> None:
    run = runtime({"node_entry": {"kind": "success"}})
    with pytest.raises(BlueprintExecutionError) as invalid:
        run.bind_generation(generation)
    assert invalid.value.code == "INVALID_GENERATION"


def test_activation_budget_is_execution_fatal_inside_all_settled() -> None:
    async def scenario() -> None:
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["first", "second"], "join": "all_settled"},
                "first": motion(),
                "second": motion(arm="right"),
            },
            limits={"max_activations": 2},
        )
        assert (await run.run()).error_code == "ACTIVATION_BUDGET"

    asyncio.run(scenario())


@pytest.mark.parametrize("code", ["CONTROL_SETTLEMENT_UNKNOWN", "RESOURCE_SETTLEMENT_UNKNOWN"])
def test_unknown_settlement_stops_overlapping_dispatch_and_drains_independent_work(code) -> None:
    async def scenario() -> None:
        events = asyncio.Queue()
        driver = Driver(
            results={"first": BlueprintExecutionError(code, "settlement not proven")},
            blocked=("first", "independent"),
            cleanup_blocked=("independent",),
        )
        run = runtime(
            {
                "node_entry": {"kind": "parallel", "branches": ["group", "independent"], "join": "all_settled"},
                "group": {"kind": "parallel", "branches": ["first", "overlap"], "join": "all_settled"},
                "first": motion(),
                "overlap": motion(),
                "independent": motion(arm="right"),
            },
            driver=driver,
            event_queue=events,
        )
        task = asyncio.create_task(run.run())
        await event(events, lambda item: item.get("node_id") == "overlap" and item.get("state") == "waiting_resources")
        assert {call[0] for call in driver.calls} == {"first", "independent"}
        driver.release["first"].set()
        assert await asyncio.wait_for(driver.cancelled.get(), 1) == "independent"
        assert not task.done() and "overlap" not in {call[0] for call in driver.calls}
        driver.cleanup["independent"].set()
        assert (await asyncio.wait_for(task, 1)).error_code == code
        assert run.export_execution()["resources"] == {"held": {}, "waiting": []}

    asyncio.run(scenario())


def test_execution_records_admitted_inputs_and_materialized_arguments_with_content_deduplication() -> None:
    async def scenario() -> None:
        driver = Driver()
        supplied = {"angles": [0.2, 0.4, 0.2]}
        run = runtime(
            {
                "node_entry": {
                    "kind": "foreach",
                    "body": "work",
                    "items": {"input": "angles"},
                    "item_type": "number",
                    "max_items": 3,
                },
                "work": motion(
                    bindings=[{"path": ["motions", "move", "joints", "joint_1"],
                        "type": "number", "value": {"local": "item"}}]
                ),
            },
            driver=driver,
            inputs={"angles": {"type": "array", "default": [0.1]}},
            runtime_options={"inputs": supplied},
        )
        supplied["angles"][0] = 999
        assert run.snapshot()["inputs"]["value"] == {"angles": [0.2, 0.4, 0.2]}
        assert (await run.run()).status == "succeeded"
        document = run.export_execution()
        inputs_id = document["inputs"]["value_id"]
        assert inputs_id.startswith("inputs/")
        assert document["values"][inputs_id] == {"angles": [0.2, 0.4, 0.2]}
        work = [node for node in document["nodes"] if node["node_id"] == "work"]
        assert all(node["inputs"]["value_id"] == inputs_id for node in work)
        argument_ids = [node["arguments"]["value_id"] for node in work]
        assert argument_ids[0] == argument_ids[2] != argument_ids[1]
        assert len([key for key in document["values"] if key.startswith("arguments/")]) == 2
        for node, call, angle in zip(work, driver.calls, [0.2, 0.4, 0.2], strict=True):
            arguments = document["values"][node["arguments"]["value_id"]]
            assert arguments == call[1]
            assert arguments["action"]["joints"]["joint_1"] == angle
        events = [item for item in document["events"]["records"] if item["kind"] == "node.arguments"]
        assert [item["arguments"]["value_id"] for item in events] == argument_ids

    asyncio.run(scenario())


def test_subgraph_records_bound_inputs_independently_from_parent_inputs() -> None:
    async def scenario() -> None:
        run = runtime(
            {"node_entry": {"kind": "subgraph", "graph": "move", "inputs": {"target": {"input": "angle"}}}},
            inputs={"angle": {"type": "number", "default": 0.3}},
            subgraphs={
                "move": {
                    "entry": "work",
                    "inputs": {"target": {"type": "number"}},
                    "nodes": {
                        "work": motion(
                            bindings=[{"path": ["motions", "move", "joints", "joint_1"],
                                "type": "number", "value": {"input": "target"}}]
                        )
                    },
                }
            },
        )
        assert (await run.run()).status == "succeeded"
        document = run.export_execution()
        child = next(node for node in document["nodes"] if node["node_key"] == "move/work")
        assert child["inputs"]["value_id"] != document["inputs"]["value_id"]
        assert document["values"][child["inputs"]["value_id"]] == {"target": 0.3}
        arguments = document["values"][child["arguments"]["value_id"]]
        assert arguments["action"]["joints"]["joint_1"] == 0.3

    asyncio.run(scenario())


def test_materialized_argument_budget_rejects_before_physical_dispatch(monkeypatch) -> None:
    async def scenario() -> None:
        import fastsim_plugin_mission.blueprint.runtime as runtime_module

        monkeypatch.setattr(runtime_module, "_VALUE_BYTES", 64)
        driver = Driver()
        run = runtime({"node_entry": motion()}, driver=driver)
        assert (await run.run()).error_code == "OUTPUT_BUDGET"
        assert driver.calls == []
        assert run.snapshot()["nodes"][0]["state"] == "failed"

    asyncio.run(scenario())
