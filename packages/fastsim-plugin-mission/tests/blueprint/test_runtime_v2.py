"""Executable edge, branch ownership and evaluation lifecycle contracts."""

from __future__ import annotations

import asyncio
import json

import pytest
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph as compile_blueprint
from fastsim_plugin_mission_test_support.graphs import task_graph

from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError, BlueprintRuntime

from .test_runtime import Driver, event, metric, motion


def _run(awaitable):
    async def bounded():
        async with asyncio.timeout(3):
            return await awaitable
    return asyncio.run(bounded())


def edge(source, target, port="success", slot=None):
    return {
        "id": f"{source}_{port}_{target}",
        "from": {"node": source, "port": port},
        "to": {"node": target, **({"input": slot} if slot else {})},
    }


def evaluation(mode="check", metric_id="distance", **extra):
    return {"kind": "evaluation", "metric_id": metric_id, "mode": mode, **extra}


def join(mode="and", fork="node_entry", slots=("left", "right")):
    return {"kind": "join", "mode": mode, "fork": {"node": fork, "port": "success"}, "inputs": list(slots)}


def runtime(nodes, edges, *, driver=None, evaluator=None, events=None, runtime_options=None, **fields):
    blueprint = compile_blueprint(task_graph(name="edges", entry="node_entry", nodes=nodes, edges=edges, **fields))
    return BlueprintRuntime(
        blueprint, driver or Driver(), ControlIdentity("run-1", "mission", "a" * 64, blueprint.digest, "execution-1"),
        evaluation=evaluator, on_event=None if events is None else events.put_nowait, **(runtime_options or {}),
    )


def diamond(left, right, mode="and", *, recovery=None, **options):
    nodes = {"node_entry": {"kind": "success"}, "left": left, "right": right, "join": join(mode), "after": motion()}
    edges = [edge("node_entry", "left"), edge("node_entry", "right"), edge("left", "join", slot="left"),
             edge("right", "join", slot="right"), edge("join", "after")]
    if recovery is not None:
        nodes["recovery"] = recovery
        edges += [edge("left", "recovery", "failure"), edge("recovery", "join", slot="left")]
    return runtime(nodes, edges, **options)


class Evaluator:
    def __init__(self, values):
        self.values = {key: list(items) for key, items in values.items()}
        self.reads = asyncio.Queue()
        self.subscribed = asyncio.Queue()
        self.release = asyncio.Queue()
        self.closed = asyncio.Queue()
        self.reports = 0

    async def evaluate(self, metric_id):
        self.reads.put_nowait(metric_id)
        result = self.values[metric_id].pop(0)
        if isinstance(result, BaseException):
            raise result
        return result

    async def next_evidence(self, after, timeout_s, *, on_ready=None):
        self.subscribed.put_nowait(after.sim_tick)
        if on_ready is not None:
            on_ready()
        try:
            await self.release.get()
        finally:
            self.closed.put_nowait(after.sim_tick)

    async def report(self):
        self.reports += 1
        return None


def test_action_execution_success_then_evaluation_failure_uses_its_own_edge():
    async def scenario():
        driver = Driver()
        evaluator = Evaluator({"distance": [metric(passed=False)]})
        run = runtime(
            {"node_entry": motion(), "check": evaluation(), "recovery": motion(arm="right"),
             "wrong": {"kind": "fail", "code": "WRONG"}},
            [edge("node_entry", "check"), edge("check", "recovery", "failure"), edge("check", "wrong")],
            driver=driver, evaluator=evaluator,
        )
        assert (await run.run()).status == "succeeded"
        assert [item[0] for item in driver.calls] == ["node_entry", "recovery"]
        states = {item["node_id"]: item["state"] for item in run.snapshot()["nodes"]}
        assert states == {"node_entry": "succeeded", "check": "failed", "recovery": "succeeded"}
        assert run.evaluation_report is None
        assert evaluator.reports == 1
    _run(scenario())


@pytest.mark.parametrize("mode", ["and", "or"])
@pytest.mark.parametrize("left_ok,right_ok", [(True, True), (True, False), (False, True), (False, False)])
def test_join_truth_table_and_unconnected_failures_close_slots(mode, left_ok, right_ok):
    async def scenario():
        driver = Driver(results={
            "left": {} if left_ok else BlueprintExecutionError("LEFT_FAILED", "failed"),
            "right": {} if right_ok else BlueprintExecutionError("RIGHT_FAILED", "failed"),
        })
        run = diamond(motion(), motion(arm="right"), mode, driver=driver)
        result = await asyncio.wait_for(run.run(), 1)
        success = left_ok and right_ok if mode == "and" else left_ok or right_ok
        assert result.status == ("succeeded" if success else "failed")
        assert [item[0] for item in driver.calls].count("after") == int(success)
        assert len([item for item in run.snapshot()["nodes"] if item["node_id"] == "join"]) == 1
    _run(scenario())


def test_same_port_fans_out_concurrently_and_waits_for_both():
    async def scenario():
        driver = Driver(blocked=("left", "right"))
        run = diamond(motion(), motion(arm="right"), driver=driver)
        task = asyncio.create_task(run.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        driver.release["left"].set()
        assert not task.done()
        driver.release["right"].set()
        assert (await task).status == "succeeded"
        assert [item[0] for item in driver.calls].count("after") == 1
    _run(scenario())


def test_recovery_is_an_alternative_completion_of_one_slot():
    async def scenario():
        driver = Driver(results={"left": BlueprintExecutionError("RECOVERABLE", "failed")})
        run = diamond(motion(), {"kind": "success"}, recovery=motion(), driver=driver)
        assert (await asyncio.wait_for(run.run(), 1)).status == "succeeded"
        assert [item[0] for item in run.driver.calls] == ["left", "recovery", "after"]
    _run(scenario())


def test_failure_edge_into_join_preserves_failed_result():
    async def scenario():
        run = runtime(
            {"node_entry": {"kind": "success"}, "left": {"kind": "fail", "code": "FAILED"},
             "right": {"kind": "success"}, "join": join(), "recover": motion()},
            [edge("node_entry", "left"), edge("node_entry", "right"), edge("left", "join", "failure", "left"),
             edge("right", "join", slot="right"), edge("join", "recover", "failure")],
        )
        assert (await run.run()).status == "succeeded"
        assert [item[0] for item in run.driver.calls] == ["recover"]
    _run(scenario())


def test_or_cancels_and_drains_only_its_domain_without_running_failure_recovery():
    async def scenario():
        driver = Driver(blocked=("winner", "loser", "unrelated"), cleanup_blocked=("loser",))
        nodes = {"node_entry": {"kind": "success"}, "fork": {"kind": "success"}, "winner": motion(),
                 "loser": motion(arm="right"), "unrelated": motion(robot="other"),
                 "inner": join("or", "fork", ("winner", "loser")), "after": motion(),
                 "recovery": motion(), "outer": join("and", slots=("fork", "unrelated"))}
        edges = [
            edge("node_entry", "fork"),
            edge("node_entry", "unrelated"),
            edge("fork", "winner"),
            edge("fork", "loser"),
            edge("winner", "inner", slot="winner"),
            edge("loser", "inner", slot="loser"),
            edge("loser", "recovery", "failure"),
            edge("recovery", "inner", slot="loser"),
            edge("inner", "after"),
            edge("after", "outer", slot="fork"),
            edge("unrelated", "outer", slot="unrelated"),
        ]
        run = runtime(nodes, edges, driver=driver)
        task = asyncio.create_task(run.run())
        assert {await driver.started.get() for _ in range(3)} == {"winner", "loser", "unrelated"}
        driver.release["winner"].set()
        assert await driver.cancelled.get() == "loser"
        assert "after" not in [item[0] for item in driver.calls]
        driver.cleanup["loser"].set()
        assert await driver.started.get() == "after"
        assert "unrelated" not in driver.cleaned
        driver.release["unrelated"].set()
        assert (await task).status == "succeeded"
        assert "recovery" not in [item[0] for item in driver.calls]
        assert [item[0] for item in driver.calls].count("after") == 1
    _run(scenario())


@pytest.mark.parametrize("fatal", ["GENERATION_CHANGED", "CONTROL_SETTLEMENT_UNKNOWN", "RESOURCE_SETTLEMENT_UNKNOWN"])
def test_fatal_failure_never_takes_recovery_or_or_success(fatal):
    async def scenario():
        driver = Driver(results={"left": BlueprintExecutionError(fatal, "fatal")})
        run = diamond(motion(), {"kind": "success"}, "or", recovery=motion(), driver=driver)
        result = await run.run()
        assert result.status == "failed"
        assert result.error_code == fatal
        assert "recovery" not in [item[0] for item in driver.calls]
        assert "after" not in [item[0] for item in driver.calls]
    _run(scenario())


def test_or_cleanup_error_prevents_successor():
    class CleanupDriver(Driver):
        async def execute(self, node, config, invocation_id):
            try:
                return await super().execute(node, config, invocation_id)
            except asyncio.CancelledError:
                raise BlueprintExecutionError("CLEANUP_FAILED", "could not finish cleanup") from None
    async def scenario():
        driver = CleanupDriver(blocked=("left", "right"))
        run = diamond(motion(), motion(arm="right"), "or", driver=driver)
        task = asyncio.create_task(run.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        driver.release["left"].set()
        result = await task
        assert result.status == "failed"
        assert result.error_code == "CLEANUP_FAILED"
        assert "after" not in [item[0] for item in driver.calls]
    _run(scenario())


def test_evaluation_wait_does_not_take_motion_budget_and_ordinary_and_keeps_waiting():
    async def scenario():
        evaluator = Evaluator({"distance": [metric(passed=False), metric(tick=2)]})
        driver = Driver(blocked=("left",))
        run = diamond(motion(), evaluation("await", timeout_s=2), driver=driver, evaluator=evaluator,
                      limits={"max_parallel": 1})
        task = asyncio.create_task(run.run())
        assert await driver.started.get() == "left"
        assert await evaluator.subscribed.get() == 1
        driver.release["left"].set()
        assert not task.done()
        evaluator.release.put_nowait(None)
        assert (await task).status == "succeeded"
    _run(scenario())


def lifecycle_run(mode="await", *, evaluator, driver, events=None, **extra):
    return diamond(
        motion(ready_after=["right"]),
        evaluation(mode, stop_when={"node": "left", "event": "settled", "boundary": "logical_completion"}, **extra),
        driver=driver, evaluator=evaluator, events=events, limits={"max_parallel": 1},
    )


def test_ready_callback_precedes_motion_and_completion_closes_pending_evaluation():
    async def scenario():
        evaluator = Evaluator({"distance": [metric(passed=False)]})
        driver = Driver(blocked=("left",))
        events = asyncio.Queue()
        run = lifecycle_run(evaluator=evaluator, driver=driver, events=events)
        task = asyncio.create_task(run.run())
        assert await evaluator.subscribed.get() == 1
        ready = await event(events, lambda value: value["kind"] == "evaluation.ready")
        assert ready["node_id"] == "right"
        assert await driver.started.get() == "left"
        driver.release["left"].set()
        result = await asyncio.wait_for(task, 1)
        assert result.status == "failed"
        assert result.error_code == "NODE_DEADLINE"
        assert await evaluator.closed.get() == 1
        assert "after" not in [item[0] for item in driver.calls]
    _run(scenario())


def test_maintain_finishes_at_explicit_logical_boundary_after_ready():
    async def scenario():
        evaluator = Evaluator({"distance": [metric()]})
        driver = Driver(blocked=("left",))
        run = lifecycle_run("maintain", evaluator=evaluator, driver=driver)
        task = asyncio.create_task(run.run())
        assert await evaluator.subscribed.get() == 1
        assert await driver.started.get() == "left"
        driver.release["left"].set()
        assert (await task).status == "succeeded"
        assert await evaluator.closed.get() == 1
    _run(scenario())


def test_maintain_violation_cancels_motion_and_blocks_following_stage():
    async def scenario():
        evaluator = Evaluator({"distance": [metric(), metric(tick=2, passed=False)]})
        driver = Driver(blocked=("left",))
        run = lifecycle_run("maintain", evaluator=evaluator, driver=driver)
        task = asyncio.create_task(run.run())
        assert await evaluator.subscribed.get() == 1
        assert await driver.started.get() == "left"
        evaluator.release.put_nowait(None)
        assert await driver.cancelled.get() == "left"
        result = await task
        assert result.status == "failed"
        assert result.error_code == "EVALUATION_FAILED"
    _run(scenario())


def test_pure_evaluation_await_then_parallel_checks():
    async def scenario():
        evaluator = Evaluator({"distance": [metric(passed=False), metric(tick=2)],
                               "b": [metric()], "c": [metric()]})
        run = runtime(
            {"node_entry": evaluation("await", timeout_s=2), "left": evaluation(metric_id="b"),
             "right": evaluation(metric_id="c"), "join": join()},
            [edge("node_entry", "left"), edge("node_entry", "right"), edge("left", "join", slot="left"),
             edge("right", "join", slot="right")], evaluator=evaluator,
        )
        task = asyncio.create_task(run.run())
        assert await evaluator.subscribed.get() == 1
        assert evaluator.values["b"] and evaluator.values["c"]
        evaluator.release.put_nowait(None)
        assert (await task).status == "succeeded"
        assert not run.driver.calls
    _run(scenario())


@pytest.mark.parametrize("ticks,expected", [([1, 1], "WAIT_EVIDENCE_INVALID"), ([1, 3], "EVALUATION_COVERAGE_GAP")])
def test_maintain_rejects_duplicate_or_missing_ticks(ticks, expected):
    async def scenario():
        evaluator = Evaluator({"distance": [metric(tick=value) for value in ticks]})
        driver = Driver(blocked=("left",))
        run = lifecycle_run("maintain", evaluator=evaluator, driver=driver)
        task = asyncio.create_task(run.run())
        await evaluator.subscribed.get()
        await driver.started.get()
        evaluator.release.put_nowait(None)
        result = await task
        assert result.status == "failed" and result.error_code == expected
    _run(scenario())


def test_retry_runs_fresh_fork_instances_and_never_reuses_prior_results():
    async def scenario():
        driver = Driver(results={"left": [BlueprintExecutionError("TRANSIENT", "again"), {}]})
        nodes = {"node_entry": {"kind": "sequence", "children": ['fork'],
                                "on_failure": 'node_entry'},
                 "fork": {"kind": "success"}, "left": motion(), "right": motion(arm="right"),
                 "join": join(fork="fork")}
        run = runtime(nodes, [edge("fork", "left"), edge("fork", "right"), edge("left", "join", slot="left"),
                              edge("right", "join", slot="right")], driver=driver)
        assert (await run.run()).status == "succeeded"
        created = [item for item in run.events(0, 200)["events"] if item["kind"] == "fork.created"]
        assert len(created) == 2
        assert created[0]["domain_id"] != created[1]["domain_id"]
        assert [item[0] for item in driver.calls].count("left") == 2
    _run(scenario())


def test_multiple_monitors_release_evaluation_budget_while_waiting():
    async def scenario():
        evaluator = Evaluator({"b": [metric()], "c": [metric()]})
        driver = Driver(blocked=("move",))
        stop = {"node": "move", "event": "settled", "boundary": "logical_completion"}
        nodes = {"node_entry": {"kind": "success"}, "move": motion(ready_after=["b", "c"]),
                 "b": evaluation("maintain", metric_id="b", stop_when=stop),
                 "c": evaluation("maintain", metric_id="c", stop_when=stop),
                 "join": join(slots=("move", "b", "c"))}
        edges = [item for name in ("move", "b", "c")
                 for item in (edge("node_entry", name), edge(name, "join", slot=name))]
        run = runtime(nodes, edges, driver=driver, evaluator=evaluator, limits={"max_parallel": 1})
        task = asyncio.create_task(run.run())
        assert [await evaluator.subscribed.get(), await evaluator.subscribed.get()] == [1, 1]
        assert await driver.started.get() == "move"
        driver.release["move"].set()
        assert (await task).status == "succeeded"
    _run(scenario())


def test_missing_subscription_acknowledgement_does_not_dispatch_motion():
    class MissingReady(Evaluator):
        async def next_evidence(self, after, timeout_s, *, on_ready=None):
            return None
    async def scenario():
        evaluator = MissingReady({"distance": [metric(passed=False)]})
        driver = Driver()
        run = lifecycle_run(evaluator=evaluator, driver=driver)
        result = await run.run()
        assert result.status == "failed"
        assert result.error_code in {"EVIDENCE_READY_MISSING", "READY_DEPENDENCY_FAILED"}
        assert not driver.calls
    _run(scenario())


def test_maintain_requires_its_requested_stability_window_at_boundary():
    async def scenario():
        evaluator = Evaluator({"distance": [metric()]})
        driver = Driver(blocked=("left",))
        run = lifecycle_run("maintain", evaluator=evaluator, driver=driver, stable_ticks=2)
        task = asyncio.create_task(run.run())
        await evaluator.subscribed.get()
        await driver.started.get()
        driver.release["left"].set()
        result = await task
        assert result.status == "failed" and result.error_code == "EVALUATION_STABILITY"
    _run(scenario())


def test_await_stability_restarts_after_a_skipped_tick():
    async def scenario():
        evaluator = Evaluator({"distance": [metric(), metric(tick=3), metric(tick=4)]})
        run = runtime({"node_entry": evaluation("await", timeout_s=2, stable_ticks=2)}, [], evaluator=evaluator)
        task = asyncio.create_task(run.run())
        assert await evaluator.subscribed.get() == 1
        evaluator.release.put_nowait(None)
        assert await evaluator.subscribed.get() == 3
        assert not task.done()
        evaluator.release.put_nowait(None)
        assert (await task).status == "succeeded"
    _run(scenario())


@pytest.mark.parametrize("mode,passed,expected", [("await", True, "failed"), ("maintain", False, "succeeded")])
def test_metric_read_completed_after_logical_boundary_cannot_change_decision(mode, passed, expected):
    class DelayedMetric(Evaluator):
        def __init__(self):
            super().__init__({"distance": [metric(passed=mode == "maintain")]})
            self.reading = asyncio.Event()
            self.finish = asyncio.Event()
            self.count = 0
        async def evaluate(self, metric_id):
            self.count += 1
            if self.count == 1:
                return await super().evaluate(metric_id)
            self.reading.set()
            try:
                await self.finish.wait()
            except asyncio.CancelledError:
                # A public read may have already completed during cancellation;
                # its late sample still cannot cross the logical acceptance fence.
                return metric(tick=2, passed=passed)
            return metric(tick=2, passed=passed)
    async def scenario():
        evaluator = DelayedMetric()
        driver = Driver(blocked=("left",))
        run = lifecycle_run(mode, evaluator=evaluator, driver=driver)
        task = asyncio.create_task(run.run())
        await evaluator.subscribed.get()
        await driver.started.get()
        evaluator.release.put_nowait(None)
        await evaluator.reading.wait()
        driver.release["left"].set()
        result = await task
        assert result.status == expected
        assert evaluator.count == 2
    _run(scenario())


def test_successful_dead_end_before_join_is_closed_failure():
    async def scenario():
        run = runtime(
            {"node_entry": {"kind": "success"}, "left": motion(), "right": motion(arm="right"),
             "dead": {"kind": "success"}, "recover": motion(), "join": join()},
            [edge("node_entry", "left"), edge("node_entry", "right"), edge("left", "dead"),
             edge("left", "recover", "failure"), edge("recover", "join", slot="left"),
             edge("right", "join", slot="right")],
        )
        result = await run.run()
        assert result.status == "failed" and result.error_code == "BRANCH_CLOSED"
    _run(scenario())


def test_fanout_without_explicit_join_is_drained_at_flow_end():
    async def scenario():
        driver = Driver(blocked=("left", "right"))
        run = runtime(
            {"node_entry": {"kind": "success"}, "left": motion(), "right": motion(arm="right")},
            [edge("node_entry", "left"), edge("node_entry", "right")], driver=driver,
        )
        task = asyncio.create_task(run.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        driver.release["left"].set()
        driver.release["right"].set()
        assert (await task).status == "succeeded"
    _run(scenario())


def test_foreach_creates_distinct_fork_and_node_instances():
    async def scenario():
        nodes = {
            "node_entry": {"kind": "foreach", "items": [1, 2], "item_type": "integer", "max_items": 2, "body": "fork"},
            "fork": {"kind": "success"},
            "left": motion(),
            "right": motion(arm="right"),
            "join": join(fork="fork"),
        }
        run = runtime(nodes, [edge("fork", "left"), edge("fork", "right"), edge("left", "join", slot="left"),
                              edge("right", "join", slot="right")])
        assert (await run.run()).status == "succeeded"
        created = [item for item in run.events(0, 200)["events"] if item["kind"] == "fork.created"]
        assert len(created) == 2 and len({item["domain_id"] for item in created}) == 2
        assert [item[0] for item in run.driver.calls].count("left") == 2
    _run(scenario())


@pytest.mark.parametrize("mode", ["and", "or"])
@pytest.mark.parametrize("both_direct", [False, True])
def test_fork_can_arrive_directly_at_join_slots(mode, both_direct):
    async def scenario():
        nodes = {"node_entry": {"kind": "success"}, "join": join(mode), "after": motion()}
        edges = [edge("node_entry", "join", slot="left"), edge("join", "after")]
        if both_direct:
            other = edge("node_entry", "join", slot="right")
            other["id"] += "_right"
            edges.append(other)
        else:
            nodes["right"] = motion(arm="right")
            edges += [edge("node_entry", "right"), edge("right", "join", slot="right")]
        run = runtime(nodes, edges)
        assert (await run.run()).status == "succeeded"
        assert [item[0] for item in run.driver.calls].count("after") == 1
        assert len([item for item in run.snapshot()["nodes"] if item["node_id"] == "join"]) == 1
    _run(scenario())


def test_failure_port_can_fan_out_into_independent_recoveries():
    async def scenario():
        driver = Driver(results={"node_entry": BlueprintExecutionError("FAILED", "retry elsewhere")})
        run = runtime(
            {"node_entry": motion(), "left": motion(), "right": motion(arm="right")},
            [edge("node_entry", "left", "failure"), edge("node_entry", "right", "failure")], driver=driver,
        )
        assert (await run.run()).status == "succeeded"
        assert [item[0] for item in driver.calls] == ["node_entry", "left", "right"]
    _run(scenario())


def test_subgraph_calls_create_independent_domains_and_preserve_node_keys():
    async def scenario():
        child = {"entry": "fork",
                 "nodes": {"fork": {"kind": "success"}, "left": motion(), "right": motion(arm="right"),
                           "join": join(fork="fork")},
                 "edges": [edge("fork", "left"), edge("fork", "right"), edge("left", "join", slot="left"),
                           edge("right", "join", slot="right")]}
        run = runtime(
            {"node_entry": {"kind": "subgraph", "graph": "child"}, "again": {"kind": "subgraph", "graph": "child"}},
            [edge("node_entry", "again")], subgraphs={"child": child},
        )
        assert (await run.run()).status == "succeeded"
        calls = [item for item in run.snapshot()["nodes"] if item["node_id"] == "left"]
        assert len(calls) == 2
        assert {item["node_key"] for item in calls} == {"child/left"}
        assert len({item["domain_id"] for item in calls}) == 2
        assert len({item["parent_invocation_id"] for item in calls}) == 2
    _run(scenario())


def test_loop_iterations_keep_fork_results_separate():
    async def scenario():
        evaluator = Evaluator({"distance": [metric(), metric(tick=2, passed=False)]})
        nodes = {
            "node_entry": {"kind": "sequence", "children": ["fork"], "on_success": "node_entry_condition"},
            "fork": {"kind": "success"},
            "left": motion(),
            "right": motion(arm="right"),
            "join": join(fork="fork"),
            "read": {"kind": "evaluate", "metric_id": "distance"},
            "node_entry_condition": {
                "kind": "branch",
                "condition": {"from": {"node": "read", "output": "passed"}},
                "if_true": "node_entry",
                "if_false": "node_entry_finished",
            },
            "node_entry_finished": {"kind": "success"},
        }
        run = runtime(nodes, [edge("fork", "left"), edge("fork", "right"), edge("left", "join", slot="left"),
                              edge("right", "join", slot="right"), edge("join", "read")], evaluator=evaluator)
        assert (await run.run()).status == "succeeded"
        created = [item for item in run.events(0, 200)["events"] if item["kind"] == "fork.created"]
        assert len(created) == 2 and len({item["domain_id"] for item in created}) == 2
    _run(scenario())


def test_retry_recreates_readiness_and_deadline_instances():
    async def scenario():
        evaluator = Evaluator({"distance": [metric(passed=False), metric(tick=2)]})
        driver = Driver(results={"left": [BlueprintExecutionError("TRANSIENT", "retry"), {}]})
        stop = {"node": "left", "event": "settled", "boundary": "logical_completion"}
        nodes = {"node_entry": {"kind": "sequence", "children": ['fork'],
                                "on_failure": 'node_entry'},
                 "fork": {"kind": "success"}, "left": motion(ready_after=["right"]),
                 "right": evaluation("await", stop_when=stop), "join": join(fork="fork")}
        run = runtime(nodes, [edge("fork", "left"), edge("fork", "right"), edge("left", "join", slot="left"),
                              edge("right", "join", slot="right")], evaluator=evaluator, driver=driver)
        assert (await run.run()).status == "succeeded"
        assert [item[0] for item in driver.calls] == ["left", "left"]
        right = [item for item in run.snapshot()["nodes"] if item["node_id"] == "right"]
        assert len(right) == 2 and len({item["domain_id"] for item in right}) == 2
        assert right[-1]["state"] == "succeeded"
    _run(scenario())


def test_generic_node_deadline_cancels_and_drains_physical_execution():
    async def scenario():
        driver = Driver(blocked=("left", "right"), cleanup_blocked=("right",))
        run = diamond(
            motion(), motion(arm="right", stop_when={"node": "left", "event": "settled",
                                                      "boundary": "logical_completion"}), driver=driver,
        )
        task = asyncio.create_task(run.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        driver.release["left"].set()
        assert await driver.cancelled.get() == "right"
        assert not task.done()
        driver.cleanup["right"].set()
        result = await task
        assert result.status == "failed" and result.error_code == "NODE_DEADLINE"
        assert "after" not in [item[0] for item in driver.calls]
    _run(scenario())


def test_ready_monitor_failure_before_dispatch_cannot_start_motion():
    class ImmediateEvidence(Evaluator):
        async def next_evidence(self, after, timeout_s, *, on_ready=None):
            if on_ready is not None:
                on_ready()
    async def scenario():
        evaluator = ImmediateEvidence({"distance": [metric(), metric(tick=2, passed=False)]})
        driver = Driver()
        run = lifecycle_run("maintain", evaluator=evaluator, driver=driver)
        result = await run.run()
        assert result.status == "failed"
        assert not driver.calls
    _run(scenario())


def test_selected_node_cancellation_is_not_success_when_driver_finishes_during_cleanup():
    class SettledDriver(Driver):
        async def execute(self, node, config, invocation_id):
            try:
                return await super().execute(node, config, invocation_id)
            except asyncio.CancelledError:
                return {"settled": True}
    async def scenario():
        driver = SettledDriver(blocked=("node_entry",))
        run = runtime({"node_entry": motion(), "after": motion(), "recovery": motion()},
                      [edge("node_entry", "after"), edge("node_entry", "recovery", "failure")], driver=driver)
        task = asyncio.create_task(run.run())
        assert await driver.started.get() == "node_entry"
        record = run.snapshot()["nodes"][0]
        await run.command("cancel", run.revision, "cancel_scope", {"invocation_id": record["invocation_id"]})
        result = await task
        assert result.status == "cancelled"
        assert [item[0] for item in driver.calls] == ["node_entry"]
    _run(scenario())


def test_large_fanout_metadata_stays_within_event_pages_and_values_are_retained():
    async def scenario():
        names = [f"n{index:04d}_" + "x" * 110 for index in range(600)]
        nodes = {"node_entry": {"kind": "success"}, **{name: {"kind": "success"} for name in names}}
        edges = [{"id": f"e{index:04d}_" + "y" * 120,
                  "from": {"node": "node_entry", "port": "success"}, "to": {"node": name}}
                 for index, name in enumerate(names)]
        run = runtime(nodes, edges, runtime_options={"event_capacity": 20_000})
        assert (await run.run()).status == "succeeded"
        after = 0
        found = {}
        while after < run.revision:
            page = run.events(after, 200)
            # The journal's byte budget covers record bytes; the array adds
            # at most 201 commas/brackets for a 200-event page.
            assert len(json.dumps(page["events"], separators=(",", ":")).encode()) <= 65_536 + 201
            for item in page["events"]:
                if item["kind"] == "fork.created":
                    found["input_slots"] = item["input_slots"]
                if item["kind"] == "edges.selected" and item["node_id"] == "node_entry":
                    found["edges"] = item["edges"]
            after = page["events"][-1]["sequence"]
        assert set(found) == {"input_slots", "edges"}
        exported = run.export_execution()["values"]
        for reference in found.values():
            assert reference["representation"] == "reference"
            assert len(exported[reference["value_id"]]) == 600
    _run(scenario())
