"""Generic lifecycle selection and reusable completion facts; no task-specific policy."""

from __future__ import annotations

import asyncio
from pathlib import Path

import pytest
import yaml

from fastsim_plugin_mission.blueprint.compiler import blueprint_to_dict, compile_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError, BlueprintRuntime

from .test_runtime import metric


def action(**fields):
    return {"kind": "action", "action": {"type": "move_to_joint_state", "robot": "robot",
                                        "joints": {"joint": 0.0}}, **fields}


def graph(**nodes):
    return {"schema": "mission-blueprint/3", "name": "choices", "entry": "start", **nodes}


def join(fork, slots, mode="and", **fields):
    return {"kind": "join", "mode": mode, "fork": {"node": fork, "port": "success"},
            "inputs": slots, **fields}


def arrival(node, slot):
    return {"success": [{"node": node, "input": slot}]}


class Driver:
    def __init__(self, blocked=(), failures=(), cleanup_blocked=(), shared=False):
        self.calls = []
        self.started = asyncio.Queue()
        self.cancelled = asyncio.Queue()
        self.release = {node: asyncio.Event() for node in blocked}
        self.cleanup = {node: asyncio.Event() for node in cleanup_blocked}
        self.failures = failures
        self.shared = shared

    def resources(self, node, config):
        return ("shared" if self.shared else node.id,)

    async def execute(self, node, config, invocation_id):
        self.calls.append(node.id)
        self.started.put_nowait(node.id)
        try:
            if node.id in self.release:
                await self.release[node.id].wait()
        except asyncio.CancelledError:
            self.cancelled.put_nowait(node.id)
            if node.id in self.cleanup:
                await self.cleanup[node.id].wait()
            raise
        if node.id in self.failures:
            raise BlueprintExecutionError("SELECTED_FAILED", "selected operation failed")
        return {}


def runtime(document, driver=None, evaluator=None, events=None):
    compiled = compile_blueprint(document)
    return BlueprintRuntime(
        compiled, driver or Driver(), ControlIdentity("run-1", "mission", "a" * 64, compiled.digest, "execution"),
        evaluation=evaluator, on_event=None if events is None else events.put_nowait,
    )


def run(coro):
    async def bounded():
        async with asyncio.timeout(3):
            return await coro
    return asyncio.run(bounded())


def choice_graph(**fields):
    return graph(
        start={"kind": "success", "next": {"success": ["left", "right"]}},
        left=action(feedback=True, next={"success": ["left_tail"]}),
        left_tail=action(next=arrival("selected", "left")),
        right=action(feedback=True, next={"success": ["right_tail"]}),
        right_tail=action(next=arrival("selected", "right")),
        selected=join("start", ["left", "right"], "choice", next={"success": ["done"]}, **fields),
        done=action(),
    )


def test_ordinary_action_finishes_before_forwarding_without_selecting():
    async def scenario():
        driver = Driver(blocked={"start"})
        events = asyncio.Queue()
        execution = runtime(graph(start=action(next={"success": ["done"]}), done=action()), driver, events=events)
        task = asyncio.create_task(execution.run())
        assert await driver.started.get() == "start"
        assert driver.calls == ["start"]
        driver.release["start"].set()
        assert (await task).status == "succeeded"
        assert driver.calls == ["start", "done"]
        while not events.empty():
            assert events.get_nowait()["kind"] != "choice.selected"
    run(scenario())


def test_feedback_waits_for_completion_instead_of_selecting_at_start():
    async def scenario():
        driver = Driver(blocked={"left", "right"})
        events = asyncio.Queue()
        execution = runtime(choice_graph(), driver, events=events)
        task = asyncio.create_task(execution.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        while not events.empty():
            assert events.get_nowait()["kind"] != "choice.selected"
        driver.release["right"].set()
        assert (await task).status == "succeeded"
        assert driver.calls == ["left", "right", "right_tail", "done"]
    run(scenario())


def test_success_choice_locks_before_tail_and_drains_loser_first():
    async def scenario():
        driver = Driver(blocked={"left", "right", "left_tail"}, cleanup_blocked={"right"})
        events = asyncio.Queue()
        execution = runtime(choice_graph(), driver, events=events)
        task = asyncio.create_task(execution.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        driver.release["left"].set()
        assert await driver.cancelled.get() == "right"
        assert driver.started.empty()
        driver.cleanup["right"].set()
        assert await driver.started.get() == "left_tail"
        assert not task.done()
        driver.release["left_tail"].set()
        assert (await task).status == "succeeded"
        assert driver.calls == ["left", "right", "left_tail", "done"]
        recorded = []
        while not events.empty():
            recorded.append(events.get_nowait())
        assert sum(item["kind"] == "choice.selected" for item in recorded) == 1
    run(scenario())


def test_all_candidates_fail_without_selection():
    async def scenario():
        driver = Driver(failures={"left", "right"})
        execution = runtime(choice_graph(), driver)
        assert (await execution.run()).status == "failed"
        assert set(driver.calls) == {"left", "right"}
    run(scenario())


def test_completion_dependency_failure_prevents_dispatch():
    async def scenario():
        document = graph(
            start={"kind": "success", "next": {"success": ["source", "dependent"]}},
            source=action(next=arrival("joined", "source")),
            dependent=action(after=["source"], next=arrival("joined", "dependent")),
            joined=join("start", ["source", "dependent"], "all_settled"),
        )
        driver = Driver(failures={"source"})
        execution = runtime(document, driver)
        assert (await execution.run()).status == "succeeded"
        assert driver.calls == ["source"]
        dependent = next(node for node in execution.snapshot()["nodes"] if node["node_id"] == "dependent")
        assert dependent["state"] == "failed"
    run(scenario())


@pytest.mark.parametrize("mutation,code", [
    (lambda doc: doc["left"].update(after=["missing"]), "NODE_NOT_FOUND"),
    (lambda doc: doc["left"].update(after=["left"]), "AFTER_SCOPE_INVALID"),
    (lambda doc: doc["left"].update(after=["right"]), "AFTER_SCOPE_INVALID"),
    (lambda doc: doc["left"].update(after=["start", "start"]), "NODE_REFERENCE_DUPLICATE"),
    (lambda doc: doc["selected"].update(select_on="started"), "UNKNOWN_FIELD"),
    (lambda doc: doc["selected"].update(select_on="success"), "UNKNOWN_FIELD"),
    (lambda doc: doc["left"].pop("feedback"), "FEEDBACK_REQUIRED"),
    (lambda doc: doc["left"].update(feedback=False), "FEEDBACK_REQUIRED"),
    (lambda doc: doc["left"].update(feedback="true"), "FEEDBACK_INVALID"),
    (lambda doc: doc["done"].update(feedback=True), "FEEDBACK_SCOPE_INVALID"),
])
def test_invalid_dependencies_and_selection_rejected(mutation, code):
    document = choice_graph()
    mutation(document)
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(document)
    assert caught.value.code == code


def test_combined_completion_cycle_rejected():
    document = graph(
        start={"kind": "success", "next": {"success": ["left", "right"]}},
        left=action(after=["right"]), right=action(after=["left"]),
    )
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(document)
    assert caught.value.code == "LIFECYCLE_CYCLE"


def test_choice_success_entry_cannot_recover_around_selection():
    document = choice_graph()
    document["left"]["next"]["failure"] = ["left_tail"]
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(document)
    assert caught.value.code == "CHOICE_SELECTION_BYPASS"


class Evaluator:
    """Node-owned release events simulate any business detector without Blueprint knowledge."""

    def __init__(self):
        self.reads = asyncio.Queue()
        self.release = {}
        self.counts = {}
        self.reports = []

    def gate(self, key):
        return self.release.setdefault(key, asyncio.Event())

    async def evaluate(self, metric_id):
        self.reads.put_nowait(metric_id)
        await self.gate(metric_id).wait()
        self.counts[metric_id] = self.counts.get(metric_id, 0) + 1
        return metric(self.counts[metric_id], passed=True)

    async def next_evidence(self, after, timeout_s, *, on_ready=None):
        raise AssertionError("single successful samples do not wait for newer evidence")

    async def report(self):
        self.reports.append(dict(self.counts))
        return None


@pytest.mark.parametrize("paths", [("direct", "direct"), ("temporary", "temporary"),
                                   ("direct", "temporary"), ("temporary", "direct")])
@pytest.mark.parametrize("door_first", [False, True])
def test_two_items_flow_independent_choices_and_shared_completion(paths, door_first):
    async def scenario():
        path = Path(__file__).parents[2] / "examples/blueprint/candidate-flow.yaml"
        document = yaml.safe_load(path.read_text())["scenario"]["behavior"]["task"]
        compiled = compile_blueprint(document)
        assert compile_blueprint(blueprint_to_dict(compiled)).digest == compiled.digest
        evaluator = Evaluator()
        events = asyncio.Queue()
        execution = runtime(document, evaluator=evaluator, events=events)
        task = asyncio.create_task(execution.run())
        assert {await evaluator.reads.get(), await evaluator.reads.get()} == {"fridge_open", "microwave_open"}
        if door_first:
            evaluator.gate("microwave_open").set()
        evaluator.gate("fridge_open").set()
        assert {await evaluator.reads.get(), await evaluator.reads.get()} == {"pick_a", "pick_b"}
        for item in ("a", "b"):
            evaluator.gate(f"pick_{item}").set()
        if not door_first:
            pending = {f"{route}_{item}" for route in ("direct", "temporary") for item in ("a", "b")}
            while pending:
                event = await events.get()
                if event["kind"] == "node.created":
                    pending.discard(event["node_id"])
            assert not any(key.startswith("direct_") for key in evaluator.counts)
        # Release the chosen entry predicates. The direct candidate still needs the shared door fact.
        for item, choice in zip(("a", "b"), paths, strict=True):
            evaluator.gate(f"{choice}_{item}").set()
            evaluator.gate(f"temporary_place_{item}").set()
            evaluator.gate(f"repick_{item}").set()
            evaluator.gate(f"place_{item}").set()
        if not door_first:
            pending = {f"repick_{item}" for item, choice in zip(("a", "b"), paths, strict=True)
                       if choice == "temporary"}
            while pending:
                event = await events.get()
                if event["kind"] == "node.created":
                    pending.discard(event["node_id"])
            assert not any(key.startswith(("repick_", "place_")) for key in evaluator.counts)
        evaluator.gate("microwave_open").set()
        assert (await task).status == "succeeded"
        for item, choice in zip(("a", "b"), paths, strict=True):
            assert evaluator.counts[f"place_{item}"] == 1
            assert evaluator.counts.get(f"repick_{item}", 0) == int(choice == "temporary")
            assert evaluator.counts.get(f"temporary_place_{item}", 0) == int(choice == "temporary")
            other = "temporary" if choice == "direct" else "direct"
            assert evaluator.counts.get(f"{other}_{item}", 0) == 0
        assert len(evaluator.reports) == 1
        assert evaluator.reports[0]["place_a"] == evaluator.reports[0]["place_b"] == 1
        assert evaluator.counts["microwave_open"] == 1
        assert not execution._tasks
    run(scenario())


def test_generic_control_node_can_route_completion_dependency_failure():
    async def scenario():
        document = graph(
            start={"kind": "success", "next": {"success": ["source", "dependent"]}},
            source={"kind": "fail", "code": "SOURCE_FAILED"},
            dependent={"kind": "success", "after": ["source"], "next": {"failure": ["recovery"]}},
            recovery=action(),
        )
        # Keep failed peer alive as an explicit all-settled input, so the failure route is observed.
        document["source"]["next"] = {"failure": [{"node": "joined", "input": "source"}]}
        document["dependent"]["next"]["success"] = [{"node": "joined", "input": "dependent"}]
        document["recovery"]["next"] = arrival("joined", "dependent")
        document["joined"] = join("start", ["source", "dependent"], "all_settled")
        driver = Driver()
        execution = runtime(document, driver)
        assert (await execution.run()).status == "succeeded"
        assert driver.calls == ["recovery"]
    run(scenario())


def test_simultaneous_release_selects_only_one_continuation():
    async def scenario():
        document = choice_graph()
        document["left"] = {"kind": "evaluation", "feedback": True, "mode": "check", "metric_id": "left",
                            "next": {"success": ["left_tail"]}}
        document["right"] = {"kind": "evaluation", "feedback": True, "mode": "check", "metric_id": "right",
                             "next": {"success": ["right_tail"]}}
        evaluator = Evaluator()
        driver = Driver()
        execution = runtime(document, driver, evaluator)
        task = asyncio.create_task(execution.run())
        assert {await evaluator.reads.get(), await evaluator.reads.get()} == {"left", "right"}
        evaluator.gate("left").set()
        evaluator.gate("right").set()
        assert (await task).status == "succeeded"
        assert driver.calls in (["left_tail", "done"], ["right_tail", "done"])
    run(scenario())


def test_choice_cancellation_during_loser_cleanup_drains_every_owned_task():
    async def scenario():
        driver = Driver(blocked={"left", "right"}, cleanup_blocked={"right"})
        execution = runtime(choice_graph(), driver)
        task = asyncio.create_task(execution.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        driver.release["left"].set()
        assert await driver.cancelled.get() == "right"
        task.cancel()
        driver.cleanup["right"].set()
        assert (await task).status == "cancelled"
        assert driver.calls == ["left", "right"]
        assert not execution._tasks
    run(scenario())


def test_repeated_subgraph_calls_do_not_reuse_completion_facts_or_selection():
    async def scenario():
        child = choice_graph()
        child.pop("schema")
        child.pop("name")
        child["right"]["after"] = ["start"]
        document = graph(
            start={"kind": "sequence", "children": ["first", "second"]},
            first={"kind": "subgraph", "graph": "child"}, second={"kind": "subgraph", "graph": "child"},
        )
        document["subgraphs"] = {"child": child}
        driver = Driver()
        execution = runtime(document, driver)
        assert (await execution.run()).status == "succeeded"
        assert driver.calls.count("done") == 2
        assert sum(name.endswith("_tail") for name in driver.calls) == 2
    run(scenario())


def test_completion_fact_waiters_do_not_consume_physical_dispatch_budget():
    async def scenario():
        document = graph(
            start={"kind": "success", "next": {"success": ["dependent", "source"]}},
            dependent=action(after=["source"]), source=action(),
        )
        document["limits"] = {"max_parallel": 1}
        driver = Driver(shared=True)
        execution = runtime(document, driver)
        assert (await execution.run()).status == "succeeded"
        assert driver.calls == ["source", "dependent"]
    run(scenario())


def test_foreach_completion_facts_are_fresh_each_iteration():
    async def scenario():
        document = graph(
            start={"kind": "foreach", "items": [1, 2], "item_type": "integer", "max_items": 2, "body": "fork"},
            fork={"kind": "success", "next": {"success": ["dependent", "source"]}},
            source=action(next=arrival("joined", "source")),
            dependent=action(after=["source"], next=arrival("joined", "dependent")),
            joined=join("fork", ["source", "dependent"]),
        )
        driver = Driver(blocked={"source", "dependent"})
        execution = runtime(document, driver)
        task = asyncio.create_task(execution.run())
        assert await driver.started.get() == "source"
        driver.release["source"].set()
        assert await driver.started.get() == "dependent"
        driver.release["source"] = asyncio.Event()
        driver.release["dependent"].set()
        assert await driver.started.get() == "source"
        assert driver.calls == ["source", "dependent", "source"]
        driver.release["source"].set()
        assert (await task).status == "succeeded"
        assert driver.calls == ["source", "dependent", "source", "dependent"]
    run(scenario())


def test_completion_dependencies_cannot_cross_restore_but_can_reference_restore_itself():
    from .test_checkpoint_cycles import Driver as CheckpointDriver

    document = graph(
        start={"kind": "checkpoint", "operation": "save", "checkpoint": "world", "next": {"success": ["restore"]}},
        restore={"kind": "checkpoint", "operation": "restore", "checkpoint": "world", "max_restores": 1,
                 "next": {"success": ["dependent"]}},
        dependent=action(after=["start"]),
    )
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(document)
    assert caught.value.code == "AFTER_SCOPE_INVALID"
    document["dependent"]["after"] = ["restore"]

    async def scenario():
        execution = runtime(document, CheckpointDriver(failures=0))
        assert (await execution.run()).status == "succeeded"
    run(scenario())


def test_subgraph_restore_invalidates_parent_completion_dependencies():
    from .test_checkpoint_cycles import Driver as CheckpointDriver

    document = graph(
        start={"kind": "success", "next": {"success": ["reset"]}},
        reset={"kind": "subgraph", "graph": "reset_world", "next": {"success": ["dependent"]}},
        dependent=action(after=["start"]),
    )
    document["subgraphs"] = {"reset_world": {
        "entry": "save",
        "save": {"kind": "checkpoint", "operation": "save", "checkpoint": "world", "next": {"success": ["restore"]}},
        "restore": {"kind": "checkpoint", "operation": "restore", "checkpoint": "world", "max_restores": 1},
    }}
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(document)
    assert caught.value.code == "AFTER_SCOPE_INVALID"
    document["dependent"]["after"] = ["reset"]

    async def scenario():
        execution = runtime(document, CheckpointDriver(failures=0))
        assert (await execution.run()).status == "succeeded"
    run(scenario())


def test_multiple_prerequisites_fail_without_waiting_for_an_unrelated_pending_source():
    async def scenario():
        document = graph(
            start={"kind": "success", "next": {"success": ["pending", "failed", "dependent"]}},
            pending=action(next=arrival("joined", "pending")),
            failed={"kind": "fail", "code": "FAILED", "next": {"failure": [{"node": "joined", "input": "failed"}]}},
            dependent=action(after=["pending", "failed"], next=arrival("joined", "dependent")),
            joined=join("start", ["pending", "failed", "dependent"], "all_settled"),
        )
        driver = Driver(blocked={"pending"})
        events = asyncio.Queue()
        execution = runtime(document, driver, events=events)
        task = asyncio.create_task(execution.run())
        while True:
            event = await events.get()
            if event["kind"] == "node.settled" and event["node_id"] == "dependent":
                assert event["status"] == "failed"
                break
        assert "dependent" not in driver.calls
        driver.release["pending"].set()
        assert (await task).status == "succeeded"
    run(scenario())


def test_failed_candidate_does_not_block_another_entry_from_selecting():
    async def scenario():
        driver = Driver(failures={"left"})
        execution = runtime(choice_graph(), driver)
        assert (await execution.run()).status == "succeeded"
        assert "left_tail" not in driver.calls
        assert driver.calls[-2:] == ["right_tail", "done"]
    run(scenario())


def test_failure_after_success_selection_cannot_activate_the_other_tail():
    async def scenario():
        driver = Driver(failures={"left_tail", "right_tail"})
        execution = runtime(choice_graph(), driver)
        assert (await execution.run()).error_code == "SELECTED_FAILED"
        assert sum(name.endswith("_tail") for name in driver.calls) == 1
        assert "done" not in driver.calls
    run(scenario())


def test_real_loser_cleanup_failure_still_blocks_selected_continuation():
    class CleanupFailure(Driver):
        async def execute(self, node, config, invocation_id):
            try:
                return await super().execute(node, config, invocation_id)
            except asyncio.CancelledError:
                raise BlueprintExecutionError("CLEANUP_FAILED", "candidate cleanup failed") from None

    async def scenario():
        driver = CleanupFailure(blocked={"left", "right"})
        execution = runtime(choice_graph(), driver)
        task = asyncio.create_task(execution.run())
        assert {await driver.started.get(), await driver.started.get()} == {"left", "right"}
        driver.release["left"].set()
        assert (await task).error_code == "CLEANUP_FAILED"
        assert driver.calls == ["left", "right"]
        assert not execution._tasks
    run(scenario())


def test_ordinary_scoring_node_forwards_its_completed_result_without_feedback():
    class Scoring(Evaluator):
        async def evaluate(self, metric_id):
            await super().evaluate(metric_id)
            return metric(passed=False)

    async def scenario():
        document = graph(
            start={"kind": "evaluation", "mode": "measure", "metric_id": "score", "next": {"success": ["done"]}},
            done=action(),
        )
        evaluator, driver, events = Scoring(), Driver(), asyncio.Queue()
        execution = runtime(document, driver, evaluator, events)
        task = asyncio.create_task(execution.run())
        assert await evaluator.reads.get() == "score"
        assert driver.calls == []
        evaluator.gate("score").set()
        assert (await task).status == "succeeded"
        assert driver.calls == ["done"]
        while not events.empty():
            assert events.get_nowait()["kind"] != "choice.selected"
    run(scenario())
