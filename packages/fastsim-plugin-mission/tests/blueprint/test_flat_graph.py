"""The only authoring contract: flat nodes and named multi-target outlets."""

import asyncio

import pytest
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph as compile_blueprint

from fastsim_plugin_mission.blueprint.compiler import blueprint_to_dict
from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.blueprint.runtime import BlueprintRuntime


def graph(**nodes):
    return {"schema": "mission-blueprint/3", "name": "flat", "entry": "start", **nodes}


class Driver:
    def resources(self, node, config):
        return ()

    async def execute(self, node, config, invocation_id):
        return {}


def execute(document):
    compiled = compile_blueprint(document)
    runtime = BlueprintRuntime(
        compiled, Driver(), ControlIdentity("run", "mission", "a" * 64, compiled.digest, "execution")
    )
    result = asyncio.run(runtime.run())
    return result, runtime


def test_flat_round_trip_has_one_connection_authority():
    document = graph(start={"kind": "success", "next": {"success": ["finish"]}}, finish={"kind": "success"})
    compiled = compile_blueprint(document)
    exported = blueprint_to_dict(compiled)
    assert "nodes" not in exported and "edges" not in exported
    assert exported["start"]["next"] == {"success": ["finish"]}
    assert compile_blueprint(exported).digest == compiled.digest
    assert execute(document)[0].status == "succeeded"


@pytest.mark.parametrize("schema", ["mission-blueprint/1", "mission-blueprint/2"])
def test_previous_versions_are_rejected(schema):
    with pytest.raises(BlueprintCompileError, match="mission-blueprint/3"):
        compile_blueprint({"schema": schema, "name": "old", "entry": "a", "nodes": {"a": {"kind": "success"}}})


@pytest.mark.parametrize("field", ["nodes", "edges"])
def test_previous_graph_containers_are_rejected(field):
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint({**graph(start={"kind": "success"}), field: {}})
    assert caught.value.code == "REMOVED_FIELD"


@pytest.mark.parametrize(
    "targets,code",
    [(["absent"], "NODE_NOT_FOUND"), (["a", "a"], "EDGE_DUPLICATE"), ("a", "ARRAY_REQUIRED"), ([], "ARRAY_REQUIRED")],
)
def test_invalid_connections_fail_closed(targets, code):
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(graph(start={"kind": "success", "next": {"success": targets}}, a={"kind": "success"}))
    assert caught.value.code == code


@pytest.mark.parametrize("match,expected", [("first", {"start", "b"}), ("all", {"start", "a", "b", "c"})])
def test_named_outlets_preserve_case_priority_and_dispatch_every_selected_target(match, expected):
    document = graph(
        start={
            "kind": "switch",
            "match": match,
            "default": "missing",
            "cases": [{"port": "second", "when": True}, {"port": "first", "when": True}],
            "next": {"second": ["b"], "first": ["a", "c"]},
        },
        a={"kind": "success"},
        b={"kind": "success"},
        c={"kind": "success"},
    )
    result, runtime = execute(document)
    assert result.status == "succeeded"
    assert {node["node_id"] for node in runtime.snapshot()["nodes"]} == expected


def test_default_outlet_handles_no_matching_condition():
    result, runtime = execute(
        graph(
            start={
                "kind": "switch",
                "match": "first",
                "default": "missing",
                "cases": [{"port": "ready", "when": False}],
                "next": {"missing": ["fallback"]},
            },
            fallback={"kind": "success"},
        )
    )
    assert result.status == "succeeded"
    assert {node["node_id"] for node in runtime.snapshot()["nodes"]} == {"start", "fallback"}


@pytest.mark.parametrize("mode,expected", [("and", "failed"), ("or", "succeeded")])
def test_explicit_and_or_join_owns_concurrent_branch_results(mode, expected):
    result, _ = execute(
        graph(
            start={"kind": "success", "next": {"success": ["a", "b"]}},
            a={"kind": "success", "next": {"success": [{"node": "join", "input": "left"}]}},
            b={"kind": "fail", "code": "NO_MATCH", "next": {"failure": [{"node": "join", "input": "right"}]}},
            join={
                "kind": "join",
                "mode": mode,
                "fork": {"node": "start", "port": "success"},
                "inputs": ["left", "right"],
            },
        )
    )
    assert result.status == expected


def test_all_match_outlets_cannot_duplicate_a_shared_descendant():
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(
            graph(
                start={
                    "kind": "switch",
                    "match": "all",
                    "default": "other",
                    "cases": [{"port": "one", "when": True}, {"port": "two", "when": True}],
                    "next": {"one": ["a"], "two": ["a"]},
                },
                a={"kind": "success"},
            )
        )
    assert caught.value.code == "PARALLEL_MERGE_REQUIRED"
