"""Model-ready physical tasks need source entities, not an expert task graph."""

import hashlib
from copy import deepcopy
from pathlib import Path

import pytest
import yaml

from fastsim_plugin_mission.evaluation.production import model_run


def configuration():
    return dict(model_plugin=dict(use="plugin://fastsim/model-paused", config=dict(inference_endpoint="model")))


def test_exact_official_ceiling_source_without_behavior_preserves_all_initial_states_and_sensors(tmp_path):
    fixture = Path(__file__).parent / "fixtures/ceiling_fruit_model_ready.yaml"
    original_bytes = fixture.read_bytes()
    assert hashlib.sha256(original_bytes).hexdigest() == (
        "20465ba524a3e3443721c31b3037f3aeb38ff6a53cdee2c8c76e7ed2fef7b84d"
    )
    source = yaml.safe_load(original_bytes)
    before = deepcopy(source)
    assert "behavior" not in source["scenario"] and "plugins" not in source
    assert set(source["scenario"]["scene"]["objects"]) == {"apple", "pear", "lemon", "plate"}
    derived = yaml.safe_load(model_run(source, configuration(), tmp_path / "runtime.yaml").read_bytes())
    assert source == before and fixture.read_bytes() == original_bytes
    assert derived["scenario"]["scene"] == before["scenario"]["scene"]
    assert derived["runtime"] == before["runtime"]
    assert derived["scenario"]["behavior"] == {}
    assert derived["control"]["precedence"] == ["model"]
    assert derived["plugins"]["model"] == configuration()["model_plugin"]
    assert derived["plugins"]["record"] == dict(use="plugin://fastsim/record")


def test_named_flip_model_ready_scene_also_uses_its_authored_physical_objects(tmp_path):
    source = dict(schema="fastsim/2", name="flip_box-model-ready", scenario=dict(scene=dict(objects={
        name: dict(use="object://test/box", pose=dict(xyz_m=[i,0,0], quat_xyzw=[0,0,0,1]))
        for i,name in enumerate(("box_left","box_right"))})))
    before = deepcopy(source)
    derived = yaml.safe_load(model_run(source, configuration(), tmp_path / "runtime.yaml").read_bytes())
    assert source == before and derived["scenario"]["scene"] == before["scenario"]["scene"]
    assert derived["scenario"]["behavior"] == {}


@pytest.mark.parametrize(
    "name", ["move_box-model-ready", "cosmetics-model-ready", "unclassified", "fruitlike", "flip_boxes"])
def test_generic_and_similar_named_tasks_still_require_authored_graph(tmp_path,name):
    source = dict(
        schema="fastsim/2",name=name,scenario=dict(scene=dict(objects=dict(item=dict(use="object://test/item")))))
    before = deepcopy(source)
    with pytest.raises(ValueError,match="no authored task graph"):
        model_run(source,configuration(),tmp_path / "runtime.yaml")
    assert source == before and not (tmp_path / "runtime.yaml").exists()


@pytest.mark.parametrize("name", ["fruit", "flip_box-model-ready"])
def test_named_task_is_not_enough_without_source_objects(tmp_path,name):
    with pytest.raises(ValueError,match="authored scene objects"):
        model_run(dict(schema="fastsim/2",name=name,scenario=dict(scene={})),configuration(),tmp_path/"runtime.yaml")


def test_existing_expert_graph_is_only_removed_from_derived_model_run(tmp_path):
    graph = dict(task=dict(entry="pick",pick=dict(kind="action",action=dict(type="pick"))),
                 solvers=dict(expert="asset://expert-only/config.yaml"))
    source = dict(schema="fastsim/2",name="move_box-authored",scenario=dict(behavior=graph,scene=dict(objects={})),
                  plugins=dict(mission=dict(use="plugin://fastsim/mission"),replay=dict(use="plugin://fastsim/replay"),
                               record=dict(use="plugin://fastsim/record",config=dict(format="fsr"))))
    before = deepcopy(source)
    derived = yaml.safe_load(model_run(source,configuration(),tmp_path/"runtime.yaml").read_bytes())
    assert source == before and source["scenario"]["behavior"] == graph
    assert derived["scenario"]["behavior"] == {} and "mission" not in derived["plugins"]
    assert "replay" not in derived["plugins"] and derived["plugins"]["record"] == before["plugins"]["record"]
