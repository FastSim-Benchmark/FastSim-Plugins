"""Lossless shared collision values and the unchanged Core compiler node budget."""

import copy
from pathlib import Path
from types import SimpleNamespace

import pytest
from fastsim.config import load_project, write_config_file
from fastsim.diagnostics import ConfigCompileError
from test_fruit_containment import feed, geometry, source, specification

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.fruit import hydrate_shared_geometry


def test_shared_geometry_is_lossless_and_atoms_do_not_duplicate_plate_or_hulls():
    spec = specification()
    shared = spec["shared_geometry"]
    assert shared["encoding"] == "json+zlib+base64"
    assert hydrate_shared_geometry(shared) == dict(schema=shared["schema"], **geometry())
    assert all("geometry" not in atom for atom in spec["atoms"])
    assert all(atom["geometry_ref"]["fruit"] == atom["object_entity_id"] for atom in spec["atoms"])
    evaluator = AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))
    detectors = [state["containment"] for state in evaluator.states.values()]
    assert all(detector.geometry["plate"] is detectors[0].geometry["plate"] for detector in detectors)


@pytest.mark.parametrize("field,value", [("decoded_sha256", "0" * 64), ("decoded_bytes", 1),
                                         ("payload", "truncated"), ("encoding", "pickle")])
def test_corrupt_geometry_is_rejected_instead_of_scored_as_model_zero(field, value):
    spec = specification()
    spec["shared_geometry"][field] = value
    with pytest.raises(ValueError):
        AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))


def test_embedded_geometry_specs_keep_identical_current_state_scoring():
    spec = specification(300)
    table = hydrate_shared_geometry(spec.pop("shared_geometry"))
    for atom in spec["atoms"]:
        atom["geometry"] = dict(plate=table["plate"], fruit=table["fruits"][atom["object_entity_id"]])
        atom.pop("geometry_ref")
    old = AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))
    new = AtomicEvaluator(specification(300), SimpleNamespace(links=(), articulations=()))
    assert feed(old) == feed(new)


def test_full_core_compiler_admits_shared_payload_and_rejects_duplicated_geometry(tmp_path):
    from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec

    values = geometry()
    values["plate"]["support_grid"]["values_z_m"] = [[.02] * 70 for _ in range(71)]
    for fruit in values["fruits"].values():
        fruit["collision_vertices_m"] = [list(vertex) for vertex in fruit["collision_vertices_m"] for _ in range(150)]
    spec = compile_spec(source(), sample_id="budget", duration_s=300, geometry_inputs=values)
    package = Path(__file__).resolve().parents[2]
    project = write_config_file(tmp_path / "project.yaml", {
        "schema": "fastsim-project/1", "installed_packages": False, "offline": True,
        "cache_dir": str(tmp_path / "cache"),
        "trusted_roots": [str(package / "src/fastsim_plugin_mission")],
        "registries": [{"name": "mission", "path": str(package / "src/fastsim_plugin_mission/catalog/index.yaml")}],
    })
    from fastsim_plugin_mission import PLUGIN_VERSION

    document = {
        "schema": "fastsim/2", "name": "fruit-node-budget", "backend": "isaaclab",
        "scenario": {"scene": {}, "behavior": {"task": {
            "name": "budget", "entry": "done", "done": {"kind": "terminal", "outcome": "success"}}}},
        "plugins": {"mission_evaluation": {
            "use": "plugin://fastsim/mission-evaluation@" + PLUGIN_VERSION,
            "config": {"blueprint": {"control_enabled": False}, "atomic_evaluation": {
                "specification": spec, "output_directory": str(tmp_path / "out")}}}},
    }
    path = write_config_file(tmp_path / "run.yaml", document)
    assert load_project(path, project_file=project).compiler().compile_file(path).execution_plan.digest
    duplicated = copy.deepcopy(spec)
    duplicated.pop("shared_geometry")
    for atom in duplicated["atoms"]:
        atom.pop("geometry_ref")
        atom["geometry"] = dict(plate=copy.deepcopy(values["plate"]),
                                fruit=copy.deepcopy(values["fruits"][atom["object_entity_id"]]))
    document["plugins"]["mission_evaluation"]["config"]["atomic_evaluation"]["specification"] = duplicated
    write_config_file(path, document)
    with pytest.raises(ConfigCompileError) as caught:
        load_project(path, project_file=project).compiler().compile_file(path)
    assert any(item.code == "COMPILED_VALUE_LIMIT_EXCEEDED" for item in caught.value.diagnostics)
