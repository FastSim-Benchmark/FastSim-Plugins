"""An isolated downloaded source keeps an explicit, read-only logical base."""
from pathlib import Path
import hashlib
import json

import pytest
import yaml

from fastsim_plugin_mission.evaluation.native_binding import semantic_inputs


def fixture(tmp_path):
    production = tmp_path / "production"
    descriptor = production / "assets/config/robot.json"
    descriptor.parent.mkdir(parents=True)
    descriptor.write_text(json.dumps(dict(urdf="../models/robot.urdf")))
    urdf = production / "assets/models/robot.urdf"
    urdf.parent.mkdir()
    urdf.write_text('<robot name="source-exact"/>\n')
    worker = tmp_path / "worker"
    project = worker / ".fastsim/project.yaml"
    project.parent.mkdir(parents=True)
    project.write_text(yaml.safe_dump(dict(schema="fastsim-project/1", installed_packages=False,
        offline=True, trusted_roots=[str(production)], registries=[])))
    source = worker / "input/sources/001.yaml"
    source.parent.mkdir(parents=True)
    source.write_text(yaml.safe_dump(dict(schema="fastsim/2", scenario=dict(scene={}))))
    return production, descriptor, urdf, project, source


def test_explicit_logical_base_works_without_assets_beside_downloaded_yaml(tmp_path):
    production, descriptor, urdf, project, source = fixture(tmp_path)
    before = {p: p.read_bytes() for p in (descriptor, urdf, source, project)}
    document = yaml.safe_load(source.read_text())
    _, reader, _ = semantic_inputs(document, project, {}, source_path=source,
                                   source_resource_base=production)
    first = reader.read_resource("assets/config/robot.json")
    second = reader.read_resource(json.loads(first["text"])["urdf"], base_uri=first["uri"])
    assert first["uri"] == str(descriptor) and second["uri"] == str(urdf)
    assert second["sha256"] == hashlib.sha256(urdf.read_bytes()).hexdigest()
    assert reader.resource_reads[0]["source_resource_base"] == str(production)
    assert reader.resource_reads[1]["base_uri"] == str(descriptor)
    assert len(reader.resource_reads) == 2
    reader.read_resource("assets/config/robot.json")
    assert len(reader.resource_reads) == 2
    assert not (source.parent / "assets").exists()
    assert all(path.read_bytes() == data for path, data in before.items())


def test_missing_base_does_not_guess_a_project_or_neighbor_directory(tmp_path):
    _, _, _, project, source = fixture(tmp_path)
    _, reader, _ = semantic_inputs(yaml.safe_load(source.read_text()), project, {}, source_path=source)
    with pytest.raises(Exception, match="RESOURCE_NOT_FOUND|RESOURCE_UNAVAILABLE"):
        reader.read_resource("assets/config/robot.json")


def test_absolute_resources_and_child_relative_resolution_do_not_get_rebased(tmp_path):
    production, descriptor, _, project, source = fixture(tmp_path)
    _, reader, _ = semantic_inputs(yaml.safe_load(source.read_text()), project, {}, source_path=source,
                                   source_resource_base=production / "assets")
    assert reader.read_resource(str(descriptor))["uri"] == str(descriptor)
    assert reader.read_resource("../models/robot.urdf", base_uri=str(descriptor))["text"] == '<robot name="source-exact"/>\n'


def test_explicit_resource_base_does_not_weaken_core_trusted_roots(tmp_path):
    production, _, _, project, source = fixture(tmp_path)
    outside = tmp_path / "outside.json"
    outside.write_text("{}")
    _, reader, _ = semantic_inputs(yaml.safe_load(source.read_text()), project, {}, source_path=source,
                                   source_resource_base=production)
    with pytest.raises(Exception, match="RESOURCE_OUTSIDE_TRUSTED_ROOT"):
        reader.read_resource("../outside.json")
