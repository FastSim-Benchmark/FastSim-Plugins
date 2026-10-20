import json

import pytest
import yaml

from fastsim_plugin_mission.evaluation.model_backends.solver_inputs import prepare_kinematics_only_solver_inputs


def _inputs(tmp_path):
    source = tmp_path / "oss-worker-cache"
    (source / "solvers").mkdir(parents=True)
    (source / "robot.yaml").write_bytes(b"urdf: ../assets/robot.urdf\n")
    (source / "profiles.yaml").write_bytes(b"profiles: {right: {ee: right_tcp}}\n")
    (source / "solvers/curobo.yaml").write_text(yaml.safe_dump({
        "backend": "curobo", "config": {"warmup": True},
        "kinematics": {"collision_link_names": ["left_tcp", "right_tcp"],
                       "collision_spheres": {"left_tcp": [{"radius": 0.1}]},
                       "use_global_cumul": True},
        "attachments": {"left_tcp": ["left_finger"], "right_tcp": ["right_finger"]},
    }))
    return source


def test_kinematics_projection_preserves_source_and_declares_removed_branches(tmp_path):
    source = _inputs(tmp_path)
    before = {str(p.relative_to(source)): p.read_bytes() for p in source.rglob("*") if p.is_file()}
    result = prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False)
    assert before == {str(p.relative_to(source)): p.read_bytes() for p in source.rglob("*") if p.is_file()}
    for name in ("robot.yaml", "profiles.yaml"):
        assert (result / name).read_bytes() == before[name]
    solver = yaml.safe_load((result / "solvers/curobo.yaml").read_text())
    assert "attachments" not in solver
    assert solver["kinematics"]["collision_link_names"] == []
    assert solver["kinematics"]["collision_spheres"] == {}
    assert solver["kinematics"]["extra_links"] == {}
    assert solver["kinematics"]["use_global_cumul"] is True
    assert solver["config"] == {"warmup": True}
    audit = json.loads((result / "projection-audit.json").read_text())
    assert audit["urdf_modified"] is False
    assert audit["collision_check"] is False
    assert len(audit["source_files"]) == len(audit["derived_files"]) == 3
    assert {row["path"] for row in audit["transformations"]} >= {
        "attachments", "kinematics.collision_link_names", "kinematics.collision_spheres"
    }
    with pytest.raises(ValueError, match="collision_check=False"):
        prepare_kinematics_only_solver_inputs(source, tmp_path / "other", collision_check=True)


def test_kinematics_projection_reuses_verified_inputs_and_rejects_cache_corruption(tmp_path):
    source = _inputs(tmp_path)
    output = tmp_path / "run"
    first = prepare_kinematics_only_solver_inputs(source, output, collision_check=False)
    before = {p.name: p.stat().st_mtime_ns for p in first.rglob("*") if p.is_file()}
    second = prepare_kinematics_only_solver_inputs(source, output, collision_check=False)
    assert second == first
    assert before == {p.name: p.stat().st_mtime_ns for p in second.rglob("*") if p.is_file()}
    (second / "solvers/curobo.yaml").write_text("backend: altered\n")
    with pytest.raises(ValueError, match="SHA256 mismatch"):
        prepare_kinematics_only_solver_inputs(source, output, collision_check=False)
