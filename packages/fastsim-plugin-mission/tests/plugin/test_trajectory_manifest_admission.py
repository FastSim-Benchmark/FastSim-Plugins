"""Trajectory settings pass through the real Core configuration dialect."""

from __future__ import annotations

import pytest
from fastsim.config import load_project
from fastsim.diagnostics import ConfigCompileError
from fastsim.plan import thaw

from .test_evaluation_manifest_admission import _project


@pytest.mark.parametrize("error", [None, "missing_jerk", "wrong_unit", "unknown_torque", "sample_budget"])
def test_public_compilation_preserves_or_rejects_trajectory_config(tmp_path, error):
    joint = {
        "position_unit": "m",
        "max_velocity": 0.4,
        "max_acceleration": 0.8,
        "max_jerk": 2.0,
        "stationary_velocity_tolerance": 0.001,
        "min_position": -1.0,
        "max_position": 1.0,
    }
    profile = {"joints": {"base_x": joint}, "max_samples": 4096}
    if error == "missing_jerk":
        del joint["max_jerk"]
    elif error == "wrong_unit":
        joint["position_unit"] = "degree"
    elif error == "unknown_torque":
        joint["max_torque"] = 10
    elif error == "sample_budget":
        profile["max_samples"] = 4097
    config = {"trajectory_limits": {"navigation": profile}}
    path, _ = _project(tmp_path, manifest_name="mission.yaml", config=config)
    compiler = load_project(path).compiler()
    if error is not None:
        with pytest.raises(ConfigCompileError) as caught:
            compiler.compile_file(path)
        assert all("trajectory_limits" in diagnostic.path for diagnostic in caught.value.diagnostics)
    else:
        plugin = thaw(compiler.compile_file(path).execution_plan.plugins)["mission"]
        assert plugin["config"]["trajectory_limits"] == config["trajectory_limits"]
