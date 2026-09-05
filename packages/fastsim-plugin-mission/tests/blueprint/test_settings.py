from pathlib import Path

import pytest

from fastsim_plugin_mission.blueprint.settings import BlueprintSettings


def test_settings_detach_inputs_and_keep_explicit_flags(tmp_path: Path) -> None:
    supplied = {"pose": {"x": 1.0}}
    settings = BlueprintSettings.from_document({
        "inputs": supplied, "require_evaluation_pass": True,
        "control_enabled": False, "artifact_directory": str(tmp_path),
    })
    supplied["pose"]["x"] = 2.0
    assert settings.inputs["pose"] == {"x": 1.0}
    assert settings.require_evaluation_pass is True
    assert settings.control_enabled is False
    assert settings.artifact_directory == tmp_path


def test_defaults_enable_control_but_leave_scoring_independent() -> None:
    settings = BlueprintSettings.from_document(None)
    assert settings.inputs == {}
    assert settings.control_enabled is True
    assert settings.require_evaluation_pass is False
    assert settings.artifact_directory is None


@pytest.mark.parametrize("value", [
    [], {"unknown": True}, {"inputs": []}, {"inputs": {1: "bad"}},
    {"require_evaluation_pass": 1}, {"control_enabled": "false"},
    {"artifact_directory": "relative"}, {"artifact_directory": 1},
])
def test_settings_reject_ambiguous_or_unsupported_configuration(value: object) -> None:
    with pytest.raises(ValueError):
        BlueprintSettings.from_document(value)
