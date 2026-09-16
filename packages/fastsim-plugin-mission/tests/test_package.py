from pathlib import Path

import fastsim_plugin_mission


def test_root_package_exports_only_the_formal_mission_surface() -> None:
    assert fastsim_plugin_mission.__version__ == "0.1.20"
    assert fastsim_plugin_mission.PLUGIN_ID == "plugin://fastsim/mission"
    assert fastsim_plugin_mission.PLUGIN_API_VERSION == "fastsim-plugin-runtime/1"
    assert fastsim_plugin_mission.MissionExecutionState.SUCCEEDED == "succeeded"
    assert len(fastsim_plugin_mission.__all__) == len(set(fastsim_plugin_mission.__all__))
    for legacy_name in (
        "ScenarioPlugin",
        "RuleTask",
        "ScenarioRuntimeStore",
        "PluginCompileContext",
    ):
        assert not hasattr(fastsim_plugin_mission, legacy_name)


def test_distribution_has_one_top_level_implementation_package() -> None:
    project_root = Path(__file__).resolve().parents[1]
    package_root = project_root / "src" / "fastsim_plugin_mission"

    assert package_root.is_dir()
    assert not (project_root / "scenario").exists()
    assert not (project_root / "ruletask").exists()
    assert not (project_root / "agent").exists()
    assert not (project_root / "unisolver").exists()
