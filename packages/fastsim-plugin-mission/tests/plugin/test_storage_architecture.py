from __future__ import annotations

import ast
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_async_runtime_depends_only_on_runtime_storage_boundary() -> None:
    source = (
        PROJECT_ROOT
        / "src"
        / "fastsim_plugin_mission"
        / "runtime"
        / "async_runtime.py"
    ).read_text()

    for forbidden in (
        "PluginRuntimeContext",
        "LegacyPluginRuntimeContext",
        "ObservationClient",
        "GeometryClient",
        "ControlClient",
        "RecoveryClient",
        "ObservationAdapterPort",
        "GeometryAdapterPort",
        "ControlAdapterPort",
        "RecoveryAdapterPort",
        "PoseResolutionAdapterPort",
        "ServiceBackedRuntimeStore",
        "build_legacy_runtime_store",
    ):
        assert forbidden not in source
    assert "ScenarioRuntimeStore" in source


def test_fastsim_sdk_imports_are_confined_to_adapter_package() -> None:
    package_root = PROJECT_ROOT / "src" / "fastsim_plugin_mission"
    # Evaluation is intentionally hosted in Mission. These modules are its
    # explicit runtime I/O boundary; scoring and YAML interpretation stay pure.
    evaluation_adapters = {
        package_root / "evaluation" / "camera_capture.py",
        package_root / "evaluation" / "episode_runner.py",
        package_root / "evaluation" / "cli_runner.py",
        package_root / "evaluation" / "native_binding.py",
        package_root / "evaluation" / "atomic_observer.py",
        # Resolve declared collision geometry through Core's read-only project
        # context before evaluating poses; this module never starts a scene.
        package_root / "evaluation" / "fruit_geometry.py",
        # Reactive I/O is confined to the selected host and fluid adapter.
        # Measurement algebra, conditions and scheduling remain Core-independent.
        package_root / "reactive" / "plugin.py",
        package_root / "reactive" / "fluid_action.py",
    }
    paths = tuple(package_root.rglob("*.py"))
    for path in paths:
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            module: str | None = None
            if isinstance(node, ast.ImportFrom):
                module = node.module
            elif isinstance(node, ast.Import):
                for alias in node.names:
                    if alias.name == "fastsim" or alias.name.startswith("fastsim."):
                        module = alias.name
            if module == "fastsim" or (
                module is not None and module.startswith("fastsim.")
            ):
                assert path.parent == package_root or path in evaluation_adapters


def test_task_core_never_depends_on_outer_runtime_package() -> None:
    task_root = PROJECT_ROOT / "src" / "fastsim_plugin_mission" / "task"
    for path in task_root.rglob("*.py"):
        tree = ast.parse(path.read_text())
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom) and node.module is not None:
                assert node.module != "fastsim_plugin_mission.runtime"
                assert not node.module.startswith("fastsim_plugin_mission.runtime.")
            elif isinstance(node, ast.Import):
                assert all(
                    alias.name != "fastsim_plugin_mission.runtime"
                    and not alias.name.startswith("fastsim_plugin_mission.runtime.")
                    for alias in node.names
                )
