from __future__ import annotations

import importlib
import sys
from pathlib import Path

import numpy as np
import pytest

from fastsim_plugin_mission.task.unisolver.backends.lula import bindings


def test_lula_module_is_discovered_in_isaac_sim_6_pip_prebundle(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    prebundle = tmp_path / "extsDeprecated" / "isaacsim.robot_motion.lula" / "pip_prebundle"
    prebundle.mkdir(parents=True)
    (prebundle / "lula.py").write_text("marker = 'native-lula'\n", encoding="utf-8")
    monkeypatch.setenv("ISAAC_PATH", str(tmp_path))

    real_import_module = importlib.import_module

    def controlled_import(name: str):
        if name == "lula" and str(prebundle) not in sys.path:
            raise ModuleNotFoundError("No module named 'lula'", name="lula")
        return real_import_module(name)

    monkeypatch.setattr(bindings.importlib, "import_module", controlled_import)
    monkeypatch.setattr(sys, "path", list(sys.path))
    previous_lula = sys.modules.pop("lula", None)
    try:
        module = bindings._load_lula_module()

        assert module.marker == "native-lula"
        assert bindings._find_lula_prebundle() == prebundle
    finally:
        sys.modules.pop("lula", None)
        if previous_lula is not None:
            sys.modules["lula"] = previous_lula


@pytest.mark.parametrize(
    "quaternion",
    (
        (1.0, 0.0, 0.0, 0.0),
        (0.0, 1.0, 0.0, 0.0),
        (0.7071067811865476, 0.0, 0.0, -0.7071067811865476),
        (0.5, 0.5, 0.5, 0.5),
    ),
)
def test_native_lula_rotation_conversion_preserves_wxyz(
    quaternion: tuple[float, float, float, float],
) -> None:
    rotation = bindings._quaternion_to_rotation_matrix(np, quaternion)

    actual = bindings._rotation_matrix_to_quaternion(np, rotation)

    assert actual == pytest.approx(quaternion)
