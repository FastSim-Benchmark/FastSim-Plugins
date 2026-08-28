from __future__ import annotations

import tomllib
from pathlib import Path


def test_release_metadata_uses_a_bounded_core_compatibility_train() -> None:
    project = tomllib.loads((Path(__file__).parents[1] / "pyproject.toml").read_text(encoding="utf-8"))["project"]

    assert project["version"] == "0.2.8"
    assert project["dependencies"] == ["fastsim>=0.1.0a15,<0.2"]
