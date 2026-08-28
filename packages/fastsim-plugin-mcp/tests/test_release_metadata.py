from __future__ import annotations

import tomllib
from pathlib import Path


def test_release_metadata_uses_bounded_optional_server_dependency_trains() -> None:
    project = tomllib.loads((Path(__file__).parents[1] / "pyproject.toml").read_text(encoding="utf-8"))["project"]

    assert project["version"] == "0.2.1"
    assert project["optional-dependencies"]["server"] == [
        "fastsim[kinematics]>=0.1.0a18,<0.2",
        "fastsim-plugin-server[kinematics]>=0.8.1,<0.9",
    ]
    assert project["optional-dependencies"]["test"][1:3] == [
        "fastsim[kinematics]>=0.1.0a18,<0.2",
        "fastsim-plugin-server[kinematics]>=0.8.1,<0.9",
    ]
