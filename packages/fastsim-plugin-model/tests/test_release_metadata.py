from __future__ import annotations

import tomllib
from pathlib import Path


def test_release_metadata_uses_bounded_compatible_dependency_trains() -> None:
    project = tomllib.loads((Path(__file__).parents[1] / "pyproject.toml").read_text(encoding="utf-8"))["project"]

    assert project["version"] == "0.2.11"
    assert project["dependencies"] == [
        "fastsim>=0.1.0a45,<0.2",
        "fastsim-control-producer-kit>=0.2.7,<0.3",
        "fastsim-control-source-spi>=0.1.0,<0.2",
        "fastsim-model-adapter-spi>=0.1.0,<0.2",
        "fastsim-model-transport-spi>=0.1.0,<0.2",
        "fastsim-model>=0.1.0,<0.2",
    ]
