from __future__ import annotations

from importlib.resources import files


def component_index() -> str:
    return str(files(__package__).joinpath("index.yaml"))


__all__ = ("component_index",)
