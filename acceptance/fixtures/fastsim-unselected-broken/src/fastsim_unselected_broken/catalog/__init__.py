"""Import-safe catalog for the selected-only failure sentinel."""

from pathlib import Path


def component_index() -> Path:
    return Path(__file__).with_name("index.yaml")


__all__ = ("component_index",)
