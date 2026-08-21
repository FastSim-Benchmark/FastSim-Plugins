"""Factory import sentinel with a deliberately unavailable dependency."""

import os
from pathlib import Path

marker = os.environ.get("FASTSIM_P06B_UNSELECTED_MARKER")
if marker:
    Path(marker).write_text("selected broken factory was imported\n", encoding="utf-8")

import fastsim_p06b_deliberately_missing_optional_dependency  # type: ignore[import-not-found]  # noqa: E402, F401


def plugin_factory() -> object:
    raise RuntimeError("broken entry point was loaded")
