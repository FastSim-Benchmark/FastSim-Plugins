from __future__ import annotations

from importlib import import_module
from typing import Any

from fastsim_plugin_mission.task.unisolver.core.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.navigation.types import NavigationError, NavigationErrorCode


def load_fastsim_navigation() -> Result[Any, NavigationError]:
    try:
        return Ok(import_module("fastsim_navigation"))
    except Exception as error:
        return Err(
            NavigationError(
                NavigationErrorCode.DEPENDENCY_UNAVAILABLE,
                "fastsim-navigation is required; install fastsim-plugin-mission[navigation]",
                diagnostics={"exception_type": type(error).__name__},
            )
        )
