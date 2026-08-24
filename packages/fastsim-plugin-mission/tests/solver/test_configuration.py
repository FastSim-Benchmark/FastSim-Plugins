from __future__ import annotations

import pytest

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver import TaskSolverRole, decode_solver_configuration
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
    FastSimNavigationConfig,
)


def test_navigation_solver_uses_product_defaults() -> None:
    configuration = decode_solver_configuration(
        {
            "navigation": {
                "backend": "fastsim_navigation",
                "role": "navigation",
                "config": {},
            }
        }
    )

    assert len(configuration.solvers) == 1
    solver = configuration.solvers[0]
    assert solver.key == "navigation"
    assert solver.role is TaskSolverRole.NAVIGATION
    assert isinstance(solver.config, FastSimNavigationConfig)
    assert solver.config.allow_reverse is True
    assert solver.config.allow_in_place_rotation is True


def test_navigation_solver_accepts_small_explicit_overrides() -> None:
    configuration = decode_solver_configuration(
        {
            "navigation": {
                "backend": "fastsim_navigation",
                "role": "navigation",
                "config": {"max_planning_time_seconds": 2.0},
            }
        }
    )

    config = configuration.solvers[0].config
    assert isinstance(config, FastSimNavigationConfig)
    assert config.max_planning_time_seconds == 2.0
    assert config.angle_bins == 72


@pytest.mark.parametrize(
    ("solver", "message"),
    (
        (
            {
                "backend": "fastsim_navigation",
                "role": "arm",
                "config": {},
            },
            "requires role 'navigation'",
        ),
        (
            {
                "backend": "fastsim_navigation",
                "role": "navigation",
                "config": {"unknown": True},
            },
            "unknown field",
        ),
        (
            {"backend": "renamed_backend", "role": "navigation", "config": {}},
            "unsupported backend",
        ),
    ),
)
def test_solver_configuration_rejects_invalid_declarations(
    solver: dict[str, object],
    message: str,
) -> None:
    with pytest.raises(ConfigurationError, match=message):
        decode_solver_configuration({"navigation": solver})
