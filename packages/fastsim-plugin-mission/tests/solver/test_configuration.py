from __future__ import annotations

import pytest

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver import TaskSolverRole, decode_solver_configuration
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
    FastSimNavigationConfig,
)
from fastsim_plugin_mission.task.unisolver.backends.lula import LulaConfig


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


def test_lula_solver_accepts_explicit_task_trajectory_limits() -> None:
    configuration = decode_solver_configuration(
        {
            "lift": {
                "backend": "lula",
                "role": "arm",
                "config": {
                    "robot_description_path": "robot_description.yaml",
                    "urdf_path": "robot.urdf",
                    "end_effector_frame": "tool",
                    "robot_root_frame": "arm_base",
                    "interpolation_dt": 1.0 / 60.0,
                    "cspace_velocity_limits": [0.4, 0.3],
                    "cspace_acceleration_limits": [0.8, 0.6],
                    "cspace_jerk_limits": [3.0, 2.0],
                    "min_time_span": 0.05,
                },
            }
        }
    )

    solver = configuration.solvers[0]
    assert solver.role is TaskSolverRole.ARM
    assert isinstance(solver.config, LulaConfig)
    assert solver.config.cspace_velocity_limits == (0.4, 0.3)
    assert solver.config.robot_root_frame == "arm_base"
    assert solver.config.cspace_acceleration_limits == (0.8, 0.6)
    assert solver.config.cspace_jerk_limits == (3.0, 2.0)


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
