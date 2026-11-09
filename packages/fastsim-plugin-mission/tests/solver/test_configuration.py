"""Task configuration selects a robot model and a solver; roles are derived."""
import pytest
from tests.solver.test_direct_robot_models import assets, config, explicit  # noqa: F401

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver import TaskSolverRole, decode_solver_configuration


def test_navigation_defaults_and_motion_limits_are_independent(config):  # noqa: F811
    config["solvers"] = {"nav": {"robot": "robot", "solver": {"schema": "fastsim-solver/1",
        "backend": "fastsim_navigation"}, "motion": {"lock_joints": {"except": ["x", "y", "yaw"]},
        "limits": {"velocity": .2, "acceleration": .4, "jerk": 1.6}}}}
    solver = decode_solver_configuration(config["solvers"], robots=config["robots"]).solvers[0]
    assert solver.role is TaskSolverRole.NAVIGATION
    assert solver.config.allow_reverse is True and solver.config.angle_bins == 72
    assert solver.trajectory_limits["joints"]["x"]["max_velocity"] == .2
    config["solvers"]["nav"]["solver"]["config"] = {"max_planning_time_seconds": 2.0}
    solver = decode_solver_configuration(config["solvers"], robots=config["robots"]).solvers[0]
    assert solver.config.max_planning_time_seconds == 2.0


@pytest.mark.parametrize("enabled", [False, True])
def test_curobo_authored_filter_policy_is_an_explicit_solver_option(config, enabled):  # noqa: F811
    config["solvers"]["carry"]["solver"]["config"]["preserve_authored_payload_collision_filters"] = enabled
    solver = decode_solver_configuration(config["solvers"], robots=config["robots"]).solvers[0]
    assert solver.config.preserve_authored_payload_collision_filters is enabled


@pytest.mark.parametrize("field,value", [("backend", "curobo"), ("role", "arm"), ("config", {}), ("profile", {})])
def test_redundant_structural_solver_fields_are_rejected(config, field, value):  # noqa: F811
    config["solvers"]["carry"][field] = value
    with pytest.raises(ConfigurationError, match="unknown field"):
        decode_solver_configuration(config["solvers"], robots=config["robots"])


def test_robot_model_is_required_for_authored_solver_selection():
    with pytest.raises(ConfigurationError, match="robot"):
        decode_solver_configuration({"solver": {"robot": "missing", "solver": {}, "motion": {}}})


@pytest.mark.parametrize("attempts", [None, 0, 2])
def test_authored_curobo_finetune_policy_reaches_resident_config(config, attempts):  # noqa: F811
    config["solvers"]["carry"]["solver"]["config"]["trajopt_finetune_attempts"] = attempts
    solver = decode_solver_configuration(config["solvers"], robots=config["robots"]).solvers[0]
    assert solver.config.trajopt_finetune_attempts == attempts


@pytest.mark.parametrize("attempts", [False, 1.0, -1])
def test_authored_curobo_finetune_policy_reports_configuration_error(config, attempts):  # noqa: F811
    config["solvers"]["carry"]["solver"]["config"]["trajopt_finetune_attempts"] = attempts
    with pytest.raises(ConfigurationError, match="trajopt_finetune_attempts"):
        decode_solver_configuration(config["solvers"], robots=config["robots"])
