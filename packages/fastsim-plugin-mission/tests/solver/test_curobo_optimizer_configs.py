import pytest
from tests.solver.test_direct_robot_models import assets, config, explicit  # noqa: F401

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver import decode_solver_configuration


@pytest.mark.parametrize("sources", [None, ["trajopt/default.yml"], ["/tmp/custom.yaml", "trajopt/second.yml"]])
def test_authored_optimizer_yaml_sources_reach_resident_config(config, sources):  # noqa: F811
    config["solvers"]["carry"]["solver"]["config"]["trajopt_optimizer_configs"] = sources
    solver = decode_solver_configuration(config["solvers"], robots=config["robots"]).solvers[0]
    assert solver.config.trajopt_optimizer_configs == (None if sources is None else tuple(sources))


@pytest.mark.parametrize("sources", [False, "one.yml", [], [""], [2], ["one.json"]])
def test_authored_optimizer_yaml_sources_report_configuration_errors(config, sources):  # noqa: F811
    config["solvers"]["carry"]["solver"]["config"]["trajopt_optimizer_configs"] = sources
    with pytest.raises(ConfigurationError, match="trajopt_optimizer_configs"):
        decode_solver_configuration(config["solvers"], robots=config["robots"])
