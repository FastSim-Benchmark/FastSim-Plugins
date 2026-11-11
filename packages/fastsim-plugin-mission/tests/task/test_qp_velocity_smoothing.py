"""Default smoothing works with standard and extended WholeBodyQP APIs."""
from dataclasses import dataclass
import inspect

import pytest

from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend


def robot_file(tmp_path):
    urdf = tmp_path / "robot.urdf"
    urdf.write_text('''<robot name="test"><link name="base"/><link name="tool"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="tool"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
    return str(urdf)


def test_default_smoothing_works_with_the_installed_solver(tmp_path):
    config = WholeBodyQPConfig(robot_file(tmp_path), "tool", dt=.1)
    backend = WholeBodyQPBackend(config)
    try:
        assert getattr(backend._solver.config, "velocity_smoothing_scale", 1.0) == 1.0
        assert backend._solver.dt == .1
        assert backend._solver.safe_distance == config.safe_distance
    finally:
        backend.close()


@pytest.mark.parametrize("supports_smoothing", [False, True])
@pytest.mark.parametrize("scale", [0.0, 1.0, 16.0, 64.0])
def test_smoothing_constructor_compatibility(tmp_path, monkeypatch, supports_smoothing, scale):
    import fastsim_wholebody_qp as qp

    installed = qp.SolverConfig
    if "velocity_smoothing_scale" in inspect.signature(installed).parameters:
        extended = installed
    else:
        @dataclass(frozen=installed.__dataclass_params__.frozen)
        class ExtendedSolverConfig(installed):
            velocity_smoothing_scale: float = 1.0
        extended = ExtendedSolverConfig

    def standard_constructor(**kwargs):
        if "velocity_smoothing_scale" in kwargs:
            raise TypeError("unexpected keyword argument 'velocity_smoothing_scale'")
        return installed(**kwargs)

    monkeypatch.setattr(qp, "SolverConfig", extended if supports_smoothing else standard_constructor)
    config = WholeBodyQPConfig(robot_file(tmp_path), "tool", dt=.1, velocity_smoothing_scale=scale)
    if not supports_smoothing and scale != 1.0:
        with pytest.raises(TypeError, match="velocity_smoothing_scale"):
            WholeBodyQPBackend(config)
        return
    backend = WholeBodyQPBackend(config)
    try:
        assert getattr(backend._solver.config, "velocity_smoothing_scale", 1.0) == scale
        assert backend._solver.dt == .1
    finally:
        backend.close()


@pytest.mark.parametrize("scale", [-1, float("inf"), float("nan"), True, "16"])
def test_invalid_smoothing_is_rejected(scale):
    with pytest.raises(ValueError, match="velocity_smoothing_scale"):
        WholeBodyQPConfig("robot.urdf", "tool", velocity_smoothing_scale=scale)
