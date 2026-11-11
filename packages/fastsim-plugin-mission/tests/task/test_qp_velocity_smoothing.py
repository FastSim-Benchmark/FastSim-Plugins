"""The authored soft smoothing multiplier reaches the numerical QP unchanged."""
import inspect

import pytest
from fastsim_wholebody_qp import SolverConfig

from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend


@pytest.mark.parametrize("scale", [0.0, 1.0, 16.0, 64.0])
def test_smoothing_reaches_backend_without_changing_control_period(tmp_path, scale):
    urdf = tmp_path / "robot.urdf"
    urdf.write_text('''<robot name="test"><link name="base"/><link name="tool"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="tool"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
    config = WholeBodyQPConfig(str(urdf), "tool", dt=.1, velocity_smoothing_scale=scale)
    if scale != 1.0 and "velocity_smoothing_scale" not in inspect.signature(SolverConfig).parameters:
        with pytest.raises(TypeError, match="velocity_smoothing_scale"):
            WholeBodyQPBackend(config)
        return
    backend = WholeBodyQPBackend(config)
    try:
        assert getattr(backend._solver.config, "velocity_smoothing_scale", 1.0) == scale
        assert backend._solver.dt == .1
        assert backend._solver.safe_distance == config.safe_distance
    finally:
        backend.close()


@pytest.mark.parametrize("scale", [-1, float("inf"), float("nan"), True, "16"])
def test_invalid_smoothing_is_rejected(scale):
    with pytest.raises(ValueError, match="velocity_smoothing_scale"):
        WholeBodyQPConfig("robot.urdf", "tool", velocity_smoothing_scale=scale)
