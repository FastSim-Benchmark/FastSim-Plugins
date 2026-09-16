"""Mission selects numerical geometry kernels through its solver profile."""

import os
from dataclasses import replace

import pytest
from fastsim_plugin_mission_test_support.solvers import numeric_configuration as decode_solver_configuration

from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


def test_profile_carries_geometry_backend():
    profile = decode_solver_configuration({"door_qp": {
        "backend": "wholebody_qp", "role": "wholebody", "config": {
            "urdf_path": "robot.urdf", "tool_frame": "tool",
            "geometry_backend": "cuda", "geometry_device": "cuda:1",
        },
    }})
    assert profile.solvers[0].config.geometry_backend == "cuda"
    assert profile.solvers[0].config.geometry_device == "cuda:1"


def test_runtime_profiles_keep_native_qp_and_reject_switch_during_execution(tmp_path):
    import numpy as np

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    urdf = tmp_path / "runtime.urdf"
    urdf.write_text('''<robot name="test"><link name="base"/><link name="tool"/>
      <joint name="x" type="prismatic"><parent link="base"/><child link="tool"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
    slow = WholeBodyQPConfig(str(urdf), "tool", joint_motion={"x": {"speed_limit": 0.1, "weight": 3.0}})
    fast = replace(slow, joint_motion={"x": {"speed_limit": 0.5, "weight": 3.0}})
    backend = WholeBodyQPBackend.from_profiles((slow, fast))
    identities = backend._solver, backend._solver.solver, backend._robot
    try:
        for config in (fast, slow, fast):
            backend.activate_profile(config)
            assert backend._solver.vmax[0] == config.joint_motion["x"]["speed_limit"]
            np.testing.assert_array_equal(backend._solver.regularizer, [[3.0]])
            assert identities == (backend._solver, backend._solver.solver, backend._robot)
        execution = backend.start()
        with pytest.raises(RuntimeError, match="executing"):
            backend.activate_profile(slow)
        execution.close()
        backend.activate_profile(slow)
        with pytest.raises(ValueError, match="not admitted"):
            backend.activate_profile(replace(slow, dt=0.1))
    finally:
        backend.close()


@pytest.mark.parametrize("value", ["gpu", "sdf", "auto", None, True])
def test_invalid_geometry_backend_is_rejected(value):
    with pytest.raises(ValueError, match="geometry_backend"):
        WholeBodyQPConfig("robot.urdf", "tool", geometry_backend=value)


@pytest.mark.skipif(os.environ.get("WHOLEBODY_QP_TEST_CUDA") != "1", reason="Set WHOLEBODY_QP_TEST_CUDA=1")
def test_mission_gpu_execution_uses_supplied_geometry_and_releases_resources(tmp_path):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
    from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyProblem

    urdf = tmp_path / "robot.urdf"
    urdf.write_text('''<robot name="test"><link name="base"/>
      <link name="tool"><collision><geometry><sphere radius="0.04"/></geometry></collision></link>
      <joint name="x" type="prismatic"><parent link="base"/><child link="tool"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint></robot>''')
    config = WholeBodyQPConfig(str(urdf), "tool", geometry_backend="cuda", geometry_device="cuda:0")
    gpu = WholeBodyQPBackend(config)
    cpu = WholeBodyQPBackend(replace(config, geometry_backend="cpu", geometry_device=None))
    try:
        sessions = [backend.start() for backend in (gpu, cpu)]
        obstacle = Obstacle("captured_panel", coal.Box(.1, .1, .1),
                            pin.SE3(np.eye(3), np.array([.11, 0, 0])), np.array([-.1, 0, 0]))
        for allowed in ((), ("tool",), ()):
            obstacle.allowed_frames = frozenset(allowed)
            problem = WholeBodyProblem(np.zeros(1), pin.SE3.Identity(), (obstacle,))
            a, b = [session.step(problem) for session in sessions]
            assert a.velocity is not None and b.velocity is not None
            assert a.active_constraints == (0 if allowed else 1)
            np.testing.assert_allclose(a.velocity, b.velocity, atol=1e-6)
        math = gpu._solver.geometry_math
        sessions[0].close()
        assert not math.closed  # Cached model/GPU resources survive separate Motions.
        gpu.start().close()
    finally:
        gpu.close()
        cpu.close()
    assert math.closed and not math.buffers


@pytest.mark.parametrize('backend,device', [('cpu', 'cuda:0'), ('cuda', 'cpu'), ('cuda', 'cuda:-1'), ('cuda', False)])
def test_mission_geometry_device_validation(backend, device):
    with pytest.raises(ValueError, match='geometry_device'):
        WholeBodyQPConfig('robot.urdf', 'tool', geometry_backend=backend, geometry_device=device)


def test_qp_rejects_separate_world_filter_link():
    with pytest.raises(TypeError, match="world_filter_link"):
        WholeBodyQPConfig("robot.urdf", "tool", world_filter_link="other")
