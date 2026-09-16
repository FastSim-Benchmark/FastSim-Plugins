import math
from types import SimpleNamespace

import pytest
import torch

from fastsim_plugin_mission.task.unisolver.arm import FkRequest
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


@pytest.mark.parametrize("separation", [0.0, 0.000005])
@pytest.mark.parametrize("corrupt", [0.0, 0.01, float("nan")])
def test_overlapping_spheres_keep_authored_identity(monkeypatch, separation, corrupt):
    backend = CuroboBackend(CuroboConfig(robot_config={"robot_cfg": {"kinematics": {
        "cspace": {"joint_names": ["arm"]},
        "collision_spheres": {"finger": [
            {"center": [0.0, 0.0, 0.0], "radius": 0.04},
            {"center": [separation, 0.0, 0.0], "radius": 0.04},
        ]},
    }}}))
    # Native allocation order need not equal authored link order. Include an
    # inactive attachment slot and two indistinguishable/near-identical spheres.
    params = SimpleNamespace(get_sphere_index_from_link_name=lambda _name: torch.tensor([1, 2]))
    model = SimpleNamespace(
        config=SimpleNamespace(kinematics_config=params),
        get_link_poses=lambda *_args: SimpleNamespace(
            position=torch.zeros((1, 1, 3)),
            quaternion=torch.tensor([[[1.0, 0.0, 0.0, 0.0]]]),
        ),
    )
    result = SimpleNamespace(robot_spheres=torch.tensor([
        [0.0, 0.0, 0.0, -1.0],
        [corrupt, 0.0, 0.0, 0.04],
        [separation, 0.0, 0.0, 0.04],
    ]))
    monkeypatch.setattr(backend, "_compute_native_kinematics", lambda _state: (
        None, model, result, SimpleNamespace(position=torch.zeros((1, 1))),
    ))
    request = FkRequest(JointState("robot", FrameId.world(), ("arm",), (0.0,)))
    try:
        if not math.isfinite(corrupt):
            with pytest.raises(ValueError, match="finite"):
                backend.compute_collision_spheres(request)
        elif corrupt:
            with pytest.raises(ConfigurationError, match="differs from authored sphere finger/sphere_0"):
                backend.compute_collision_spheres(request)
        else:
            spheres = backend.compute_collision_spheres(request)
            assert tuple(s.sphere_id for s in spheres) == ("finger/sphere_0", "finger/sphere_1")
            assert spheres[1].center[0] == pytest.approx(separation)
    finally:
        backend.close()
