from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.unisolver.arm import JointHoldLayout
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


@pytest.mark.parametrize("held,modeled", [
    ((), ()),
    (("slider", "follower"), ("follower",)),
    (("left_finger", "right_finger"), ("left_finger", "right_finger")),
    (("thumb", "index", "middle"), ("thumb", "index", "middle")),
])
def test_layout_projects_complete_physical_state(held, modeled):
    layout = JointHoldLayout(("arm",), held, modeled)
    captured = tuple((name, index * 0.1) for index, name in enumerate(held))
    assert layout.project(captured) == tuple(sorted((n, v) for n, v in captured if n in modeled))


@pytest.mark.parametrize("active,held,modeled", [
    (("arm",), ("arm",), ("arm",)),
    ((), ("finger",), ("unknown",)),
    ((), ("finger", "finger"), ()),
    ((), ("",), ()),
])
def test_layout_rejects_invalid_partition(active, held, modeled):
    with pytest.raises(ValueError):
        JointHoldLayout(active, held, modeled)


@pytest.mark.parametrize("positions", [(), (("other", 0.0),),
    (("finger", 0.0), ("finger", 0.0)), (("finger", float("nan")),),
    (("finger", float("inf")),), (("finger", True),)])
def test_capture_rejects_incomplete_duplicate_or_invalid_state(positions):
    with pytest.raises(ValueError):
        JointHoldLayout(("arm",), ("finger",), ()).project(positions)


def test_pruned_joint_state_is_attested_without_native_rebuild():
    config = CuroboConfig(robot_config={"robot_cfg": {"kinematics": {
        "cspace": {"joint_names": ["arm"]}, "lock_joints": {},
    }}}, physical_hold_positions={"slider": 0.0, "follower": 0.0})
    backend = CuroboBackend(config)
    try:
        assert backend.joint_hold_layout.modeled_hold_names == ()
        captured = (("follower", 0.4), ("slider", -0.019))
        assert backend.apply_locked_joint_positions(captured)
        assert backend.locked_joint_positions == captured
        assert backend.locked_joints == {}
        assert not backend.apply_locked_joint_positions(captured)
        assert backend.apply_locked_joint_positions((("follower", 0.2), ("slider", -0.01)))
        with pytest.raises(ConfigurationError, match="configured name set"):
            backend.apply_locked_joint_positions((("slider", 0.0),))
        assert backend.locked_joint_positions == (("follower", 0.2), ("slider", -0.01))
    finally:
        backend.close()
    with pytest.raises(ValueError, match="finite"):
        replace(config, physical_hold_positions={"slider": float("nan")})


def test_active_coordinate_cannot_be_captured_as_physical_hold():
    backend = CuroboBackend(CuroboConfig(robot_config={"robot_cfg": {"kinematics": {
        "cspace": {"joint_names": ["finger"]}, "lock_joints": {},
    }}}, physical_hold_positions={"finger": 0.0}))
    try:
        with pytest.raises(ValueError, match="active joints"):
            backend.apply_locked_joint_positions((("finger", 0.0),))
    finally:
        backend.close()


def test_native_projection_excludes_pruned_joints_and_failure_preserves_evidence(monkeypatch):
    backend = CuroboBackend(CuroboConfig(robot_config={"robot_cfg": {"kinematics": {
        "cspace": {"joint_names": ["arm"]}, "lock_joints": {"finger": 0.0},
    }}}, physical_hold_positions={"finger": 0.0, "linkage": 0.0}))
    calls = []

    def reject(positions):
        calls.append(positions)
        raise RuntimeError("native update failed")

    monkeypatch.setattr(backend, "_apply_modeled_locked_joint_positions", reject)
    try:
        with pytest.raises(RuntimeError, match="native update failed"):
            backend.apply_locked_joint_positions((("finger", 0.2), ("linkage", 0.4)))
        assert calls == [(("finger", 0.2),)]
        assert backend.locked_joint_positions == (("finger", 0.0), ("linkage", 0.0))
    finally:
        backend.close()
