"""Solver windows remain local after navigation while control keeps physical joints."""

import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission._wholebody_fastsim import WholeBodyCapture
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.unisolver import FrameId, JointState, JointTrajectory

from .test_curobo_profile_runtime import _configured_plugin

BASE = ("base_x", "base_y", "base_yaw")


def test_xy_motion_observes_complete_carrier_history(monkeypatch, tmp_path):
    from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
    async def run():
        plugin, target, _lease, _service, _solver = await _configured_plugin(
            monkeypatch, tmp_path, locked_joints={"base_yaw": 0.}, carrier_position=(3., 4., .4))
        declaration = plugin._solver_configuration.solvers[0]
        model = replace(declaration.robot_model, joint_names=(*BASE, "joint1", "joint2"), planar_joints=BASE)
        plugin._solver_configuration = replace(plugin._solver_configuration,
            solvers=(replace(declaration, robot_model=model),))
        plugin._blueprint_scene_query = object()
        plugin._carrier_observations = object()
        calls = []
        class History:
            def __init__(self, _scene, _entity, names, _timeout, *, observations):
                assert names == BASE and observations is plugin._carrier_observations
            async def start(self):
                calls.append('start')
            async def close(self):
                calls.append('close')
        async def submit(**kwargs):
            assert isinstance(kwargs['carrier_history'], History)
            calls.append('submit')
        monkeypatch.setattr(mission_module, 'CarrierSceneHistory', History)
        monkeypatch.setattr(plugin, '_submit_profiled_arm_observed', submit)
        motion = JointMotion('xy', MotionKind.JOINTS, 'arm', {'joint1': .6}, solver_profile=declaration.key)
        try:
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert calls == ['start', 'submit', 'close']
        finally:
            plugin._session = plugin._solver_session = None
            await plugin.close()
    asyncio.run(run())


@pytest.mark.parametrize("yaw_drift, accepted", [(0.0, True), (1.e-6, True), (2.e-5, False)])
def test_xy_solver_trajectory_retains_captured_yaw(yaw_drift, accepted):
    start = JointState("robot", FrameId.world(), (*BASE, "arm"), (0., 0., 0., .7))
    trajectory = JointTrajectory(start.frame_id, start.joint_names,
        (start.position, (.1, .2, yaw_drift, .8), (.2, .3, 0., .9)), dt=.1)
    target = SimpleNamespace(position_units=("m", "m", "rad", "rad"))
    def validate():
        MissionPlugin._validate_profiled_arm_trajectory(trajectory, target=target, start=start,
            goal=None, solver_profile="xy", planned_carrier_joint_ids=BASE,
            locked_joint_ids=("base_yaw",), tolerance=1.e-5)
    if accepted:
        validate()
        restored = MissionPlugin._restore_planar_base_trajectory(trajectory, (3., 4., math.pi/2))
        assert restored.position[-1] == pytest.approx((2.7, 4.2, math.pi/2, .9))
    else:
        with pytest.raises(PluginContractError, match="moves locked joint 'base_yaw'"):
            validate()


def test_one_solver_switches_motion_locks_without_reusing_the_previous_capture(monkeypatch, tmp_path):
    from fastsim_plugin_mission.task.motions import JointMotion, MotionConstraints, MotionKind

    async def run():
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch, tmp_path, carrier_position=(3, 4.54, .4), locked_joints=dict.fromkeys(BASE, 0.0),
        )
        declaration = plugin._solver_configuration.solvers[0]
        model = replace(declaration.robot_model, joint_names=(*BASE, "joint1", "joint2"), planar_joints=BASE)
        plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(replace(
            declaration, robot_model=model,
        ),))
        motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .5}, solver_profile=declaration.key)
        try:
            for locks in ([], list(BASE), []):
                selected = plugin._motion_solver(replace(motion, constraints=MotionConstraints({"lock_joints": locks})))
                c0 = plugin._captured_locked_joint_evidence(lease.view, target, declaration.key, True, selected.motion)
                c1 = plugin._captured_locked_joint_evidence(lease.view, target, declaration.key, False, selected.motion)
                assert c0.joint_ids == c1.joint_ids == tuple(sorted(locks))
                assert dict(solver.locked_joint_positions) == dict.fromkeys(locks, 0.0)
                assert selected.config is declaration.config
                if locks:
                    assert dict(zip(c0.joint_ids, c0.positions, strict=True)) == {
                        "base_x": 3, "base_y": 4.54, "base_yaw": .4,
                    }
            assert plugin._solver_configuration.solvers[0].motion is declaration.motion
        finally:
            plugin._session = plugin._solver_session = None
            await plugin.close()

    asyncio.run(run())


def test_arm_local_capture_and_physical_trajectory_round_trip():
    state = JointState("robot", FrameId.world(), (*BASE, "arm"), (3, 4.54, math.pi / 2, 0.7),
                       velocity=(0.2, 0.1, 0, 0.3), acceleration=(0.1, 0.2, 0, 0.4), revision=17)
    local, anchor = MissionPlugin._rebase_arm_joint_state(state, BASE)
    assert local.position == (0, 0, 0, 0.7)
    assert local.velocity == pytest.approx((0.1, -0.2, 0, 0.3))
    assert local.revision == 17 and local.joint_names == state.joint_names
    restored = MissionPlugin._restore_planar_base_trajectory(JointTrajectory(
        state.frame_id, state.joint_names, (local.position, (0.1, 0, 0, 0.8)),
        velocity=(local.velocity, local.velocity), acceleration=(local.acceleration, local.acceleration), dt=0.1,
    ), anchor)
    assert restored.position[0] == pytest.approx(state.position)
    assert restored.position[1] == pytest.approx((3, 4.64, math.pi / 2, 0.8))
    assert restored.velocity[0] == pytest.approx(state.velocity)
    assert restored.acceleration[0] == pytest.approx(state.acceleration)
    assert MissionPlugin._rebase_arm_joint_state(state, ()) == (state, None)
    with pytest.raises(PluginContractError, match="prefix"):
        MissionPlugin._rebase_arm_joint_state(state, tuple(reversed(BASE)))


@pytest.mark.parametrize("locks", [BASE, ("base_yaw",)])
def test_curobo_base_keeps_physical_evidence_and_zero_solver_holds(monkeypatch, tmp_path, locks):
    async def run():
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch, tmp_path, carrier_position=(3, 4.54, 0.4), locked_joints=dict.fromkeys(locks, 0.0),
        )
        declaration = plugin._solver_configuration.solvers[0]
        model = replace(declaration.robot_model, joint_names=(*BASE, "joint1", "joint2"), planar_joints=BASE)
        plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(replace(
            declaration, robot_model=model,
        ),))
        try:
            assert plugin._planned_carrier_for(declaration.key, target) == ()
            assert plugin._solver_carrier_for(declaration.key, target) == BASE
            assert plugin._controlled_carrier_for(declaration.key, target, locks) == (() if locks == BASE else BASE)
            evidence = plugin._captured_locked_joint_evidence(lease.view, target, declaration.key, True)
            physical = dict(zip(evidence.joint_ids, evidence.positions, strict=True))
            assert physical == {k: v for k, v in zip(BASE, (3, 4.54, .4), strict=True) if k in locks}
            assert dict(solver.locked_joint_positions) == dict.fromkeys(locks, 0.0)
            assert plugin._motion_hold_captures[declaration.key, target.entity_id] == physical
        finally:
            # These two services are non-owning test doubles without lifecycle methods.
            plugin._session = plugin._solver_session = None
            await plugin.close()

    asyncio.run(run())


def test_qp_base_anchor_is_fixed_during_motion_and_refreshed_for_the_next():
    capture = object.__new__(WholeBodyCapture)
    capture.robot_entity, capture.door_entity = "robot", "door"
    motion = SimpleNamespace(robot_collision_exempt_objects=())
    capture.begin_motion(motion, BASE)
    physical = {"base_x": 3, "base_y": 4.54, "base_yaw": math.pi / 2, "arm": 0.7}
    with pytest.raises(PluginContractError, match="captured planar anchor"):
        capture.physical_positions(physical)
    local = capture.solver_positions(physical)
    assert local == {"base_x": 0, "base_y": 0, "base_yaw": 0, "arm": 0.7}
    after = {**physical, "base_y": 4.64}
    assert capture.solver_positions(after)["base_x"] == pytest.approx(0.1)
    assert capture.physical_positions(local) == pytest.approx(physical)
    assert capture.physical_positions(capture.solver_positions(after)) == pytest.approx(after)
    capture.begin_motion(motion, BASE)
    assert capture.solver_positions(after)["base_x"] == 0
    capture.begin_motion(motion, ())
    assert capture.solver_positions(after) == capture.physical_positions(after) == after
