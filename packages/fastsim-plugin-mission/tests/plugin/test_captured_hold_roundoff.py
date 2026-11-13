"""Captured hold roundoff uses a separate solver state and measured geometry."""

from __future__ import annotations

import asyncio
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest
from fastsim.control import ChunkStatus
from fastsim.plugins import PluginContractError
from fastsim_plugin_mission_test_support.solvers import model_fixture

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
from fastsim_plugin_mission.task.unisolver import (
    FrameId,
    JointState,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
)
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import solver_joint_state_sha256

from .test_curobo_profile_runtime import _configured_plugin, _profiled_pose_motion, _projection


def _catalog(names=("arm", "grip", "yaw")):
    joints = tuple(NS(authored_name=name, position_unit="m" if name == "grip" else "rad",
                      lower=-1., upper=0. if name == "grip" else 1.) for name in names)
    return NS(scene_catalog=NS(articulations=(NS(entity_id="robot", joints=joints),)))


def test_numeric_hold_state_keeps_raw_active_carrier_and_pruned_axes():
    raw = JointState("robot", FrameId.world(), ("arm", "grip", "yaw"), (2., 1.1301285e-8, 2.))
    numerical, corrections = MissionPlugin._numerical_captured_hold_state(
        _catalog(), NS(entity_id="robot"), raw, ("grip", "yaw", "pruned"), ("yaw",),
    )
    assert numerical.position == (2., 0., 2.)
    assert raw.position == (2., 1.1301285e-8, 2.)
    assert tuple(item.joint_id for item in corrections) == ("grip",)
    assert corrections[0].delta_si == -1.1301285e-8


@pytest.mark.parametrize("value", [1e-4, float("nan"), float("inf")])
def test_numeric_hold_rejects_real_excursion_and_invalid_observation(value):
    with pytest.raises(PluginContractError, match="captured hold numerical correction rejected") as caught:
        MissionPlugin._project_captured_hold_positions(
            _catalog(), NS(entity_id="robot"), {"grip": value}, ("grip",), (),
        )
    assert isinstance(caught.value.__cause__, ValueError)


def test_missing_public_bound_fields_are_rejected():
    capture = _catalog()
    del capture.scene_catalog.articulations[0].joints[1].upper
    raw = JointState("robot", FrameId.world(), ("grip",), (1.13e-8,))
    with pytest.raises(PluginContractError, match="omitted physical bound fields"):
        MissionPlugin._numerical_captured_hold_state(capture, NS(entity_id="robot"), raw, ("grip",), ())


def test_numeric_hold_alignment_composes_planar_projection_and_keeps_world_facts(monkeypatch, tmp_path):
    async def scenario():
        _plugin, _target, _lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        source = replace(solver.source, joint_ids=("base_x", "base_y", "base_yaw", "grip"))
        physical = JointState("robots.arm", FrameId("frame.world"), source.joint_ids, (1., 2., .3, 1.13e-8))
        projection = _projection(source)
        original = replace(projection.simulator_alignment, joint_state_sha256=solver_joint_state_sha256(
            physical.robot_id, physical.joint_names, physical.position,
        ))
        projection = replace(projection, simulator_alignment=original)
        rebased, captured, _anchor = MissionPlugin._rebase_curobo_planar_base(
            projection, physical, source, physical.joint_names[:3],
        )
        capture = _catalog(("grip",))
        capture.scene_catalog.articulations[0].entity_id = "robots.arm"
        numerical, corrections = MissionPlugin._numerical_captured_hold_state(
            capture, NS(entity_id="robots.arm"), captured, ("grip",), (),
        )
        corrected = MissionPlugin._bind_curobo_numerical_hold_alignment(rebased, captured, numerical, corrections)
        assert corrected.simulator_alignment is original
        assert projection.projected_alignment is None
        assert corrected.planning_alignment.link_world_poses == rebased.planning_alignment.link_world_poses
        assert corrected.planning_alignment.solver_root_world_pose == rebased.planning_alignment.solver_root_world_pose
        assert corrected.robot_root is rebased.robot_root
        assert corrected.collision_world is projection.collision_world
        assert corrected.planning_alignment.sphere_templates is original.sphere_templates
        assert corrected.planning_alignment.joint_state_sha256 == solver_joint_state_sha256(
            numerical.robot_id, numerical.joint_names, numerical.position,
        )
        with pytest.raises(PluginContractError, match="alignment source state"):
            MissionPlugin._bind_curobo_numerical_hold_alignment(
                replace(rebased, projected_alignment=replace(rebased.planning_alignment, joint_state_sha256="a" * 64)),
                captured, numerical, corrections,
            )
    asyncio.run(scenario())


@pytest.mark.parametrize("geometry_matches", [True, False])
def test_curobo_real_entry_uses_numeric_hold_for_start_goal_and_alignment(monkeypatch, tmp_path, geometry_matches):
    async def scenario():
        raw_hold = 1.1301285e-8
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch, tmp_path, gripper_position=raw_hold, locked_joints={"gripper_leader": 0.},
        )
        planning = lease.view
        gripper = next(j for j in planning.scene_catalog.articulations[0].joints
                       if j.authored_name == "gripper_leader")
        gripper.lower, gripper.upper = -.03, 0.
        original_positions = planning.scene_state.articulation_states[0].positions
        projection = _projection(solver.source)
        original_alignment = replace(projection.simulator_alignment, joint_state_sha256=solver_joint_state_sha256(
            target.entity_id, solver.source.joint_ids, (.4, .5, raw_hold),
        ))
        projection = replace(projection, simulator_alignment=original_alignment)

        async def capture_projection(*_args, **_kwargs):
            return projection

        capture_facts = solver.capture_arm_alignment_facts

        def numerical_facts(profile, request, simulation):
            facts = capture_facts(profile, request, simulation).value
            return SolverOk(replace(facts, joint_state_sha256=solver_joint_state_sha256(
                request.state.robot_id, request.state.joint_names, request.state.position,
            )))

        monkeypatch.setattr(mission_module, "capture_curobo_projection", capture_projection)
        monkeypatch.setattr(solver, "capture_arm_alignment_facts", numerical_facts)
        if not geometry_matches:
            solver.root_pose = replace(solver.root_pose, position_m=(100., 0., 0.))
        motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .6}, solver_profile="left_curobo")
        if geometry_matches:
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            request = solver.requests[0][1]
            assert request.start_state.position == (.4, .5, 0.)
            assert request.goal_state.position == (.6, .5, 0.)
            assert request.posture.goals[0].position == (.6, .5, 0.)
            assert "gripper_leader" in request.posture.held_joints
            assert dict(solver.lock_updates[0])["gripper_leader"] == 0.
            assert plugin._motion_hold_captures["left_curobo", target.entity_id]["gripper_leader"] == 0.
        else:
            with pytest.raises(PluginContractError, match="fixed acceptance thresholds"):
                await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert not solver.requests
            assert not plugin._session.submissions
        assert planning.scene_state.articulation_states[0].positions == original_positions
        assert projection.simulator_alignment is original_alignment
        assert projection.projected_alignment is None
        alignment_request, compared = solver.alignment_requests[0][1:]
        assert alignment_request.state.position[-1] == 0.
        assert compared.link_world_poses == original_alignment.link_world_poses
        events = [payload for topic, payload in plugin._events.events if topic == "mission.captured_hold.roundoff"]
        assert len(events) == 1
        event = events[0]
        assert event["capture_id"] == planning.capture_id
        assert event["captured_joint_state_sha256"] != event["numerical_joint_state_sha256"]
        assert event["captured_locked_state_sha256"] != event["numerical_locked_state_sha256"]
        assert event["corrections"][0]["original_position"] == raw_hold
        assert event["corrections"][0]["corrected_position"] == 0.
        assert event["physical_state_changed"] is False
    asyncio.run(scenario())


def test_curobo_capture_rejects_real_hold_excursion_before_configuration(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch, tmp_path, gripper_position=1e-4, locked_joints={"gripper_leader": 0.},
        )
        gripper = next(j for j in lease.view.scene_catalog.articulations[0].joints
                       if j.authored_name == "gripper_leader")
        gripper.lower, gripper.upper = -.03, 0.
        with pytest.raises(PluginContractError, match="numerical correction budget: gripper_leader"):
            plugin._captured_locked_joint_evidence(lease.view, target, "left_curobo", True)
        assert not solver.lock_updates
        assert not plugin._motion_hold_captures
    asyncio.run(scenario())


def test_lula_real_entry_binds_the_same_numeric_hold_to_configuration_and_request(monkeypatch, tmp_path):
    async def scenario():
        raw_hold = 1.1301285e-8
        plugin, target, lease, _service, _old_solver = await _configured_plugin(
            monkeypatch, tmp_path, arm_positions=(.4, raw_hold),
        )
        planning = lease.view
        planning.profile = "static"
        held = next(j for j in planning.scene_catalog.articulations[0].joints if j.authored_name == "joint2")
        held.lower, held.upper = -.03, 0.
        model, numeric = model_fixture(locks=("joint2",))
        plugin._solver_configuration = NS(solvers=(NS(
            key="lula", robot_model=model, motion=numeric, robot_reference_link="base_link",
        ),))
        configurations, requests, paths = [], [], []

        def configure(profile, configuration):
            assert profile == "lula"
            configurations.append(configuration)
            return SolverOk(None)

        def plan(profile, request):
            assert profile == "lula"
            requests.append(request)
            return SolverOk(MotionPlanResult(
                PlanStatus.SUCCESS, JointTrajectory(request.start_state.frame_id, request.start_state.joint_names,
                                                   (request.start_state.position, (.6, 0.)), dt=.1),
                selected_goal_index=0,
                diagnostics={"generator": "CapturedKinematics+LulaCSpace", "collision_checked": False},
            ))

        plugin._solver_session = NS(configure_motion=configure, apply_arm_context=lambda *_: SolverOk(None),
                                    plan_to_pose=plan)
        monkeypatch.setattr(plugin, "_aligned_lula_robot_root", lambda _session, _profile, view, role, state, _link:
                            plugin._captured_lula_robot_root(view, role, state.frame_id, robot_root_frame=None))
        live = NS(descriptor=target.descriptor, actor=target.actor, group=target.group, entity_id=target.entity_id,
                  joint_ids=target.joint_ids, positions=(.4, raw_hold), position_units=target.position_units,
                  lower_limits=(-1., -.03), upper_limits=(1., 0.))
        source = NS(closed=False, view=NS(planning=planning, target=lambda *_: live))

        async def close():
            source.closed = True

        source.close = close

        async def capture(*_args, **_kwargs):
            return source

        async def control(path, **_kwargs):
            paths.append(path)
            return NS(ok=True, raw=NS(terminal=NS(status=ChunkStatus.SUCCEEDED,
                      reason_code="control.controller_converged", final_observation=planning.observation_ref,
                      planned_frames=len(path), applied_frames=len(path), applied_batches=1)))

        client = NS(capture=capture, control=NS(joints=control))
        motion = replace(_profiled_pose_motion("lift"), solver_profile="lula")
        result = await plugin._submit_lula_arm_bounded(
            client=client, target=target, motion=motion, ordinal=1,
            pose_candidates=motion.target.pose.data, grasp_collision_entity_id=None,
        )
        assert configurations[0].held_positions == {"joint2": 0.}
        assert configurations[0].position_bounds["joint2"] == (-.03, 0.)
        assert requests[0].start_state.position == (.4, 0.)
        assert all(row[1] == 0. for row in paths[0])
        assert live.positions == (.4, raw_hold)
        assert source.closed
        assert result.postprocess_payload["captured_start_recovery_intervals"] == 0
        events = [payload for topic, payload in plugin._events.events if topic == "mission.captured_hold.roundoff"]
        assert len(events) == 1 and events[0]["backend"] == "lula"
    asyncio.run(scenario())
