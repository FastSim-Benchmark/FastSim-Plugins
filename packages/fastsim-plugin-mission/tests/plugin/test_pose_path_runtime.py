import asyncio
from dataclasses import replace

import pytest
from fastsim.control import CompletionPolicy

from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.unisolver import JointTrajectory, MotionPlanResult, Ok, PlanStatus
from fastsim_plugin_mission.task.unisolver.arm.pose_path import PosePathExecution

from ..task.test_pose_path_motion import document
from .test_curobo_profile_runtime import _configured_plugin


def motion():
    value = document()
    value.update(arm="arm", solver_profile="left_curobo")
    return decode_motion(value, "$.motion")


@pytest.mark.parametrize("displacement", [0.0, 1e-6, 0.25])
def test_mpc_segment_uses_sealed_submission_without_interior_settlement(monkeypatch, tmp_path, displacement):
    async def run():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        path = PosePathExecution(
            position_tolerance_m=0.005, orientation_tolerance_rad=0.05,
            terminal_joint_velocity_tolerance=0.01, max_steps=10, command_dt=0.1,
        )

        endpoints = []

        def step(profile, request, execution):
            assert execution is path
            execution.steps += 1
            state = request.start_state
            endpoint = tuple(value + displacement for value in state.position)
            endpoints.append(endpoint)
            return Ok(MotionPlanResult(
                PlanStatus.SUCCESS,
                JointTrajectory(state.frame_id, state.joint_names, (state.position, endpoint), dt=0.1),
                diagnostics={"path_done": False, "waypoint_index": 0},
            ))

        solver.step_pose_path = step
        selected = motion()
        outcome = await plugin._submit_profiled_arm_bounded(
            target=target, motion=selected, ordinal=1,
            pose_candidates=selected.target.pose.data, path_execution=path,
        )
        assert outcome.positions == endpoints[0]
        assert outcome.postprocess_payload["solver_operation"] == "step_pose_path"
        chunk, seal = plugin._session.submissions[0]
        assert chunk.execution.completion is CompletionPolicy.ALL_FRAMES_APPLIED
        assert seal is not None
        assert lease.closed

    asyncio.run(run())


@pytest.mark.parametrize("cancel", [False, True])
def test_whole_path_retains_execution_and_closes_on_terminal(monkeypatch, tmp_path, cancel):
    async def run():
        plugin, target, *_ = await _configured_plugin(monkeypatch, tmp_path)
        plugin._solver_backends = {"left_curobo": "curobo"}
        selected = motion()
        backend = plugin._solver_configuration.solvers[0]
        plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(
            replace(backend, config=replace(backend.config, interpolation_dt=0.1)),
        ))
        executions = []
        started = asyncio.Event()
        blocked = asyncio.Event()

        async def submit(**kwargs):
            execution = kwargs["path_execution"]
            executions.append(execution)
            started.set()
            if cancel:
                await blocked.wait()
            execution.steps += 1
            execution.done = execution.steps == 2
            return "outcome"

        plugin._submit_profiled_arm_bounded = submit
        task = asyncio.create_task(plugin._submit_pose_path_bounded(target=target, motion=selected, ordinal=1))
        await started.wait()
        if cancel:
            task.cancel()
            with pytest.raises(asyncio.CancelledError):
                await task
        else:
            assert await task == "outcome"
            assert executions[0] is executions[1]
        assert executions[0]._closed

    asyncio.run(run())
