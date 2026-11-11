"""Exercise capture ownership and fallback with the actual continuation producer."""

import asyncio
from contextlib import AsyncExitStack
from types import SimpleNamespace as NS

import numpy as np
import pytest


@pytest.mark.parametrize("mode", ["join", "late", "collision", "capture_failure"])
def test_continuation_lifecycle_closes_leases_and_retains_checked_predecessor(tmp_path, monkeypatch, mode):
    import fastsim.control as control
    import pinocchio as pin
    from fastsim_wholebody_qp import RobotModel

    from fastsim_plugin_mission import _continuation_geometry as geometry
    from fastsim_plugin_mission._single_door_continuation import run_single_door_continuation
    from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand

    urdf = tmp_path / "test.urdf"
    urdf.write_text(
        """<robot name="test"><link name="base"/><link name="tool"><collision><geometry><sphere radius="0.05"/></geometry></collision></link><joint name="slide" type="prismatic"><parent link="base"/><child link="tool"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>"""
    )
    robot = RobotModel(str(urdf), "tool")
    h = NS(events=[], closed=[], captures=0, accepted=0, submitted=[], tick=1, checks=0, refs={"slide": 0.0})
    monkeypatch.setattr(control, "ControlChunk", lambda **kw: NS(**kw))

    def validate(planner, *args):
        h.checks += 1
        planner._continuation_collision_detail = None
        return ("scene_collision" if mode == "collision" and h.checks == 2 else None), 1

    monkeypatch.setattr(geometry, "validate_samples", validate)
    descriptor = NS(max_command_rate_hz=30.0)
    target = NS(
        descriptor=descriptor,
        entity_id="robot",
        group="arm",
        controller_id="joint.passthrough@1",
        command_space_id="joint.position@1",
        joint_ids=("slide",),
        position_units=("m",),
    )
    execution = NS(
        single_grasp_tracking=True,
        robot=robot,
        _prepared_solver=NS(),
        _initial_command_positions={"slide": 0.0},
        _passive_joints=(),
        _held_positions={},
        command_q=robot.configuration({"slide": 0.0}),
        goal=NS(direction=1.0),
        diagnostics={},
    )
    history = NS(v=np.zeros(1))
    execution.solver = NS(solver=NS(vmax=np.ones(1)), restore_command_history=lambda v: setattr(history, "v", v.copy()))
    execution._checkpoint_single_command = lambda: NS(q=execution.command_q.copy(), v=history.v.copy())

    def restore(cp):
        execution.command_q = cp.q.copy()
        history.v = cp.v.copy()
        h.events.append("restore")

    execution._restore_single_command = restore
    execution._captured_model_positions = lambda state: (state.positions, None)
    execution._command_positions = lambda q, state: robot.positions(q)

    def step(state, *, close_on_done):
        assert not close_on_done
        done = h.accepted >= 2
        if not done:
            execution.command_q = pin.integrate(robot.model, execution.command_q, np.array([0.01]))
        execution.diagnostics = {"sim_time_s": state.timestamp}
        return WholeBodyCommand(robot.positions(execution.command_q), done, 0.1, 0.1, 0.0, None)

    execution.step = step

    def state(view):
        return NS(
            positions=dict(h.refs),
            timestamp=h.tick / 60,
            measured_angle=0.1,
            world_from_model=pin.SE3.Identity(),
            hinge_axis=np.array([0.0, 0.0, 1.0]),
            hinge_pose=pin.SE3.Identity(),
            obstacles=(),
        )

    def validation():
        return NS(
            validated_at=NS(
                run_id="run", generation=1, plan_digest="plan", targets=(descriptor,), observation_ref=None
            ),
            result=NS(dependency=None),
            submission=object(),
            provenance_details={},
        )

    async def capture(*, resources, **kwargs):
        h.captures += 1
        number = h.captures
        resources.callback(h.closed.append, number)
        await asyncio.sleep(0)
        if mode == "capture_failure":
            raise RuntimeError("capture failed")
        return validation()

    async def retained(label, fn, *args):
        await asyncio.sleep(0)
        try:
            return fn(*args)
        except RuntimeError as error:
            # Plugin supervisors treat any escaping worker exception as fatal.
            if type(error).__name__ == "_ContinuationRejected":
                pytest.fail("an expected rejection escaped the numerical worker")
            raise

    class Submission:
        def __init__(self, chunk):
            self.chunk = chunk
            self.execution = self
            self.done = False
            self.result = None

        async def wait_admitted_async(self, timeout):
            pass

        async def wait_for_applied_frames_async(self, n, timeout):
            await asyncio.sleep(0)
            if mode == "late" and len(h.submitted) == 2:
                self.done = True
                self.result = NS(
                    status=control.ChunkStatus.EXPIRED,
                    applied_frames=0,
                    planned_frames=len(self.chunk.tracks[0].frames),
                )
                return NS(applied_frames=0)
            start = self.chunk.timing.start_sim_time_s
            self.started_tick = h.tick if start is None else round(start * 60)
            h.tick = self.started_tick
            h.accepted += 1
            if self.chunk.continuation_of:
                old = h.submitted[-2]
                old.done = True
                old.result = NS(status=control.ChunkStatus.PREEMPTED, diagnostics={"by_chunk_id": self.chunk.chunk_id})
                old_frames = old.chunk.tracks[0].frames
                new_frames = self.chunk.tracks[0].frames
                np.testing.assert_allclose(new_frames[0].values, old_frames[6].values, atol=1e-12)
                np.testing.assert_allclose(
                    np.subtract(new_frames[1].values, new_frames[0].values),
                    np.subtract(old_frames[6].values, old_frames[5].values),
                    atol=1e-12,
                )
            return NS(applied_frames=1, started_tick=self.started_tick)

        async def wait_result_async(self, timeout):
            if self.result is None:
                self.done = True
                frames = self.chunk.tracks[0].frames
                h.tick = self.started_tick + round(frames[-1].time_from_start_s * 60)
                h.refs = dict(zip(frames[-1].axes, frames[-1].values))
                self.result = NS(
                    status=control.ChunkStatus.SUCCEEDED, applied_frames=len(frames), planned_frames=len(frames)
                )
            return self.result

    async def submit(chunk, **kwargs):
        s = Submission(chunk)
        h.submitted.append(s)
        return s

    async def cancel(session, submission):
        submission.done = True
        h.events.append("cancel")

    host = NS(
        _physical_joint_clock=lambda: NS(physics_hz=60.0, rate_policy="exact"),
        _external_door_release=lambda m: None,
        _run_id="run",
        _plan_digest="plan",
        _pose_entity_ids={"door": "door"},
        _motion_timeout_s=1.0,
        _capture_wholebody_step=capture,
        _validate_tree_holds=lambda *a: None,
        _run_retained_thread=retained,
        _publish=lambda name, payload: h.events.append(name),
        _cancel_and_drain_submission=cancel,
        _control_references=NS(record=lambda *a: None, invalidate=lambda *a: None),
    )
    session = NS(session_id="session", submit=submit)
    host._session = session
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

    config = WholeBodyQPConfig(
        str(urdf), "tool", dt=0.1, pipelined_execution=True, continuation_horizon_s=0.1, alignment_tolerance_m=0.1
    )

    async def run():
        resources = AsyncExitStack()
        resources.callback(h.closed.append, 0)
        return await run_single_door_continuation(
            host,
            execution=execution,
            capture=NS(physical_positions=dict, state=state),
            target=target,
            motion=NS(
                name="door",
                ee="tool",
                secondary_ee=None,
                solver_profile="qp",
                door=NS(object="door", target_angle_rad=1.0),
            ),
            declaration=NS(motion=NS(lock_joints=())),
            config=config,
            session=session,
            ordinal=1,
            attempt=0,
            initial_revalidation=validation(),
            initial_state=state(None),
            initial_resources=resources,
            step_budget=12,
            collision_exempt_entities=(),
        )

    if mode == "capture_failure":
        with pytest.raises(RuntimeError, match="capture failed"):
            asyncio.run(run())
        assert "cancel" in h.events
    else:
        asyncio.run(run())
        assert h.accepted == 2
        if mode == "join":
            assert "mission.revolute_door.continuation_join" in h.events
        else:
            assert "mission.revolute_door.continuation_fallback" in h.events and "restore" in h.events
    assert sorted(h.closed) == list(range(h.captures + 1))
    assert all(s.done for s in h.submitted)
