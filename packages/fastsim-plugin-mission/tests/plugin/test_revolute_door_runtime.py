import asyncio
import math
from contextlib import AsyncExitStack
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.control import CompletionPolicy
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.solver.models import TaskSolverBackend, TaskSolverConfiguration, TaskSolverRole
from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile
from fastsim_plugin_mission.task.unisolver import Ok
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyState

from ..task.test_revolute_door_motion import document, secondary_document
from .test_curobo_profile_runtime import _configured_plugin


@pytest.mark.parametrize("stage", ["prepare", "revalidate"])
@pytest.mark.parametrize("failure", ["transient", "exhausted", "reset", "cancelled", "close"])
def test_wholebody_recaptures_before_solving_and_closes_each_attempt(monkeypatch, stage, failure):
    async def run():
        monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 2)
        plugin = object.__new__(mission_module.MissionPlugin)
        plugin._session = SimpleNamespace(session_id="session")
        plugin._motion_timeout_s = 1.0
        leases = []
        valid_closed = []

        class Lease:
            closed = False

            async def close(self):
                self.closed = True
                if failure == "close":
                    raise RuntimeError("resource close failed")

            async def revalidate(self, **kwargs):
                assert kwargs["expected_motion_entities"] == ("door", "robot")
                if stage == "revalidate":
                    fail()

                async def close():
                    valid_closed.append(True)

                return SimpleNamespace(close=close)

        def fail():
            if failure == "cancelled":
                raise asyncio.CancelledError
            if failure != "transient" or len(leases) == 1:
                code = "CAPTURE_RESET" if failure == "reset" else "CAPTURE_STALE"
                raise mission_module.PlanningCaptureError(code, "changed")

        async def acquire(**kwargs):
            assert kwargs["geometry"] is True
            assert all(lease.closed for lease in leases)
            lease = Lease()
            leases.append(lease)
            return lease

        async def prepare(lease):
            assert lease is leases[-1]
            if stage == "prepare":
                fail()

        plugin._planning = SimpleNamespace(capture=acquire)
        capture = SimpleNamespace(prepare=prepare)
        async with AsyncExitStack() as resources:
            if failure == "transient":
                await plugin._capture_wholebody_step(
                    capture=capture, target_entity_id="robot", door_entity_id="door", resources=resources,
                )
                assert len(leases) == 2 and not leases[-1].closed and not valid_closed
            else:
                expected = (asyncio.CancelledError if failure == "cancelled" else
                            RuntimeError if failure == "close" else mission_module.PlanningCaptureError)
                with pytest.raises(expected):
                    await plugin._capture_wholebody_step(
                        capture=capture, target_entity_id="robot", door_entity_id="door", resources=resources,
                    )
                assert len(leases) == (3 if failure == "exhausted" else 1)
        assert all(lease.closed for lease in leases)
        assert bool(valid_closed) == (failure == "transient")

    asyncio.run(run())


@pytest.mark.parametrize("outcome,mode", [
    (outcome, mode) for outcome in ("complete", "reject", "budget", "stale-start")
    for mode in ("single", "secondary", "handoff")
] + [("incremental-release", "handoff")])
@pytest.mark.parametrize("with_reference", [False, True])
def test_wholebody_uses_revalidated_state_atomic_seal_and_angle_completion(
    monkeypatch, tmp_path, outcome, mode, with_reference,
):
    secondary, handoff = mode != "single", mode == "handoff"
    async def run():
        plugin, target, lease, _service, _solver = await _configured_plugin(monkeypatch, tmp_path)
        incremental = outcome == "incremental-release"
        plugin._motion_timeout_s = 0.3 if incremental else 0.1
        observed = []
        lease.revalidation.validated_at.targets = (target.descriptor,)
        initial_reference = dict(zip(target.joint_ids, target.positions, strict=True))
        if with_reference:
            from .test_control_references import chunk as reference_chunk
            from .test_control_references import result as reference_result
            view = lease.revalidation.validated_at
            for name, value in initial_reference.items():
                c = reference_chunk(axis=name, value=value + 0.001,
                                    generation=view.generation, session=plugin._session.session_id)
                c.run_id = view.run_id
                c.tracks[0].resource.entity_id.value = target.entity_id
                plugin._control_references.record(c, reference_result())
            initial_reference = {name: value + 0.001 for name, value in initial_reference.items()}

        class Capture:
            robot = None
            def begin_motion(self, motion, planar_joints):
                assert not planar_joints

            def physical_positions(self, positions):
                return positions

            def solver_positions(self, positions):
                return positions

            def __init__(self, config, motion, robot_entity, door_entity, reference_link):
                assert reference_link == "base"
                assert not hasattr(config, "reference_link")

            async def prepare(self, source):
                assert source is lease

            def state(self, view):
                assert view is lease.revalidation.validated_at
                observed.append(view.capture_id)
                if handoff:
                    angle = 0 if len(observed) == 1 else math.pi / 2
                    view.scene_state = SimpleNamespace(link_states=(SimpleNamespace(
                        link_id="panel-id", pose=SimpleNamespace(frame_id="world",
                            xyz_m=(0 if len(observed) == 1 else 2, 0, 0),
                            quat_xyzw=(0, 0, math.sin(angle / 2), math.cos(angle / 2))),
                    ),))
                return WholeBodyState(
                    dict(zip(target.joint_ids, target.positions, strict=True)), 0, 0, None, None, None, None, (),
                )

        class Execution:
            steps = 0
            closed = False
            def __init__(self):
                self.diagnostics = {}
                self.handoff = SimpleNamespace(release_targets={})

            def step(self, state):
                self.steps += 1
                if secondary and self.steps == 1:
                    expected = (1, 0.3, 0) if handoff and len(observed) > 1 else (0.3, 1, 0)
                    assert state.secondary_goals[0].position == pytest.approx(expected)
                elif handoff:
                    assert state.secondary_goals[0].position == pytest.approx((1, 0.3, 0))
                else:
                    assert not state.secondary_goals  # Resolve once at Motion start.
                if outcome == "reject":
                    raise RuntimeError("wholebody QP rejected: primal infeasible")
                if incremental:
                    self.handoff.release_targets = {"grip": self.steps * .0005} if self.steps <= 2 else {}
                    return WholeBodyCommand(state.positions, self.steps == 4, 0.8, 0.05, 0.0, 0.4,
                                            phase="release" if self.steps <= 2 else "push")
                return WholeBodyCommand(state.positions, self.steps == 2 and outcome in {"complete", "stale-start"},
                                        0.8 if self.steps == 2 else 0.0, 0.05, 0.0, 0.4)

            def close(self):
                self.closed = True

        execution = Execution()
        def start():
            assert len(configurations) == 1 or outcome == "stale-start"
            if outcome == "stale-start":
                execution.steps = 0
                execution.closed = False
            return execution
        backend = SimpleNamespace(start=start)
        configurations = []
        plugin._solver_session = SimpleNamespace(
            wholebody_backend=lambda _key: Ok(backend),
            configure_motion=lambda key, numeric: (configurations.append((key, numeric)), Ok(None))[1],
        )
        plugin._validate_tree_holds = lambda *_args: None
        plugin._pose_entity_ids = {"door": "doors.door"}
        plugin._solver_configuration = TaskSolverConfiguration((TaskSolverBackend(
            "door_qp", "wholebody_qp", TaskSolverRole.WHOLEBODY,
            WholeBodyQPConfig("robot.urdf", "right", dt=0.1),
            robot_reference_link="base",
            motion=NumericMotionProfile((), {"velocity": dict.fromkeys(target.joint_ids, 1.0)}),
        ),), ())
        monkeypatch.setattr(mission_module, "WholeBodyCapture", Capture)
        from fastsim_plugin_mission.task.motions import door_execution
        def create_execution(*args, **kwargs):
            assert args[-1] == (initial_reference if with_reference else None)
            assert kwargs == ({"external_release": True} if incremental else {})
            return execution
        monkeypatch.setattr(door_execution, "RevoluteDoorExecution", create_execution)
        data = document()
        if secondary:
            data["secondary_ee"] = secondary_document()
        if handoff:
            data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel"}
            data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
            view = lease.revalidation.validated_at
            view.frame_catalog = SimpleNamespace(frames=(SimpleNamespace(frame_id="world", kind=FrameKind.WORLD),))
            view.scene_catalog = SimpleNamespace(links=(SimpleNamespace(
                link_id="panel-id", entity_id="doors.door", authored_name="panel",
            ),))
        motion = decode_motion(data, "$.motion")
        release_calls = []
        if incremental:
            from fastsim_plugin_mission.task.motions import JointMotion, MotionKind

            release_motion = JointMotion("release", MotionKind.JOINTS, motion.robot, {"grip": .04})
            plugin._external_door_release = lambda _motion: release_motion
            plugin._target_for_motion = lambda _motion: target
            plugin._client = object()

            async def release(_client, **kwargs):
                # Each increment follows an applied body command and closed
                # capture; the next increment requires another fresh capture.
                assert lease.closed and lease.revalidation.closed
                assert len(observed) == len(release_calls) + 1
                assert len(plugin._session.submissions) == len(observed)
                assert kwargs["physical_duration_s"] == .1
                release_calls.append(dict(kwargs["motion"].joints))

            plugin._submit_captured_motion_bounded = release
        candidates = motion.secondary_ee.pose.data if secondary else None
        attempted_chunks = []
        if outcome == "stale-start":
            original_submit = plugin._submit_sealed_arm_control

            async def submit(session, chunk, **kwargs):
                attempted_chunks.append(chunk)
                if len(attempted_chunks) == 1:
                    raise mission_module.PlanningCaptureError("CAPTURE_STALE", "unapplied first command")
                return await original_submit(session, chunk, **kwargs)

            plugin._submit_sealed_arm_control = submit
        if outcome == "reject":
            with pytest.raises(RuntimeError, match="infeasible"):
                await plugin._submit_revolute_door_bounded(
                    target=target, motion=motion, ordinal=1, pose_candidates=candidates,
                )
            assert not plugin._session.submissions
        elif outcome == "budget":
            with pytest.raises(PluginContractError, match="timeout-derived command budget"):
                await plugin._submit_revolute_door_bounded(
                    target=target, motion=motion, ordinal=1, pose_candidates=candidates,
                )
            assert len(plugin._session.submissions) == 1
            assert execution.steps == 2
        else:
            result = await plugin._submit_revolute_door_bounded(
                target=target, motion=motion, ordinal=1, pose_candidates=candidates,
            )
            assert result.postprocess_payload["verification_mode"] == "measured_door_joint_angle"
            assert result.postprocess_payload["secondary_error_m"] == 0.4  # Never a second completion gate.
            assert len(plugin._session.submissions) == (3 if incremental else 1)
            chunk, seal = plugin._session.submissions[0]
            assert seal is lease.revalidation.submission
            assert chunk.execution.completion is CompletionPolicy.ALL_FRAMES_APPLIED
            assert len(chunk.tracks) == 1
            assert chunk.tracks[0].frames[0].axes == target.joint_ids
            assert chunk.tracks[0].frames[0].values == tuple(initial_reference[name] for name in target.joint_ids)
            assert len(observed) == (4 if incremental else 3 if outcome == "stale-start" else 2)
            if incremental:
                assert release_calls == [{"grip": .0005}, {"grip": .001}]
            if outcome == "stale-start":
                assert len(attempted_chunks) == 2
                assert attempted_chunks[0].chunk_id != attempted_chunks[1].chunk_id
        assert len(configurations) == (2 if outcome == "stale-start" else 1)
        assert configurations[0][0] == "door_qp"
        assert execution.closed and lease.closed and lease.revalidation.closed
        assert all(entities == ("doors.door", "robots.arm") for entities, _timeout in lease.revalidation_calls)

    asyncio.run(run())


@pytest.mark.parametrize("failure", ["exhausted", "after-control", "cancelled"])
def test_wholebody_start_retry_is_bounded_and_never_retries_later_history(monkeypatch, failure):
    async def run():
        monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 2)
        plugin = object.__new__(mission_module.MissionPlugin)
        attempts = []

        async def attempt(**kwargs):
            attempts.append(kwargs["attempt"])
            if failure == "cancelled":
                raise asyncio.CancelledError
            error = mission_module.PlanningCaptureError("CAPTURE_STALE", "stale")
            if failure == "exhausted":
                raise mission_module._WholeBodyStartStale(error)
            raise error

        plugin._submit_revolute_door_attempt = attempt
        expected = asyncio.CancelledError if failure == "cancelled" else mission_module.PlanningCaptureError
        with pytest.raises(expected):
            await plugin._submit_revolute_door_bounded(target=None, motion=None, ordinal=1)
        assert attempts == ([0, 1, 2] if failure == "exhausted" else [0])

    asyncio.run(run())
