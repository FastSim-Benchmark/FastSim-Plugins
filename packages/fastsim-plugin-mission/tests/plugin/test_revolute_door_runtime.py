import asyncio
import math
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


@pytest.mark.parametrize("outcome", ["complete", "reject", "budget"])
@pytest.mark.parametrize("mode", ["single", "secondary", "handoff"])
def test_wholebody_uses_revalidated_state_atomic_seal_and_angle_completion(monkeypatch, tmp_path, outcome, mode):
    secondary, handoff = mode != "single", mode == "handoff"
    async def run():
        plugin, target, lease, _service, _solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._motion_timeout_s = 0.1  # One dt: allow one command and its final completion observation.
        observed = []
        lease.revalidation.validated_at.targets = (target.descriptor,)

        class Capture:
            robot = None
            def begin_motion(self, motion, planar_joints):
                assert not planar_joints

            def physical_positions(self, positions):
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

            def step(self, state):
                self.steps += 1
                if secondary and self.steps == 1:
                    assert state.secondary_goals[0].position == (0.3, 1, 0)
                elif handoff:
                    assert state.secondary_goals[0].position == pytest.approx((1, 0.3, 0))
                else:
                    assert not state.secondary_goals  # Resolve once at Motion start.
                if outcome == "reject":
                    raise RuntimeError("wholebody QP rejected: primal infeasible")
                return WholeBodyCommand(state.positions, self.steps == 2 and outcome == "complete",
                                        0.8 if self.steps == 2 else 0.0, 0.05, 0.0, 0.4)

            def close(self):
                self.closed = True

        execution = Execution()
        def start():
            assert len(configurations) == 1  # Numeric configuration must precede an active solve.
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
        monkeypatch.setattr(door_execution, "RevoluteDoorExecution", lambda *_args: execution)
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
        candidates = motion.secondary_ee.pose.data if secondary else None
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
            assert len(plugin._session.submissions) == 1
            chunk, seal = plugin._session.submissions[0]
            assert seal is lease.revalidation.submission
            assert chunk.execution.completion is CompletionPolicy.ALL_FRAMES_APPLIED
            assert len(chunk.tracks) == 1
            assert chunk.tracks[0].frames[0].axes == target.joint_ids
            assert len(observed) == 2
        assert len(configurations) == 1 and configurations[0][0] == "door_qp"
        assert execution.closed and lease.closed and lease.revalidation.closed
        assert all(entities == ("doors.door", "robots.arm") for entities, _timeout in lease.revalidation_calls)

    asyncio.run(run())
