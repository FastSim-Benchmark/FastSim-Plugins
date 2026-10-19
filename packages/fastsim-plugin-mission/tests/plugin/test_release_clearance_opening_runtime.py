"""At-goal clearance opening preserves one acknowledged jaw reference."""

import asyncio
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.control import ChunkStatus, ControlObservationRef, ControlValidationError
from fastsim.plugins import PluginRuntimeContext, PluginServices
from fastsim_plugin_mission_test_support.clock import RunClock

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind, decode_motion, door_execution
from fastsim_plugin_mission.task.solver.models import TaskSolverBackend, TaskSolverConfiguration, TaskSolverRole
from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile, RobotModelDefinition
from fastsim_plugin_mission.task.unisolver import Ok
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyState

from ..task.test_revolute_door_motion import document, secondary_document
from .test_curobo_profile_runtime import _configured_plugin, _ControlSubmission, _RevalidationLease
from .test_fastsim_contract import _binding, _Scenario


async def run_opening(monkeypatch, tmp_path, outcome):
    monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 2)
    plugin, target, lease, _, _ = await _configured_plugin(monkeypatch, tmp_path)
    plugin._motion_timeout_s = 1.
    plugin._validate_tree_holds = lambda *args: None
    plugin._pose_entity_ids = {"door": "doors.door"}
    template = lease.revalidation.validated_at
    scenario = _Scenario(template.run_id, template.plan_digest)
    plugin._timing_context = PluginRuntimeContext(
        template.run_id, template.plan_digest, _binding(), PluginServices({"run.info": RunClock(scenario)}),
    )
    captures, seals, body_attempts, jaw_calls, admissions = [], [], [], [], []
    state_positions = dict(zip(target.joint_ids, target.positions, strict=True))
    initial_capture = []
    configured = []

    class Capture:
        robot = None
        swept_obstacle_names = ("panel", "door_handle")

        def __init__(self, *args):
            initial_capture.append(self)

        def begin_motion(self, *args):
            pass

        @staticmethod
        def physical_positions(positions):
            return dict(positions)

        solver_positions = physical_positions

        async def prepare(self, source):
            assert source is lease
            if captures:
                assert lease.closed and seals[-1].closed
            lease.closed = False
            count = len(captures)+1
            view = SimpleNamespace(**vars(template))
            view.capture_id = f"body-{count}"
            view.targets = (target.descriptor,)
            view.observation_ref = ControlObservationRef(
                run_id=view.run_id, generation=view.generation, sim_tick=count,
                sim_time_s=count*.1, sequence=count, captured_monotonic_ns=count,
                schema_version="fastsim.observation/1",
            )
            view.frame_catalog = SimpleNamespace(frames=(SimpleNamespace(frame_id="world", kind=FrameKind.WORLD),))
            view.scene_catalog = SimpleNamespace(links=(SimpleNamespace(
                link_id="panel-id", entity_id="doors.door", authored_name="panel",
            ),))
            view.scene_state = SimpleNamespace(link_states=(SimpleNamespace(
                link_id="panel-id",
                pose=SimpleNamespace(frame_id="world", xyz_m=(0., 0., 0.), quat_xyzw=(0., 0., 0., 1.)),
            ),))
            view.positions = {**state_positions, "jaw_a": count*.001, "jaw_b": count*.002}
            lease.revalidation = _RevalidationLease(view, view)
            lease.revalidation.submission.handle_id = f"seal-{count}"
            captures.append(view)
            seals.append(lease.revalidation)

        def state(self, view):
            return WholeBodyState(dict(view.positions), view.observation_ref.sim_time_s, 0.,
                                  None, None, None, None, ())

    class Execution:
        serial_handoff = True
        steps = revalidations = 0
        closed = False

        def _bind_owned_captured_holds(self, **kwargs):
            self.owned_hold_binding = kwargs

        def _canonicalize_owned_physical_holds(self, positions):
            return dict(positions)

        def _enable_entry_command_transactions(self):
            pass

        def _enable_reference_windows(self, *, frame_period_s, max_window_s):
            self.window_frame_period_s = frame_period_s
            self.max_window_s = max_window_s

        def _set_entry_reference_period(self, period_s, *, legacy_reference_period_s):
            self.reference_period_s = period_s
            self.legacy_reference_period_s = legacy_reference_period_s

        def _requires_grasp_drive_reference(self):
            return False

        def __init__(self):
            self.diagnostics = {}
            self.handoff = SimpleNamespace(
                primary_cleared=False, release_unloading=False, release_clearance_opening=False,
                door_stationary=True, release_targets={}, phase="pull", _release_drive_preparation_enabled=False,
            )
            self.prepared = None

        def step(self, state):
            self.steps += 1
            if self.steps == 1:
                phase = "pull"
            else:
                phase = "release"
                self.handoff.release_unloading = True
                self.handoff.release_clearance_opening = self.steps == 2
                self.handoff.door_stationary = not (outcome == "not_quiet" and self.steps == 2)
                self.handoff.release_targets = {"jaw_a": .02} if self.steps == 2 else {}
                self.handoff.primary_cleared = self.steps >= 5
            self.handoff.phase = phase
            self.prepared = tuple(dict(state.positions) for _ in range(3))
            return WholeBodyCommand(state.positions, self.steps == 6, .8 if self.steps == 6 else .1,
                                    .01, 0., 0., phase=phase)

        def _prepared_revalidation_positions(self):
            return tuple(dict(row) for row in self.prepared)

        def _revalidate_prepared_command(self, state, **kwargs):
            self.revalidations += 1
            assert self.steps == 2 and not jaw_calls and len(body_attempts) == 2
            return WholeBodyCommand(state.positions, False, .1, .01, 0., 0., phase="release")

        def admit_physical_release(self, state, scene_catalog, requested, duration_s):
            assert self.steps >= 2 and duration_s == .1
            holds = {name: state.positions[name] for name in requested}
            is_opening = self.steps == 2 and self.handoff.release_clearance_opening
            if is_opening and outcome == "admitted":
                admitted = {**holds, "jaw_a": state.positions["jaw_a"]+.0005}
                self.diagnostics["release_opening_status"] = "admitted_model_path"
            else:
                admitted = holds
                self.diagnostics["release_opening_status"] = "captured_hold"
            admissions.append((dict(requested), holds, admitted))
            return admitted

        def close(self):
            self.closed = True

    execution = Execution()
    plugin._solver_session = SimpleNamespace(
        wholebody_backend=lambda _key: Ok(SimpleNamespace(start=lambda: SimpleNamespace(close=lambda: None))),
        configure_motion=lambda key, numeric: (configured.append((key, numeric)), Ok(None))[1],
    )
    limits = {key: dict.fromkeys(target.joint_ids, value)
              for key, value in (("velocity", 1.), ("acceleration", 4.), ("jerk", 60.))}
    model = RobotModelDefinition("robot", {}, target.joint_ids, ("right", "left"), "base", limits,
                                dict.fromkeys(target.joint_ids, "rad"), {}, ())
    plugin._solver_configuration = TaskSolverConfiguration((TaskSolverBackend(
        "door_qp", "wholebody_qp", TaskSolverRole.WHOLEBODY, WholeBodyQPConfig("robot.urdf", "right", dt=.1),
        robot_reference_link="base", robot_model=model,
        motion=NumericMotionProfile((), {"velocity": limits["velocity"]}),
    ),), ())
    monkeypatch.setattr(mission_module, "WholeBodyCapture", Capture)
    monkeypatch.setattr(door_execution, "RevoluteDoorExecution", lambda *args, **kwargs: execution)
    data = document()
    data["secondary_ee"] = secondary_document()
    data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
    data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel",
                       "order": "release_then_enter"}
    motion = decode_motion(data, "$.motion")
    release = JointMotion("release", MotionKind.JOINTS, motion.robot, {"jaw_a": .04, "jaw_b": .04})
    plugin._external_door_release = lambda _motion: release
    plugin._target_for_motion = lambda _motion: SimpleNamespace(group="jaw", joint_ids=("jaw_a", "jaw_b"))
    plugin._client = object()
    session = plugin._session
    original_submit = session.submit

    async def submit(chunk, *, planning_submission=None):
        body_attempts.append((chunk, planning_submission))
        if len(body_attempts) != 2:
            return await original_submit(chunk, planning_submission=planning_submission)
        result = SimpleNamespace(chunk_id=chunk.chunk_id, status=ChunkStatus.REJECTED, accepted_sequence=None,
                                 accepted_tick=None, started_tick=None, planned_frames=2, applied_batches=0,
                                 applied_frames=0, final_observation=None)
        submission = _ControlSubmission(result)

        async def rejected(_timeout):
            raise ControlValidationError("observation is stale for an exact-freshness session")

        submission.wait_admitted_async = rejected
        return submission

    session.submit = submit

    async def sdk(_client, **kwargs):
        assert lease.closed and all(seal.closed for seal in seals)
        if not jaw_calls:
            assert execution.steps == 2 and execution.revalidations == 1
            assert len(body_attempts) == 3 and len(session.submissions) == 2
            assert kwargs["motion"].joints["jaw_a"] == (.003 if outcome == "not_quiet" else .02)
            assert kwargs["physical_hold_joint_ids"] == (
                ("jaw_a", "jaw_b") if outcome == "not_quiet" else ("jaw_b",))
        assert kwargs["motion"].completion == "all_frames_applied"
        assert kwargs["physical_expected_motion_entities"] == (target.entity_id, "doors.door")
        # The jaw subtransaction captures independently after the body applied.
        # Its hold values intentionally differ from both old body captures.
        view = SimpleNamespace(**vars(captures[-1]))
        view.capture_id = f"jaw-C2-{len(jaw_calls)}"
        view.positions = {**view.positions, "jaw_a": .007+len(jaw_calls)*.001,
                          "jaw_b": .009+len(jaw_calls)*.001}
        requested = dict(kwargs["motion"].joints)
        # Model the SDK's fresh hold-axis resolution before physical admission.
        fresh_request = {**requested, **{name: view.positions[name] for name in kwargs["physical_hold_joint_ids"]}}
        admitted = dict(kwargs["physical_admission"](view, fresh_request, kwargs["physical_duration_s"]))
        jaw_calls.append((requested, admitted, dict(view.positions)))
        if outcome == "failed":
            raise RuntimeError("SDK did not acknowledge the hold")
        if outcome == "cancelled":
            raise asyncio.CancelledError("SDK hold cancelled before ACK")
        return mission_module._CapturedMotionOutcome(tuple(admitted[name] for name in kwargs["target"].joint_ids), None)

    plugin._submit_captured_motion_bounded = sdk
    failure = None
    try:
        result = await plugin._submit_revolute_door_bounded(
            target=target, motion=motion, ordinal=1, pose_candidates=motion.secondary_ee.pose.data,
        )
    except (RuntimeError, asyncio.CancelledError) as error:
        result, failure = None, error
    assert execution.closed and lease.closed and all(seal.closed for seal in seals)
    assert execution.reference_period_s == .1
    assert execution.legacy_reference_period_s == .2
    return SimpleNamespace(result=result, failure=failure, execution=execution, plugin=plugin,
                           jaw_calls=jaw_calls, admissions=admissions, captures=captures,
                           body_attempts=body_attempts, configured=configured)


def test_clearance_opening_survives_unloading_pause_and_late_body_revalidation(monkeypatch, tmp_path):
    run = asyncio.run(run_opening(monkeypatch, tmp_path, "admitted"))
    assert run.failure is None and run.result is not None
    assert len(run.configured) == 1 and run.execution.revalidations == 1
    # One real opening is followed by one acknowledged pause; later captures
    # and primary-clearance transition keep that reference rather than ratchet it.
    assert len(run.jaw_calls) == 2 and run.jaw_calls[0][1]["jaw_a"] == .0075
    admitted, fresh = run.jaw_calls[1][1:]
    assert admitted == {name: fresh[name] for name in ("jaw_a", "jaw_b")}
    assert admitted == pytest.approx({"jaw_a": .008, "jaw_b": .010})
    assert run.execution.steps == 6


def test_rejected_clearance_opening_acknowledges_full_actual_hold_without_repeated_pause(monkeypatch, tmp_path):
    run = asyncio.run(run_opening(monkeypatch, tmp_path, "held"))
    assert run.failure is None and run.result is not None
    assert len(run.jaw_calls) == 1
    requested, admitted, fresh = run.jaw_calls[0]
    assert requested == {"jaw_a": .02, "jaw_b": .006}
    assert admitted == {"jaw_a": fresh["jaw_a"], "jaw_b": fresh["jaw_b"]} == {"jaw_a": .007, "jaw_b": .009}
    assert run.execution.steps == 6 and len(run.captures) == 7
    assert run.execution.diagnostics["release_applied_kind"] == "hold"


def test_clearance_flag_cannot_override_the_existing_door_stationary_pause(monkeypatch, tmp_path):
    run = asyncio.run(run_opening(monkeypatch, tmp_path, "not_quiet"))
    assert run.failure is None and run.result is not None
    assert len(run.jaw_calls) == 1
    assert run.jaw_calls[0][0] == {"jaw_a": .003, "jaw_b": .006}
    assert run.jaw_calls[0][1] == {"jaw_a": .007, "jaw_b": .009}
    assert run.execution.diagnostics["release_applied_kind"] == "hold"


@pytest.mark.parametrize("outcome", ["failed", "cancelled"])
def test_failed_or_cancelled_sdk_hold_has_no_ack_or_following_body_step(monkeypatch, tmp_path, outcome):
    run = asyncio.run(run_opening(monkeypatch, tmp_path, outcome))
    expected = asyncio.CancelledError if outcome == "cancelled" else RuntimeError
    assert isinstance(run.failure, expected) and run.result is None
    assert len(run.jaw_calls) == 1 and run.execution.steps == 2
    assert len(run.body_attempts) == len(run.captures) == 3
    assert run.jaw_calls[0][1] == {"jaw_a": .007, "jaw_b": .009}
    assert "release_applied_kind" not in run.execution.diagnostics
