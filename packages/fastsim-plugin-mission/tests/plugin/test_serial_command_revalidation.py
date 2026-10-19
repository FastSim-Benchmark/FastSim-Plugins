"""A rejected serial command gets fresh authority without another solver step."""

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.api.services import ControlAxisDescriptor
from fastsim.control import ChunkStatus, ControlObservationRef, ControlValidationError
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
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


async def run_case(monkeypatch, tmp_path, mode="complete"):
    monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 2)
    plugin, target, source, _, _ = await _configured_plugin(monkeypatch, tmp_path)
    clock_view = source.revalidation.validated_at
    scenario = _Scenario(clock_view.run_id, clock_view.plan_digest)
    plugin._timing_context = PluginRuntimeContext(
        clock_view.run_id, clock_view.plan_digest, _binding(), PluginServices({"run.info": RunClock(scenario)}),
    )
    names = tuple(f"joint{index}" for index in range(1, 23))
    target.joint_ids = names
    target.positions = tuple(.1+index*.01 for index in range(22))
    target.position_units = ("rad",)*22
    command_space = replace(target.descriptor.command_spaces[0],
                            axes=tuple(ControlAxisDescriptor(name, ("rad",)) for name in names))
    target.descriptor = replace(target.descriptor, command_spaces=(command_space,))
    initial = dict(zip(names, target.positions, strict=True))
    serial = mode != "nonserial"
    plugin._motion_timeout_s = 1.
    plugin._validate_tree_holds = lambda *_args: None
    plugin._pose_entity_ids = {"door": "doors.door"}
    plugin._external_door_release = lambda _motion: None
    template = source.revalidation.validated_at
    configured, executions, captures, seals, attempts, rejected, jaw_calls = [], [], [], [], [], [], []
    backend_starts = []

    class Capture:
        robot = None
        swept_obstacle_names = ("panel", "door_handle")
        chart = 0.
        serial_captures = 0

        def __init__(self, *args):
            pass

        def begin_motion(self, motion, planar_joints):
            self.chart = 0.

        def physical_positions(self, positions):
            return {**positions, names[0]: positions[names[0]]+self.chart}

        def solver_positions(self, positions):
            return {**positions, names[0]: positions[names[0]]-self.chart}

        async def prepare(self, lease):
            assert lease is source
            if captures:
                assert source.closed and seals[-1].closed
            count = len(captures)+1
            if count == 3 and mode == "cancel_capture":
                raise asyncio.CancelledError("cancel fresh capture")
            # Deliberately change the numerical chart after C0's late rejection.
            # A physical command must not acquire this artificial chart offset.
            self.chart = .125 if count >= 3 and mode != "stale_start" else 0.
            source.closed = False
            view = SimpleNamespace(**vars(template))
            view.capture_id = f"serial-capture-{count}"
            view.targets = (target.descriptor,)
            view.publication = SimpleNamespace(sim_tick=count)
            view.observation_ref = ControlObservationRef(
                run_id=view.run_id, generation=view.generation, sim_tick=count,
                sim_time_s=count*.1, sequence=count, captured_monotonic_ns=count,
                schema_version="fastsim.observation/1",
            )
            view.frame_catalog = SimpleNamespace(frames=(SimpleNamespace(frame_id="world", kind=FrameKind.WORLD),))
            anchor = "new-panel" if count == 3 and mode == "anchor" else "panel-id"
            view.scene_catalog = SimpleNamespace(links=(SimpleNamespace(
                link_id=anchor, entity_id="doors.door", authored_name="panel",
            ),))
            view.scene_state = SimpleNamespace(link_states=(SimpleNamespace(
                link_id=anchor,
                pose=SimpleNamespace(frame_id="world", xyz_m=(0., 0., 0.), quat_xyzw=(0., 0., 0., 1.)),
            ),))
            if count == 3:
                if mode == "run_id":
                    view.run_id = "other-run"
                elif mode == "generation":
                    view.generation += 1
                elif mode == "plan_digest":
                    view.plan_digest = "b"*64
                elif mode == "grant":
                    view.targets = ()
                elif mode == "session":
                    plugin._session = SimpleNamespace(session_id="other-session")
            source.revalidation = _RevalidationLease(view, view)
            source.revalidation.submission.handle_id = f"serial-seal-{count}"
            if count == 3 and mode == "seal":
                source.revalidation.submission = None
            captures.append(view)
            seals.append(source.revalidation)

        def state(self, view):
            assert view is captures[-1]
            physical = {**initial, "inactive_jaw": len(captures)*.001}
            if mode == "jaw_once":
                physical["jaw_driver"] = len(captures)*.0005
            self.last_state = WholeBodyState(self.solver_positions(physical), len(captures)*.1, 0.,
                                             None, None, None, None, ())
            return self.last_state

    capture = None

    class Execution:
        def __init__(self, initial_positions):
            self.diagnostics = {}
            self.serial_handoff = serial
            self.handoff = SimpleNamespace(primary_cleared=False, release_targets={},
                                           release_unloading=False, door_stationary=True,
                                           phase="pull", _release_drive_preparation_enabled=False) if serial else None
            self.steps = self.solver_steps = self.path_index = self.tracker_index = self.resets = 0
            self.closed = False
            self.prepared_calls = 0
            self.revalidations = []
            self.previous_physical = dict(initial)
            self.prepared = None
            assert initial_positions is None or initial_positions == initial

        def step(self, state):
            self.steps += 1
            if self.steps == 3:
                return WholeBodyCommand(state.positions, True, .8, .01, 0., 0., phase="finish")
            self.solver_steps += 1
            self.path_index += 1
            self.tracker_index += 1
            physical = {**initial, **{name: initial[name]+.01*self.steps for name in names},
                        "inactive_jaw": state.positions["inactive_jaw"]}
            if mode == "jaw_once":
                physical["jaw_driver"] = state.positions["jaw_driver"]
                self.handoff.release_targets = {} if self.steps == 1 else {"jaw_driver": .005}
            candidate = capture.solver_positions(physical)
            reference = {**candidate, names[1]: candidate[names[1]]-.001}
            previous = capture.solver_positions({**self.previous_physical,
                                                 "inactive_jaw": state.positions["inactive_jaw"]})
            self.prepared = candidate.copy(), reference, previous
            self.previous_physical = physical.copy()
            phase = "pull" if mode == "jaw_once" and self.steps == 1 else "release"
            if self.serial_handoff:
                self.handoff.phase = phase
            return WholeBodyCommand(candidate, False, .1*self.steps, .01, 0., 0., phase=phase)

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

        def _prepared_revalidation_positions(self):
            self.prepared_calls += 1
            if mode == "missing_facts":
                return None
            result = tuple(dict(row) for row in self.prepared)
            if mode == "target_changed":
                result[0][names[0]] += .001
            return result

        def _revalidate_prepared_command(self, state, *, candidate_positions, reference_positions, previous_positions):
            assert (self.steps, self.solver_steps, self.path_index, self.tracker_index, self.resets) == (2, 2, 2, 2, 0)
            assert not self.closed
            frozen = tuple(capture.physical_positions(row) for row in (
                candidate_positions, reference_positions, previous_positions,
            ))
            self.revalidations.append((state, frozen))
            prior_chunk = attempts[0][0]
            assert tuple(frozen[2][name] for name in names) == prior_chunk.tracks[0].frames[-1].values
            assert candidate_positions[names[0]] == pytest.approx(initial[names[0]]+.02-.125)
            assert state.positions["inactive_jaw"] > candidate_positions["inactive_jaw"]
            if mode == "guard":
                raise RuntimeError("fresh geometry rejected")
            if mode == "cancel_guard":
                raise asyncio.CancelledError("cancel fresh validator")
            positions = {**candidate_positions, "inactive_jaw": state.positions["inactive_jaw"]}
            if mode == "jaw_once":
                positions["jaw_driver"] = state.positions["jaw_driver"]
            if mode == "fresh_target_changed":
                positions[names[0]] += .001
            elif mode == "lost_reference":
                plugin._control_references.clear()
            elif mode == "changed_reference":
                view = captures[-1]
                plugin._control_references.record_completed_positions(
                    view.run_id, view.generation, plugin._session.session_id, target.entity_id,
                    {names[0]: frozen[2][names[0]]+.001},
                )
            return WholeBodyCommand(positions, mode == "advanced_done", .2, .01, 0., 0., phase="release")

        def close(self):
            self.closed = True

    def start():
        backend_starts.append(True)
        return SimpleNamespace(close=lambda: None)

    plugin._solver_session = SimpleNamespace(
        wholebody_backend=lambda _key: Ok(SimpleNamespace(start=start)),
        configure_motion=lambda key, numeric: (configured.append((key, numeric)), Ok(None))[1],
    )
    limits = {key: dict.fromkeys(names, value)
              for key, value in (("velocity", 1.), ("acceleration", 4.), ("jerk", 60.))}
    robot = RobotModelDefinition("robot", {}, names, ("right", "left"), "base", limits,
                                dict.fromkeys(names, "rad"), {}, ())
    plugin._solver_configuration = TaskSolverConfiguration((TaskSolverBackend(
        "door_qp", "wholebody_qp", TaskSolverRole.WHOLEBODY, WholeBodyQPConfig("robot.urdf", "right", dt=.1),
        robot_reference_link="base", robot_model=robot,
        motion=NumericMotionProfile((), {"velocity": limits["velocity"]}),
    ),), ())

    def new_capture(*args):
        nonlocal capture
        capture = Capture(*args)
        return capture

    def new_execution(*args, **kwargs):
        execution = Execution(args[-1])
        executions.append(execution)
        return execution

    monkeypatch.setattr(mission_module, "WholeBodyCapture", new_capture)
    monkeypatch.setattr(door_execution, "RevoluteDoorExecution", new_execution)
    session = plugin._session
    original_submit = session.submit

    async def submit(chunk, *, planning_submission=None):
        attempts.append((chunk, planning_submission))
        number = len(attempts)
        if number == 2 and mode == "undrained_stale":
            raise mission_module.PlanningCaptureError("CAPTURE_STALE", "submit failed without a terminal drain")
        fail = ((number == 1 and mode == "stale_start")
                or (number >= 2 and mode == "exhausted")
                or (number == 2 and mode != "stale_start"))
        if not fail:
            return await original_submit(chunk, planning_submission=planning_submission)
        result = SimpleNamespace(
            chunk_id=chunk.chunk_id, status=ChunkStatus.REJECTED, accepted_sequence=None,
            accepted_tick=None, started_tick=None, planned_frames=2, applied_batches=0,
            applied_frames=1 if mode == "partial" else 0, final_observation=None,
        )
        rejected.append(result)
        submission = _ControlSubmission(result)

        async def not_admitted(_timeout):
            if mode == "unrelated":
                raise ControlValidationError("unrelated authority rejection")
            raise ControlValidationError("observation is stale for an exact-freshness session")

        submission.wait_admitted_async = not_admitted
        return submission

    session.submit = submit
    data = document()
    if serial:
        data["secondary_ee"] = secondary_document()
        data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
        data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel",
                           "order": "release_then_enter"}
    motion = decode_motion(data, "$.motion")
    if mode == "jaw_once":
        release = JointMotion("release", MotionKind.JOINTS, motion.robot, {"jaw_driver": .04, "inactive_jaw": .04})
        plugin._external_door_release = lambda _motion: release
        plugin._target_for_motion = lambda _motion: SimpleNamespace(group="jaw")
        plugin._client = object()

        async def apply_jaw(_client, **kwargs):
            assert source.closed and all(seal.closed for seal in seals)
            assert len(attempts) == 3 and len(session.submissions) == 2
            assert len(captures) == 3
            assert kwargs["physical_hold_joint_ids"] == ("inactive_jaw",)
            assert kwargs["motion"].completion == "all_frames_applied"
            assert callable(kwargs["physical_admission"])
            jaw_calls.append((dict(kwargs["motion"].joints), dict(capture.last_state.positions)))

        plugin._submit_captured_motion_bounded = apply_jaw
    failure = None
    try:
        result = await plugin._submit_revolute_door_bounded(
            target=target, motion=motion, ordinal=1,
            pose_candidates=motion.secondary_ee.pose.data if serial else None,
        )
    except (PluginContractError, mission_module.PlanningCaptureError, RuntimeError, asyncio.CancelledError) as error:
        failure, result = error, None
    assert source.closed and all(seal.closed for seal in seals)
    assert all(execution.closed for execution in executions)
    return SimpleNamespace(plugin=plugin, target=target, executions=executions, captures=captures,
                           seals=seals, attempts=attempts, result=result, failure=failure, rejected=rejected,
                           configured=configured, starts=backend_starts, session=session, jaw_calls=jaw_calls)


def test_later_serial_stale_revalidates_frozen_physical_22_axes_without_advancing_history(monkeypatch, tmp_path):
    run = asyncio.run(run_case(monkeypatch, tmp_path))
    assert run.failure is None and run.result.postprocess_payload["verification_mode"] == "measured_door_joint_angle"
    assert len(run.executions) == len(run.configured) == len(run.starts) == 1
    execution, = run.executions
    assert (execution.steps, execution.solver_steps, execution.path_index, execution.tracker_index) == (3, 2, 2, 2)
    assert execution.resets == 0 and execution.prepared_calls == len(execution.revalidations) == 1
    assert len(run.captures) == 4 and len(run.attempts) == 3 and len(run.session.submissions) == 2
    old, fresh = run.attempts[1:]
    assert old[0].chunk_id != fresh[0].chunk_id
    assert old[1] is run.seals[1].submission and fresh[1] is run.seals[2].submission
    assert old[1].handle_id != fresh[1].handle_id
    assert old[0].observation != fresh[0].observation
    assert len(old[0].tracks[0].frames[-1].axes) == 22
    for a, b in zip(old[0].tracks[0].frames, fresh[0].tracks[0].frames, strict=True):
        assert a.axes == b.axes and a.values == b.values
    fresh_state, frozen = execution.revalidations[0]
    assert fresh_state.timestamp > .2 and fresh_state.positions["joint1"] < 0.
    assert frozen[0]["inactive_jaw"] == .002 and fresh_state.positions["inactive_jaw"] == .003
    events = [payload for topic, payload in run.plugin._events.events
              if topic == "mission.revolute_door.command_revalidated"]
    assert len(events) == 1 and events[0]["source_capture_id"] == run.captures[1].capture_id
    assert events[0]["capture_id"] == run.captures[2].capture_id


@pytest.mark.parametrize("mode, message", [
    ("guard", "fresh geometry rejected"),
    ("run_id", "capture identity changed"),
    ("generation", "capture identity changed"),
    ("plan_digest", "capture identity changed"),
    ("grant", "exact session or grant"),
    ("session", "exact session or grant"),
    ("seal", "fresh sealed submission"),
    ("anchor", "secondary anchor identity changed"),
    ("missing_facts", "retained validation facts"),
    ("target_changed", "changed its physical target"),
    ("fresh_target_changed", "changed an actuator target"),
    ("lost_reference", "previously applied drive reference"),
    ("changed_reference", "previously applied drive reference"),
    ("advanced_done", "advanced command completion"),
])
def test_fresh_retry_rejects_invalid_facts_without_another_step_or_submission(monkeypatch, tmp_path, mode, message):
    run = asyncio.run(run_case(monkeypatch, tmp_path, mode))
    assert run.failure is not None and message in str(run.failure)
    assert run.result is None and len(run.attempts) == 2 and len(run.session.submissions) == 1
    execution, = run.executions
    assert (execution.steps, execution.solver_steps, execution.path_index, execution.tracker_index) == (2, 2, 2, 2)
    assert execution.resets == 0 and len(run.starts) == len(run.configured) == 1


@pytest.mark.parametrize("mode", ["cancel_capture", "cancel_guard"])
def test_cancel_during_fresh_retry_closes_leases_without_reissuing(monkeypatch, tmp_path, mode):
    run = asyncio.run(run_case(monkeypatch, tmp_path, mode))
    assert isinstance(run.failure, asyncio.CancelledError)
    assert run.result is None and len(run.attempts) == 2
    assert len(run.session.submissions) == 1
    assert run.executions[0].steps == run.executions[0].solver_steps == 2


def test_repeated_late_stale_exhausts_fixed_retry_budget_without_advancing_history(monkeypatch, tmp_path):
    run = asyncio.run(run_case(monkeypatch, tmp_path, "exhausted"))
    assert isinstance(run.failure, mission_module.PlanningCaptureError) and run.failure.code == "CAPTURE_STALE"
    assert len(run.attempts) == 4 and len(run.rejected) == 3
    execution, = run.executions
    assert execution.steps == execution.solver_steps == 2 and execution.prepared_calls == 1
    assert len(execution.revalidations) == 2 and execution.resets == 0
    assert len(run.session.submissions) == 1 and len(run.captures) == 4
    targets = [chunk.tracks[0].frames[-1].values for chunk, _ in run.attempts[1:]]
    assert targets == [targets[0]]*3
    assert len({seal.handle_id for _, seal in run.attempts[1:]}) == 3


@pytest.mark.parametrize("mode", ["nonserial", "partial", "unrelated", "undrained_stale"])
def test_only_unapplied_late_serial_freshness_rejection_can_retry(monkeypatch, tmp_path, mode):
    run = asyncio.run(run_case(monkeypatch, tmp_path, mode))
    expected = mission_module.PlanningCaptureError if mode in {"nonserial", "undrained_stale"} else PluginContractError
    assert isinstance(run.failure, expected)
    assert len(run.attempts) == len(run.captures) == 2
    execution, = run.executions
    assert execution.steps == 2 and execution.prepared_calls == 0 and not execution.revalidations
    assert len(run.configured) == len(run.starts) == 1
    if mode == "undrained_stale":
        assert not run.rejected and not isinstance(run.failure, mission_module._UnappliedSealedCaptureStale)


def test_first_step_stale_retains_original_bounded_startup_restart(monkeypatch, tmp_path):
    run = asyncio.run(run_case(monkeypatch, tmp_path, "stale_start"))
    assert run.failure is None and run.result is not None
    assert len(run.executions) == len(run.configured) == len(run.starts) == 2
    assert [execution.steps for execution in run.executions] == [1, 3]
    assert all(execution.prepared_calls == 0 and not execution.revalidations for execution in run.executions)
    assert len(run.attempts) == 3 and run.attempts[0][0].chunk_id != run.attempts[1][0].chunk_id


def test_external_jaw_runs_once_after_fresh_body_success_and_uses_fresh_unrequested_axis(monkeypatch, tmp_path):
    run = asyncio.run(run_case(monkeypatch, tmp_path, "jaw_once"))
    assert run.failure is None and run.result is not None
    joints, state = run.jaw_calls[0]
    assert len(run.jaw_calls) == 1 and joints == {"jaw_driver": .005, "inactive_jaw": .003}
    assert state["inactive_jaw"] == .003
    assert state["jaw_driver"] == .0015
    assert len(run.executions[0].revalidations) == 1 and run.executions[0].solver_steps == 2
