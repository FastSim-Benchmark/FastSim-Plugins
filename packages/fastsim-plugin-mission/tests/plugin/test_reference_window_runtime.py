"""Host reference windows retain one physical proposal and require truthful ACKs."""

import asyncio
import math
from dataclasses import replace
from itertools import pairwise
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.api.services import ControlAxisDescriptor
from fastsim.control import (
    ChunkStatus,
    ControlObservationRef,
    ControlValidationError,
    compile_chunk_schedule,
    compile_track_schedule,
)
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim_plugin_mission_test_support.clock import RunClock

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions import decode_motion, door_execution
from fastsim_plugin_mission.task.motions.reference_window import _ReferenceWindowConfiguration
from fastsim_plugin_mission.task.planar import PlanarMapping
from fastsim_plugin_mission.task.solver.models import TaskSolverBackend, TaskSolverConfiguration, TaskSolverRole
from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile, RobotModelDefinition
from fastsim_plugin_mission.task.unisolver import Ok
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.wholebody import (
    WholeBodyCommand,
    WholeBodyReferenceFrame,
    WholeBodyReferenceWindow,
    WholeBodyState,
)

from ..task.test_revolute_door_motion import document, secondary_document
from .test_curobo_profile_runtime import _configured_plugin, _ControlSubmission, _RevalidationLease
from .test_fastsim_contract import _binding, _Scenario


async def window_run(monkeypatch, tmp_path, mode="complete", phase="enter", *,
                     physics_hz=60., rate_policy="exact", max_command_rate_hz=60.):
    plugin, target, source, _, _ = await _configured_plugin(monkeypatch, tmp_path)
    template = source.revalidation.validated_at
    plugin._timing_context = PluginRuntimeContext(
        template.run_id, template.plan_digest, _binding(),
        PluginServices({"run.info": RunClock(_Scenario(template.run_id, template.plan_digest),
                                           physics_hz=physics_hz, rate_policy=rate_policy)}),
    )
    names = tuple(f"joint{index}" for index in range(1, 23))
    planar = PlanarMapping((.7, -.4, .3)) if mode.startswith("planar_") else None
    initial = dict.fromkeys(names, .1)
    target.joint_ids, target.positions, target.position_units = names, tuple(initial.values()), ("rad",)*22
    space = replace(target.descriptor.command_spaces[0],
                    axes=tuple(ControlAxisDescriptor(name, ("rad",)) for name in names))
    target.descriptor = replace(target.descriptor, command_spaces=(space,), max_command_rate_hz=max_command_rate_hz)
    plugin._motion_timeout_s = 1.
    plugin._validate_tree_holds = lambda *_args: None
    plugin._pose_entity_ids = {"door": "doors.door"}
    plugin._external_door_release = lambda _motion: None
    attempts, captures, seals, acknowledgments, drains, restores, waits = [], [], [], [], [], [], []
    session = plugin._session
    original_submit = session.submit
    original_drain = plugin._cancel_and_drain_submission

    async def drain(owned_session, submission):
        drains.append(submission)
        await original_drain(owned_session, submission)

    plugin._cancel_and_drain_submission = drain

    async def wait_for_fresh_tick(view, pause, *, session_id):
        assert source.closed and seals[-1].closed and session_id == session.session_id
        waits.append((view.capture_id, pause.timestamp))

    plugin._wait_for_door_quiet_tick = wait_for_fresh_tick

    class Capture:
        robot = None
        swept_obstacle_names = frozenset(("panel",))
        chart = 0.

        def __init__(self, *_args):
            pass

        def begin_motion(self, *_args):
            pass

        def physical_positions(self, positions):
            if planar is not None:
                row = planar.to_parent(tuple(positions[name] for name in names[:3]))
                return {**positions, **dict(zip(names[:3], row, strict=True))}
            return {**positions, names[0]: positions[names[0]]+self.chart}

        def solver_positions(self, positions):
            if planar is not None:
                row = planar.to_local(tuple(positions[name] for name in names[:3]))
                return {**positions, **dict(zip(names[:3], row, strict=True))}
            return {**positions, names[0]: positions[names[0]]-self.chart}

        async def prepare(self, lease):
            assert lease is source
            if captures:
                assert source.closed and seals[-1].closed
            source.closed = False
            count = len(captures)+1
            self.chart = .125 if count >= 3 and mode.startswith("stale") else 0.
            view = SimpleNamespace(**vars(template))
            view.capture_id = f"window-capture-{count}"
            view.targets = (target.descriptor,)
            view.observation_ref = ControlObservationRef(
                run_id=view.run_id, generation=view.generation, sim_tick=round(count*.1*physics_hz),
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
            source.revalidation = _RevalidationLease(view, view)
            source.revalidation.submission.handle_id = f"window-seal-{count}"
            captures.append(view)
            seals.append(source.revalidation)

        def state(self, view):
            return WholeBodyState(self.solver_positions({**initial, "inactive": len(captures)*.001}),
                                  view.observation_ref.sim_time_s, 0., None, None, None, None, ())

    capture = Capture()

    class Execution:
        serial_handoff = True
        steps = revalidations = 0
        closed = False

        def __init__(self):
            self.diagnostics = {}
            self.handoff = SimpleNamespace(primary_cleared=False, release_targets={}, door_stationary=True,
                                           phase=phase, _release_drive_preparation_enabled=False)
            self.proposals = []
            self.c1_previous = None
            self.c1_window = None
            self.restored_command = None

        def _bind_owned_captured_holds(self, **kwargs):
            self.owned_hold_binding = kwargs

        def _canonicalize_owned_physical_holds(self, positions):
            return dict(positions)

        def _enable_entry_command_transactions(self):
            pass

        def _set_entry_reference_period(self, period_s, *, legacy_reference_period_s):
            self.reference_period_s, self.legacy_reference_period_s = period_s, legacy_reference_period_s

        def _enable_reference_windows(self, *, frame_period_s, max_window_s):
            self.frame_period_s, self.max_window_s = frame_period_s, max_window_s
            self.window_configuration = _ReferenceWindowConfiguration.create(frame_period_s, max_window_s, .1)

        def _requires_grasp_drive_reference(self):
            return False

        def step(self, state):
            self.steps += 1
            if self.steps == (4 if mode == "planar_zero_then_window" else 3):
                return WholeBodyCommand(state.positions, True, .8, .01, 0., 0., phase="finish")
            previous = {**initial, "inactive": state.positions["inactive"]}
            if self.steps == 1:
                candidate = {**previous, **dict.fromkeys(names, .101)}
                if planar is not None:
                    candidate.update(dict(zip(names[:3], (.1, .2, .3), strict=True)))
                return WholeBodyCommand(candidate, False, .1, .01, 0., 0., phase="pull")
            configuration = self.window_configuration
            if planar is None:
                rows = tuple({**previous, **dict.fromkeys(names, .101+index*.001)}
                             for index in range(configuration.intervals+1))
            else:
                references = plugin._control_references.positions(
                    template.run_id, template.generation, session.session_id, target.entity_id,
                )
                baseline = (self.restored_command if self.steps == 3 else
                            capture.solver_positions({**previous, **references}))
                rows = tuple({**previous, **{name: baseline[name]+index*.001 for name in names}}
                             for index in range(configuration.intervals+1))
                if mode == "planar_changed_start":
                    rows = (dict(rows[0], **{names[1]: rows[0][names[1]]+2e-6}), *rows[1:])
            self.proposal = WholeBodyReferenceWindow(state.timestamp, tuple(
                WholeBodyReferenceFrame(index/configuration.intervals*configuration.duration_s, row)
                for index, row in enumerate(rows)
            ))
            self.proposals.append(self.proposal)
            self.prepared = dict(rows[-1]), dict(rows[-1]), dict(rows[0])
            if mode == "missing_start_ack":
                plugin._control_references.clear()
            return WholeBodyCommand(rows[-1], False, .2, .01, 0., 0., phase=phase,
                                    reference_window=self.proposal)

        def _prepared_revalidation_positions(self):
            return tuple(dict(row) for row in self.prepared)

        def _revalidate_prepared_command(self, state, *, reference_window, previous_positions, **_kwargs):
            self.revalidations += 1
            assert self.steps == 2 and reference_window.basis_timestamp_s == .2
            if planar is None:
                assert reference_window.frames[0].positions[names[0]] == pytest.approx(.101-.125)
            else:
                assert all(reference_window.frames[0].positions[name] == previous_positions[name] for name in names)
                self.c1_previous, self.c1_window = dict(previous_positions), reference_window
            frames = tuple(WholeBodyReferenceFrame(frame.time_from_start_s,
                                                   {**frame.positions, "inactive": state.positions["inactive"]})
                           for frame in reference_window.frames)
            if mode == "stale_interior":
                frames = (frames[0], replace(frames[1], positions={**frames[1].positions, names[1]: .1035}),
                          *frames[2:])
            elif mode == "stale_time":
                frames = (frames[0], replace(frames[1], time_from_start_s=1.5*self.frame_period_s), *frames[2:])
            elif mode == "planar_changed_target":
                frames = (frames[0], replace(frames[1], positions={
                    **frames[1].positions, names[1]: frames[1].positions[names[1]]+2e-6,
                }), *frames[2:])
            window = WholeBodyReferenceWindow(.3 if mode == "stale_basis" else .2, frames)
            if mode.startswith("stale_defer") or mode == "planar_zero_then_window":
                if mode == "stale_defer_lost_ack":
                    plugin._control_references.clear()
                return door_execution._DeferredDoorEntryCommand(
                    state.timestamp, 5., None, SimpleNamespace(), {}, reference_window=window,
                )
            if mode == "stale_drop":
                window = None
            return WholeBodyCommand(frames[-1].positions, False, .2, .01, 0., 0., phase=phase,
                                    reference_window=window)

        def _acknowledge_reference_window(self):
            assert self.steps == (3 if mode == "planar_zero_then_window" else 2)
            acknowledgments.append(plugin._control_references.positions(
                template.run_id, template.generation, session.session_id, target.entity_id,
            ))

        def _acknowledge_entry_command(self):
            raise AssertionError("a window must not receive the old single-point ACK")

        def _restore_unapplied_reference_window(self, state, previous_positions):
            assert not acknowledgments and self.revalidations == 1 and self.steps == 2
            if planar is None:
                assert capture.physical_positions(previous_positions)[names[0]] == pytest.approx(.101)
            self.restored_command = dict(previous_positions)
            restores.append(state.timestamp)

        def close(self):
            self.closed = True

    execution = Execution()
    monkeypatch.setattr(mission_module, "WholeBodyCapture", lambda *_args: capture)
    monkeypatch.setattr(door_execution, "RevoluteDoorExecution", lambda *_args, **_kwargs: execution)
    limits = {key: dict.fromkeys(names, value)
              for key, value in (("velocity", 1.), ("acceleration", 4.), ("jerk", 60.))}
    robot = RobotModelDefinition("robot", {}, names, ("right", "left"), "base", limits,
                                dict.fromkeys(names, "rad"), {}, ())
    plugin._solver_configuration = TaskSolverConfiguration((TaskSolverBackend(
        "door_qp", "wholebody_qp", TaskSolverRole.WHOLEBODY, WholeBodyQPConfig("robot.urdf", "right", dt=.1),
        robot_reference_link="base", robot_model=robot,
        motion=NumericMotionProfile((), {"velocity": limits["velocity"]}),
    ),), ())
    plugin._solver_session = SimpleNamespace(
        wholebody_backend=lambda _key: Ok(SimpleNamespace(start=lambda: SimpleNamespace(close=lambda: None))),
        configure_motion=lambda *_args: Ok(None),
    )

    async def submit(chunk, *, planning_submission=None):
        attempts.append((chunk, planning_submission))
        if len(attempts) == 2 and (mode.startswith("stale") or mode in {
            "planar_stale", "planar_changed_target", "planar_zero_then_window",
        }):
            terminal = SimpleNamespace(
                chunk_id=chunk.chunk_id, status=ChunkStatus.REJECTED, accepted_sequence=None,
                accepted_tick=None, started_tick=None, planned_frames=chunk.planned_frame_count, applied_batches=0,
                applied_frames=0, final_observation=None,
            )
            submission = _ControlSubmission(terminal)

            async def reject(_timeout):
                raise ControlValidationError("observation is stale for an exact-freshness session")

            submission.wait_admitted_async = reject
            return submission
        submission = await original_submit(chunk, planning_submission=planning_submission)
        result = submission.result
        result.session_id = session.session_id
        result.final_observation = replace(chunk.observation, sim_tick=chunk.observation.sim_tick+round(.1*physics_hz),
                                           sim_time_s=chunk.observation.sim_time_s+.1)
        if len(attempts) == 2:
            if mode == "partial":
                result.status, result.applied_frames = ChunkStatus.FAILED, 3
            elif mode == "wrong_chunk":
                result.chunk_id = "wrong-chunk"
            elif mode == "wrong_session":
                result.session_id = "wrong-session"
            elif mode == "short_ack":
                result.planned_frames = result.applied_frames = 2
            elif mode == "missing_observation":
                result.final_observation = None
            elif mode == "old_observation":
                result.final_observation = replace(chunk.observation, sim_tick=0, sim_time_s=0.)
            elif mode == "early_observation":
                result.final_observation = replace(chunk.observation, sim_tick=chunk.observation.sim_tick+1,
                                                   sim_time_s=chunk.observation.sim_time_s+1/60)
            elif mode == "missing_ledger":
                original_record = plugin._control_references.record

                def lose_window_ledger(applied_chunk, applied_result):
                    original_record(applied_chunk, applied_result)
                    plugin._control_references.invalidate(applied_chunk)

                plugin._control_references.record = lose_window_ledger
            elif mode == "unknown":
                async def unknown(_timeout):
                    raise RuntimeError("application unknown")

                submission.wait_result_async = unknown
        return submission

    session.submit = submit
    data = document()
    data["secondary_ee"] = secondary_document()
    data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
    data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel",
                       "order": "release_then_enter"}
    motion = decode_motion(data, "$.motion")
    failure, result = None, None
    try:
        result = await plugin._submit_revolute_door_bounded(
            target=target, motion=motion, ordinal=1, pose_candidates=motion.secondary_ee.pose.data,
        )
    except (PluginContractError, RuntimeError) as error:
        failure = error
    assert execution.closed and source.closed and all(seal.closed for seal in seals)
    return SimpleNamespace(execution=execution, plugin=plugin, attempts=attempts, captures=captures,
                           acknowledgments=acknowledgments, failure=failure, result=result, drains=drains,
                           session=session, target=target, restores=restores, waits=waits, planar=planar)


@pytest.mark.parametrize("phase", ["enter", "withdraw"])
def test_window_lowers_all_physical_frames_and_commits_only_after_full_ack(monkeypatch, tmp_path, phase):
    run = asyncio.run(window_run(monkeypatch, tmp_path, phase=phase))
    assert run.failure is None and run.result is not None
    assert run.execution.owned_hold_binding["owned_joint_ids"] == run.target.joint_ids
    assert run.execution.owned_hold_binding["captured_hold_positions"] == {}
    assert callable(run.execution.owned_hold_binding["to_physical"])
    assert callable(run.execution.owned_hold_binding["to_model"])
    chunk, seal = run.attempts[1]
    frames = chunk.tracks[0].frames
    assert len(frames) == 3 and len(frames[-1].axes) == 22
    assert tuple(frame.time_from_start_s for frame in frames) == (0., .05, .1)
    assert tuple(frame.values[0] for frame in frames) == tuple(.101+index*.001 for index in range(3))
    assert seal.handle_id == "window-seal-2"
    assert run.execution.reference_period_s == .1 and run.execution.legacy_reference_period_s == .2
    assert run.execution.frame_period_s == .05 and run.execution.max_window_s == .1
    assert run.acknowledgments == [dict.fromkeys(run.target.joint_ids, .101+2*.001)]


def test_zero_applied_stale_window_revalidates_every_frame_without_new_step(monkeypatch, tmp_path):
    run = asyncio.run(window_run(monkeypatch, tmp_path, "stale"))
    assert run.failure is None and run.result is not None
    assert run.execution.steps == 3 and run.execution.revalidations == 1
    old, fresh = run.attempts[1:]
    assert old[0].chunk_id != fresh[0].chunk_id and old[1].handle_id != fresh[1].handle_id
    assert old[0].tracks[0].frames == fresh[0].tracks[0].frames
    assert len(run.acknowledgments) == 1 and not run.drains


def test_zero_applied_fresh_soft_defer_restores_only_uncommitted_window(monkeypatch, tmp_path):
    run = asyncio.run(window_run(monkeypatch, tmp_path, "stale_defer"))
    assert run.failure is None and run.result is not None
    assert run.restores == [.30000000000000004] and len(run.waits) == 1
    assert len(run.attempts) == 2 and not run.acknowledgments and not run.drains


def test_zero_applied_soft_defer_requires_the_real_previous_ack_before_restoring(monkeypatch, tmp_path):
    run = asyncio.run(window_run(monkeypatch, tmp_path, "stale_defer_lost_ack"))
    assert isinstance(run.failure, PluginContractError)
    assert not run.restores and not run.waits and not run.acknowledgments


@pytest.mark.parametrize("mode", ["stale_interior", "stale_time", "stale_basis", "stale_drop"])
def test_fresh_validation_cannot_change_interior_targets_times_or_original_basis(monkeypatch, tmp_path, mode):
    run = asyncio.run(window_run(monkeypatch, tmp_path, mode))
    assert isinstance(run.failure, PluginContractError) and run.result is None
    assert len(run.attempts) == 2 and run.execution.steps == 2 and run.execution.revalidations == 1
    assert not run.acknowledgments


@pytest.mark.parametrize("mode", [
    "partial", "unknown", "wrong_chunk", "wrong_session", "short_ack", "missing_observation",
    "old_observation", "early_observation", "missing_ledger", "missing_start_ack",
])
def test_partial_unknown_missing_or_unowned_ack_never_commits_window(monkeypatch, tmp_path, mode):
    run = asyncio.run(window_run(monkeypatch, tmp_path, mode))
    assert run.failure is not None and run.result is None and not run.acknowledgments
    if mode in {"partial", "unknown"}:
        assert run.drains
    if mode != "missing_start_ack":
        assert not run.plugin._control_references.positions(
            run.captures[-1].run_id, run.captures[-1].generation, run.session.session_id, run.target.entity_id,
        )


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
def test_reference_window_grid_uses_public_physics_and_command_rate(policy):
    select = mission_module.MissionPlugin._select_reference_window_frame_period
    assert select(.1, physics_hz=60., rate_policy=policy, max_command_rate_hz=60.) == .05
    assert select(.1, physics_hz=100., rate_policy=policy, max_command_rate_hz=40.) == .05
    assert select(.1, physics_hz=1000., rate_policy=policy, max_command_rate_hz=1000.) == .05
    with pytest.raises(PluginContractError, match="no legal two-frame"):
        select(.01, physics_hz=60., rate_policy=policy, max_command_rate_hz=60.)


@pytest.mark.parametrize("physics_hz, policy, rate", [
    (None, "exact", 60.), (60., None, 60.), (60., "bad", 60.), (60., "exact", 0.),
])
def test_reference_window_grid_rejects_missing_or_invalid_clock(physics_hz, policy, rate):
    with pytest.raises(PluginContractError, match="valid clock"):
        mission_module.MissionPlugin._select_reference_window_frame_period(
            .1, physics_hz=physics_hz, rate_policy=policy, max_command_rate_hz=rate,
        )


def test_optional_window_selection_preserves_legal_low_rate_single_point_policy():
    select = mission_module.MissionPlugin._select_reference_window_frame_period
    assert mission_module.MissionPlugin._select_entry_reference_period(
        .2, physics_hz=60., rate_policy="exact", max_command_rate_hz=5.,
    ) == .4
    assert select(.2, physics_hz=60., rate_policy="exact", max_command_rate_hz=5., required=False) is None
    with pytest.raises(PluginContractError, match="no legal two-frame"):
        select(.2, physics_hz=60., rate_policy="exact", max_command_rate_hz=5.)
    with pytest.raises(PluginContractError, match="valid clock"):
        select(.2, physics_hz=None, rate_policy="exact", max_command_rate_hz=5., required=False)


def test_optional_window_requires_a_complete_reference_period_within_the_fresh_horizon():
    select = mission_module.MissionPlugin._select_reference_window_frame_period
    assert select(.1, physics_hz=60., rate_policy="exact", max_command_rate_hz=60.,
                  reference_period_s=.2, required=False) is None
    assert select(.1, physics_hz=37., rate_policy="exact", max_command_rate_hz=60., required=False) is None
    with pytest.raises(PluginContractError, match="valid reference period"):
        select(.1, physics_hz=60., rate_policy="exact", max_command_rate_hz=60., reference_period_s=.05)


@pytest.mark.parametrize("offset, maximum, period, message", [
    (.025, .1, 1/60, "physical tick grid"),
    (.1, .05, 1/60, "admitted duration"),
    (.1, None, None, "not enabled"),
])
def test_host_rejects_well_formed_windows_outside_the_admitted_grid_or_budget(offset, maximum, period, message):
    window = WholeBodyReferenceWindow(1., (
        WholeBodyReferenceFrame(0., {"joint": 0.}), WholeBodyReferenceFrame(offset, {"joint": .001}),
    ))
    command = WholeBodyCommand(window.frames[-1].positions, False, 0., .1, 0., None, reference_window=window)
    with pytest.raises(PluginContractError, match=message):
        mission_module.MissionPlugin._physical_reference_window(
            command, dict, basis_timestamp_s=1., frame_period_s=period, max_window_s=maximum,
            active_joint_ids=("joint",),
        )


def test_host_single_point_default_needs_no_window_timing_or_changed_mapping():
    command = WholeBodyCommand({"joint": .001}, False, 0., .1, 0., None)
    assert mission_module.MissionPlugin._physical_reference_window(
        command, dict, basis_timestamp_s=1., frame_period_s=None, max_window_s=None, active_joint_ids=("joint",),
    ) is None


def test_fresh_window_may_refresh_only_unsubmitted_inactive_coordinates():
    original = WholeBodyReferenceWindow(1., tuple(
        WholeBodyReferenceFrame(index/60, {"joint": index*.001, "inactive": .1}) for index in range(3)
    ))
    fresh = WholeBodyReferenceWindow(1., tuple(
        replace(frame, positions={**frame.positions, "inactive": .2}) for frame in original.frames
    ))
    mission_module.MissionPlugin._validate_retained_reference_window(original, fresh, ("joint",))


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
@pytest.mark.parametrize("physics_hz, maximum_rate, ticks_per_frame, final_tick, frame_count", [
    (60., 60., 3, 6, 3),
    (210., 210., 21, 21, 2),
    (1000., 1000., 50, 100, 3),
    (100., 40., 5, 10, 3),
])
def test_lowered_window_compiles_on_the_public_schedule_without_endpoint_or_rate_drift(
    monkeypatch, tmp_path, policy, physics_hz, maximum_rate, ticks_per_frame, final_tick, frame_count,
):
    run = asyncio.run(window_run(
        monkeypatch, tmp_path, physics_hz=physics_hz, rate_policy=policy, max_command_rate_hz=maximum_rate,
    ))
    assert run.failure is None and run.result is not None and len(run.acknowledgments) == 1
    chunk, _seal = run.attempts[1]
    track, = chunk.tracks
    frames = track.frames
    assert len(frames) == frame_count and 2 <= len(frames) <= 16
    assert frames[0].time_from_start_s == 0. and frames[-1].time_from_start_s == .1
    assert frames[-1].values == tuple(
        run.execution.proposal.frames[-1].positions[name] for name in frames[-1].axes
    )
    expected_ticks = tuple(range(0, final_tick+1, ticks_per_frame))
    compiled_track = compile_track_schedule(track, physics_dt_seconds=1/physics_hz, rate_policy=policy)
    compiled_chunk = compile_chunk_schedule(chunk, physics_dt_seconds=1/physics_hz, rate_policy=policy)
    assert compiled_track.track is track
    assert compiled_track.due_tick_offsets == expected_ticks
    assert compiled_track.final_tick_offset == compiled_chunk.final_tick_offset == final_tick
    assert tuple(tick.tick_offset for tick in compiled_chunk.control_ticks) == expected_ticks
    assert compiled_chunk.tracks == (compiled_track,)
    assert tuple(frame.frame_index for tick in compiled_chunk.control_ticks for frame in tick.frames) == tuple(
        range(frame_count)
    )
    assert tuple(frame.authored_time_s for tick in compiled_chunk.control_ticks for frame in tick.frames) == tuple(
        frame.time_from_start_s for frame in frames
    )
    assert all((later-earlier)/physics_hz >= 1/maximum_rate
               for earlier, later in pairwise(expected_ticks))
    assert compiled_chunk.final_tick_offset/physics_hz == .1
    bound = compiled_chunk.bind(chunk.observation.sim_tick+1)
    assert bound.final_tick == chunk.observation.sim_tick+1+final_tick
    final_control_tick = bound.at_tick(bound.final_tick)
    assert final_control_tick is not None and final_control_tick.frames[-1].frame_index == frame_count-1


def test_real_planar_roundtrip_canonicalizes_only_the_first_physical_frame_to_exact_ack(monkeypatch, tmp_path):
    run = asyncio.run(window_run(monkeypatch, tmp_path, "planar_complete"))
    assert run.failure is None and run.result is not None
    prior = run.attempts[0][0].tracks[0].frames[-1]
    frames = run.attempts[1][0].tracks[0].frames
    roundtrip = run.planar.to_parent(run.planar.to_local(prior.values))
    assert roundtrip != prior.values
    assert any(abs(old-new) == math.ulp(old) for old, new in zip(prior.values, roundtrip, strict=True))
    assert frames[0].values == prior.values
    proposal, = run.execution.proposals
    for frame, proposed in zip(frames[1:], proposal.frames[1:], strict=True):
        assert frame.values == run.planar.to_parent(tuple(proposed.positions[name] for name in frame.axes))


def test_real_planar_c1_uses_the_same_canonical_previous_and_retries_identical_physical_literals(monkeypatch, tmp_path):
    run = asyncio.run(window_run(monkeypatch, tmp_path, "planar_stale"))
    assert run.failure is None and run.result is not None and run.execution.revalidations == 1
    prior = run.attempts[0][0].tracks[0].frames[-1]
    old, fresh = run.attempts[1:]
    assert old[0].tracks[0].frames == fresh[0].tracks[0].frames
    assert old[0].tracks[0].frames[0].values == prior.values
    previous = run.execution.c1_previous
    first = run.execution.c1_window.frames[0]
    assert tuple(previous[name] for name in prior.axes) == run.planar.to_local(prior.values)
    assert all(first.positions[name] == previous[name] for name in prior.axes)


def test_real_planar_zero_restore_then_next_window_keeps_the_true_ack_literal(monkeypatch, tmp_path):
    run = asyncio.run(window_run(monkeypatch, tmp_path, "planar_zero_then_window"))
    assert run.failure is None and run.result is not None
    assert len(run.restores) == len(run.waits) == len(run.acknowledgments) == 1
    assert len(run.attempts) == 3 and run.execution.steps == 4
    prior = run.attempts[0][0].tracks[0].frames[-1]
    restored = tuple(run.execution.restored_command[name] for name in prior.axes)
    assert run.planar.to_parent(restored) != prior.values
    next_frames = run.attempts[2][0].tracks[0].frames
    assert next_frames[0].values == prior.values
    assert run.attempts[1][0].tracks[0].frames[0].values == prior.values
    for frame, proposed in zip(next_frames[1:], run.execution.proposals[1].frames[1:], strict=True):
        assert frame.values == run.planar.to_parent(tuple(proposed.positions[name] for name in frame.axes))


@pytest.mark.parametrize("mode, message", [
    ("planar_changed_start", "acknowledged drive reference"),
    ("planar_changed_target", "actuator reference window frame"),
])
def test_planar_roundtrip_budget_cannot_hide_real_baseline_or_future_target_changes(
    monkeypatch, tmp_path, mode, message,
):
    run = asyncio.run(window_run(monkeypatch, tmp_path, mode))
    assert isinstance(run.failure, PluginContractError) and message in str(run.failure)
    assert run.result is None and not run.acknowledgments
    assert len(run.attempts) == (1 if mode == "planar_changed_start" else 2)
