"""Rejected openings retain an acknowledged jaw hold without new SDK frames."""

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.api.services import ControlAxisDescriptor
from fastsim.control import ChunkStatus, ControlObservationRef
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim.plugins.easy import PluginControlStatus
from fastsim_plugin_mission_test_support.clock import RunClock

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind, decode_motion, door_execution
from fastsim_plugin_mission.task.solver.models import TaskSolverBackend, TaskSolverConfiguration, TaskSolverRole
from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile, RobotModelDefinition
from fastsim_plugin_mission.task.unisolver import Ok
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyState

from ..task.test_revolute_door_motion import document, secondary_document
from .test_curobo_profile_runtime import _configured_plugin, _RevalidationLease
from .test_fastsim_contract import _binding, _Scenario


async def retained_run(monkeypatch, tmp_path, failure=None, *, execution_hook=None, control_result_hook=None):
    plugin, jaw, template_lease, _, _ = await _configured_plugin(monkeypatch, tmp_path)
    names = jaw.joint_ids if failure == "overlap" else ("body1", "body2")
    space = replace(jaw.descriptor.command_spaces[0],
                    axes=tuple(ControlAxisDescriptor(name, ("rad",)) for name in names))
    body = replace(jaw, group="body", joint_ids=names,
                   descriptor=replace(jaw.descriptor, resource_group="body", command_spaces=(space,)))
    plugin._motion_timeout_s = 1.
    plugin._validate_tree_holds = lambda *args: None
    plugin._pose_entity_ids = {"door": "doors.door"}
    template = template_lease.revalidation.validated_at
    scenario = _Scenario(template.run_id, template.plan_digest)
    plugin._timing_context = PluginRuntimeContext(
        template.run_id, template.plan_digest, _binding(),
        PluginServices({"run.info": RunClock(scenario, physics_hz=100.)}),
    )
    body_views, leases, sources, paths, worker_failures = [], [], [], [], []
    session = plugin._session

    def observation(view, index):
        return ControlObservationRef(run_id=view.run_id, generation=view.generation, sim_tick=index,
                                     sim_time_s=index*.1, sequence=index, captured_monotonic_ns=index,
                                     schema_version="fastsim.observation/1")

    def view(index):
        result = SimpleNamespace(**vars(template))
        result.capture_id = f"capture-{index}"
        result.observation_ref = observation(result, index)
        result.frame_catalog = SimpleNamespace(frames=(SimpleNamespace(frame_id="world", kind=FrameKind.WORLD),))
        result.scene_catalog = SimpleNamespace(links=(SimpleNamespace(
            link_id="panel-id", entity_id="doors.door", authored_name="panel",
        ),))
        result.scene_state = SimpleNamespace(link_states=(SimpleNamespace(
            link_id="panel-id",
            pose=SimpleNamespace(frame_id="world", xyz_m=(0., 0., 0.), quat_xyzw=(0., 0., 0., 1.)),
        ),))
        result.positions = {"body1": .4, "body2": .5, "joint1": .8-index*.00001, "joint2": .9-index*.00001}
        return result

    class Capture:
        robot = None
        swept_obstacle_names = ("panel",)
        def __init__(self, *args):
            pass
        def begin_motion(self, *args):
            pass
        def state(self, captured):
            return WholeBodyState(dict(captured.positions), captured.observation_ref.sim_time_s,
                                  0., None, None, None, None, ())
        @staticmethod
        def physical_positions(positions):
            return dict(positions)
        solver_positions = physical_positions

    async def body_capture(*, resources, **kwargs):
        captured = view(len(body_views)+1)
        captured.targets = (body.descriptor,)
        body_views.append(captured)
        lease = _RevalidationLease(captured, captured)
        leases.append(lease)
        resources.push_async_callback(lease.close)
        return lease

    class Execution:
        serial_handoff = True
        steps = 0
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
            self.handoff = SimpleNamespace(primary_cleared=False, release_unloading=True,
                                           release_clearance_opening=True, door_stationary=True,
                                           phase="release", _release_drive_preparation_enabled=False,
                                           release_targets={"joint1": .84, "joint2": .94})
        def step(self, state):
            self.steps += 1
            complete = self.steps == (6 if failure == "mixed" else 5)
            return WholeBodyCommand(state.positions, complete, .8, .01, 0., 0., phase="release")
        def admit_physical_release(self, state, scene_catalog, requested, duration):
            if failure == "mixed" and self.steps == 3:
                self.diagnostics["release_opening_status"] = "admitted_model_path"
                return {**{name: state.positions[name] for name in requested},
                        "joint1": state.positions["joint1"]+.0005}
            self.diagnostics["release_opening_status"] = "opening_model_uncertified"
            return {name: state.positions[name] for name in requested}
        def close(self):
            self.closed = True

    execution = Execution()
    if execution_hook is not None:
        execution_hook(execution, plugin, template)
    monkeypatch.setattr(mission_module, "WholeBodyCapture", Capture)
    monkeypatch.setattr(door_execution, "RevoluteDoorExecution", lambda *args, **kwargs: execution)
    plugin._capture_wholebody_step = body_capture
    limits = {key: dict.fromkeys(names, value)
              for key, value in (("velocity", 1.), ("acceleration", 4.), ("jerk", 60.))}
    model = RobotModelDefinition("robot", {}, names, ("right", "left"), "base", limits,
                                dict.fromkeys(names, "rad"), {}, ())
    plugin._solver_configuration = TaskSolverConfiguration((TaskSolverBackend(
        "door_qp", "wholebody_qp", TaskSolverRole.WHOLEBODY, WholeBodyQPConfig("robot.urdf", "right", dt=.1),
        robot_reference_link="base", robot_model=model,
        motion=NumericMotionProfile((), {"velocity": limits["velocity"]}),
    ),), ())
    plugin._solver_session = SimpleNamespace(wholebody_backend=lambda key: Ok(SimpleNamespace(start=lambda: object())),
                                            configure_motion=lambda *args: Ok(None))
    data = document()
    data["secondary_ee"] = secondary_document()
    data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
    data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel",
                       "order": "release_then_enter"}
    motion = decode_motion(data, "$.motion")
    release = JointMotion("release", MotionKind.JOINTS, motion.robot, {"joint1": .9, "joint2": 1.})
    plugin._external_door_release = lambda motion: release
    plugin._target_for_motion = lambda motion: jaw
    monkeypatch.setattr(mission_module, "physical_joint_path_timing", lambda *args, **kwargs: SimpleNamespace(
        scheduled_duration_s=.1, velocity_limited_interval_s=.1, interval_s=.1, missing_velocity_limits=()))

    async def evidence(source, live, **kwargs):
        return SimpleNamespace(capture_id=source.view.planning.capture_id, actor=live.actor, group=live.group,
                               generation=source.view.planning.generation, sim_tick=1, world_revision=1,
                               catalog_revision=1, geometry_revision=1, geometry_transform_revision=1,
                               geometry_transform_count=0, geometry_resource_reference_count=0, resources=(),
                               scene_state_sha256="a"*64, frame_transforms_sha256="b"*64,
                               geometry_transforms_sha256="c"*64)

    plugin._capture_evidence = evidence
    runner = plugin._run_retained_thread

    async def supervised(label, function, *args, **kwargs):
        def invoke():
            try:
                return function(*args)
            except BaseException as error:
                worker_failures.append((label, error))
                raise
        return await runner(label, invoke, **kwargs)

    plugin._run_retained_thread = supervised

    class Source:
        closed = False
        close_attempts = 0
        def __init__(self, captured):
            self.view = SimpleNamespace(planning=captured, target=lambda actor, group: SimpleNamespace(
                actor=jaw.actor, group=jaw.group, entity_id=jaw.entity_id, joint_ids=jaw.joint_ids,
                positions=tuple(captured.positions[name] for name in jaw.joint_ids), position_units=jaw.position_units,
            ))
        async def close(self):
            self.close_attempts += 1
            if len(sources) == 2 and failure in {"close", "close_cancel"}:
                if failure == "close_cancel":
                    raise asyncio.CancelledError("capture close cancelled")
                raise RuntimeError("capture close failed")
            self.closed = True

    async def acquire(*args, **kwargs):
        captured = view(10+len(sources))
        if sources:
            if failure == "run":
                captured.run_id = "other-run"
            elif failure == "generation":
                captured.generation += 1
            elif failure == "session":
                plugin._session = SimpleNamespace(session_id="other-session")
            elif failure == "reference_missing":
                plugin._control_references.clear()
            elif failure == "one_axis_missing":
                plugin._control_references.clear()
                plugin._control_references.record_completed_positions(
                    template.run_id, template.generation, session.session_id, jaw.entity_id,
                    {"joint1": paths[0][-1][0]},
                )
            elif failure == "reference_changed":
                plugin._control_references.record_completed_positions(
                    template.run_id, template.generation, session.session_id, jaw.entity_id, {"joint1": .79},
                )
            elif failure == "other_axis_changed":
                plugin._control_references.record_completed_positions(
                    template.run_id, template.generation, session.session_id, jaw.entity_id, {"joint2": .89},
                )
            elif failure == "capture_cancel":
                raise asyncio.CancelledError("capture cancelled")
        source = Source(captured)
        sources.append(source)
        return source

    async def control(path, *, source, **kwargs):
        paths.append(tuple(tuple(row) for row in path))
        if failure == "sdk_failed":
            raise RuntimeError("SDK failed before ACK")
        if failure == "sdk_cancelled":
            raise asyncio.CancelledError("SDK cancelled before ACK")
        if failure == "sdk_partial":
            return SimpleNamespace(ok=False, status=PluginControlStatus.CONTROL_FAILED,
                                   chunk_id="partial-jaw", message="SDK partially applied then failed",
                                   raw=SimpleNamespace(terminal=SimpleNamespace(
                                       status=ChunkStatus.FAILED, applied_batches=1, applied_frames=1,
                                       diagnostics={"message": "partial jaw frame"}, final_observation=None,
                                   )))
        captured = source.view.planning
        result = SimpleNamespace(ok=True, status=PluginControlStatus.SUCCEEDED, raw=SimpleNamespace(
            terminal=SimpleNamespace(status=ChunkStatus.SUCCEEDED, final_observation=observation(captured, 30)),
        ))
        if control_result_hook is not None:
            control_result_hook(result, captured)
        return result

    plugin._client = SimpleNamespace(capture=acquire, control=SimpleNamespace(joints=control))
    error = None
    try:
        result = await plugin._submit_revolute_door_bounded(
            target=body, motion=motion, ordinal=1, pose_candidates=motion.secondary_ee.pose.data,
        )
    except (RuntimeError, PluginContractError, asyncio.CancelledError) as caught:
        result, error = None, caught
    assert execution.closed and all(lease.closed for lease in leases)
    assert execution.reference_period_s == .1
    assert execution.legacy_reference_period_s == .2
    references = plugin._control_references.positions(template.run_id, template.generation,
                                                      session.session_id, jaw.entity_id)
    return SimpleNamespace(result=result, error=error, plugin=plugin, execution=execution,
                           sources=sources, paths=paths, references=references, worker_failures=worker_failures)


def test_nonempty_rejected_openings_keep_one_acknowledged_hold_with_zero_new_frames(monkeypatch, tmp_path):
    run = asyncio.run(retained_run(monkeypatch, tmp_path))
    assert run.error is None and run.result is not None
    assert len(run.sources) == 4 and len(run.paths) == 1
    assert run.references["joint1"] == run.paths[0][-1][0]
    assert run.references["joint2"] == run.paths[0][-1][1]
    assert run.sources[-1].view.planning.positions["joint1"] != run.references["joint1"]
    assert all(source.closed and source.close_attempts == 1 for source in run.sources)
    assert not run.worker_failures
    checked = [payload for topic, payload in run.plugin._events.events
               if topic == "mission.revolute_door.release.checked"]
    assert [item["target_status"] for item in checked] == ["requested"]+["reference_retained"]*3
    assert all(item["release_opening_status"] == "opening_model_uncertified" for item in checked)
    assert all(item["retained_joints"] == dict(zip(("joint1", "joint2"), run.paths[0][-1], strict=True))
               for item in checked[1:])
    completed = [payload for topic, payload in run.plugin._events.events if topic == "mission.capture.completed"]
    assert len(completed) == 1
    assert run.execution.diagnostics["release_applied_kind"] == "hold"


def test_real_opening_invalidates_prior_hold_and_the_next_rejection_applies_one_new_hold(monkeypatch, tmp_path):
    run = asyncio.run(retained_run(monkeypatch, tmp_path, "mixed"))
    assert run.error is None and run.result is not None
    assert len(run.sources) == 5 and len(run.paths) == 3
    assert run.paths[0][0] == run.paths[0][-1]
    assert run.paths[1][-1][0] > run.paths[1][0][0]
    assert run.paths[2][0] == run.paths[2][-1] and run.paths[2][-1] != run.paths[0][-1]
    assert run.references["joint1"] == run.paths[2][-1][0]
    assert run.references["joint2"] == run.paths[2][-1][1]
    checked = [payload for topic, payload in run.plugin._events.events
               if topic == "mission.revolute_door.release.checked"]
    assert [item["target_status"] for item in checked] == [
        "requested", "reference_retained", "requested", "requested", "reference_retained",
    ]
    assert checked[1]["retained_joints"] != checked[-1]["retained_joints"]
    assert not run.worker_failures and all(source.closed for source in run.sources)


def test_overlapping_body_and_jaw_group_cannot_retain_a_hold_across_body_writes(monkeypatch, tmp_path):
    run = asyncio.run(retained_run(monkeypatch, tmp_path, "overlap"))
    assert run.error is None and run.result is not None
    assert len(run.sources) == len(run.paths) == 4
    assert all(path[0] == path[-1] for path in run.paths)
    assert all(payload["target_status"] == "requested" for topic, payload in run.plugin._events.events
               if topic == "mission.revolute_door.release.checked")
    assert run.references["joint1"] == run.paths[-1][-1][0]
    assert run.references["joint2"] == run.paths[-1][-1][1]
    assert not run.worker_failures


@pytest.mark.parametrize("failure", [
    "run", "generation", "session", "reference_missing", "one_axis_missing", "reference_changed", "other_axis_changed",
])
def test_retaining_a_hold_requires_its_original_identity_and_complete_unchanged_reference(
    monkeypatch, tmp_path, failure,
):
    run = asyncio.run(retained_run(monkeypatch, tmp_path, failure))
    assert isinstance(run.error, PluginContractError) and run.result is None
    assert "acknowledged" in str(run.error)
    assert len(run.paths) == 1 and len(run.sources) == 2
    assert all(source.closed for source in run.sources)
    assert not any(payload.get("target_status") == "reference_retained"
                   for topic, payload in run.plugin._events.events if topic == "mission.revolute_door.release.checked")


@pytest.mark.parametrize("failure", [
    "sdk_failed", "sdk_cancelled", "sdk_partial", "capture_cancel", "close", "close_cancel",
])
def test_preservation_never_masks_failed_ack_cancel_or_capture_close_failure(monkeypatch, tmp_path, failure):
    run = asyncio.run(retained_run(monkeypatch, tmp_path, failure))
    expected = (asyncio.CancelledError if failure in {"sdk_cancelled", "capture_cancel", "close_cancel"}
                else PluginContractError if failure == "sdk_partial" else RuntimeError)
    assert isinstance(run.error, expected) and run.result is None
    assert len(run.paths) == 1
    assert len(run.sources) == (1 if failure in {"sdk_failed", "sdk_cancelled", "sdk_partial", "capture_cancel"} else 2)
    if failure in {"sdk_failed", "sdk_cancelled", "sdk_partial"}:
        assert "release_applied_kind" not in run.execution.diagnostics
        assert "joint1" not in run.references and "joint2" not in run.references
    elif failure in {"close", "close_cancel"}:
        assert str(run.error).startswith("capture close")
        assert run.sources[-1].close_attempts == 1 and not run.sources[-1].closed
        assert not run.worker_failures
