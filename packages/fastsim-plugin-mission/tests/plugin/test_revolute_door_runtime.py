import asyncio
import math
from contextlib import AsyncExitStack
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.control import CompletionPolicy
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim_plugin_mission_test_support.clock import RunClock

from fastsim_plugin_mission import plugin as mission_module
from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.solver.models import TaskSolverBackend, TaskSolverConfiguration, TaskSolverRole
from fastsim_plugin_mission.task.solver.robot_models import NumericMotionProfile, RobotModelDefinition
from fastsim_plugin_mission.task.unisolver import Ok
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyCommand, WholeBodyState

from ..task.test_revolute_door_motion import document, secondary_document
from .test_curobo_profile_runtime import _configured_plugin
from .test_fastsim_contract import _binding, _Scenario


@pytest.mark.parametrize("stage", ["prepare", "revalidate"])
@pytest.mark.parametrize("failure", ["transient", "exhausted", "reset", "cancelled", "close"])
@pytest.mark.parametrize("carrying", [False, True])
def test_wholebody_recaptures_before_solving_and_closes_each_attempt(monkeypatch, stage, failure, carrying):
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
                assert kwargs["expected_motion_entities"] == (("door", "milk", "robot") if carrying
                                                             else ("door", "robot"))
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
                    robot_collision_exempt_entities=("milk",) if carrying else (),
                )
                assert len(leases) == 2 and not leases[-1].closed and not valid_closed
            else:
                expected = (asyncio.CancelledError if failure == "cancelled" else
                            RuntimeError if failure == "close" else mission_module.PlanningCaptureError)
                with pytest.raises(expected):
                    await plugin._capture_wholebody_step(
                        capture=capture, target_entity_id="robot", door_entity_id="door", resources=resources,
                        robot_collision_exempt_entities=("milk",) if carrying else (),
                    )
                assert len(leases) == (3 if failure == "exhausted" else 1)
        assert all(lease.closed for lease in leases)
        assert bool(valid_closed) == (failure == "transient")

    asyncio.run(run())


@pytest.mark.parametrize("outcome,mode", [
    (outcome, mode) for outcome in ("complete", "reject", "budget", "stale-start")
    for mode in ("single", "secondary", "handoff", "carrying")
] + [("stale-later", "single"), ("stale-later-exhausted", "single"), ("stale-later-unsafe", "single"),
     ("incremental-release", "handoff"), ("release-clear-hold", "handoff"),
     ("release-unload-hold", "handoff"),
     ("release-unload-overlap", "handoff"),
     ("preflight-revalidate", "handoff"),
     ("preflight-failed", "handoff"),
     ("preflight-publication-failed", "handoff"),
     ("policy-failed", "handoff")])
@pytest.mark.parametrize("with_reference", [False, True])
@pytest.mark.parametrize("explicit_incremental", [False, True])
def test_wholebody_uses_revalidated_state_atomic_seal_and_angle_completion(
    monkeypatch, tmp_path, outcome, mode, with_reference, explicit_incremental,
):
    secondary, handoff = mode in ("secondary", "handoff"), mode == "handoff"
    async def run():
        plugin, target, lease, _service, _solver = await _configured_plugin(monkeypatch, tmp_path)
        clock_view = lease.revalidation.validated_at
        scenario = _Scenario(clock_view.run_id, clock_view.plan_digest)
        plugin._timing_context = PluginRuntimeContext(
            clock_view.run_id, clock_view.plan_digest, _binding(), PluginServices({"run.info": RunClock(scenario)}),
        )
        body_overlap = outcome == "release-unload-overlap"
        single_retry = outcome.startswith("stale-later")
        restored_single_commands = []
        if single_retry:
            monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 2)
            plugin._run_id, plugin._plan_digest = clock_view.run_id, clock_view.plan_digest
        unload_hold = outcome in {"release-unload-hold", "release-unload-overlap"}
        clear_hold = outcome == "release-clear-hold" or unload_hold
        incremental = outcome == "incremental-release" or clear_hold
        preflight = outcome == "preflight-revalidate"
        failed_policy = outcome == "policy-failed"
        failed_preflight = outcome in {"preflight-failed", "preflight-publication-failed"} or failed_policy
        if body_overlap:
            # A larger body transport can cover the jaw too. It cannot rely
            # on another resource retaining a reference across body writes.
            target.joint_ids += ("grip",)
            target.positions += (0.,)
            target.position_units += ("m",)
        plugin._motion_timeout_s = (
            1.0 if single_retry else 0.8 if unload_hold else 0.6 if clear_hold else 0.3 if incremental or preflight else 0.1
        )
        observed = []
        preflight_seals = []
        background_failures = []
        task_authority = SimpleNamespace(revoked=False)
        failed_publications = []
        failed_context_publications = []
        preflight_error = RuntimeError("serial handoff gradual release stalled" if failed_policy else
                                      "serial release preload exit rejected: cartesian_cartesian_ik_rejected")
        retained_worker = plugin._run_retained_thread
        original_publish = plugin._publish

        def publish(topic, payload):
            if failed_preflight and topic == "mission.revolute_door.preflight":
                if task_authority.revoked:
                    raise RuntimeError("event authority revoked by a retained worker failure")
                assert not lease.closed and not lease.revalidation.closed
                assert not plugin._session.submissions
                assert not background_failures
                failed_publications.append(payload)
                if outcome == "preflight-publication-failed":
                    raise RuntimeError("injected preflight evidence publication failure")
            elif failed_preflight and topic == "mission.revolute_door.preflight.context":
                assert failed_publications and not task_authority.revoked
                assert not lease.closed and not lease.revalidation.closed
                assert not plugin._session.submissions and not background_failures
                failed_context_publications.append(payload)
            return original_publish(topic, payload)

        plugin._publish = publish

        async def observe_retained_worker(label, function, *args, **kwargs):
            def monitored_call():
                try:
                    return function(*args)
                except BaseException as error:
                    # Retained-task supervision sees failures at this boundary,
                    # before an outer await/catch can classify them as control flow.
                    background_failures.append((label, error))
                    task_authority.revoked = True
                    raise

            return await retained_worker(label, monitored_call, **kwargs)

        plugin._run_retained_thread = observe_retained_worker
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
            swept_obstacle_names = frozenset(("panel",))
            def begin_motion(self, motion, planar_joints, *, robot_collision_exempt_entities=()):
                assert not planar_joints
                assert robot_collision_exempt_entities == (("objects.milk",) if mode == "carrying" else ())

            def physical_positions(self, positions):
                return positions

            def solver_positions(self, positions):
                return positions

            def __init__(self, config, motion, robot_entity, door_entity, reference_link):
                assert reference_link == "base"
                assert not hasattr(config, "reference_link")
                assert config.full_trajectory_duration_s == 0.

            async def prepare(self, source):
                assert source is lease
                if preflight or single_retry:
                    if observed:
                        assert lease.closed and lease.revalidation.closed
                    lease.closed = lease.revalidation.closed = False
                    # Give every refreshed observation a distinct submission
                    # seal so reuse of the preflight capture is detectable.
                    seal = SimpleNamespace(**vars(lease.revalidation.submission))
                    seal.handle_id = f"preflight-seal-{len(preflight_seals)}"
                    lease.revalidation.submission = seal
                    lease.revalidation.validated_at.capture_id = f"preflight-capture-{len(preflight_seals)}"
                    preflight_seals.append(seal)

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
                positions = dict(zip(target.joint_ids, target.positions, strict=True))
                if clear_hold:
                    apertures = ((0., .0002, .00015, .0001, .00055, .00050, .00045, .00045)
                                 if unload_hold else (0., .0002, .0002, .00055, .0006, .0006))
                    positions["grip"] = apertures[len(observed)-1]
                return WholeBodyState(positions, 0, 0, None, None, None, None, ())

        class Execution:
            steps = 0
            closed = False
            def __init__(self):
                self.diagnostics = {}
                self._failed_preflight_diagnostics = None
                self.serial_handoff = clear_hold or preflight or failed_preflight
                self.handoff = SimpleNamespace(release_targets={}, primary_cleared=False,
                                               release_unloading=False, release_clearance_opening=False,
                                               door_stationary=True, phase="pull",
                                               _release_drive_preparation_enabled=False)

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

            def _checkpoint_single_command(self):
                if not single_retry or self.steps == 0:
                    return None
                return SimpleNamespace(values={"command_q": dict(self.command_q), "steps": self.steps})

            def _command_positions(self, q, state):
                return dict(q)

            def _restore_single_command(self, checkpoint):
                restored_single_commands.append(checkpoint)
                self.command_q = dict(checkpoint.values["command_q"])
                self.steps = checkpoint.values["steps"]

            def step(self, state):
                self.steps += 1
                self.command_q = dict(state.positions)
                if self.serial_handoff:
                    assert self.handoff.swept_obstacle_names == frozenset(("panel",))
                if secondary and self.steps == 1:
                    expected = (1, 0.3, 0) if handoff and len(observed) > 1 else (0.3, 1, 0)
                    assert state.secondary_goals[0].position == pytest.approx(expected)
                elif handoff:
                    assert state.secondary_goals[0].position == pytest.approx((1, 0.3, 0))
                else:
                    assert not state.secondary_goals  # Resolve once at Motion start.
                if outcome == "reject":
                    raise RuntimeError("wholebody QP rejected: primal infeasible")
                if failed_preflight:
                    self.handoff.phase = "release"
                    self.diagnostics = {"sim_time_s": -1., "compound_attempts": [{"status": "old_success"}]}
                    self._failed_preflight_diagnostics = {
                        "sim_time_s": state.timestamp,
                        "serial_policy_failed": True, "preflight_failed": not failed_policy,
                        "handoff_phase": "release",
                        "raw_model_positions": dict(state.positions),
                        "compound_attempts": ([] if failed_policy else [{"stage": "body_exit", "candidate_index": 3,
                                                                       "status": "cartesian_ik_rejected",
                                                                       "sim_time_s": -0.125}]),
                    }
                    raise preflight_error
                if preflight and self.steps == 1:
                    from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired

                    assert not plugin._session.submissions
                    raise DoorRevalidationRequired("preflight finished; capture again")
                if preflight and self.steps == 2:
                    assert not self.closed and not plugin._session.submissions
                    assert len(observed) == len(preflight_seals) == 2
                if incremental:
                    if clear_hold:
                        # A paused short release window keeps its measured
                        # aperture target; later clearance stops the pending
                        # .0007 opening reference at the actual .00055 aperture.
                        values = {1: .0005, 4 if unload_hold else 3: .0007}
                        self.handoff.release_unloading = unload_hold and self.steps in {2, 3, 5}
                        self.handoff.release_targets = ({"grip": values[self.steps]}
                                                        if self.steps in values else
                                                        {"grip": state.positions["grip"]}
                                                        if self.handoff.release_unloading else {})
                        boundary = 6 if unload_hold else 4
                        self.handoff.primary_cleared = self.steps >= boundary
                        self.handoff.phase = "release" if self.steps < boundary else "withdraw"
                        return WholeBodyCommand(state.positions, self.steps == (8 if unload_hold else 6),
                                                0.8, 0.05, 0.0, 0.4,
                                                phase=self.handoff.phase)
                    self.handoff.release_targets = {"grip": self.steps * .0005} if self.steps <= 2 else {}
                    self.handoff.phase = "release" if self.steps <= 2 else "push"
                    return WholeBodyCommand(state.positions, self.steps == 4, 0.8, 0.05, 0.0, 0.4,
                                            phase=self.handoff.phase)
                complete = self.steps == (3 if preflight else 2) and outcome in {
                    "complete", "stale-start", "preflight-revalidate",
                }
                if single_retry:
                    complete = self.steps == 3
                return WholeBodyCommand(state.positions, complete,
                                        0.8 if self.steps == 2 else 0.0, 0.05, 0.0, 0.4)

            def close(self):
                self.closed = True
                if failed_preflight:
                    for attempt in self._failed_preflight_diagnostics["compound_attempts"]:
                        attempt["status"] = "closed"
                    self._failed_preflight_diagnostics["raw_model_positions"].clear()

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
        plugin._pose_entity_ids = {"door": "doors.door", "milk": "objects.milk"}
        velocity_limits = {name: .25 + .05 * index for index, name in enumerate(target.joint_ids)}
        construction_limits = {
            "velocity": dict.fromkeys(target.joint_ids, 1.),
            "acceleration": dict.fromkeys(target.joint_ids, 4.),
            "jerk": dict.fromkeys(target.joint_ids, 60.),
        }
        robot_model = RobotModelDefinition(
            "robot", {}, target.joint_ids, ("right", "left"), "base", construction_limits,
            dict.fromkeys(target.joint_ids, "rad"), {}, (),
        )
        plugin._solver_configuration = TaskSolverConfiguration((TaskSolverBackend(
            "door_qp", "wholebody_qp", TaskSolverRole.WHOLEBODY,
            WholeBodyQPConfig("robot.urdf", "right", dt=0.1,
                              full_trajectory_duration_s=20. if explicit_incremental else 0.),
            robot_reference_link="base",
            robot_model=robot_model,
            motion=NumericMotionProfile((), {"velocity": velocity_limits}),
        ),), ())
        monkeypatch.setattr(mission_module, "WholeBodyCapture", Capture)
        from fastsim_plugin_mission.task.motions import door_execution
        def create_execution(*args, **kwargs):
            expected_reference = {**initial_reference, **({"grip": 0.} if clear_hold and not body_overlap else {})}
            assert args[-1] == (expected_reference if with_reference else None)
            # Speculative rollout must receive the same per-joint limits that
            # were admitted to the live solver, including lower nonuniform caps.
            assert kwargs["planning_velocity_limits"] == configurations[-1][1].velocity_limits == velocity_limits
            assert kwargs == {"planning_velocity_limits": velocity_limits, "revalidate_after_planning": True,
                              "transfer_limits": ({**construction_limits, "velocity": velocity_limits}
                                                  if preflight or clear_hold or failed_preflight else None),
                              "transfer_duration_budget_s": plugin._motion_timeout_s,
                              **({"external_release": True} if incremental else {})}
            return execution
        monkeypatch.setattr(door_execution, "RevoluteDoorExecution", create_execution)
        data = document()
        if explicit_incremental:
            data["execution_mode"] = "incremental"
        if mode == "carrying":
            data["robot_collision_exempt_objects"] = ["milk"]
        if secondary:
            data["secondary_ee"] = secondary_document()
        if handoff:
            data["handoff"] = {"pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel"}
            if preflight or clear_hold or failed_preflight:
                data["handoff"]["order"] = "release_then_enter"
            data["secondary_ee"]["target"]["pose"].update(frame="object_link", object="door", link="panel")
            view = lease.revalidation.validated_at
            view.frame_catalog = SimpleNamespace(frames=(SimpleNamespace(frame_id="world", kind=FrameKind.WORLD),))
            view.scene_catalog = SimpleNamespace(links=(SimpleNamespace(
                link_id="panel-id", entity_id="doors.door", authored_name="panel",
            ),))
        motion = decode_motion(data, "$.motion")
        release_calls = []
        release_holds = []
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
                if unload_hold and not body_overlap:
                    assert len(observed) == (1, 2, 4, 5)[len(release_calls)]
                else:
                    assert len(observed) == len(release_calls) + 1
                assert len(plugin._session.submissions) == len(observed)
                assert kwargs["physical_duration_s"] == .1
                assert kwargs["motion"].completion == ("all_frames_applied" if clear_hold else "controller_done")
                release_calls.append(dict(kwargs["motion"].joints))
                release_holds.append(kwargs["physical_hold_joint_ids"])
                assert callable(kwargs["physical_admission"]) is clear_hold
                assert kwargs["physical_expected_motion_entities"] == (
                    (target.entity_id, "doors.door") if clear_hold else ()
                )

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
        if single_retry:
            original_submit = plugin._submit_sealed_arm_control

            async def submit_single(session, chunk, **kwargs):
                attempted_chunks.append(chunk)
                if len(attempted_chunks) > 1 and (
                    outcome != "stale-later" or len(attempted_chunks) == 2
                ):
                    error_type = (mission_module.PlanningCaptureError if outcome == "stale-later-unsafe"
                                  else mission_module._UnappliedSealedCaptureStale)
                    raise error_type("CAPTURE_STALE", "injected expired observation")
                return await original_submit(session, chunk, **kwargs)

            plugin._submit_sealed_arm_control = submit_single
        if outcome == "reject":
            with pytest.raises(RuntimeError, match="infeasible"):
                await plugin._submit_revolute_door_bounded(
                    target=target, motion=motion, ordinal=1, pose_candidates=candidates,
                )
            assert not plugin._session.submissions
        elif failed_preflight:
            expected_failure = "gradual release stalled" if failed_policy else "serial release preload exit rejected"
            with pytest.raises(RuntimeError, match=expected_failure) as caught:
                await plugin._submit_revolute_door_bounded(
                    target=target, motion=motion, ordinal=1, pose_candidates=candidates,
                )
            assert caught.value is preflight_error
            frames = []
            traceback = caught.value.__traceback__
            while traceback is not None:
                frames.append(traceback.tb_frame.f_code.co_name)
                traceback = traceback.tb_next
            assert "advance_door" in frames and "step" in frames
            assert not task_authority.revoked and not background_failures
            assert execution.steps == len(observed) == 1
            assert not plugin._session.submissions
            assert len(failed_publications) == 1
            evidence = failed_publications[0]
            view = lease.revalidation.validated_at
            assert {name: evidence[name] for name in (
                "capture_id", "run_id", "generation", "plan_digest", "sim_tick",
            )} == {"capture_id": view.capture_id, "run_id": view.run_id, "generation": view.generation,
                  "plan_digest": view.plan_digest, "sim_tick": view.publication.sim_tick}
            assert evidence["next"] == "failed" and evidence["control_steps"] == 0
            expected_positions = dict(zip(target.joint_ids, target.positions, strict=True))
            assert evidence["physical_positions"] == expected_positions
            assert evidence["diagnostics"]["raw_model_positions"] == expected_positions
            assert evidence["diagnostics"]["sim_time_s"] == 0
            assert evidence["diagnostics"]["serial_policy_failed"] is True
            assert evidence["diagnostics"]["preflight_failed"] is (not failed_policy)
            assert evidence["diagnostics"]["handoff_phase"] == "release"
            expected_context = ([] if failed_policy else [
                {"stage": "body_exit", "candidate_index": 3, "status": "cartesian_ik_rejected", "sim_time_s": -0.125},
            ])
            assert "compound_attempts" not in evidence["diagnostics"]
            context = evidence["diagnostics"]["preflight_context"]
            assert context == {
                "context_id": f"{view.run_id}:{view.generation}:{view.capture_id}:0",
                "context_event_count": len(expected_context), "compound_attempts_count": len(expected_context),
                "entry_route_proposal_present": False, "data_source": "retained_policy_planning_history",
            }
            assert evidence["diagnostics"]["capture_to_command_wall_s"] >= 0
            assert plugin._control_references.positions(
                view.run_id, view.generation, plugin._session.session_id, target.entity_id,
            ) == (initial_reference if with_reference else {})
            recorded = [payload for topic, payload in plugin._events.events
                        if topic == "mission.revolute_door.preflight"]
            recorded_context = [payload for topic, payload in plugin._events.events
                                if topic == "mission.revolute_door.preflight.context"]
            assert not any(topic == "mission.revolute_door.progress" for topic, _ in plugin._events.events)
            if outcome == "preflight-publication-failed":
                assert not recorded
                assert not recorded_context and not failed_context_publications
                assert preflight_error.__notes__ == [
                    "additional Mission door preflight failure evidence error: RuntimeError: "
                    "injected preflight evidence publication failure",
                ]
            else:
                assert recorded == failed_publications
                assert recorded_context == failed_context_publications
                assert [row["value"] for row in recorded_context] == expected_context
                for index, row in enumerate(recorded_context):
                    assert row["context_id"] == context["context_id"]
                    assert row["context_index"] == index and row["context_event_count"] == len(expected_context)
                    assert row["context_kind"] == "compound_attempt" and row["failure_sim_time_s"] == 0
                    assert row["data_source"] == "retained_policy_planning_history"
                    assert all(row[name] == evidence[name] for name in (
                        "ordinal", "motion", "control_steps", "capture_id", "run_id", "generation",
                        "plan_digest", "sim_tick",
                    ))
                assert not hasattr(preflight_error, "__notes__")
        elif outcome in {"stale-later-exhausted", "stale-later-unsafe"}:
            with pytest.raises(mission_module.PlanningCaptureError, match="expired"):
                await plugin._submit_revolute_door_bounded(target=target, motion=motion, ordinal=1)
            assert len(restored_single_commands) == (2 if outcome == "stale-later-exhausted" else 0)
            assert len(attempted_chunks) == (4 if outcome == "stale-later-exhausted" else 2)
            assert len(plugin._session.submissions) == 1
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
            assert len(plugin._session.submissions) == (
                2 if single_retry else 7 if unload_hold else 5 if clear_hold else 3 if incremental else 1
            )
            chunk, seal = plugin._session.submissions[0]
            assert seal is (preflight_seals[0] if single_retry else preflight_seals[1] if preflight
                            else lease.revalidation.submission)
            assert chunk.execution.completion is CompletionPolicy.ALL_FRAMES_APPLIED
            assert len(chunk.tracks) == 1
            assert chunk.tracks[0].frames[0].axes == target.joint_ids
            assert chunk.tracks[0].frames[0].values == tuple(initial_reference[name] for name in target.joint_ids)
            assert len(observed) == (4 if single_retry else 8 if unload_hold else 6 if clear_hold else 4 if incremental
                                     else 3 if outcome == "stale-start" or preflight else 2)
            if single_retry:
                assert len(restored_single_commands) == 1
                discarded = [payload for topic, payload in plugin._events.events
                             if topic == "mission.revolute_door.command_discarded"]
                assert len(discarded) == 1 and discarded[0]["sdk_zero_applied"] is True
                assert len({c.chunk_id for c in attempted_chunks}) == 3
            if body_overlap:
                assert release_calls == [{"grip": .0005}, {"grip": .0002}, {"grip": .00015},
                                         {"grip": .0007}, {"grip": .00055}, {"grip": .00050}]
                assert release_holds == [(), ("grip",), ("grip",), (), ("grip",), ("grip",)]
            elif unload_hold:
                # A successfully applied pause is not rebound to the drifting
                # .00015/.0001 measurement. A new opening invalidates that
                # pause; the next .00055 hold then survives partial clearance.
                assert release_calls == [{"grip": .0005}, {"grip": .0002}, {"grip": .0007}, {"grip": .00055}]
                assert release_holds == [(), ("grip",), (), ("grip",)]
            elif clear_hold:
                assert release_calls == [{"grip": .0005}, {"grip": .0002}, {"grip": .0007}, {"grip": .00055}]
                assert release_holds == [(), ("grip",), (), ("grip",)]
            elif incremental:
                assert release_calls == [{"grip": .0005}, {"grip": .001}]
                assert release_holds == [(), ()]
            if outcome == "stale-start":
                assert len(attempted_chunks) == 2
                assert attempted_chunks[0].chunk_id != attempted_chunks[1].chunk_id
            if preflight:
                assert len(set(observed)) == len(preflight_seals) == 3
                assert all(submitted_seal is not preflight_seals[0]
                           for _chunk, submitted_seal in plugin._session.submissions)
                planning_events = [payload for topic, payload in plugin._events.events
                                   if topic == "mission.revolute_door.preflight"]
                assert len(planning_events) == 1 and planning_events[0]["next"] == "fresh_capture"
        assert len(configurations) == (2 if outcome == "stale-start" else 1)
        assert configurations[0][0] == "door_qp"
        if outcome == "reject":
            assert len(background_failures) == 1
            assert isinstance(background_failures[0][1], RuntimeError)
            assert task_authority.revoked
            assert "infeasible" in str(background_failures[0][1])
            assert not any(topic == "mission.revolute_door.preflight" for topic, _ in plugin._events.events)
        else:
            # In particular, DoorRevalidationRequired must be consumed inside
            # the worker. An outer catch would still leave this failure recorded.
            assert not background_failures
        assert execution.closed and lease.closed and lease.revalidation.closed
        expected_entities = (("doors.door", "objects.milk", "robots.arm") if mode == "carrying"
                             else ("doors.door", "robots.arm"))
        assert all(entities == expected_entities for entities, _timeout in lease.revalidation_calls)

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
