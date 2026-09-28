from __future__ import annotations

import asyncio
import json
import time
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.checkpoint import CHECKPOINT_SERVICE_ID
from fastsim.api.scenario import ScenarioSection
from fastsim.api.scene import (
    SCENE_QUERY_SERVICE_ID,
)
from fastsim.api.services import ControlAxisDescriptor
from fastsim.control import ChunkResult, ChunkStatus, ControlSessionError, TrackResult
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices, PluginServiceUnavailableError
from fastsim.plugins.easy import ControlResult, PluginControlStatus, RawControlResult
from fastsim_plugin_mission_test_support.clock import RunClock
from fastsim_plugin_mission_test_support.graphs import action_node, task_graph
from fastsim_plugin_mission_test_support.scene import JointScene as _JointScene
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory
from tools.migrate_actions import convert_actions

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.blueprint.admission import AdmittedBlueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError
from fastsim_plugin_mission.plugin import MissionExecutionState, MissionPluginState
from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.effects import compile_configured_fluid_effect
from fastsim_plugin_mission.task.motions.codec import decode_motion_slot
from fastsim_plugin_mission.task.unisolver import JointState, JointTrajectory, MotionPlanResult, PlanStatus
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk

from ..evaluation.test_scene import Scene
from .test_fastsim_contract import (
    _binding,
    _Control,
    _Events,
    _ExecutionSession,
    _ExecutionSubmission,
    _ExecutionTicket,
    _Lifecycle,
    _pose,
    _Scenario,
    _Targets,
)
from .test_fluid_overlay import _admission as _overlay_admission
from .test_fluid_overlay import _effect as _overlay_effect
from .test_fluid_tail import _configured_effect, _configured_fluids
from .test_public_world_capture import _Capture, _planning


def _document(nodes, *, entry="node_entry"):
    return task_graph(name="plugin-contract", entry=entry, nodes=nodes)


def _motion(role="arm", group="arm", *, value=0.0, joint="joint1"):
    return action_node(
        {"kind": "joints", "robot": "robot", "joints": {joint: value}}, robot=role, action_type="restore_joint_state"
    )


def _action(role="arm", group="arm", *, value=0.0):
    return {
        "kind": "action",
        "action": {
            "name": "recipe", "type": "move_to_joint_state", "robot": role,
            "motions": {"move": {"kind": "joints", "robot": "robot", "joints": {"joint1": value, "joint2": value}}},
        },
    }


class _FailedCapturedControl:
    """Public easy-control failures with explicit admission/terminal evidence."""

    def __init__(self, status, *, chunk_id=None, error=None, max_command_rate_hz=None):
        self.status, self.chunk_id, self.error = status, chunk_id, error
        self.max_command_rate_hz = max_command_rate_hz
        self.control = self
        self.captures = []
        self.control_calls = 0
        self.motion_contracts = []
        self.close_calls = 0
        self.closed = False

    async def capture(self, actor, group, **_kwargs):
        assert (actor, group) == ("arm", "arm")
        capture = _Capture(_planning(f"capture-{len(self.captures)}", (0.4, 0.4), geometry=False), (0.4, 0.4))
        capture.view._target.descriptor = _Targets().descriptors[0]
        if self.max_command_rate_hz is not None:
            capture.view._target.descriptor = replace(
                capture.view._target.descriptor, max_command_rate_hz=self.max_command_rate_hz,
            )
        capture.view._target.lower_limits = (-1., -1.)
        capture.view._target.upper_limits = (1., 1.)
        capture.close_calls = 0
        close = capture.close

        async def counted_close():
            capture.close_calls += 1
            await close()

        capture.close = counted_close
        self.captures.append(capture)
        return capture

    async def joints(self, _path, *, source, **_kwargs):
        assert not source.closed
        self.control_calls += 1
        self.motion_contracts.append(_kwargs.get("motion_contract", "tree-planned"))
        if self.error is not None:
            raise self.error
        return ControlResult(
            False, self.status, "public control refusal", self.chunk_id, (),
            RawControlResult("fastsim-plugin-control-raw/1", None, None),
        )

    async def close(self):
        self.close_calls += 1
        self.closed = True


@pytest.mark.parametrize("detail", ["chunk observation is stale", "", None])
def test_captured_control_error_retains_terminal_diagnostic(detail):
    terminal = ChunkResult(
        chunk_id="close", session_id="mission", status=ChunkStatus.REJECTED,
        accepted_sequence=None, accepted_tick=None, started_tick=None, finished_tick=None,
        planned_frames=2, applied_batches=0, applied_frames=0,
        track_results=(TrackResult("gripper", 2, 0, 0, None),), final_observation=None,
        reason_code="control.validation_rejected", diagnostics={"message": detail},
    )
    result = ControlResult(
        False, PluginControlStatus.CONTROL_REJECTED, "control refused", "close", (),
        RawControlResult("fastsim-plugin-control-raw/1", None, terminal),
    )
    error = mission_module._CapturedControlError.from_result(result, result.message)
    assert error.code == "CONTROL_REJECTED"
    assert str(error) == (f"control refused; control diagnostic: {detail}" if detail else "control refused")


@pytest.mark.parametrize("status", [PluginControlStatus.CAPTURE_STALE, PluginControlStatus.CONTROL_REJECTED])
def test_public_captured_failure_reaches_blueprint_with_its_exact_code(tmp_path, status):
    async def scenario():
        expected_attempts = 1
        document = _document({"node_entry": {"kind": "sequence", "children": ["move"]}, "move": _motion(value=0.2)})
        harness = _context(document, tmp_path)
        await harness.plugin.prepare(harness.context)
        client = _FailedCapturedControl(status)
        harness.plugin._client = client
        await harness.plugin.start()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == status.value
        per_attempt = (
            mission_module._CAPTURE_STALE_RETRY_LIMIT + 1 if status is PluginControlStatus.CAPTURE_STALE else 1
        )
        assert client.control_calls == expected_attempts * per_attempt
        assert set(client.motion_contracts) == {"physical-joints"}
        assert len(client.captures) == client.control_calls
        assert all(capture.closed and capture.close_calls == 1 for capture in client.captures)
        records = harness.plugin._blueprint.snapshot()["nodes"]
        assert sum(record["node_id"] == "move" for record in records) == expected_attempts
        assert sum(record["node_id"] == "recover" for record in records) == expected_attempts - 1
        assert client.close_calls == harness.session.close_calls == 1
        assert harness.plugin._invocation_context.get() is None
        await harness.plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "status,chunk_id,expected_code,error",
    [
        (PluginControlStatus.RESET_DURING_PLAN, None, "GENERATION_CHANGED", None),
        (PluginControlStatus.CONTROL_TIMEOUT, "submitted-chunk", "CONTROL_SETTLEMENT_UNKNOWN", None),
        (PluginControlStatus.CAPTURE_STALE, "submitted-chunk", "CONTROL_SETTLEMENT_UNKNOWN", None),
        (PluginControlStatus.CONTROL_TIMEOUT, None, "CONTROL_SETTLEMENT_UNKNOWN", TimeoutError()),
        (PluginControlStatus.CONTROL_FAILED, None, "CONTROL_SETTLEMENT_UNKNOWN", ControlSessionError("drain failed")),
    ],
)
def test_unsettled_or_reset_public_control_is_fatal_even_with_a_failure_back_edge(
    tmp_path, status, chunk_id, expected_code, error,
):
    async def scenario():
        document = _document({
            "node_entry": {"kind": "sequence", "children": ['move'],
                           "on_failure": 'recover'},
            "move": _motion(), "recover": {"kind": "success", "on_success": 'node_entry'},
        })
        harness = _context(document, tmp_path)
        await harness.plugin.prepare(harness.context)
        client = _FailedCapturedControl(status, chunk_id=chunk_id, error=error)
        harness.plugin._client = client
        await harness.plugin.start()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == expected_code
        assert client.control_calls == 1
        assert len(client.captures) == 1 and client.captures[0].close_calls == 1
        assert not any(record["node_id"] == "recover" for record in harness.plugin._blueprint.snapshot()["nodes"])
        assert client.close_calls == harness.session.close_calls == 1
        await harness.plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "status,chunk_id,code,control_calls",
    [
        (PluginControlStatus.CAPTURE_STALE, None, "CAPTURE_STALE", mission_module._CAPTURE_STALE_RETRY_LIMIT + 1),
        (PluginControlStatus.CONTROL_REJECTED, None, "CONTROL_REJECTED", 1),
        (PluginControlStatus.RESET_DURING_PLAN, None, "GENERATION_CHANGED", 1),
        (PluginControlStatus.CONTROL_TIMEOUT, "submitted-chunk", "CONTROL_SETTLEMENT_UNKNOWN", 1),
    ],
)
@pytest.mark.parametrize("recover_start", [False, True])
def test_lula_public_control_failure_keeps_code_and_closes_every_capture(
    tmp_path, status, chunk_id, code, control_calls, recover_start,
):
    class Solver:
        def configure_motion(self, profile, configuration):
            assert configuration.position_bounds == {"joint1": (-1., 1.), "joint2": (-1., 1.)}
            return SolverOk(None)

        def __init__(self):
            self.context_calls = self.plan_calls = 0

        def apply_arm_context(self, profile, _context):
            assert profile == "lula"
            self.context_calls += 1
            return SolverOk(None)

        def plan_to_pose(self, profile, request):
            assert profile == "lula"
            self.plan_calls += 1
            return SolverOk(MotionPlanResult(
                PlanStatus.SUCCESS,
                JointTrajectory(request.start_state.frame_id, request.start_state.joint_names,
                                (request.start_state.position,
                                 (.400001, .400001) if recover_start else (.2, .2)),
                                dt=1/60 if recover_start else .1),
                diagnostics={"generator": "CapturedKinematics+LulaCSpace", "collision_checked": False,
                             "captured_start_recovery_intervals": 1 if recover_start else 0},
            ))

        def close(self):
            return SolverOk(None)

    async def scenario():
        harness = _context(_document({"node_entry": _motion()}), tmp_path)
        await harness.plugin.prepare(harness.context)
        solver = Solver()
        harness.plugin._solver_session = solver
        from fastsim_plugin_mission_test_support.solvers import model_fixture
        model, numeric = model_fixture()
        harness.plugin._solver_configuration = SimpleNamespace(
            solvers=(
                SimpleNamespace(
                    key="lula", robot_reference_link="root", robot_model=model, motion=numeric
                ),
            ),
        )
        # This test isolates control settlement; full capture validation is exercised separately.
        harness.plugin._captured_joint_state = lambda _capture, target, names, frame: JointState(
            target.entity_id, frame, names, (.4, .4) if recover_start else (0., 0.), revision=1)
        harness.plugin._validate_tree_holds = lambda *_args: None
        harness.plugin._aligned_lula_robot_root = lambda _session, _profile, planning, target, start, _link: (
            harness.plugin._captured_lula_robot_root(planning, target, start.frame_id, robot_root_frame=None)
        )
        motion = decode_motion_slot("move", {**_pose(), "solver_profile": "lula"}, "$.motion")
        client = _FailedCapturedControl(status, chunk_id=chunk_id, max_command_rate_hz=60. if recover_start else None)
        with pytest.raises(PluginContractError) as caught:
            await harness.plugin._submit_lula_arm_bounded(
                client=client, target=harness.plugin._targets["arm", "arm"], motion=motion,
                ordinal=1, pose_candidates=motion.target.pose.data, grasp_collision_entity_id=None,
            )
        assert caught.value.code == code
        assert client.control_calls == solver.plan_calls == solver.context_calls == control_calls
        assert set(client.motion_contracts) == {"tree-planned"}
        assert all(capture.closed and capture.close_calls == 1 for capture in client.captures)
        assert harness.plugin.world_capture_evidence == ()
        await harness.plugin.close()

    asyncio.run(scenario())


class _ControlWithCount(_Control):
    def __init__(self, session):
        super().__init__(session)
        self.opens = 0

    async def open_session(self, timeout=None):
        self.opens += 1
        return await super().open_session(timeout)


class _OwnedSubmission(_ExecutionSubmission):
    """A public submission test double whose cancellation is independently settled."""

    def __init__(self, chunk, *, blocked):
        self.chunk = chunk
        self.execution = SimpleNamespace(chunk_id=chunk.chunk_id, done=False)
        self.cancel_requested = asyncio.Event()
        self.terminal = asyncio.Event()
        self.status = ChunkStatus.SUCCEEDED
        if not blocked:
            self.finish()

    def finish(self, status=ChunkStatus.SUCCEEDED):
        self.status = status
        self.execution.done = True
        self.terminal.set()

    async def wait_result_async(self, timeout=None):
        async with asyncio.timeout(timeout):
            await self.terminal.wait()
        result = await super().wait_result_async(timeout)
        result.status = self.status
        result.chunk_id = self.chunk.chunk_id
        result.started_tick = 2
        return result


class _OwnedSession(_ExecutionSession):
    def __init__(self, *, blocked=False):
        super().__init__()
        self.blocked = blocked
        self.submissions = []
        self.submitted = {count: asyncio.Event() for count in range(1, 5)}
        self.cancelled_chunks = []
        self.close_calls = 0
        self.operations = []

    async def observe(self, timeout=None):
        self.operations.append("control.observe")
        return await super().observe(timeout)

    async def submit(self, chunk):
        self.operations.append("control.submit")
        assert not self.closed
        assert chunk.chunk_id not in {item.chunk_id for item in self.chunks}
        self.chunks.append(chunk)
        submission = _OwnedSubmission(chunk, blocked=self.blocked)
        self.submissions.append(submission)
        self.submitted[len(self.chunks)].set()
        return submission

    async def cancel(self, chunk_id, _timeout=None):
        self.cancelled_chunks.append(chunk_id)
        submission = next(item for item in self.submissions if item.execution.chunk_id == chunk_id)
        submission.cancel_requested.set()
        return _ExecutionTicket()

    async def close(self, timeout=None):
        assert all(item.execution.done for item in self.submissions), "session closed before owned chunks drained"
        self.close_calls += 1
        await super().close(timeout)



def _context(
    document, tmp_path, *, mode="robots", session=None, include_second=True, alias_axes=False,
    config_changes=None, evaluation=None, extra_services=None,
):
    first = _Targets().descriptors[0]
    second_role, second_entity, second_group = (
        ("other", "robots.other", "arm") if mode == "robots" else ("arm", "robots.arm", "right")
    )
    second_axes = first.command_spaces[0].axes if alias_axes else (ControlAxisDescriptor("right_joint", ("rad",)),)
    second = replace(
        first, binding_role=second_role, entity_id=second_entity, resource_group=second_group,
        command_spaces=(replace(first.command_spaces[0], axes=second_axes),),
    )
    targets = _Targets()
    targets.descriptors = (first, second) if include_second else (first,)
    config = {
        "motion_duration_s": 0.1, "motion_timeout_s": 1.0, "solvers": {},
        "blueprint": {"artifact_directory": str(tmp_path), "control_enabled": False},
    }
    config.update(config_changes or {})
    binding = replace(
        _binding(config=config),
        bindings=freeze({"arm": "robots.arm", **({"other": "robots.other"} if mode == "robots" else {})}),
        access=freeze({
            "control": {"arm": ["arm"], "other": ["arm"]} if mode == "robots" else {"arm": ["arm", "right"]},
            "observe": [], "services": [],
        }),
    )
    scenario = _Scenario("run-mission", "a" * 64)
    robots = {}
    for descriptor in (first, second):
        robot = robots.setdefault(descriptor.binding_role, {
            "id": descriptor.entity_id,
            "pose": {"xyz_m": [0.0, 0.0, 0.0], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]},
            "initial_state": {"joints": {}},
        })
        for axis in descriptor.command_spaces[0].axes:
            robot["initial_state"]["joints"][axis.name] = {"position": 0.4, "velocity": 0.0}
    scenario._values[ScenarioSection.SCENE] = freeze({"robots": robots})
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": convert_actions(document)})
    if evaluation is not None:
        scenario._values[ScenarioSection.EVALUATION] = freeze(evaluation)
    session = session or _OwnedSession()
    control, events, lifecycle = _ControlWithCount(session), _Events(), _Lifecycle()
    joint_scene = _JointScene((first, second))
    joint_scene.operations = session.operations
    services = PluginServices({
        "scenario.read": scenario, "run.info": RunClock(scenario), "control.targets": targets, "control": control,
        "event.publish": events, "run.lifecycle": lifecycle, "scene.query": joint_scene,
        **(extra_services or {}),
    })
    return SimpleNamespace(
        plugin=plugin_factory().create(binding),
        context=PluginRuntimeContext("run-mission", "a" * 64, binding, services),
        session=session, control=control, events=events, lifecycle=lifecycle, scene=joint_scene,
    )


async def _finish_run(harness):
    assert harness.plugin._worker is not None
    await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
    assert harness.plugin.execution_state is MissionExecutionState.SUCCEEDED
    owns_control = bool(harness.plugin._task.units)
    assert harness.session.closed is owns_control
    assert harness.control.opens == int(owns_control)
    assert harness.session.close_calls == int(owns_control)
    assert len(harness.lifecycle.requests) == 1
    assert harness.lifecycle.requests[0].outcome.value == "succeeded"
    directory = harness.plugin._blueprint_directory
    assert directory is not None
    artifact = json.loads((directory / "execution.json").read_text())
    assert artifact
    await harness.plugin.close()


def test_prepare_and_execute_motion_through_an_action_recipe(tmp_path):
    async def scenario():
        harness = _context(_document({"arbitrary_slot": _motion()}, entry="arbitrary_slot"), tmp_path)
        await harness.plugin.prepare(harness.context)
        assert harness.plugin.state is MissionPluginState.PREPARED
        assert harness.control.opens == 0
        assert isinstance(harness.plugin._task, AdmittedBlueprint)
        assert all(isinstance(unit, ActionConfig) for unit in harness.plugin._task.units)
        await harness.plugin.start()
        await _finish_run(harness)
        assert harness.plugin.summary.action_count == 1
        assert harness.plugin.summary.motion_count == 1

    asyncio.run(scenario())


@pytest.mark.parametrize("ambiguous_name", [False, True])
def test_direct_start_joins_control_axis_names_to_scoped_scene_joint_ids(tmp_path, ambiguous_name):
    async def scenario():
        harness = _context(_document({"node_entry": _motion(value=0.3)}), tmp_path)
        descriptor = harness.scene.static.articulations[0]
        joints = tuple(
            replace(joint, joint_id=f"{descriptor.entity_id}/joint/{joint.authored_name}")
            for joint in reversed(descriptor.joints)
        )
        if ambiguous_name:
            joints = (replace(joints[0], authored_name=joints[1].authored_name), joints[1])
        harness.scene.static = replace(
            harness.scene.static,
            articulations=(replace(descriptor, joints=joints), *harness.scene.static.articulations[1:]),
        )
        state = harness.scene.dynamic.articulation_states[0]
        harness.scene.dynamic = replace(harness.scene.dynamic, articulation_states=(
            replace(state, joint_ids=tuple(joint.joint_id for joint in joints), positions=(-0.22, 0.11)),
            *harness.scene.dynamic.articulation_states[1:],
        ))
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        if ambiguous_name:
            with pytest.raises(BlueprintExecutionError) as failure:
                await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
            assert failure.value.code == "STATE_LAYOUT_MISMATCH"
            assert harness.session.chunks == []
            await harness.plugin.close()
        else:
            await _finish_run(harness)
            track = harness.session.chunks[0].tracks[0]
            assert track.frames[0].axes == ("joint1", "joint2")
            assert track.frames[0].values == (0.11, -0.22)
            assert track.frames[-1].values == (0.3, -0.22)

    asyncio.run(scenario())


def test_prepare_validates_target_union_even_for_an_unselected_branch(tmp_path):
    async def scenario():
        document = _document({
            "node_entry": {"kind": "branch", "condition": True, "if_true": "first", "if_false": "missing"},
            "first": _motion(), "missing": _motion("other", joint="right_joint"),
        })
        harness = _context(document, tmp_path, include_second=False)
        with pytest.raises(PluginContractError, match="no granted control target"):
            await harness.plugin.prepare(harness.context)
        assert harness.control.opens == 0
        assert not harness.session.chunks

    asyncio.run(scenario())


@pytest.mark.parametrize("mode", ["robots", "groups"])
def test_parallel_actions_share_one_session_and_unique_ordinals(tmp_path, mode):
    async def scenario():
        second_role, second_group = ("other", "arm") if mode == "robots" else ("arm", "right")
        document = _document({
            "node_entry": {"kind": "parallel", "join": "all", "branches": ["recipe", "motion"]},
            "recipe": _action(), "motion": _motion(second_role, second_group, joint="right_joint"),
        })
        harness = _context(document, tmp_path, mode=mode, session=_OwnedSession(blocked=True))
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        await asyncio.wait_for(harness.session.submitted[2].wait(), timeout=1.0)
        assert harness.control.opens == 1
        assert not harness.session.closed
        assert all(not item.execution.done for item in harness.session.submissions)
        assert len({chunk.chunk_id for chunk in harness.session.chunks}) == 2
        assert len({chunk.tracks[0].track_id for chunk in harness.session.chunks}) == 2
        started = [payload for topic, payload in harness.events.events if topic == "mission.motion.started"]
        assert {item["ordinal"] for item in started} == {1, 2}
        assert len({item["invocation_id"] for item in started}) == 2
        for submission in harness.session.submissions:
            submission.finish()
        await _finish_run(harness)
        assert harness.plugin.summary.action_count == 2
        assert harness.plugin.summary.motion_count == 2

    asyncio.run(scenario())


def test_scope_cancellation_drains_its_chunk_before_releasing_resource_without_closing_sibling(tmp_path):
    async def scenario():
        document = _document({
            "node_entry": {"kind": "parallel", "join": "all_settled", "branches": ["first", "sibling", "queued"]},
            "first": _motion(value=0.1), "sibling": _motion("other", joint="right_joint"),
            "queued": _motion(value=0.2),
        })
        harness = _context(document, tmp_path, session=_OwnedSession(blocked=True))
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        await asyncio.wait_for(harness.session.submitted[2].wait(), timeout=1.0)
        selected = next(
            item for item in harness.session.submissions if item.chunk.tracks[0].frames[-1].values[0] == 0.1
        )
        sibling = next(item for item in harness.session.submissions if item is not selected)
        started = next(payload for topic, payload in harness.events.events
                       if topic == "mission.motion.started"
                       and payload["action"] == harness.plugin._task.for_node((), "first")[0].unit.name)
        runtime = harness.plugin._blueprint
        assert runtime is not None
        await runtime.command(
            "cancel-first", runtime.revision, "cancel_scope", {"invocation_id": started["invocation_id"]}
        )
        await asyncio.wait_for(selected.cancel_requested.wait(), timeout=1.0)
        assert not selected.execution.done
        assert not sibling.execution.done
        assert not sibling.cancel_requested.is_set()
        assert not harness.session.closed
        assert len(harness.session.chunks) == 2
        harness.scene.set_positions("robots.arm", {"joint1": 0.15, "joint2": 0.35})
        selected.finish(ChunkStatus.CANCELLED)
        await asyncio.wait_for(harness.session.submitted[3].wait(), timeout=1.0)
        assert not sibling.execution.done
        assert not sibling.cancel_requested.is_set()
        assert set(harness.session.cancelled_chunks) == {selected.chunk.chunk_id}
        assert not harness.session.closed
        assert harness.session.chunks[2].tracks[0].frames[0].values == (0.15, 0.35)
        sibling.finish()
        harness.session.submissions[2].finish()
        await _finish_run(harness)
        assert harness.plugin.summary.motion_count == 2

    asyncio.run(scenario())


@pytest.mark.parametrize("mode", ["robots", "groups"])
@pytest.mark.parametrize("kind", ["motion", "coordinated_motion"])
def test_prepare_rejects_motion_nodes_before_control_opens(tmp_path, mode, kind):
    async def scenario():
        first = {"kind": "joints", "robot": "robot", "joints": {"joint1": 0.1}}
        second = {"kind": "joints", "robot": "robot",
                  "joints": {"right_joint": 0.2}}
        node = {"kind": "motion", "robot": "arm", "motion": first} if kind == "motion" else {
            "kind": "coordinated_motion", "timeout_s": 1.0, "motions": [
                {"id": "first", "robot": "arm", "motion": first},
                {"id": "second", "robot": "other" if mode == "robots" else "arm", "motion": second},
            ],
        }
        harness = _context(_document({"node_entry": node}), tmp_path, mode=mode)
        with pytest.raises(BlueprintCompileError) as caught:
            await harness.plugin.prepare(harness.context)
        assert caught.value.code == "ACTION_REQUIRED"
        assert harness.control.opens == 0
        assert harness.session.chunks == []
        await harness.plugin.close()

    asyncio.run(scenario())


def test_success_only_blueprint_executes_without_physical_targets(tmp_path):
    async def scenario():
        harness = _context(_document({"node_entry": {"kind": "success"}}), tmp_path)
        harness.context.services.require("control.targets").descriptors = ()
        await harness.plugin.prepare(harness.context)
        assert harness.plugin._task.units == ()
        assert harness.control.opens == 0
        await harness.plugin.start()
        await _finish_run(harness)
        assert harness.session.chunks == []
        assert harness.plugin.summary.action_count == 0
        assert harness.plugin.summary.motion_count == 0
        assert harness.scene.reads == 0
        assert harness.session.operations == []

    asyncio.run(scenario())


def test_action_cancellation_drains_its_chunk(tmp_path):
    async def scenario():
        harness = _context(_document({"node_entry": _motion()}), tmp_path, session=_OwnedSession(blocked=True))
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        await asyncio.wait_for(harness.session.submitted[1].wait(), timeout=1.0)
        submission = harness.session.submissions[0]
        runtime = harness.plugin._blueprint
        await runtime.command("cancel", runtime.revision, "cancel_scope", {})
        await asyncio.wait_for(submission.cancel_requested.wait(), timeout=1.0)
        assert not harness.session.closed
        assert not submission.execution.done
        submission.finish(ChunkStatus.CANCELLED)
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert set(harness.session.cancelled_chunks) == {submission.chunk.chunk_id}
        assert harness.session.close_calls == 1
        await harness.plugin.close()

    asyncio.run(scenario())


class _EvaluationScene(Scene):
    service_id = SCENE_QUERY_SERVICE_ID

    def __init__(self):
        super().__init__()
        self.static = replace(self.static, run_id="run-mission")
        self.dynamic = replace(self.dynamic, run_id="run-mission")

    def state(self, query=None):
        if self.reads == 0:
            self.dynamic = replace(self.dynamic, captured_monotonic_ns=time.monotonic_ns())
        return super().state(query)

    def subscribe(self, query=None, capacity=16):
        raise AssertionError("an Evaluate-only graph should only read complete scene snapshots")


def test_evaluate_only_blueprint_reads_metric_and_completes_without_physical_targets(tmp_path):
    async def scenario():
        scene = _EvaluationScene()
        evaluation = {
            "schema": "mission-evaluation/1",
            "metrics": {"placement": {
                "kind": "position_error", "entity_id": "cup", "target": [0, 0, 0], "tolerance": 0.1,
                "score": {"kind": "linear", "full_at": 0, "zero_at": 1},
            }},
            "aggregate": {"weights": {"placement": 1}, "require_pass": ["placement"], "missing": "error"},
        }
        harness = _context(
            _document({"node_entry": {"kind": "evaluate", "metric_id": "placement"}}), tmp_path,
            evaluation=evaluation, extra_services={"scene.query": scene},
        )
        harness.context.services.require("control.targets").descriptors = ()
        await harness.plugin.prepare(harness.context)
        assert harness.plugin._task.units == ()
        await harness.plugin.start()
        await _finish_run(harness)
        assert harness.session.chunks == []
        report = harness.plugin._blueprint.evaluation_report
        assert report.validity == "valid"
        assert report.passed is True
        assert report.score == 1.0
        assert scene.reads == 2
        assert harness.session.operations == []

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("called_graph", "stable_ticks", "requires_ticks"),
    [(None, 2, False), ("waiting", 1, False), ("waiting", 2, True), ("wrapper", 2, True)],
)
def test_prepare_requires_tick_grant_only_for_called_wait_subgraphs(
    tmp_path, called_graph, stable_ticks, requires_ticks,
):
    async def scenario():
        document = _document({
            "entry": {"kind": "success"} if called_graph is None else {"kind": "subgraph", "graph": called_graph},
        })
        document["subgraphs"] = {
            "wrapper": {"entry": "call", "call": {"kind": "subgraph", "graph": "waiting"}},
            "waiting": {
                "entry": "wait",
                "wait": {
                    "kind": "evaluation",
                    "mode": "await",
                    "metric_id": "joint",
                    "timeout_s": 1,
                    "stable_ticks": stable_ticks,
                },
            },
        }
        evaluation = {
            "schema": "mission-evaluation/1",
            "metrics": {"joint": {
                "kind": "joint_error", "entity_id": "robots.arm", "joint_id": "joint1",
                "target": 0.4, "unit": "rad", "tolerance": 0.01,
            }},
            "aggregate": {"weights": {}, "require_pass": ["joint"], "missing": "error"},
        }
        harness = _context(document, tmp_path, evaluation=evaluation)
        try:
            if requires_ticks:
                with pytest.raises(PluginServiceUnavailableError, match="observations"):
                    await harness.plugin.prepare(harness.context)
            else:
                await harness.plugin.prepare(harness.context)
                assert harness.plugin.state is MissionPluginState.PREPARED
                assert harness.plugin._evaluation.supports_tick_notifications is False
            assert harness.control.opens == 0
            assert harness.session.chunks == []
        finally:
            await harness.plugin.close()

    asyncio.run(scenario())


def test_blueprint_rejects_legacy_before_node_checkpoint_before_opening_session(tmp_path):
    async def scenario():
        def unused(*args, **kwargs):
            raise AssertionError("checkpoint admission must reject before a checkpoint is touched")

        checkpoint = SimpleNamespace(service_id=CHECKPOINT_SERVICE_ID, create=unused, save=unused, load=unused)
        harness = _context(
            _document({"node_entry": _action()}), tmp_path,
            config_changes={"checkpoint": {
                "enabled": True, "before_node": "recipe", "path": str(tmp_path / "legacy.fsc"),
            }},
            extra_services={"checkpoint": checkpoint},
        )
        harness.lifecycle.subscribe = unused
        with pytest.raises(PluginContractError, match=r"before_node .* must identify exactly one"):
            await harness.plugin.prepare(harness.context)
        assert harness.control.opens == 0
        assert not harness.session.chunks

    asyncio.run(scenario())


def test_resource_claims_overlap_for_alias_groups_of_the_same_physical_joints(tmp_path):
    async def scenario():
        document = _document({
            "node_entry": {"kind": "parallel", "join": "all", "branches": ["first", "alias"]},
            "first": _motion(), "alias": _motion(group="right"),
        })
        harness = _context(document, tmp_path, mode="groups", alias_axes=True)
        await harness.plugin.prepare(harness.context)
        admitted = harness.plugin._task
        assert isinstance(admitted, AdmittedBlueprint)
        first = set(harness.plugin._blueprint_resources(admitted.for_node((), "first")))
        alias = set(harness.plugin._blueprint_resources(admitted.for_node((), "alias")))
        assert first == alias
        assert {"joint:robots.arm:joint1", "joint:robots.arm:joint2"} <= first
        assert harness.control.opens == 0
        await harness.plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(("mutation", "expected"), [
    ("missing_axis", "STATE_LAYOUT_MISMATCH"),
    ("wrong_unit", "STATE_LAYOUT_MISMATCH"),
    ("stale", "STATE_STALE"),
    ("different_run", "STATE_IDENTITY_MISMATCH"),
    ("different_generation", "GENERATION_CHANGED"),
])
def test_live_start_state_failure_rejects_before_submitting_any_control(tmp_path, mutation, expected):
    async def scenario():
        harness = _context(_document({"node_entry": _motion()}), tmp_path)
        state = harness.scene.dynamic
        if mutation == "missing_axis":
            first = replace(
                state.articulation_states[0], joint_ids=("joint1",), positions=(0.4,), velocities=(0.0,),
                position_units=("rad",), velocity_units=("rad/s",),
            )
            state = replace(state, articulation_states=(first, *state.articulation_states[1:]))
        elif mutation == "wrong_unit":
            first = replace(state.articulation_states[0], position_units=("m", "rad"), velocity_units=("m/s", "rad/s"))
            state = replace(state, articulation_states=(first, *state.articulation_states[1:]))
        elif mutation == "stale":
            state = replace(state, captured_monotonic_ns=time.monotonic_ns() - 1_000_000_000)
        elif mutation == "different_run":
            state = replace(state, run_id="another-run")
        else:
            state = replace(state, generation=2)
        harness.scene.dynamic = state
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == expected
        assert harness.session.operations[0] == "control.observe"
        assert harness.plugin._blueprint.snapshot()["generation"] == 1
        assert harness.plugin.execution_state is MissionExecutionState.FAILED
        assert harness.session.chunks == []
        assert harness.session.closed
        assert len(harness.lifecycle.requests) == 1
        assert harness.lifecycle.requests[0].outcome.value == "failed"

    asyncio.run(scenario())


def test_first_evaluation_after_physical_generation_change_is_fatal_without_valid_score(tmp_path):
    async def scenario():
        evaluation = {
            "schema": "mission-evaluation/1",
            "metrics": {"joint": {
                "kind": "joint_error", "entity_id": "robots.arm", "joint_id": "joint1", "unit": "rad",
                "target": 0.4, "tolerance": 0.1, "score": {"kind": "linear", "full_at": 0, "zero_at": 1},
            }},
            "aggregate": {"weights": {"joint": 1}, "require_pass": ["joint"], "missing": "error"},
        }
        document = _document({
            "node_entry": {"kind": "sequence", "children": ["physical", "metric"]},
            "physical": _motion(value=0.4),
            "metric": {"kind": "evaluate", "metric_id": "joint", "on_failure": "recover"},
            "recover": {"kind": "success"},
        })
        harness = _context(document, tmp_path, evaluation=evaluation, session=_OwnedSession(blocked=True))
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        await asyncio.wait_for(harness.session.submitted[1].wait(), timeout=1.0)
        harness.scene.static = replace(harness.scene.static, generation=2)
        harness.scene.dynamic = replace(
            harness.scene.dynamic, generation=2, captured_monotonic_ns=time.monotonic_ns(),
        )
        harness.session.submissions[0].finish()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == "GENERATION_CHANGED"
        runtime = harness.plugin._blueprint
        assert runtime.state == "failed"
        assert runtime.snapshot()["generation"] == 1
        assert not any(record["node_id"] == "recover" for record in runtime.snapshot()["nodes"])
        assert runtime.evaluation_report is None or runtime.evaluation_report.validity != "valid"
        artifact = json.loads((harness.plugin._blueprint_directory / "execution.json").read_text())
        assert artifact["mission_outcome"] == "failed"
        reports = [payload for topic, payload in harness.events.events if topic == "mission.blueprint.report"]
        assert len(reports) == 1
        assert reports[0]["evaluation"] is None or reports[0]["evaluation"]["validity"] != "valid"
        assert len(harness.session.chunks) == 1
        assert harness.session.closed

    asyncio.run(scenario())


@pytest.mark.parametrize("cancelled", [False, True])
@pytest.mark.parametrize(("topic", "payload"), [
    ("mission.liquid.settlement_unknown", {"operation_id": "uncertain-effect"}),
    ("mission.attachment.settlement_unknown", {"status": "not_settled"}),
])
def test_unsettled_effect_invocation_is_fatal_and_cannot_retry_or_recover(
    tmp_path, monkeypatch, cancelled, topic, payload,
):
    async def scenario():
        document = _document({
            "node_entry": {"kind": "sequence", "children": ['effect'],
                           "on_failure": 'recover'},
            "effect": _motion(), "recover": {"kind": "success", "on_success": 'node_entry'},
        })
        harness = _context(document, tmp_path)
        await harness.plugin.prepare(harness.context)
        calls = []

        async def unsettled_action(task, action, ordinal):
            calls.append((task, action, ordinal))
            harness.plugin._publish(topic, payload)
            if cancelled:
                raise asyncio.CancelledError("effect cancellation has no terminal receipt")
            return 1

        monkeypatch.setattr(harness.plugin, "_execute_action", unsettled_action)
        await harness.plugin.start()
        with pytest.raises(BlueprintExecutionError) as caught:
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert caught.value.code == "RESOURCE_SETTLEMENT_UNKNOWN"
        assert len(calls) == 1
        unsettled = [
            event_payload for event_topic, event_payload in harness.events.events if event_topic == topic
        ]
        assert len(unsettled) == 1
        assert harness.plugin._blueprint_unsettled == {unsettled[0]["invocation_id"]}
        assert harness.plugin._invocation_context.get() is None
        runtime = harness.plugin._blueprint
        assert runtime.state == "failed"
        assert not any(record["node_id"] == "recover" for record in runtime.snapshot()["nodes"])
        assert len(harness.lifecycle.requests) == 1
        assert harness.lifecycle.requests[0].outcome.value == "failed"

    asyncio.run(scenario())


@pytest.mark.parametrize("status", ["applied", "duplicate", "rejected"])
def test_settled_attachment_with_unknown_post_capture_preserves_cancellation_without_fatal_error(
    tmp_path, monkeypatch, status,
):
    async def scenario():
        harness = _context(_document({"node_entry": _motion()}), tmp_path)
        await harness.plugin.prepare(harness.context)

        async def cancelled_after_settlement(task, action, ordinal):
            harness.plugin._publish("mission.attachment.settlement_unknown", {
                "status": status, "post_settlement_capture_status": "unknown",
            })
            raise asyncio.CancelledError("post-settlement capture cancelled")

        monkeypatch.setattr(harness.plugin, "_execute_action", cancelled_after_settlement)
        await harness.plugin.start()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert harness.plugin._blueprint_unsettled == set()
        assert harness.plugin._invocation_context.get() is None
        assert harness.plugin._blueprint.state == "cancelled"
        assert len(harness.lifecycle.requests) == 1
        assert harness.lifecycle.requests[0].outcome.value == "cancelled"

    asyncio.run(scenario())


@pytest.mark.parametrize("first_cancelled", [False, True])
def test_configured_emitter_cannot_replay_in_a_second_blueprint_invocation(first_cancelled):
    async def scenario():
        plugin = plugin_factory().create(_binding())
        effect = _configured_effect()
        plan = compile_configured_fluid_effect(
            effect, operation_scope="run-fill:mission:0004:fill-cup", plan_digest="a" * 64,
            scenario_digest="a" * 64, scene=freeze({"fluids": _configured_fluids()}),
        )
        calls = []

        class Tail:
            async def execute(self, effect, **kwargs):
                calls.append((effect, kwargs["configured_plan"]))
                if first_cancelled:
                    raise asyncio.CancelledError("first effect invocation was cancelled")

        plugin._client = object()
        plugin._run_id = "run-fill"
        plugin._fluid_tail = Tail()
        plugin._configured_fluid_plans = {(4, "dispense"): plan}

        async def execute(invocation_id):
            token = plugin._invocation_context.set(invocation_id)
            try:
                await plugin._execute_fluid_motion(
                    action_name="fill-cup", action_ordinal=4, motion_name="dispense", motion_ordinal=9,
                    effect=effect, target=SimpleNamespace(actor="arm", group="arm"),
                )
            finally:
                plugin._invocation_context.reset(token)

        if first_cancelled:
            with pytest.raises(asyncio.CancelledError):
                await execute("first")
        else:
            await execute("first")
        with pytest.raises(BlueprintExecutionError) as caught:
            await execute("retry")
        assert caught.value.code == "EFFECT_REPLAY_UNAVAILABLE"
        assert calls == [(effect, plan)]
        assert plugin._blueprint_used_emitters == {effect.emitter_id}

    asyncio.run(scenario())


def test_overlay_reissues_unique_operation_admission_for_each_blueprint_invocation():
    async def scenario():
        plugin = plugin_factory().create(_binding())
        effect = _overlay_effect()
        prepared = _overlay_admission(effect)
        executed = []

        class Tail:
            async def execute(self, admission, **kwargs):
                executed.append(admission)

        plugin._client = object()
        plugin._run_id = "run-fill"
        plugin._overlay_tail = Tail()
        plugin._overlay_admissions = {(4, "dispense"): prepared}
        plugin._fluid_source_entity_ids = {"faucet": "objects.faucet"}
        for ordinal, invocation in enumerate(("first", "second"), 1):
            token = plugin._invocation_context.set(invocation)
            try:
                await plugin._execute_fluid_motion(
                    action_name="emit-water", action_ordinal=4, motion_name="dispense", motion_ordinal=ordinal,
                    effect=effect, target=SimpleNamespace(actor="arm", group="arm"),
                )
            finally:
                plugin._invocation_context.reset(token)
        assert len(executed) == 2
        assert len({prepared.plan.operation_id, *(admission.plan.operation_id for admission in executed)}) == 3
        assert all(admission.effect == effect for admission in executed)
        assert all(admission.plan.source_entity_id == "objects.faucet" for admission in executed)
        assert plugin._overlay_admissions[4, "dispense"] is prepared

    asyncio.run(scenario())


@pytest.mark.parametrize("kind", ["motion", "coordinated_motion"])
def test_execution_adapter_rejects_forged_motion_node(tmp_path, kind):
    async def scenario():
        harness = _context(_document({"node_entry": _motion()}), tmp_path)
        await harness.plugin.prepare(harness.context)
        admitted = harness.plugin._task
        node = replace(admitted.blueprint.nodes["node_entry"], kind=kind)
        with pytest.raises(BlueprintExecutionError) as caught:
            await harness.plugin._execute_blueprint_entries(node, admitted.entries, "forged")
        assert caught.value.code == "ACTION_REQUIRED"
        assert harness.control.opens == 0
        assert harness.session.chunks == []
        await harness.plugin.close()

    asyncio.run(scenario())
