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
    ArticulationDescriptor,
    ArticulationState,
    EntityDescriptor,
    EntityState,
    JointDescriptor,
    LinkDescriptor,
    LinkState,
    Pose,
    SceneCatalogSnapshot,
    SceneStateSnapshot,
    Twist,
)
from fastsim.api.services import ControlAxisDescriptor
from fastsim.control import ChunkStatus, CompletionPolicy, ControlSessionError
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices, PluginServiceUnavailableError
from fastsim.plugins.easy import ControlResult, PluginControlStatus, RawControlResult

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.blueprint.admission import AdmittedBlueprint, StandaloneMotionUnit
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError
from fastsim_plugin_mission.factory import plugin_factory
from fastsim_plugin_mission.plugin import MissionExecutionState, MissionPluginState
from fastsim_plugin_mission.task.effects import compile_configured_fluid_effect
from fastsim_plugin_mission.task.motions.codec import decode_motion_slot
from fastsim_plugin_mission.task.unisolver import JointTrajectory, MotionPlanResult, PlanStatus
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


def _document(nodes, *, entry="entry"):
    return {"schema": "mission-blueprint/1", "name": "plugin-contract", "entry": entry, "nodes": nodes}


def _motion(role="arm", group="arm", *, value=0.0, joint="joint1"):
    return {"kind": "motion", "robot": role, "motion": {"kind": "joints", "arm": group, "joints": {joint: value}}}


def _action(role="arm", group="arm", *, value=0.0):
    return {
        "kind": "action",
        "action": {
            "name": "recipe", "type": "move_to_joint_state", "robot": role,
            "motions": {"move": {"kind": "joints", "arm": group, "joints": {"joint1": value, "joint2": value}}},
        },
    }


class _FailedCapturedControl:
    """Public easy-control failures with explicit admission/terminal evidence."""

    def __init__(self, status, *, chunk_id=None, error=None):
        self.status, self.chunk_id, self.error = status, chunk_id, error
        self.control = self
        self.captures = []
        self.control_calls = 0
        self.close_calls = 0
        self.closed = False

    async def capture(self, actor, group, **_kwargs):
        assert (actor, group) == ("arm", "arm")
        capture = _Capture(_planning(f"capture-{len(self.captures)}", (0.4, 0.4), geometry=False), (0.4, 0.4))
        capture.view._target.descriptor = _Targets().descriptors[0]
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
        if self.error is not None:
            raise self.error
        return ControlResult(
            False, self.status, "public control refusal", self.chunk_id, (),
            RawControlResult("fastsim-plugin-control-raw/1", None, None),
        )

    async def close(self):
        self.close_calls += 1
        self.closed = True


@pytest.mark.parametrize(
    "status,retry_on,expected_attempts",
    [
        (PluginControlStatus.CAPTURE_STALE, "CAPTURE_STALE", 2),
        (PluginControlStatus.CAPTURE_STALE, "CONTROL_REJECTED", 1),
        (PluginControlStatus.CONTROL_REJECTED, "CONTROL_REJECTED", 2),
        (PluginControlStatus.CONTROL_REJECTED, "CAPTURE_STALE", 1),
    ],
)
def test_public_captured_failure_reaches_blueprint_retry_with_its_exact_code(
    tmp_path, status, retry_on, expected_attempts,
):
    async def scenario():
        document = _document({
            "entry": {"kind": "retry", "body": "move", "recover": "recover", "max_attempts": 2,
                      "retry_on": [retry_on]},
            "move": _motion(value=0.2), "recover": {"kind": "success"},
        })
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
def test_unsettled_or_reset_public_control_is_fatal_even_when_retry_lists_its_code(
    tmp_path, status, chunk_id, expected_code, error,
):
    async def scenario():
        document = _document({
            "entry": {"kind": "retry", "body": "move", "recover": "recover", "max_attempts": 2,
                      "retry_on": [status.value, expected_code]},
            "move": _motion(), "recover": {"kind": "success"},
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
def test_lula_public_control_failure_keeps_code_and_closes_every_capture(
    tmp_path, status, chunk_id, code, control_calls,
):
    class Solver:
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
                                (request.start_state.position, (0.2, 0.2)), dt=0.1),
                diagnostics={"generator": "LulaTaskSpaceTrajectoryGenerator", "collision_checked": False},
            ))

        def close(self):
            return SolverOk(None)

    async def scenario():
        harness = _context(_document({"entry": _motion()}), tmp_path)
        await harness.plugin.prepare(harness.context)
        solver = Solver()
        harness.plugin._solver_session = solver
        harness.plugin._solver_configuration = SimpleNamespace(
            solvers=(SimpleNamespace(key="lula", config=SimpleNamespace(robot_root_frame=None)),),
        )
        motion = decode_motion_slot("move", {**_pose(), "solver_profile": "lula"}, "$.motion")
        client = _FailedCapturedControl(status, chunk_id=chunk_id)
        with pytest.raises(PluginContractError) as caught:
            await harness.plugin._submit_lula_arm_bounded(
                client=client, target=harness.plugin._targets["arm", "arm"], motion=motion,
                ordinal=1, pose_candidates=motion.target.pose.data, grasp_collision_entity_id=None,
            )
        assert caught.value.code == code
        assert client.control_calls == solver.plan_calls == solver.context_calls == control_calls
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


class _JointScene:
    service_id = SCENE_QUERY_SERVICE_ID

    def __init__(self, descriptors):
        layouts = {}
        for target in descriptors:
            axes = layouts.setdefault(target.entity_id, {})
            axes.update(dict.fromkeys((axis.name for axis in target.command_spaces[0].axes), 0.4))
        entities, links, articulations, states = [], [], [], []
        pose, twist = Pose("world", (0, 0, 0), (0, 0, 0, 1)), Twist("world", (0, 0, 0), (0, 0, 0))
        for entity_id, joints in layouts.items():
            root_id, root_frame = f"{entity_id}.root", f"{entity_id}.root_frame"
            entity_links = [LinkDescriptor(root_id, entity_id, "root", root_frame)]
            joint_descriptors = []
            for axis in joints:
                child_id, child_frame = f"{entity_id}.{axis}.child", f"{entity_id}.{axis}.frame"
                entity_links.append(LinkDescriptor(child_id, entity_id, axis, child_frame, root_id))
                joint_descriptors.append(
                    JointDescriptor(axis, axis, root_id, child_id, "revolute", root_frame, (0, 0, 1), "rad", -3, 3)
                )
            entities.append(EntityDescriptor(
                entity_id, entity_id, "robot", True, "robot://test/arm", "1.0.0",
                link_ids=tuple(sorted(item.link_id for item in entity_links)),
                frame_ids=tuple(sorted(item.frame_id for item in entity_links)),
            ))
            links.extend(entity_links)
            articulations.append(ArticulationDescriptor(entity_id, tuple(joint_descriptors)))
            states.append(ArticulationState(
                entity_id, tuple(joints), tuple(joints.values()), (0.0,) * len(joints),
                ("rad",) * len(joints), ("rad/s",) * len(joints),
            ))
        links.sort(key=lambda item: item.link_id)
        self.static = SceneCatalogSnapshot(
            "run-mission", "a" * 64, 1, 1, "b" * 64, tuple(entities), tuple(links), tuple(articulations),
        )
        self.dynamic = SceneStateSnapshot(
            "run-mission", 1, 1, 0.01, 1, time.monotonic_ns(), 1, 1, "b" * 64, 1,
            tuple(EntityState(entity.entity_id, pose, twist) for entity in entities),
            tuple(LinkState(link.link_id, pose, twist) for link in links), tuple(states), (),
        )
        self.reads = 0
        self.operations = []

    def catalog(self, query=None):
        assert query is None
        return self.static

    def state(self, query=None):
        assert query is None
        self.operations.append("scene.state")
        self.reads += 1
        return self.dynamic

    def set_positions(self, entity_id, positions):
        states = tuple(
            replace(state, positions=tuple(positions.get(axis, old) for axis, old in zip(
                state.joint_ids, state.positions, strict=True
            ))) if state.entity_id == entity_id else state
            for state in self.dynamic.articulation_states
        )
        self.dynamic = replace(
            self.dynamic, articulation_states=states, sim_tick=self.dynamic.sim_tick + 1,
            sequence=self.dynamic.sequence + 1, sim_time_s=self.dynamic.sim_time_s + 0.01,
            captured_monotonic_ns=time.monotonic_ns(),
        )

    def subscribe(self, query=None, capacity=16):
        raise AssertionError("direct control only reads committed full snapshots")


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
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": document})
    if evaluation is not None:
        scenario._values[ScenarioSection.EVALUATION] = freeze(evaluation)
    session = session or _OwnedSession()
    control, events, lifecycle = _ControlWithCount(session), _Events(), _Lifecycle()
    joint_scene = _JointScene((first, second))
    joint_scene.operations = session.operations
    services = PluginServices({
        "scenario.read": scenario, "control.targets": targets, "control": control,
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


def test_prepare_and_execute_standalone_motion_without_an_action_recipe(tmp_path):
    async def scenario():
        harness = _context(_document({"arbitrary_slot": _motion()}, entry="arbitrary_slot"), tmp_path)
        await harness.plugin.prepare(harness.context)
        assert harness.plugin.state is MissionPluginState.PREPARED
        assert harness.control.opens == 0
        assert isinstance(harness.plugin._task, AdmittedBlueprint)
        assert all(isinstance(unit, StandaloneMotionUnit) for unit in harness.plugin._task.units)
        await harness.plugin.start()
        await _finish_run(harness)
        assert harness.plugin.summary.action_count == 0
        assert harness.plugin.summary.motion_count == 1

    asyncio.run(scenario())


@pytest.mark.parametrize("ambiguous_name", [False, True])
def test_direct_start_joins_control_axis_names_to_scoped_scene_joint_ids(tmp_path, ambiguous_name):
    async def scenario():
        harness = _context(_document({"entry": _motion(value=0.3)}), tmp_path)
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
            "entry": {"kind": "branch", "condition": True, "if_true": "first", "if_false": "missing"},
            "first": _motion(), "missing": _motion("other", joint="right_joint"),
        })
        harness = _context(document, tmp_path, include_second=False)
        with pytest.raises(PluginContractError, match="outside the compiled FastSim grant"):
            await harness.plugin.prepare(harness.context)
        assert harness.control.opens == 0
        assert not harness.session.chunks

    asyncio.run(scenario())


@pytest.mark.parametrize("mode", ["robots", "groups"])
def test_parallel_action_and_motion_share_one_session_and_unique_ordinals(tmp_path, mode):
    async def scenario():
        second_role, second_group = ("other", "arm") if mode == "robots" else ("arm", "right")
        document = _document({
            "entry": {"kind": "parallel", "join": "all", "branches": ["recipe", "motion"]},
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
        assert harness.plugin.summary.action_count == 1
        assert harness.plugin.summary.motion_count == 2

    asyncio.run(scenario())


def test_scope_cancellation_drains_its_chunk_before_releasing_resource_without_closing_sibling(tmp_path):
    async def scenario():
        document = _document({
            "entry": {"kind": "parallel", "join": "all_settled", "branches": ["first", "sibling", "queued"]},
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
                       if topic == "mission.motion.started" and payload["motion"] == "first")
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
def test_coordinated_direct_motions_submit_one_chunk_with_two_synchronous_tracks(tmp_path, mode):
    async def scenario():
        role, group = ("other", "arm") if mode == "robots" else ("arm", "right")
        first, second = _motion(value=0.1), _motion(role, group, value=0.2, joint="right_joint")
        document = _document({"entry": {"kind": "coordinated_motion", "timeout_s": 1.0, "motions": [
            {"id": "first", "robot": first["robot"], "motion": first["motion"]},
            {"id": "second", "robot": second["robot"], "motion": second["motion"]},
        ]}})
        harness = _context(document, tmp_path, mode=mode)
        await harness.plugin.prepare(harness.context)
        assert all(isinstance(unit, StandaloneMotionUnit) for unit in harness.plugin._task.units)
        await harness.plugin.start()
        await _finish_run(harness)
        assert len(harness.session.chunks) == 1
        chunk = harness.session.chunks[0]
        assert len(chunk.tracks) == 2
        assert chunk.execution.completion is CompletionPolicy.CONTROLLER_DONE
        assert {tuple(frame.time_from_start_s for frame in track.frames) for track in chunk.tracks} == {(0.0, 0.1)}
        assert len({track.resource for track in chunk.tracks}) == 2
        assert harness.scene.reads == 1
        assert harness.plugin.summary.action_count == 0
        assert harness.plugin.summary.motion_count == 2

    asyncio.run(scenario())


def test_success_only_blueprint_executes_without_physical_targets(tmp_path):
    async def scenario():
        harness = _context(_document({"entry": {"kind": "success"}}), tmp_path)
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


def test_coordinated_cancellation_drains_the_entire_multi_track_chunk(tmp_path):
    async def scenario():
        first, second = _motion(), _motion("other", joint="right_joint")
        document = _document({"entry": {"kind": "coordinated_motion", "timeout_s": 1.0, "motions": [
            {"id": "first", "robot": first["robot"], "motion": first["motion"]},
            {"id": "second", "robot": second["robot"], "motion": second["motion"]},
        ]}})
        harness = _context(document, tmp_path, session=_OwnedSession(blocked=True))
        await harness.plugin.prepare(harness.context)
        await harness.plugin.start()
        await asyncio.wait_for(harness.session.submitted[1].wait(), timeout=1.0)
        submission = harness.session.submissions[0]
        assert len(submission.chunk.tracks) == 2
        runtime = harness.plugin._blueprint
        await runtime.command("cancel-group", runtime.revision, "cancel_scope", {})
        await asyncio.wait_for(submission.cancel_requested.wait(), timeout=1.0)
        assert not harness.session.closed
        assert not submission.execution.done
        submission.finish(ChunkStatus.CANCELLED)
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(harness.plugin._worker, timeout=2.0)
        assert set(harness.session.cancelled_chunks) == {submission.chunk.chunk_id}
        assert harness.session.closed
        assert harness.session.close_calls == 1
        assert harness.plugin.execution_state is MissionExecutionState.CANCELLED
        assert len(harness.lifecycle.requests) == 1
        assert harness.lifecycle.requests[0].outcome.value == "cancelled"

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
            _document({"entry": {"kind": "evaluate", "metric_id": "placement"}}), tmp_path,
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
            "wrapper": {"entry": "call", "nodes": {"call": {"kind": "subgraph", "graph": "waiting"}}},
            "waiting": {"entry": "wait", "nodes": {"wait": {
                "kind": "wait", "metric_id": "joint", "timeout_s": 1, "stable_ticks": stable_ticks,
            }}},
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


def test_blueprint_rejects_legacy_before_action_checkpoint_before_opening_session(tmp_path):
    async def scenario():
        def unused(*args, **kwargs):
            raise AssertionError("checkpoint admission must reject before a checkpoint is touched")

        checkpoint = SimpleNamespace(service_id=CHECKPOINT_SERVICE_ID, create=unused, save=unused, load=unused)
        harness = _context(
            _document({"entry": _action()}), tmp_path,
            config_changes={"checkpoint": {
                "enabled": True, "before_action": "recipe", "path": str(tmp_path / "legacy.fsc"),
            }},
            extra_services={"checkpoint": checkpoint},
        )
        harness.lifecycle.subscribe = unused
        with pytest.raises(PluginContractError, match="legacy before_action checkpoints cannot restore a Blueprint"):
            await harness.plugin.prepare(harness.context)
        assert harness.control.opens == 0
        assert not harness.session.chunks

    asyncio.run(scenario())


def test_resource_claims_overlap_for_alias_groups_of_the_same_physical_joints(tmp_path):
    async def scenario():
        document = _document({
            "entry": {"kind": "parallel", "join": "all", "branches": ["first", "alias"]},
            "first": _motion(), "alias": _motion(group="right"),
        })
        harness = _context(document, tmp_path, mode="groups", alias_axes=True)
        await harness.plugin.prepare(harness.context)
        admitted = harness.plugin._task
        assert isinstance(admitted, AdmittedBlueprint)
        first = set(harness.plugin._blueprint_resources(admitted.for_node((), "first")))
        alias = set(harness.plugin._blueprint_resources(admitted.for_node((), "alias")))
        assert first & alias == {"joint:robots.arm:joint1", "joint:robots.arm:joint2"}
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
        harness = _context(_document({"entry": _motion()}), tmp_path)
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
            "entry": {"kind": "sequence", "children": ["physical", "metric"]},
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
            "entry": {
                "kind": "retry", "body": "effect", "recover": "recover", "max_attempts": 2,
                "retry_on": ["RESOURCE_SETTLEMENT_UNKNOWN"],
            },
            "effect": _motion(), "recover": {"kind": "success"},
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
        harness = _context(_document({"entry": _motion()}), tmp_path)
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
