"""Door-local receipts preserve applied references through the real Host builder.

The public capture/control facade and its ACKs are synthetic. Closure geometry
is exercised separately by the task tests; these cases do not prove physics.
"""

import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.control import ChunkStatus, ControlObservationRef
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim.plugins.easy import ControlResult, PluginControlStatus, RawControlResult
from fastsim_plugin_mission_test_support.clock import RunClock

from fastsim_plugin_mission import plugin as module
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind, door_execution

from .test_curobo_profile_runtime import _configured_plugin
from .test_fastsim_contract import _binding, _Scenario
from .test_retained_release_hold_runtime import retained_run

SCOPE = ("run", 1, "session", "robot", "plan", ("jaw",))


def test_first_release_ignores_a_prior_closing_reference_until_its_own_ACK():
    assert module._release_reference_positions({"jaw": -.1}, SCOPE, None) is None
    assert module._release_reference_positions({"jaw": .1}, SCOPE, SCOPE) == {"jaw": .1}


@pytest.mark.parametrize("field", range(6))
def test_established_reference_rejects_every_changed_authority_component(field):
    changed = list(SCOPE)
    changed[field] = ("other",) if field == 5 else (2 if field == 1 else "other")
    with pytest.raises(PluginContractError, match="control identity"):
        module._release_reference_positions({"jaw": .1}, tuple(changed), SCOPE)


@pytest.mark.parametrize("references", [{}, {"jaw": True}, {"jaw": float("nan")}, {"jaw": float("inf")}])
def test_established_reference_requires_complete_finite_literal_values(references):
    with pytest.raises(PluginContractError, match="complete finite"):
        module._release_reference_positions(references, SCOPE, SCOPE)


def test_fresh_receipt_is_single_use_and_keeps_its_literal_nonzero_reference():
    view, owner = SimpleNamespace(capture_id="fresh"), object()
    receipt = module._ReleaseReferenceAdmission(owner, view, "fresh", SCOPE, .1, (.1,), (.1005,), (.10008,), (.100125,))
    admitted = module._ReleaseReferenceTargets({"jaw": .100125}, receipt)
    options = dict(owner=owner, view=view, scope=SCOPE, raw=(.1,), requested={"jaw": .1005},
                   duration_s=.1, references={"jaw": .10008})
    assert module._consume_release_reference(admitted, **options) == (.10008,)
    with pytest.raises(PluginContractError, match="same-capture"):
        module._consume_release_reference(admitted, **options)


async def run_builder(monkeypatch, tmp_path, variant):
    plugin, target, lease, _, _ = await _configured_plugin(monkeypatch, tmp_path)
    template = lease.revalidation.validated_at
    for articulation in template.scene_catalog.articulations:
        for joint in articulation.joints:
            joint.max_velocity = None
    plugin._run_id, plugin._plan_digest = template.run_id, template.plan_digest
    session = plugin._session
    plugin._timing_context = PluginRuntimeContext(
        template.run_id, template.plan_digest, _binding(),
        PluginServices({"run.info": RunClock(_Scenario(template.run_id, template.plan_digest), physics_hz=100.)}),
    )
    owner = object()
    sources, paths, checked = [], [], []
    previous = {name: value+.00008 for name, value in zip(target.joint_ids, target.positions, strict=True)}
    plugin._control_references.record_completed_positions(
        template.run_id, template.generation, session.session_id, target.entity_id, previous,
    )

    class Source:
        closed = False

        def __init__(self, index):
            planning = SimpleNamespace(**vars(template))
            planning.capture_id = f"fresh-{index}"
            self.view = SimpleNamespace(planning=planning, target=lambda actor, group: SimpleNamespace(
                actor=target.actor, group=target.group, entity_id=target.entity_id,
                joint_ids=target.joint_ids, positions=target.positions, position_units=target.position_units,
            ))

        async def close(self):
            self.closed = True

    async def acquire(*args, **kwargs):
        source = Source(len(sources))
        sources.append(source)
        return source

    async def evidence(source, live, **kwargs):
        return SimpleNamespace(capture_id=source.view.planning.capture_id, actor=live.actor, group=live.group,
                               generation=template.generation, sim_tick=1, world_revision=1, catalog_revision=1,
                               geometry_revision=1, geometry_transform_revision=1, geometry_transform_count=0,
                               geometry_resource_reference_count=0, resources=(), scene_state_sha256="a"*64,
                               frame_transforms_sha256="b"*64, geometry_transforms_sha256="c"*64)

    def admit(view, requested, duration):
        checked.append(view.capture_id)
        raw = target.positions
        end = {name: value+.000125 for name, value in zip(target.joint_ids, raw, strict=True)}
        if variant == "initial_raw":
            return end
        if variant == "hold_raw":
            return dict(zip(target.joint_ids, raw, strict=True))
        scope = (view.run_id, view.generation, session.session_id, target.entity_id, view.plan_digest, target.joint_ids)
        receipt = module._ReleaseReferenceAdmission(
            owner, view, view.capture_id, scope, duration, raw, tuple(requested[name] for name in target.joint_ids),
            tuple(previous[name] for name in target.joint_ids), tuple(end[name] for name in target.joint_ids),
        )
        if variant == "foreign_capture":
            receipt = replace(receipt, view=SimpleNamespace(**vars(view)))
        elif variant == "duration_changed":
            receipt = replace(receipt, duration_s=duration+.01)
        elif variant == "request_changed":
            receipt = replace(receipt, requested=tuple(value+.00001 for value in receipt.requested))
        elif variant == "raw_changed":
            receipt = replace(receipt, raw=tuple(value+.00001 for value in raw))
        elif variant == "ledger_changed":
            plugin._control_references.record_completed_positions(
                view.run_id, view.generation, session.session_id, target.entity_id,
                {name: value+.00001 for name, value in previous.items()},
            )
        return module._ReleaseReferenceTargets(end, receipt)

    async def control(path, *, source, **kwargs):
        paths.append(path)
        if variant.startswith("stale_") and len(paths) == 1:
            if variant in {"stale_unsubmitted", "stale_unsubmitted_wrong_status"}:
                return ControlResult(
                    ok=False,
                    status=(PluginControlStatus.CAPTURE_STALE if variant == "stale_unsubmitted"
                            else PluginControlStatus.CONTROL_REJECTED),
                    message="planning dependency changed during planning",
                    chunk_id=None, track_results=(),
                    raw=RawControlResult("fastsim-plugin-control-raw/1", None, None),
                )
            terminal = None if variant == "stale_unknown" else SimpleNamespace(
                status=ChunkStatus.REJECTED, accepted_sequence=None, accepted_tick=None, started_tick=None,
                applied_batches=1 if variant == "stale_partial" else 0,
                applied_frames=1 if variant == "stale_partial" else 0, final_observation=None,
                diagnostics={}, reason_code="stale",
            )
            return SimpleNamespace(ok=False, status=PluginControlStatus.CAPTURE_STALE,
                                   message="observation exceeds session freshness window", chunk_id="stale",
                                   raw=SimpleNamespace(terminal=terminal))
        observation = ControlObservationRef(
            run_id=template.run_id, generation=template.generation, sim_tick=10, sim_time_s=.1,
            sequence=10, captured_monotonic_ns=10, schema_version="fastsim.observation/1",
        )
        return SimpleNamespace(ok=True, status=PluginControlStatus.SUCCEEDED, raw=SimpleNamespace(
            terminal=SimpleNamespace(status=ChunkStatus.SUCCEEDED, planned_frames=2,
                                     applied_frames=1 if variant == "partial_success" else 2,
                                     applied_batches=7, final_observation=observation),
        ))

    plugin._capture_evidence = evidence
    client = SimpleNamespace(capture=acquire, control=SimpleNamespace(joints=control))
    motion = JointMotion("release", MotionKind.JOINTS, target.actor,
                         {name: value+.0005 for name, value in zip(target.joint_ids, target.positions, strict=True)},
                         completion="all_frames_applied")
    outcome, error = None, None
    try:
        outcome = await plugin._submit_captured_motion_bounded(
            client, target=target, motion=motion, ordinal=1, physical_duration_s=.1,
            physical_admission=admit, physical_expected_motion_entities=(target.entity_id,),
            _release_reference_owner=None if variant == "generic_receipt" else owner,
        )
    except PluginContractError as caught:
        error = caught
    assert all(source.closed for source in sources)
    return SimpleNamespace(plugin=plugin, paths=paths, checked=checked, outcome=outcome, error=error,
                           previous=previous, target=target)


def test_actual_builder_keeps_previous_ACK_at_first_frame_and_original_raw_cap_at_end(monkeypatch, tmp_path):
    run = asyncio.run(run_builder(monkeypatch, tmp_path, "continuous"))
    assert run.error is None and run.outcome is not None
    first, last = run.paths[0]
    assert first == tuple(run.previous[name] for name in run.target.joint_ids)
    assert last == tuple(value+.000125 for value in run.target.positions)
    assert all(end-start > 0. for start, end in zip(first, last, strict=True))


@pytest.mark.parametrize("variant", ["initial_raw", "hold_raw"])
def test_initial_and_intentional_stop_keep_the_original_raw_first_frame(monkeypatch, tmp_path, variant):
    run = asyncio.run(run_builder(monkeypatch, tmp_path, variant))
    assert run.error is None and run.paths[0][0] == run.target.positions
    if variant == "hold_raw":
        assert run.paths[0][0] == run.paths[0][-1]


@pytest.mark.parametrize("variant", ["foreign_capture", "duration_changed", "request_changed", "raw_changed",
                                     "ledger_changed", "generic_receipt"])
def test_invalid_receipt_never_reaches_the_SDK(monkeypatch, tmp_path, variant):
    run = asyncio.run(run_builder(monkeypatch, tmp_path, variant))
    assert run.error is not None and not run.paths


def test_known_zero_retry_rebuilds_the_receipt_at_the_new_capture(monkeypatch, tmp_path):
    run = asyncio.run(run_builder(monkeypatch, tmp_path, "stale_zero"))
    assert run.error is None and run.checked == ["fresh-0", "fresh-1"] and len(run.paths) == 2
    assert run.paths[0] == run.paths[1]


def test_unsubmitted_stale_revalidation_recaptures_without_advancing_the_reference(monkeypatch, tmp_path):
    run = asyncio.run(run_builder(monkeypatch, tmp_path, "stale_unsubmitted"))
    assert run.error is None and run.checked == ["fresh-0", "fresh-1"] and len(run.paths) == 2
    assert run.paths[0] == run.paths[1]


def test_unsubmitted_other_rejection_is_not_retried(monkeypatch, tmp_path):
    run = asyncio.run(run_builder(monkeypatch, tmp_path, "stale_unsubmitted_wrong_status"))
    assert run.error is not None and run.checked == ["fresh-0"] and len(run.paths) == 1


@pytest.mark.parametrize("variant", ["stale_partial", "stale_unknown", "partial_success"])
def test_partial_or_unknown_application_never_advances_or_retries_the_reference(monkeypatch, tmp_path, variant):
    run = asyncio.run(run_builder(monkeypatch, tmp_path, variant))
    assert run.error is not None and len(run.paths) == 1 and run.checked == ["fresh-0"]
    references = run.plugin._control_references.positions(
        run.plugin._run_id, 1, run.plugin._session.session_id, run.target.entity_id,
    )
    assert references == run.previous


def test_outer_motion_establishes_and_updates_only_actual_release_ACKs(monkeypatch, tmp_path):
    previous_calls = []

    def configure_execution(execution, plugin, template):
        plugin._run_id, plugin._plan_digest = template.run_id, template.plan_digest
        execution.handoff._release_drive_preparation_enabled = True
        original_step = execution.step

        def step(state):
            return replace(original_step(state), done=execution.steps == 6)

        def initial(state, catalog, requested, duration):
            assert execution.steps == 1
            return {name: state.positions[name]+.00005 for name in requested}

        def following(state, catalog, requested, duration, *, previous_positions):
            previous_calls.append((execution.steps, dict(previous_positions)))
            if execution.steps in {3, 4}:
                return {name: state.positions[name] for name in requested}
            return {name: previous_positions[name]+.00001 for name in requested}

        execution.step = step
        execution.admit_physical_release = initial
        execution._admit_physical_release_reference = following

    def complete_ack(result, captured):
        result.raw.terminal.planned_frames = 2
        result.raw.terminal.applied_frames = 2
        result.raw.terminal.applied_batches = 7

    run = asyncio.run(retained_run(
        monkeypatch, tmp_path, execution_hook=configure_execution, control_result_hook=complete_ack,
    ))
    assert run.error is None and run.result is not None
    assert len(run.paths) == 4 and len(run.sources) == 5
    first, continuous, stop, resumed = run.paths
    assert continuous[0] == first[-1]
    assert stop[0] == stop[-1] and stop[-1] != continuous[-1]
    assert resumed[0] == stop[-1]
    previous_by_step = dict(previous_calls)
    assert list(previous_by_step) == [2, 3, 4, 5]
    axes = ("joint1", "joint2")
    assert previous_by_step[2] == dict(zip(axes, first[-1], strict=True))
    assert previous_by_step[3] == dict(zip(axes, continuous[-1], strict=True))
    assert previous_by_step[4] == previous_by_step[5] == dict(zip(axes, stop[-1], strict=True))
    assert run.references["joint1"] == resumed[-1][0]
    assert run.references["joint2"] == resumed[-1][1]
    admitted = [payload for topic, payload in run.plugin._events.events
                if topic == "mission.revolute_door.release.admitted"]
    assert [payload["continuous_applied_reference"] for payload in admitted] == [False, True, False, True]


@pytest.mark.parametrize("failure", ["reference_changed", "one_axis_missing", "other_axis_changed"])
def test_outer_motion_rejects_changed_established_ledger_before_another_geometry_proof(
    monkeypatch, tmp_path, failure,
):
    def configure_execution(execution, plugin, template):
        plugin._run_id, plugin._plan_digest = template.run_id, template.plan_digest
        execution.handoff._release_drive_preparation_enabled = True

        def initial(state, catalog, requested, duration):
            assert execution.steps == 1
            return {name: state.positions[name]+.00005 for name in requested}

        execution.admit_physical_release = initial
        execution._admit_physical_release_reference = lambda *args, **kwargs: pytest.fail(
            "changed ACK authority cannot enter another geometry proof",
        )

    def complete_ack(result, captured):
        result.raw.terminal.planned_frames = result.raw.terminal.applied_frames = 2
        result.raw.terminal.applied_batches = 7

    run = asyncio.run(retained_run(
        monkeypatch, tmp_path, failure, execution_hook=configure_execution, control_result_hook=complete_ack,
    ))
    assert isinstance(run.error, PluginContractError) and len(run.paths) == 1 and len(run.sources) == 2
    assert "release reference" in str(run.error)


def fresh_stop_sequence(monkeypatch, tmp_path, variant=None):
    seen, completed = [], []

    def configure(execution, plugin, template):
        plugin._run_id, plugin._plan_digest = template.run_id, template.plan_digest
        execution.handoff._release_drive_preparation_enabled = True
        original = execution.step
        execution.step = lambda state: replace(original(state), done=execution.steps == 7)
        execution.admit_physical_release = lambda state, catalog, requested, duration: {
            name: state.positions[name] for name in requested
        }

        def following(state, catalog, requested, duration, *, previous_positions):
            seen.append((execution.steps, dict(previous_positions), dict(state.positions)))
            raw = {name: state.positions[name] for name in requested}
            if execution.steps in {2, 3}:
                if variant == "changed":
                    raw["joint1"] += .000001
                elif variant == "ulp":
                    raw["joint1"] = math.nextafter(raw["joint1"], math.inf)
                elif variant == "missing":
                    raw.pop("joint2")
                elif variant == "extra":
                    raw["unowned"] = 0.
                elif variant in {"nan", "inf", "bool"}:
                    raw["joint1"] = {"nan": float("nan"), "inf": float("inf"), "bool": True}[variant]
                return door_execution._FreshReleaseReferenceStopTargets(raw)
            if execution.steps == 4:
                return {name: value+.00001 for name, value in previous_positions.items()}
            return raw

        execution._admit_physical_release_reference = following

    def ack(result, captured):
        completed.append(captured.capture_id)
        result.raw.terminal.planned_frames = result.raw.terminal.applied_frames = 2
        result.raw.terminal.applied_batches = 7
        if len(completed) == 2:
            if variant == "partial":
                result.raw.terminal.applied_frames = 1
            elif variant == "unknown":
                result.raw.terminal = None
            elif variant == "zero":
                result.ok, result.status = False, PluginControlStatus.CAPTURE_STALE
                result.message, result.chunk_id = "observation exceeds session freshness window", "known-zero"
                result.raw.terminal = SimpleNamespace(
                    status=ChunkStatus.REJECTED, accepted_sequence=None, accepted_tick=None, started_tick=None,
                    applied_batches=0, applied_frames=0, final_observation=None, diagnostics={}, reason_code="stale",
                )

    run = asyncio.run(retained_run(
        monkeypatch, tmp_path, execution_hook=configure, control_result_hook=ack,
    ))
    return run, seen


def test_budget_stop_must_apply_a_new_raw_ACK_before_resuming_or_retaining(monkeypatch, tmp_path):
    run, seen = fresh_stop_sequence(monkeypatch, tmp_path)
    assert run.error is None and run.result is not None
    assert len(run.paths) == 5 and len(run.sources) == 6
    initial, first_stop, second_stop, opening, ordinary_stop = run.paths
    assert initial[0] == initial[-1]
    assert first_stop[0] == first_stop[-1] and first_stop[-1] != initial[-1]
    assert second_stop[0] == second_stop[-1] and second_stop[-1] != first_stop[-1]
    assert opening[0] == second_stop[-1]
    assert ordinary_stop[0] == ordinary_stop[-1] and ordinary_stop[-1] != opening[-1]
    previous = {step: values for step, values, _ in seen}
    axes = ("joint1", "joint2")
    assert previous[2] == dict(zip(axes, initial[-1], strict=True))
    assert previous[3] == dict(zip(axes, first_stop[-1], strict=True))
    assert previous[4] == dict(zip(axes, second_stop[-1], strict=True))
    assert previous[5] == dict(zip(axes, opening[-1], strict=True))
    assert previous[6] == dict(zip(axes, ordinary_stop[-1], strict=True))
    assert run.references["joint1"] == ordinary_stop[-1][0]
    assert run.references["joint2"] == ordinary_stop[-1][1]


@pytest.mark.parametrize("variant", ["changed", "ulp", "missing", "extra", "nan", "inf", "bool"])
def test_invalid_fresh_stop_tag_cannot_reach_the_SDK(monkeypatch, tmp_path, variant):
    run, _ = fresh_stop_sequence(monkeypatch, tmp_path, variant)
    assert isinstance(run.error, PluginContractError) and len(run.paths) == 1
    assert run.references["joint1"] == run.paths[0][-1][0]
    assert run.references["joint2"] == run.paths[0][-1][1]


@pytest.mark.parametrize("variant", ["partial", "unknown"])
def test_incomplete_fresh_stop_application_never_updates_or_advances_the_reference(monkeypatch, tmp_path, variant):
    run, seen = fresh_stop_sequence(monkeypatch, tmp_path, variant)
    assert isinstance(run.error, PluginContractError) and len(run.paths) == 2
    assert [step for step, _, _ in seen] == [2]
    assert run.references["joint1"] == run.paths[0][-1][0]
    assert run.references["joint2"] == run.paths[0][-1][1]


def test_known_zero_fresh_stop_retry_rechecks_raw_before_an_actual_stop_ACK(monkeypatch, tmp_path):
    run, seen = fresh_stop_sequence(monkeypatch, tmp_path, "zero")
    assert run.error is None and len(run.paths) == 6 and len(run.sources) == 7
    first, retried = seen[0], seen[1]
    assert first[0] == retried[0] == 2 and first[1] == retried[1]
    assert first[2]["joint1"] != retried[2]["joint1"]
    assert run.paths[1][0] == run.paths[1][-1] and run.paths[2][0] == run.paths[2][-1]
    assert run.paths[1] != run.paths[2]
