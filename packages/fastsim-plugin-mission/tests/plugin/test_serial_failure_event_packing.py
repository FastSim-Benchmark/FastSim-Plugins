"""Portable failure packets fit the public event budget without losing guard checks."""

import asyncio
import json
from copy import deepcopy
from pathlib import Path
from types import MappingProxyType

import pytest
from fastsim.api.services import PublishedPluginEvent
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission import plugin as mission

from . import test_serial_command_revalidation as runtime


@pytest.fixture
def payload():
    fixture = Path(__file__).parent / "fixtures/feedback_failure_738_shape.json"
    document = json.loads(fixture.read_text())
    assert "all values synthetic" in document["scope"]
    return document["payload"]


def nodes(value):
    if isinstance(value, dict):
        return 1+sum(nodes(item) for item in value.values())
    if isinstance(value, (list, tuple)):
        return 1+sum(nodes(item) for item in value)
    return 1


def public_event(topic, payload):
    """Standard immutable containers; the real public DTO owns validation."""
    def immutable(value):
        if isinstance(value, dict):
            return MappingProxyType({name: immutable(item) for name, item in value.items()})
        if isinstance(value, list):
            return tuple(immutable(item) for item in value)
        return value

    # Publication injects the invocation ID even when the packer did not get it.
    complete = {**payload, "invocation_id": "node-00000005"}
    return PublishedPluginEvent(
        run_id=payload["run_id"], plan_digest=payload["plan_digest"], instance="mission",
        topic=topic, sequence=1, published_monotonic_ns=1, payload=immutable(complete),
    )


def with_attempts(payload, count):
    original = deepcopy(payload["diagnostics"]["feedback_guard_attempts"][0])
    rows = []
    for index in range(count):
        row = deepcopy(original)
        row["candidate_model_q"] = [index*1e-6 for _ in row["candidate_model_q"]]
        row["candidate_model_positions"] = dict.fromkeys(row["candidate_model_positions"], index*1e-6)
        row["reason"] = None if index == 1 else "synthetic callback rejection"
        rows.append(row)
    payload["diagnostics"]["feedback_guard_attempts"] = rows
    payload["diagnostics"]["feedback_final_guard_candidate_model_positions"] = (
        None if not rows else deepcopy(rows[-1]["candidate_model_positions"])
    )
    return payload


@pytest.mark.parametrize("count", [0, 2, 10])
def test_native_43_axis_tree_all_actual_checks_fit_complete_public_packets(payload, count):
    original = with_attempts(payload, count)
    memory = deepcopy(original)
    main, contexts = mission._door_failure_event_payloads(original)
    assert original == memory
    diagnostics = main["diagnostics"]
    assert diagnostics["feedback_guard_attempts_encoding"] == "model-q-v1"
    assert diagnostics["feedback_guard_model_q_layout"] == "checked_robot_model_configuration"
    assert len(diagnostics["feedback_guard_attempts"]) == count
    for before, after in zip(original["diagnostics"]["feedback_guard_attempts"],
                             diagnostics["feedback_guard_attempts"], strict=True):
        assert after == {name: value for name, value in before.items() if name != "candidate_model_positions"}
    for name in ("raw_model_positions", "numerical_model_positions", "issued_model_positions",
                 "feedback_nominal_model_positions", "feedback_previous_model_positions",
                 "feedback_final_guard_candidate_model_positions", "world_from_model_se3",
                 "hinge_model_se3", "hinge_axis_model", "original_waiting_world_se3", "obstacles_model"):
        assert diagnostics[name] == original["diagnostics"][name]
    assert main["physical_positions"] == original["physical_positions"] and len(main["physical_positions"]) == 64
    public_event("mission.revolute_door.preflight", main)
    assert nodes(main) <= 2048
    assert "compound_attempts" not in diagnostics and "entry_route_proposal" not in diagnostics
    link = diagnostics["preflight_context"]
    assert len(contexts) == link["context_event_count"] == len(memory["diagnostics"]["compound_attempts"])+1
    for index, context in enumerate(contexts):
        public_event("mission.revolute_door.preflight.context", context)
        assert nodes({**context, "invocation_id": "node-00000005"}) <= 2048
        assert context["context_id"] == link["context_id"] and context["context_index"] == index
        assert context["context_event_count"] == len(contexts)
        for name in ("run_id", "generation", "plan_digest", "capture_id", "control_steps", "sim_tick"):
            assert context[name] == main[name]
    assert [context["value"] for context in contexts[:-1]] == memory["diagnostics"]["compound_attempts"]
    assert contexts[-1]["context_kind"] == "entry_route_proposal"
    assert contexts[-1]["value"] == memory["diagnostics"]["entry_route_proposal"]


def test_real_prior_two_row_structure_is_1764_nodes_but_maximal_old_format_is_rejected(payload):
    assert nodes(payload) == 1764
    public_event("mission.revolute_door.preflight", payload)
    maximal = with_attempts(payload, 10)
    assert nodes(maximal) == 2492
    with pytest.raises(ValueError, match="maximum node count 2048"):
        public_event("mission.revolute_door.preflight", maximal)


def test_context_retains_original_history_times_and_is_detached_from_in_memory_snapshot(payload):
    diagnostics = payload["diagnostics"]
    diagnostics["sim_time_s"] = 8.
    for index, row in enumerate(diagnostics["compound_attempts"]):
        row["sim_time_s"] = 1.+index
    memory = deepcopy(payload)
    main, contexts = mission._door_failure_event_payloads(payload)
    assert all(context["failure_sim_time_s"] == 8. for context in contexts)
    assert [context["value"]["sim_time_s"] for context in contexts[:-1]] == [1., 2., 3.]
    assert all(context["data_source"] == "retained_policy_planning_history" for context in contexts)
    contexts[0]["value"]["sim_time_s"] = 100.
    main["diagnostics"]["feedback_guard_attempts"][0]["candidate_model_q"][0] = 100.
    assert payload == memory


def test_raised_guard_keeps_returned_false_and_unknown_reason(payload):
    original = payload["diagnostics"]["feedback_guard_attempts"][0]
    original.update(returned=False, reason=None)
    main, _ = mission._door_failure_event_payloads(payload)
    compact = main["diagnostics"]["feedback_guard_attempts"][0]
    assert compact["returned"] is False and compact["reason"] is None
    assert compact["candidate_model_q"] == original["candidate_model_q"]


def test_maximal_packets_also_fit_same_capture_measured_hold_failure(payload):
    with_attempts(payload, 10)
    pose = [[float(row == column) for column in range(4)] for row in range(4)]
    evidence = {
        "source": "measured_transfer_hold", "sim_time_s": 1., "frame": "left_gripper_center",
        "target_model_se3": pose, "target_world_se3": pose,
        "actual_model_se3": pose, "actual_world_se3": pose,
        "position_residual_m": None, "rotation_residual_rad": .011,
        "position_residual_finite": False, "rotation_residual_finite": True,
        "position_limit_m": .002, "rotation_limit_rad": .01,
    }
    payload["diagnostics"]["measured_transfer_hold_failure"] = evidence
    original = deepcopy(payload)
    main, contexts = mission._door_failure_event_payloads(payload)
    assert main["diagnostics"]["measured_transfer_hold_failure"] == evidence
    public_event("mission.revolute_door.preflight", main)
    assert nodes({**main, "invocation_id": "node-00000005"}) <= 2048
    for row in contexts:
        public_event("mission.revolute_door.preflight.context", row)
    assert payload == original


@pytest.mark.parametrize("bad", ["eleven", "missing_q", "mixed_compact", "planning_rows"])
def test_malformed_complete_diagnostics_cannot_silently_change_format(payload, bad):
    if bad == "eleven":
        with_attempts(payload, 11)
    elif bad == "missing_q":
        del payload["diagnostics"]["feedback_guard_attempts"][0]["candidate_model_q"]
    elif bad == "mixed_compact":
        del payload["diagnostics"]["feedback_guard_attempts"][0]["candidate_model_positions"]
    else:
        payload["diagnostics"]["compound_attempts"] = "not original planning history"
    with pytest.raises(PluginContractError):
        mission._door_failure_event_payloads(payload)


def test_absent_planning_and_callback_evidence_remains_explicitly_absent(payload):
    for name in ("compound_attempts", "entry_route_proposal", "feedback_guard_attempts"):
        del payload["diagnostics"][name]
    main, contexts = mission._door_failure_event_payloads(payload)
    assert not contexts
    assert "feedback_guard_attempts_encoding" not in main["diagnostics"]
    link = main["diagnostics"]["preflight_context"]
    assert link["context_event_count"] == 0 and link["compound_attempts_count"] is None
    assert link["entry_route_proposal_present"] is False


@pytest.mark.parametrize("context_publication_fails", [False, True])
def test_host_publishes_main_before_context_and_original_fatal_without_sdk_application(
    payload, monkeypatch, tmp_path, context_publication_fails,
):
    error = RuntimeError("synthetic feedback budget failure")
    configured = runtime._configured_plugin
    original_thread = mission.MissionPlugin._run_retained_thread
    published = []
    memory = payload["diagnostics"]

    async def configure(*args, **kwargs):
        plugin, *rest = await configured(*args, **kwargs)
        original_publish = plugin._publish

        def publish(topic, event):
            if topic == "mission.revolute_door.preflight" and event["next"] == "failed":
                assert len(plugin._session.submissions) == 1
                published.append((topic, event))
                public_event(topic, event)
            elif topic == "mission.revolute_door.preflight.context":
                assert published and published[0][0] == "mission.revolute_door.preflight"
                published.append((topic, event))
                public_event(topic, event)
                if context_publication_fails:
                    raise ValueError("synthetic context publication failure")
            return original_publish(topic, event)

        plugin._publish = publish
        return plugin, *rest

    async def threaded(self, label, function, *args, **kwargs):
        if label.startswith("wholebody-step:") and args[0].steps == 1:
            execution = args[0]

            def fail(captured):
                execution._failed_preflight_diagnostics = memory
                execution.close()
                raise error

            execution.step = fail
        return await original_thread(self, label, function, *args, **kwargs)

    monkeypatch.setattr(runtime, "_configured_plugin", configure)
    monkeypatch.setattr(mission.MissionPlugin, "_run_retained_thread", threaded)
    run = asyncio.run(runtime.run_case(monkeypatch, tmp_path))
    assert run.failure is error and len(run.session.submissions) == len(run.attempts) == 1 and not run.jaw_calls
    assert run.executions[0]._failed_preflight_diagnostics is memory
    assert all("candidate_model_positions" in row for row in memory["feedback_guard_attempts"])
    assert all(seal.closed for seal in run.seals) and run.executions[0].closed
    assert len(published) == (2 if context_publication_fails else 5)
    if context_publication_fails:
        assert any("context publication failure" in note for note in error.__notes__)
