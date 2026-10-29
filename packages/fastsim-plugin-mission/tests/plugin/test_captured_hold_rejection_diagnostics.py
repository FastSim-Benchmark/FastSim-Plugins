"""Rejected holds retain the failed comparison and that exact capture."""

import json
import math
from copy import deepcopy
from types import SimpleNamespace as NS

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.captured_hold_roundoff import (
    _CapturedHoldBudgetExceeded,
    project_captured_holds,
)


def _capture(identity="failed-capture", *, value=-1e-6, tick=77, generation=3):
    names = ("held", "carrier", "arm")
    catalog = NS(articulations=(NS(entity_id="robot", joints=tuple(
        NS(joint_id="id-" + name, authored_name=name, position_unit="rad", lower=0., upper=1.)
        for name in names
    )),), point_closures=())
    state = NS(entity_id="robot", joint_ids=tuple("id-" + name for name in names),
               positions=(value, 2., .25), velocities=(0., 0., 0.), position_units=("rad",) * 3)
    return NS(capture_id=identity, generation=generation, publication=NS(sim_tick=tick),
              scene_catalog=catalog, scene_state=NS(articulation_states=(state,)))


def _logged_diagnostic(caplog):
    records = [record for record in caplog.records
               if record.getMessage().startswith("Mission captured hold rejection ")]
    assert len(records) == 1
    return json.loads(records[0].getMessage().removeprefix("Mission captured hold rejection "))


@pytest.mark.parametrize("direction", [-1., 1.])
def test_budget_failure_retains_exact_comparison_and_original_error_prefix(direction):
    budget = 4 * 2**-23
    position = math.nextafter(direction * budget, direction * math.inf)
    bounds = {"held": (0., None) if direction < 0 else (None, 0.)}
    positions = {"held": position}
    with pytest.raises(ValueError, match="correction budget: held") as caught:
        project_captured_holds(positions, bounds, ("held",))
    assert type(caught.value) is _CapturedHoldBudgetExceeded
    record = caught.value.rejection
    assert record.joint_id == "held"
    assert record.original_position == position and record.corrected_position == 0.
    assert record.delta_si == -position and record.budget_si == budget
    assert (record.lower, record.upper) == bounds["held"]
    assert str(caught.value) == "captured held position exceeds numerical correction budget: held"
    assert positions == {"held": position}


def test_later_rejection_keeps_only_the_failed_comparison_and_does_not_apply_partial_corrections():
    positions = {"tiny": 1e-8, "large": 1e-4}
    with pytest.raises(_CapturedHoldBudgetExceeded) as caught:
        project_captured_holds(positions, {name: (-1., 0.) for name in positions}, tuple(positions))
    assert caught.value.rejection.joint_id == "large"
    assert caught.value.rejection.original_position == 1e-4
    assert positions == {"tiny": 1e-8, "large": 1e-4}


@pytest.mark.parametrize("value", [-4 * 2**-23, 0., .25])
def test_success_has_no_rejection_log_event_or_changed_budget(value, caplog):
    planning = _capture(value=value)
    events = []
    corrected, corrections = MissionPlugin._project_captured_hold_positions(
        planning, NS(entity_id="robot"), {"held": value, "carrier": 2., "arm": .25},
        ("held", "carrier"), ("carrier",), rejection_event=lambda *args: events.append(args),
    )
    assert corrected == {"held": max(value, 0.), "carrier": 2., "arm": .25}
    assert len(corrections) == int(value < 0.)
    assert not events and not caplog.records
    assert planning.scene_state.articulation_states[0].positions == (value, 2., .25)


def test_rejection_logs_complete_actual_axes_and_identity_then_preserves_exception_chain(caplog):
    planning = _capture()
    original = deepcopy(planning)
    events = []
    with pytest.raises(PluginContractError, match="numerical correction rejected") as caught:
        MissionPlugin._project_captured_hold_positions(
            planning, NS(entity_id="robot", group="wholebody"), {"held": -1e-6, "carrier": 2., "arm": .25},
            ("held", "carrier"), ("carrier",), rejection_event=lambda *args: events.append(args),
        )
    diagnostic = _logged_diagnostic(caplog)
    assert diagnostic["schema_version"] == "fastsim-mission-captured-hold-rejection/1"
    assert diagnostic["group"] == "wholebody"
    assert diagnostic["capture_id"] == "failed-capture"
    assert diagnostic["generation"] == 3 and diagnostic["sim_tick"] == 77
    assert diagnostic["capture_context_complete"] is True
    assert diagnostic["rejection"] == {
        "joint_id": "held", "original_position": -1e-6, "boundary_position": 0., "delta_si": 1e-6,
        "budget_si": 4 * 2**-23, "lower": 0., "upper": 1., "projection_role": "held",
        "projection_excluded": False, "physical_actuation_role": "unclassified",
    }
    assert diagnostic["captured_physical_axes"] == [
        {"joint_id": "id-held", "name": "held", "position": -1e-6, "position_unit": "rad",
         "projection_role": "held"},
        {"joint_id": "id-carrier", "name": "carrier", "position": 2., "position_unit": "rad",
         "projection_role": "excluded_carrier"},
        {"joint_id": "id-arm", "name": "arm", "position": .25, "position_unit": "rad",
         "projection_role": "not_projected"},
    ]
    assert diagnostic["physical_state_changed"] is False
    assert planning == original
    assert type(caught.value.__cause__) is _CapturedHoldBudgetExceeded
    assert events[0][0] == "mission.captured_hold.rejected"
    assert events[0][1]["capture_id"] == diagnostic["capture_id"]
    summary = json.loads(str(caught.value).split("capture_rejection=", 1)[1])
    assert summary["rejection"] == diagnostic["rejection"]
    assert "captured_physical_axes" not in summary


def test_event_failure_retains_raw_log_and_original_rejection(caplog):
    def fail(*args):
        raise RuntimeError("fixture event unavailable")

    with pytest.raises(PluginContractError) as caught:
        MissionPlugin._project_captured_hold_positions(
            _capture(), NS(entity_id="robot"), {"held": -1e-6}, ("held",), (), rejection_event=fail,
        )
    diagnostic = _logged_diagnostic(caplog)
    assert diagnostic["event_publication_error"] == {
        "type": "RuntimeError", "message": "fixture event unavailable",
    }
    assert type(caught.value.__cause__) is _CapturedHoldBudgetExceeded


@pytest.mark.parametrize("damage", ["unmapped_axis", "unequal_arrays", "missing_state"])
def test_supplemental_capture_metadata_failure_never_replaces_the_budget_rejection(caplog, damage):
    planning = _capture()
    state = planning.scene_state.articulation_states[0]
    if damage == "unmapped_axis":
        state.joint_ids = (*state.joint_ids[:-1], "unmapped-extra-id")
    elif damage == "unequal_arrays":
        state.position_units = state.position_units[:-1]
    else:
        del planning.scene_state
    with pytest.raises(PluginContractError) as caught:
        MissionPlugin._project_captured_hold_positions(
            planning, NS(entity_id="robot"), {"held": -1e-6}, ("held",), (),
        )
    diagnostic = _logged_diagnostic(caplog)
    assert diagnostic["capture_id"] == "failed-capture" and diagnostic["sim_tick"] == 77
    assert diagnostic["rejection"]["original_position"] == -1e-6
    assert diagnostic["rejection"]["budget_si"] == 4 * 2**-23
    assert diagnostic["captured_physical_axes"] == []
    assert diagnostic["capture_axes_error"]["type"] in {"KeyError", "ValueError", "AttributeError"}
    assert type(caught.value.__cause__) is _CapturedHoldBudgetExceeded


def test_existing_invalid_input_rejection_does_not_fabricate_a_budget_comparison(caplog):
    with pytest.raises(PluginContractError, match="finite SI") as caught:
        MissionPlugin._project_captured_hold_positions(
            _capture(value=math.nan), NS(entity_id="robot"), {"held": math.nan}, ("held",), (),
        )
    assert type(caught.value.__cause__) is ValueError
    assert "capture_rejection=" not in str(caught.value)
    assert not caplog.records


def test_locked_state_caller_publishes_the_exact_failing_capture_before_raising(caplog):
    plugin = object.__new__(MissionPlugin)
    plugin._solver_session = object()
    plugin._solver_configuration = NS(solvers=(NS(key="arm", backend="curobo",
                                                motion=NS(lock_joints=("held",))),))
    plugin._embedded_base_contracts = {}
    events = []
    plugin._publish = lambda *args: events.append(args)
    planning = _capture("actual-revalidation", value=-9e-7, tick=119, generation=4)
    with pytest.raises(PluginContractError) as caught:
        plugin._captured_locked_joint_evidence(planning, NS(entity_id="robot"), "arm", True)
    diagnostic = _logged_diagnostic(caplog)
    assert events[0][0] == "mission.captured_hold.rejected"
    assert events[0][1]["capture_id"] == "actual-revalidation"
    assert diagnostic["sim_tick"] == 119 and diagnostic["generation"] == 4
    assert diagnostic["rejection"]["original_position"] == -9e-7
    assert type(caught.value.__cause__) is _CapturedHoldBudgetExceeded
