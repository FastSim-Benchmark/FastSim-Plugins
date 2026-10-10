"""Captured held-position correction stays bounded and preserves observations."""

import math
from dataclasses import FrozenInstanceError

import pytest

from fastsim_plugin_mission.task.captured_hold_roundoff import project_captured_holds


def test_recorded_open_gripper_excursion_is_projected_without_mutating_capture():
    name = "op3_e_r_joint1"
    observed = 1.1301285240961079e-8
    positions = {name: observed, "arm": 0.25}
    bounds = {name: (-0.02, 0.0)}
    corrected, records = project_captured_holds(positions, bounds, (name,))
    assert corrected == {name: 0.0, "arm": 0.25}
    assert positions == {name: observed, "arm": 0.25}
    assert bounds == {name: (-0.02, 0.0)}
    assert corrected is not positions
    record, = records
    assert record.joint_id == name
    assert record.original_position == observed
    assert record.corrected_position == 0.0
    assert record.delta_si == -observed
    assert record.budget_si == 4 * 2**-23
    assert (record.lower, record.upper) == (-0.02, 0.0)
    with pytest.raises(FrozenInstanceError):
        record.delta_si = 0.0


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_exact_budget_is_admitted_but_next_representable_excursion_is_rejected(direction):
    budget = 4 * 2**-23
    bounds = {"hold": (0.0, None) if direction < 0 else (None, 0.0)}
    corrected, records = project_captured_holds({"hold": direction * budget}, bounds, ("hold",))
    assert corrected == {"hold": 0.0}
    assert records[0].delta_si == -direction * budget
    next_position = math.nextafter(direction * budget, direction * math.inf)
    with pytest.raises(ValueError, match="correction budget"):
        project_captured_holds({"hold": next_position}, bounds, ("hold",))


@pytest.mark.parametrize("direction", [-1.0, 1.0])
def test_both_nonzero_boundaries_project_to_the_adjacent_limit(direction):
    bounds = {"hold": (-0.02, 0.03)}
    boundary = bounds["hold"][0 if direction < 0 else 1]
    position = boundary + direction * 1e-8
    corrected, records = project_captured_holds({"hold": position}, bounds, ("hold",))
    assert corrected["hold"] == boundary
    assert records[0].delta_si == boundary - position
    assert records[0].budget_si == 4 * 2**-23


def test_large_boundary_budget_is_capped_at_native_projection_precision():
    corrected, records = project_captured_holds({"hold": 3.0 + 5e-7}, {"hold": (-3.0, 3.0)}, ("hold",))
    assert corrected["hold"] == 3.0
    assert records[0].budget_si == 1e-6
    with pytest.raises(ValueError, match="correction budget"):
        project_captured_holds({"hold": 3.0 + 1.1e-6}, {"hold": (-3.0, 3.0)}, ("hold",))


@pytest.mark.parametrize("position", [-0.02, -0.01, 0.0])
def test_in_bound_positions_are_copied_exactly_without_a_correction_record(position):
    original = {"hold": position}
    corrected, records = project_captured_holds(original, {"hold": (-0.02, 0.0)}, ("hold",))
    assert corrected == original
    assert corrected is not original
    assert not records


def test_active_and_excluded_carrier_coordinates_are_not_projected():
    positions = {"hold": 1e-8, "active": 1e-4, "carrier": 100.0}
    corrected, records = project_captured_holds(
        positions, {"hold": (-0.02, 0.0), "active": (-0.02, 0.0)},
        ("hold", "carrier"), excluded_joints=("carrier",),
    )
    assert corrected == {"hold": 0.0, "active": 1e-4, "carrier": 100.0}
    assert tuple(record.joint_id for record in records) == ("hold",)
    assert positions == {"hold": 1e-8, "active": 1e-4, "carrier": 100.0}


def test_unbounded_coordinate_is_unchanged():
    corrected, records = project_captured_holds({"hold": 1e6}, {"hold": (None, None)}, ("hold",))
    assert corrected == {"hold": 1e6}
    assert not records


@pytest.mark.parametrize("position", [math.nan, math.inf, -math.inf, True, "0"])
@pytest.mark.parametrize("held", [(), ("joint",)])
def test_invalid_captured_value_is_rejected_even_for_an_active_coordinate(position, held):
    with pytest.raises(ValueError, match="finite SI"):
        project_captured_holds({"joint": position}, {"joint": (-1.0, 1.0)}, held)


@pytest.mark.parametrize("interval", [
    (1.0, -1.0), (math.nan, 0.0), (0.0, math.inf), (False, 0.0), (0.0,), None,
])
def test_invalid_physical_bounds_are_rejected(interval):
    with pytest.raises(ValueError, match="bound"):
        project_captured_holds({"hold": 0.0}, {"hold": interval}, ("hold",))


@pytest.mark.parametrize("positions,bounds,held", [
    ({}, {"hold": (-1.0, 1.0)}, ("hold",)),
    ({"hold": 0.0}, {}, ("hold",)),
    ({"hold": 0.0}, {"hold": (-1.0, 1.0)}, ("hold", "hold")),
])
def test_incomplete_or_ambiguous_held_evidence_is_rejected(positions, bounds, held):
    with pytest.raises(ValueError, match="held"):
        project_captured_holds(positions, bounds, held)


@pytest.mark.parametrize("position", [-0.0201, 1e-4])
def test_real_position_violation_is_rejected_without_mutating_inputs(position):
    positions = {"hold": position}
    with pytest.raises(ValueError, match="correction budget"):
        project_captured_holds(positions, {"hold": (-0.02, 0.0)}, ("hold",))
    assert positions == {"hold": position}


def test_later_rejection_does_not_partially_modify_original_positions():
    positions = {"tiny": 1e-8, "large": 1e-4}
    bounds = {"tiny": (-0.02, 0.0), "large": (-0.02, 0.0)}
    with pytest.raises(ValueError, match="correction budget: large"):
        project_captured_holds(positions, bounds, ("tiny", "large"))
    assert positions == {"tiny": 1e-8, "large": 1e-4}
