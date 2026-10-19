"""Grasp preparation consumes applied body references, never capture substitutes."""

from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.plugin import PluginContractError, _capture_grasp_drive_reference


@pytest.fixture
def applied_case():
    names = tuple(f"body_{index}" for index in range(22))
    raw = dict.fromkeys((*names, "jaw", "passive"), .1)
    prior = {**raw, **dict.fromkeys(names, .2)}
    calls = []
    capture = SimpleNamespace(
        physical_positions=lambda positions: {name: value+.5 for name, value in positions.items()},
        solver_positions=lambda positions: {name: value-.5 for name, value in positions.items()},
    )
    execution = SimpleNamespace(
        command_q=object(), robot=SimpleNamespace(independent=tuple(raw)), diagnostics={},
        _command_positions=lambda q, state: dict(prior),
        _capture_applied_command_reference=lambda state, positions: calls.append((state, positions)),
    )
    state = SimpleNamespace(positions=raw, timestamp=1.)
    references = dict.fromkeys(names, .7) | {"jaw": 8., "passive": 9.}
    return execution, capture, state, references, names, calls


def test_complete_applied_22_axis_reference_retains_fresh_uncommanded_geometry(applied_case):
    execution, capture, state, references, names, calls = applied_case
    original_raw, original_refs = dict(state.positions), dict(references)
    _capture_grasp_drive_reference(execution, capture, state, references, names)
    assert len(calls) == 1 and calls[0][0] is state
    assert calls[0][1] == pytest.approx(dict.fromkeys(names, .2) | {"jaw": .1, "passive": .1})
    assert execution.diagnostics["grasp_drive_applied_axes"] == list(names)
    assert state.positions == original_raw and references == original_refs
    references[names[0]] = 12.
    state.positions["jaw"] = 10.
    assert calls[0][1][names[0]] == pytest.approx(.2)
    assert calls[0][1]["jaw"] == pytest.approx(.1)


@pytest.mark.parametrize("index", [0, 10, 21])
def test_missing_applied_axis_cannot_be_filled_from_measured_capture(applied_case, index):
    execution, capture, state, references, names, calls = applied_case
    del references[names[index]]
    with pytest.raises(PluginContractError, match="complete previously applied"):
        _capture_grasp_drive_reference(execution, capture, state, references, names)
    assert not calls and not execution.diagnostics


@pytest.mark.parametrize("value", [.700000000002, .6, float("nan"), float("inf")])
def test_changed_or_invalid_applied_reference_rejects_before_preparation(applied_case, value):
    execution, capture, state, references, names, calls = applied_case
    references[names[-1]] = value
    with pytest.raises(PluginContractError, match="complete previously applied"):
        _capture_grasp_drive_reference(execution, capture, state, references, names)
    assert not calls and not execution.diagnostics


def test_literal_reference_roundoff_uses_existing_one_picounit_bound(applied_case):
    execution, capture, state, references, names, calls = applied_case
    references[names[-1]] += 5e-13
    _capture_grasp_drive_reference(execution, capture, state, references, names)
    assert calls[0][1][names[-1]] == references[names[-1]]-.5


@pytest.mark.parametrize("invalid", [(), ("body_0", "body_0")])
def test_empty_or_duplicated_controlled_axes_cannot_define_an_applied_reference(applied_case, invalid):
    execution, capture, state, references, _, calls = applied_case
    with pytest.raises(PluginContractError, match="complete previously applied"):
        _capture_grasp_drive_reference(execution, capture, state, references, invalid)
    assert not calls and not execution.diagnostics
