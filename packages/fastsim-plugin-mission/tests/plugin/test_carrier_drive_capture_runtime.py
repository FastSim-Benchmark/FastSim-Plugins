"""Scoped pull references use actual ledger values and the fixed planar chart."""

import math
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission._wholebody_fastsim import WholeBodyCapture
from fastsim_plugin_mission.plugin import PluginContractError, _capture_carrier_drive_reference
from tests.plugin import test_grasp_drive_applied_reference as fixtures

applied_case = fixtures.applied_case


def identity(names):
    return ("run", 7, "session", "robot", "plan", names)


def capture(case, *, established=None, scope=None):
    execution, owner, state, references, names, _ = case
    return _capture_carrier_drive_reference(
        execution, owner, state, references, names,
        identity(names) if scope is None else scope, established,
    )


@pytest.mark.parametrize("unready", ["uninitialized", "missing", "unmatched"])
def test_initial_unready_reference_cannot_capture_or_substitute_measured_values(applied_case, unready):
    execution, _, state, references, names, calls = applied_case
    before = dict(state.positions)
    if unready == "uninitialized":
        execution.command_q = None
    elif unready == "missing":
        del references[names[-1]]
    else:
        references[names[-1]] += .0001
    assert capture(applied_case) is None
    assert not calls and not execution.diagnostics
    assert state.positions == before


def test_complete_matching_reference_preserves_literal_ack_and_current_unowned_geometry(applied_case):
    execution, _, state, references, names, calls = applied_case
    references[names[0]] += 5e-13
    assert capture(applied_case) == identity(names)
    assert len(calls) == 1 and calls[0][0] is state
    assert calls[0][1][names[0]] == references[names[0]]-.5
    assert calls[0][1]["jaw"] == pytest.approx(state.positions["jaw"])
    assert calls[0][1]["passive"] == pytest.approx(state.positions["passive"])
    assert execution.diagnostics["grasp_drive_applied_axes"] == list(names)


@pytest.mark.parametrize("lost", ["uninitialized", "missing", "unmatched"])
def test_established_reference_loss_is_fatal_instead_of_returning_to_initial_pull(applied_case, lost):
    execution, _, _, references, names, calls = applied_case
    established = capture(applied_case)
    calls.clear()
    if lost == "uninitialized":
        execution.command_q = None
    elif lost == "missing":
        del references[names[0]]
    else:
        references[names[0]] += .0001
    with pytest.raises(PluginContractError, match="carrier reference lost"):
        capture(applied_case, established=established)
    assert not calls


@pytest.mark.parametrize("index", range(6))
def test_established_control_scope_cannot_be_reused_by_another_identity(applied_case, index):
    _, _, _, _, names, calls = applied_case
    established = capture(applied_case)
    changed = list(established)
    changed[index] = tuple(reversed(names)) if index == 5 else (8 if index == 1 else "different")
    calls.clear()
    with pytest.raises(PluginContractError, match="carrier reference"):
        capture(applied_case, established=established, scope=tuple(changed))
    assert not calls


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf, True, "invalid"])
@pytest.mark.parametrize("initialized", [False, True])
def test_present_invalid_ack_is_never_an_initialization_defer(applied_case, value, initialized):
    execution, _, _, references, names, calls = applied_case
    if not initialized:
        execution.command_q = None
    references[names[-1]] = value
    with pytest.raises(PluginContractError, match="finite literal body positions"):
        capture(applied_case)
    assert not calls


@pytest.mark.parametrize("names", [(), ("body_0", "body_0")])
def test_invalid_owned_axis_layout_cannot_establish_authority(applied_case, names):
    execution, owner, state, references, _, calls = applied_case
    with pytest.raises(PluginContractError, match="exact owned body axes"):
        _capture_carrier_drive_reference(execution, owner, state, references, names, identity(names), None)
    assert not calls


def test_real_planar_capture_keeps_its_nonzero_anchor_while_the_measured_root_moves():
    owner = WholeBodyCapture.__new__(WholeBodyCapture)
    owner._planar_joints = ("base_x", "base_y", "base_yaw")
    owner._planar_mapping = None
    initial = {"base_x": 16.4, "base_y": -11.6, "base_yaw": 2*math.pi+.7,
               "arm": .1, "jaw": -.01, "passive": .02}
    owner.solver_positions(initial)
    anchor = owner._planar_mapping
    raw = {**initial, "base_x": 16.403, "base_y": -11.604,
           "base_yaw": initial["base_yaw"]+.003, "arm": .11, "jaw": -.012, "passive": .024}
    measured = owner.solver_positions(raw)
    previous = {**measured, "base_x": measured["base_x"]+.0002,
                "base_y": measured["base_y"]-.0001, "base_yaw": measured["base_yaw"]+.0001,
                "arm": measured["arm"]+.0003}
    names = (*owner._planar_joints, "arm")
    references = owner.physical_positions(previous) | {"jaw": 99., "passive": 98.}
    calls = []
    execution = SimpleNamespace(
        command_q=previous, robot=SimpleNamespace(independent=tuple(raw)), diagnostics={},
        _command_positions=lambda q, state: dict(q),
        _capture_applied_command_reference=lambda state, positions: calls.append((state, positions)),
    )
    state = SimpleNamespace(positions=measured, timestamp=1., world_from_model=object())
    established = _capture_carrier_drive_reference(
        execution, owner, state, references, names, identity(names), None,
    )
    state.world_from_model = object()
    state.timestamp += .1
    state.positions = {**measured, "jaw": -.013, "passive": .026}
    assert _capture_carrier_drive_reference(
        execution, owner, state, references, names, identity(names), established,
    ) == established
    assert owner._planar_mapping is anchor and len(calls) == 2
    for name in names:
        assert owner.physical_positions(calls[-1][1])[name] == references[name]
    assert calls[-1][1]["jaw"] == state.positions["jaw"]
    assert calls[-1][1]["passive"] == state.positions["passive"]
    assert references["base_yaw"] > 2*math.pi
