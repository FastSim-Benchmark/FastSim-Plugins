"""Private SDK ownership retains Motion locks without replacing raw geometry."""

from dataclasses import replace
from types import MappingProxyType, SimpleNamespace

import pytest
from tests.task import test_reference_window_basic_scope as window_scope
from tests.task import test_serial_basic_segment_scope as basic
from tests.task import test_serial_carrier_command_safety as fixtures
from tests.task import test_serial_entry_hold_reserve_c1 as entry
from tests.task import test_serial_execution_guard_receipt as receipt
from tests.task import test_serial_parking_c1 as parking
from tests.task.test_revolute_door_motion import start_door

from fastsim_plugin_mission.task.motions import grasp_contact
from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution
from fastsim_plugin_mission.task.planar import PlanarMapping

np = fixtures.np
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene


@pytest.fixture
def owned_controller(shared_carrier_scene, monkeypatch):
    backend, motion, observed = shared_carrier_scene
    robot = backend._robot
    robot.update(robot.configuration(observed.positions))
    handle = replace(observed.obstacles[1], pose=fixtures.pin.SE3(np.eye(3),
                     robot.pose(motion.ee).translation+np.array([0., -.006, 0.])))
    panel = replace(observed.obstacles[0], pose=fixtures.pin.SE3(np.eye(3), np.array([0., 1., -.07])))
    observed = replace(observed, obstacles=(panel, handle))
    motion = replace(motion, free_joints=tuple(name for name in motion.free_joints if name != "carrier_yaw"))
    execution = start_door(backend, motion)
    policy, robot = execution.handoff, execution.robot
    execution.config = policy.config = replace(execution.config, held_joints=("carrier_yaw",))
    # This explicit fake SDK grant owns the carrier and arms, but not the jaw.
    owned = tuple(name for name in robot.independent if name != "grip")
    captured = {"carrier_yaw": observed.positions["carrier_yaw"]}
    execution._bind_owned_captured_holds(owned_joint_ids=owned, captured_hold_positions=captured)
    monkeypatch.setattr(policy, "update", lambda state, goal, current, *args, **kwargs:
                        (current, (), state.obstacles))
    monkeypatch.setattr(execution._contact_witness, "observe", lambda *args: {
        "established": True, "retained": True, "gaps_m": {},
    })
    velocity = np.zeros(robot.model.nv)
    monkeypatch.setattr(execution._prepared_solver, "step", lambda problem: SimpleNamespace(
        velocity=velocity.copy(), status="solved", minimum_distance=.1, closest_pair=None,
    ))
    try:
        first = execution.step(observed)
        yield execution, policy, observed, velocity, first, captured
    finally:
        execution.close()


@pytest.fixture
def controller(owned_controller):
    execution, policy, observed, velocity, _, _ = owned_controller
    return execution, policy, observed, [], 0, velocity


parking_prepared = parking.parking_prepared
entry_prepared = entry.entry_prepared
entering = receipt.entering
physical_entry = basic.physical_entry
window_entry = window_scope.window_entry


def test_owned_scalar_is_literal_across_measured_drift_and_repeated_held_qp_residue(owned_controller):
    execution, policy, observed, velocity, first, captured = owned_controller
    latch = captured["carrier_yaw"]
    axis = execution.robot.model.joints[execution.robot.model.getJointId("carrier_yaw")]
    velocity[axis.idx_v] = 3e-7
    assert first.positions["carrier_yaw"] == latch
    for index in range(1, 4):
        state = replace(observed, timestamp=observed.timestamp+index*execution.config.dt,
                        positions={**observed.positions, "carrier_yaw": latch+index*1e-5, "grip": index*.0001})
        before = dict(state.positions)
        command = execution.step(state)
        assert command.positions["carrier_yaw"] == latch
        assert execution.robot.positions(execution.command_q)["carrier_yaw"] == latch
        assert command.positions["grip"] == state.positions["grip"]
        assert state.positions == before
        assert "carrier_yaw" not in execution._prepared_command.inactive_names
        assert "grip" in execution._prepared_command.inactive_names
        assert execution._prepared_command.positions[1]["carrier_yaw"] == latch
    assert policy._owned_captured_hold_positions["carrier_yaw"] == latch
    assert execution._owned_hold_basic_authority()
    with pytest.raises(TypeError):
        execution._owned_captured_hold_positions["carrier_yaw"] = .1


def test_original_one_shot_binding_and_unknown_runtime_helper_cannot_claim_scalar_authority(
    owned_controller, monkeypatch,
):
    execution, _, _, _, _, _ = owned_controller
    with pytest.raises(RuntimeError, match="idle physical serial"):
        execution._bind_owned_captured_holds(owned_joint_ids=execution._owned_joint_ids,
                                             captured_hold_positions={})
    authority = execution._owned_hold_authority()
    execution._owned_captured_hold_positions = MappingProxyType({"carrier_yaw": .071})
    assert execution._owned_hold_authority() != authority
    original = execution._canonicalize_owned_captured_holds
    monkeypatch.setattr(execution, "_canonicalize_owned_captured_holds", lambda values: original(values))
    assert not execution._owned_hold_basic_authority()


@pytest.mark.parametrize("fact", ["owned_tuple", "captured_map", "canonicalizer"])
def test_changed_serial_facts_invalidate_same_c0_scalar_cache_authority(owned_controller, fact):
    execution, policy, _, _, _, _ = owned_controller
    assert execution._owned_hold_basic_authority()
    before = execution._owned_hold_authority()
    if fact == "owned_tuple":
        policy._owned_joint_ids = tuple(name for name in policy._owned_joint_ids if name != "carrier_yaw")
    elif fact == "captured_map":
        policy._owned_captured_hold_positions = MappingProxyType({"carrier_yaw": .071})
    else:
        original = policy._owned_hold_canonicalizer
        policy._owned_hold_canonicalizer = lambda values: original(values)
    assert execution._owned_hold_authority() != before
    assert not execution._owned_hold_basic_authority()


def test_fresh_c1_keeps_owned_literal_and_rejects_a_changed_owned_target(owned_controller, monkeypatch):
    execution, policy, observed, _, _, captured = owned_controller
    robot = execution.robot
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    monkeypatch.setattr(grasp_contact.GraspContactWitness, "observe", lambda *args: {
        "established": True, "retained": True, "gaps_m": {},
    })
    c0 = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    execution.step(c0)
    candidate, reference, previous = execution._prepared_revalidation_positions()
    fresh = replace(c0, timestamp=c0.timestamp+execution.config.dt,
                    positions={**c0.positions, "carrier_yaw": captured["carrier_yaw"]+1e-5, "grip": .0001})
    command = execution._revalidate_prepared_command(
        fresh, candidate_positions=candidate, reference_positions=reference, previous_positions=previous,
    )
    assert command.positions["carrier_yaw"] == captured["carrier_yaw"]
    assert command.positions["grip"] == fresh.positions["grip"]
    with pytest.raises(RuntimeError, match="owned captured hold"):
        execution._revalidate_prepared_command(
            fresh, candidate_positions={**candidate, "carrier_yaw": captured["carrier_yaw"]+.0002},
            reference_positions=reference, previous_positions=previous,
        )


def test_timed_parking_hold_freezes_owned_nominal_before_fresh_c1(parking_prepared, monkeypatch):
    execution, policy, observed, _, _ = parking_prepared
    latch = execution._owned_captured_hold_positions["carrier_yaw"]
    policy.transfer_command_q = None
    monkeypatch.setattr(policy, "update", lambda state, goal, current, *args, **kwargs:
                        (current, (), state.obstacles))
    c0 = replace(observed, timestamp=observed.timestamp+execution.config.dt,
                 positions={**observed.positions, "carrier_yaw": latch+1e-5, "grip": .01201})
    command = execution.step(c0)
    assert command.positions["carrier_yaw"] == latch
    assert execution._prepared_command.positions[1]["carrier_yaw"] == latch
    assert execution._prepared_command.positions[2]["carrier_yaw"] == latch
    history = parking.parking_history(policy)
    fresh = replace(c0, timestamp=c0.timestamp+execution.config.dt,
                    positions={**c0.positions, "grip": .01202})
    candidate, nominal, previous = execution._prepared_revalidation_positions()
    checked = execution._revalidate_prepared_command(
        fresh, candidate_positions=candidate, reference_positions=nominal, previous_positions=previous,
    )
    assert checked.positions["carrier_yaw"] == latch and checked.positions["grip"] == .01202
    assert parking.parking_history(policy) == history


@pytest.mark.parametrize("fixture", ["physical_entry", "window_entry"])
def test_bound_scalar_actual_c0_reuses_original_guards_across_tracker_creation(request, fixture):
    execution, policy, state, _ = request.getfixturevalue(fixture)
    assert execution._transfer_tracker is None and execution._owned_hold_basic_authority()
    with basic.actual_basic_calls(policy.planner) as calls:
        command = execution.step(state)
    assert command.phase == "enter"
    assert execution._owned_hold_basic_authority()
    assert execution.diagnostics["transfer_basic_scope_enabled"] is True
    assert execution.diagnostics["transfer_basic_guard_reuses"] > 0
    raw = execution.robot.configuration(state.positions)
    endpoint = execution.robot.configuration(command.positions)
    exact = [row for row in calls if row[3] and np.array_equal(row[0], raw) and np.array_equal(row[1], endpoint)]
    assert len(exact) == (2 if fixture == "window_entry" else 1)


def bare_execution():
    """No Model/FK: exercise the actual private capture and SE(2) mapping API."""
    names = ("x", "y", "yaw", "waist", "head")
    execution = object.__new__(RevoluteDoorExecution)
    execution.robot = SimpleNamespace(independent=names)
    execution.motion = SimpleNamespace(free_joints=(), unspecified_joints="hold_current")
    execution.config = SimpleNamespace(held_joints=("waist",))
    execution.serial_handoff, execution.closed, execution.started_at = True, False, None
    execution._owned_joint_ids = None
    execution._transfer_tracker = None
    execution._passive_joints = ()
    execution._owned_hold_resolved = False
    execution._held_positions = dict.fromkeys(names, 0.)
    execution.handoff = SimpleNamespace(
        pull=SimpleNamespace(open_joints=()), push=SimpleNamespace(open_joints=()),
        _bind_owned_captured_holds=lambda **kwargs: None,
    )
    return execution


class ChangingPlanarCapture:
    def __init__(self):
        self._planar_mapping = PlanarMapping((.7, -.4, .3))

    def physical_positions(self, values):
        mapped = self._planar_mapping.to_parent(tuple(values[name] for name in ("x", "y", "yaw")))
        return {**values, **dict(zip(("x", "y", "yaw"), mapped, strict=True))}

    def solver_positions(self, values):
        mapped = self._planar_mapping.to_local(tuple(values[name] for name in ("x", "y", "yaw")))
        return {**values, **dict(zip(("x", "y", "yaw"), mapped, strict=True))}


def test_planar_owned_holds_rebase_through_existing_mapping_and_unowned_geometry_stays_fresh():
    execution, capture = bare_execution(), ChangingPlanarCapture()
    first = {"x": 0., "y": 0., "yaw": 0., "waist": .03, "head": .01}
    execution._held_positions = dict(first)
    captured = {"waist": .03}
    execution._bind_owned_captured_holds(
        owned_joint_ids=("x", "y", "yaw", "waist"), captured_hold_positions=captured,
        planar_joint_ids=("x", "y", "yaw"), to_physical=capture.physical_positions,
        to_model=capture.solver_positions,
    )
    captured["waist"] = .9
    execution._resolve_owned_captured_holds(first)
    original_physical = capture.physical_positions(first)
    capture._planar_mapping = PlanarMapping((.8, -.2, .4))
    fresh = {**first, "x": .04, "y": .05, "yaw": .06, "waist": .031, "head": .23}
    proposed = execution._canonicalize_owned_captured_holds(fresh)
    physical = execution._canonicalize_owned_physical_holds(capture.physical_positions(proposed))
    for name in ("x", "y", "yaw", "waist"):
        assert physical[name] == original_physical[name]
    assert proposed["head"] == fresh["head"] == .23
    assert fresh["waist"] == .031 and proposed["waist"] == .03
    assert not execution._owned_hold_basic_authority()


def test_free_axis_outside_actual_SDK_grant_is_rejected():
    execution = bare_execution()
    execution.motion.free_joints = ("head",)
    with pytest.raises(ValueError, match="SDK owned axes"):
        execution._bind_owned_captured_holds(owned_joint_ids=("waist",), captured_hold_positions={})
