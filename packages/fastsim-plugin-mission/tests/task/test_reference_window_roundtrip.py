"""C1 keeps physical literals while admitting numeric model round trips."""

import math
from dataclasses import replace

import pytest
from tests.task import test_serial_reference_window as fixtures

from fastsim_plugin_mission.task.planar import PlanarMapping
from fastsim_plugin_mission.task.unisolver.wholebody import WholeBodyReferenceFrame, WholeBodyReferenceWindow

scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
entering = fixtures.entering
windowed = fixtures.windowed


def test_recorded_planar_roundtrip_can_differ_by_one_ulp_without_a_changed_physical_target():
    mapping = PlanarMapping((.21261072158813477, -.5825403332710266, .3821941018104553))
    local = (.04423784055420333, .4024550085180042, .024285453549340974)
    physical = mapping.to_parent(local)
    fresh = mapping.to_local(physical)
    assert fresh != local
    assert abs(fresh[0]-local[0]) == math.ulp(local[0])
    assert all(math.isclose(first, second, rel_tol=0., abs_tol=1e-12)
               for first, second in zip(mapping.to_parent(fresh), physical, strict=True))


def test_fresh_c1_model_roundtrip_does_not_commit_or_retarget_the_pending_window(windowed):
    execution, policy, state, _ = windowed
    command = execution.step(state)
    pending = execution._reference_window_transaction
    original = command.reference_window
    name = "carrier_x"

    def roundtrip(positions):
        return {**positions, name: math.nextafter(positions[name], math.inf)}

    candidate, nominal, previous = map(roundtrip, execution._prepared_revalidation_positions())
    fresh_window = WholeBodyReferenceWindow(original.basis_timestamp_s, tuple(
        WholeBodyReferenceFrame(frame.time_from_start_s, roundtrip(frame.positions)) for frame in original.frames
    ))
    assert fresh_window != original
    result = execution._revalidate_prepared_command(
        replace(state, timestamp=state.timestamp+execution.config.dt),
        candidate_positions=candidate, reference_positions=nominal, previous_positions=previous,
        reference_window=fresh_window,
    )
    assert result.reference_window == fresh_window
    assert command.reference_window is original
    assert execution._reference_window_transaction is pending
    fixtures.np.testing.assert_array_equal(execution.command_q, pending.previous_command_q)
    assert policy.transfer_path.index == pending.path_preview.index_before


def test_model_roundtrip_budget_does_not_admit_a_changed_internal_active_target(windowed):
    execution, _, state, _ = windowed
    command = execution.step(state)
    frames = list(command.reference_window.frames)
    frame = frames[2]
    frames[2] = WholeBodyReferenceFrame(frame.time_from_start_s,
                                        {**frame.positions, "carrier_x": frame.positions["carrier_x"]+2e-12})
    with pytest.raises(RuntimeError, match="active frame changed"):
        fixtures.revalidate(execution, replace(state, timestamp=state.timestamp+execution.config.dt),
                            WholeBodyReferenceWindow(command.reference_window.basis_timestamp_s, tuple(frames)))


def test_proven_zero_restore_admits_model_roundtrip_without_reanchoring_or_consuming_reference(windowed):
    execution, policy, state, _ = windowed
    progress = policy.last_progress
    execution.step(state)
    pending = execution._reference_window_transaction
    previous = execution.robot.positions(pending.previous_command_q)
    previous["carrier_x"] = math.nextafter(previous["carrier_x"], math.inf)
    execution._restore_unapplied_reference_window(
        replace(state, timestamp=state.timestamp+execution.config.dt), previous,
    )
    assert execution._reference_window_transaction is None
    assert policy.last_progress == progress
    assert policy.transfer_path.index == pending.path_preview.index_before
    assert policy.transfer_path._last_timestamp == state.timestamp
    assert policy._entry_deferred_deadline_s == pending.phase_deadline_s
    fixtures.np.testing.assert_array_equal(execution.command_q, execution.robot.configuration(previous))
    fixtures.np.testing.assert_allclose(execution.command_q, pending.previous_command_q, rtol=0., atol=1e-12)
    fixtures.np.testing.assert_array_equal(execution._transfer_tracker.command_q, pending.previous_command_q)
