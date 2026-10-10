from dataclasses import replace

import pytest

from fastsim_plugin_mission.carrier_stationarity import CarrierSample, measured_rest


def samples():
    return tuple(CarrierSample("run", 1, "robot", ("x", "y", "yaw"), i * 24,
                               i * 0.02, (1.422435998916626, 1.4363982677459717, 5.488924503326416))
                 for i in range(11))


def test_observed_fixed_carrier_has_zero_excursion():
    evidence = measured_rest(samples())
    assert evidence.stationary
    assert evidence.position_spans == evidence.maximum_secant_speeds == (0.0, 0.0, 0.0)


def test_real_drift_is_rejected():
    moving = tuple(replace(s, positions=(s.positions[0] + 0.006 * s.time_s, *s.positions[1:]))
                   for s in samples())
    assert not measured_rest(moving).stationary


def test_out_and_back_motion_cannot_cancel():
    moving = list(samples())
    moving[5] = replace(moving[5], positions=(moving[5].positions[0], moving[5].positions[1], 5.49))
    assert not measured_rest(tuple(moving)).stationary


@pytest.mark.parametrize("axis", range(3))
@pytest.mark.parametrize("direction", [-1, 1])
@pytest.mark.parametrize("speed,accepted", [(0.019999, True), (0.02, True), (0.020001, False)])
def test_measured_rest_speed_threshold_is_inclusive(axis, direction, speed, accepted):
    times = sorted([i / 64 for i in range(14)] + [8 / 64 + 1 / 1024])
    observed = tuple(CarrierSample(
        "run", 1, "robot", ("x", "y", "yaw"), i, time_s,
        tuple(direction * speed / 1024 if j == axis and i == 9 else 0.0 for j in range(3)),
    ) for i, time_s in enumerate(times))
    evidence = measured_rest(observed)
    assert evidence.position_spans[axis] < 0.0001
    assert evidence.maximum_secant_speeds[axis] == pytest.approx(speed)
    assert evidence.stationary is accepted


@pytest.mark.parametrize("field,value", [("run_id", "other"), ("generation", 2),
                                        ("entity_id", "other"), ("joint_ids", ("y", "x", "yaw"))])
def test_changed_identity_is_not_evidence(field, value):
    broken = list(samples())
    broken[-1] = replace(broken[-1], **{field: value})
    with pytest.raises(ValueError, match="identity"):
        measured_rest(tuple(broken))


@pytest.mark.parametrize("indices", [(0, 10), (0, 1, 2), (0, 1, 10), (0, 1, 1, 10)])
def test_missing_or_duplicate_coverage_is_rejected(indices):
    with pytest.raises(ValueError):
        measured_rest(tuple(samples()[i] for i in indices))


def test_nonfinite_positions_are_rejected():
    broken = list(samples())
    broken[4] = replace(broken[4], positions=(float("nan"), 0.0, 0.0))
    with pytest.raises(ValueError, match="Invalid"):
        measured_rest(tuple(broken))
