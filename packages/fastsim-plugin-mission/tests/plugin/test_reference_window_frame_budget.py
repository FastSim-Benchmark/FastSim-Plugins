"""Idle selection keeps a complete reference horizon on a bounded tick subset."""

import math
from fractions import Fraction
from itertools import pairwise

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions.reference_window import _ReferenceWindowConfiguration


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
def test_original_60hz_horizon_uses_three_frames_without_shortening_or_retiming(policy):
    selected = MissionPlugin._select_reference_window_frame_period(
        .1, physics_hz=60., rate_policy=policy, max_command_rate_hz=60.,
    )
    assert selected == .05
    configuration = _ReferenceWindowConfiguration.create(selected, .1, .1)
    assert configuration.intervals == 2 and configuration.duration_s == .1
    assert [index/2*configuration.duration_s for index in range(3)] == [0., .05, .1]


@pytest.mark.parametrize("dt,hz,rate,period,old_intervals,old_ticks", [
    (.1, 60., 60., .05, 6, 1),
    (.1, 100., 40., .05, 2, 5),
    (.1, 1000., 1000., .05, 10, 10),
    (.1, 210., 210., .1, 7, 3),
    (.1, 110., 110., .1, 11, 1),
    (.1, 60., 15., .1, 1, 6),
    (.1, 60., 10., .1, 1, 6),
    (.01, 1000., 1000., .005, 10, 1),
])
def test_selected_grid_is_an_endpoint_preserving_subset_of_the_original_legal_grid(
    dt, hz, rate, period, old_intervals, old_ticks,
):
    selected = MissionPlugin._select_reference_window_frame_period(
        dt, physics_hz=hz, rate_policy="exact", max_command_rate_hz=rate,
    )
    assert selected == period and selected >= 1/rate
    frequency = Fraction(str(hz))
    total_ticks = Fraction(str(dt))*frequency
    original = {index*old_ticks for index in range(old_intervals+1)}
    configuration = _ReferenceWindowConfiguration.create(selected, dt, dt)
    assert configuration.intervals in (1, 2)
    assert configuration.duration_s == dt
    ticks = [round(index/configuration.intervals*configuration.duration_s*hz)
             for index in range(configuration.intervals+1)]
    assert ticks[0] == 0 and ticks[-1] == total_ticks
    assert set(ticks) <= original
    assert all(second-first >= math.ceil(hz/rate) for first, second in pairwise(ticks))


@pytest.mark.parametrize("dt,hz,rate,reference", [
    (.1, 37., 60., None), (.02, 60., 60., None),
    (.1, 100., 9., None), (.2, 60., 5., None), (.1, 60., 60., .2),
])
def test_no_complete_legal_grid_retains_the_original_required_or_optional_result(dt, hz, rate, reference):
    kwargs = dict(physics_hz=hz, rate_policy="exact", max_command_rate_hz=rate,
                  reference_period_s=reference)
    assert MissionPlugin._select_reference_window_frame_period(dt, required=False, **kwargs) is None
    with pytest.raises(PluginContractError, match="no legal two-frame"):
        MissionPlugin._select_reference_window_frame_period(dt, **kwargs)


@pytest.mark.parametrize("dt,hz,policy,rate", [
    (True, 60., "exact", 60.), (.1, None, "exact", 60.),
    (.1, float("nan"), "exact", 60.), (.1, 60., "bad", 60.),
    (.1, 60., "exact", float("inf")), (.1, 60., "exact", 0.),
])
def test_invalid_public_clock_or_grant_still_fails_even_when_windows_are_optional(dt, hz, policy, rate):
    with pytest.raises(PluginContractError, match="valid clock"):
        MissionPlugin._select_reference_window_frame_period(
            dt, physics_hz=hz, rate_policy=policy, max_command_rate_hz=rate, required=False,
        )


@pytest.mark.parametrize("reference", [False, float("nan"), .05, .21])
def test_invalid_reference_period_is_never_repaired_by_frame_coarsening(reference):
    with pytest.raises(PluginContractError, match="valid reference period"):
        MissionPlugin._select_reference_window_frame_period(
            .1, physics_hz=60., rate_policy="exact", max_command_rate_hz=60.,
            reference_period_s=reference, required=False,
        )
