"""Host entry reference cadence is bounded policy, not a target capability."""

import pytest

from fastsim_plugin_mission.plugin import MissionPlugin, PluginContractError


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
def test_host_selects_largest_legal_integer_tick_within_twice_controller_dt(policy):
    select = MissionPlugin._select_entry_reference_period
    assert select(.1, physics_hz=60., rate_policy=policy, max_command_rate_hz=60.) == .2
    assert select(.07, physics_hz=60., rate_policy=policy, max_command_rate_hz=10.) == pytest.approx(8/60)


@pytest.mark.parametrize("dt,hz,rate", [(.01, 30., 60.), (.1, 60., 4.)])
def test_no_legal_tick_or_rate_room_is_explicitly_rejected(dt, hz, rate):
    with pytest.raises(PluginContractError, match="no legal physics tick"):
        MissionPlugin._select_entry_reference_period(
            dt, physics_hz=hz, rate_policy="exact", max_command_rate_hz=rate,
        )


@pytest.mark.parametrize("field,value", [("dt", True), ("dt", 0.), ("physics_hz", float("nan")),
                                         ("physics_hz", -60.), ("max_command_rate_hz", float("inf")),
                                         ("max_command_rate_hz", 0.), ("rate_policy", "unknown")])
def test_invalid_public_clock_and_rate_metadata_are_not_silently_defaulted(field, value):
    values = dict(dt=.1, physics_hz=60., rate_policy="exact", max_command_rate_hz=60.)
    values[field] = value
    with pytest.raises(PluginContractError, match="valid clock"):
        MissionPlugin._select_entry_reference_period(**values)
