"""A native GoalSet must fit in the single captured navigation world."""

import pytest

from fastsim_plugin_mission.navigation_world import NavigationWorldError, WorldSE2, _map_window


def test_navigation_map_window_covers_all_candidates_and_full_footprint():
    footprint = (((-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)),)
    goals = (WorldSE2(-4, 3, 0), WorldSE2(8, -5, 0))
    window = _map_window(WorldSE2(0, 0, 0), WorldSE2(1, 1, 0), footprint, goals)
    from fastsim_plugin_mission.navigation_world import _window_xy_bounds
    x0, y0, x1, y1 = _window_xy_bounds(window)
    for goal in goals:
        assert x0 < goal.x_m - 0.5 < goal.x_m + 0.5 < x1
        assert y0 < goal.y_m - 0.5 < goal.y_m + 0.5 < y1
    with pytest.raises(NavigationWorldError, match="bounded costmap limit"):
        _map_window(WorldSE2(0, 0, 0), WorldSE2(1, 1, 0), footprint, (WorldSE2(10000, 0, 0),))
