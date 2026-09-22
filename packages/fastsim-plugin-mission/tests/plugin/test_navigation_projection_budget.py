from __future__ import annotations

import asyncio

import pytest
from fastsim.api.geometry import InlineBox, InlineSphere
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.factory import plugin_factory
from fastsim_plugin_mission.navigation_world import (
    NavigationProjectionBudget,
    NavigationWorldBuilder,
    NavigationWorldError,
    NavigationWorldErrorCode,
    WorldSE2,
)
from tests.plugin.test_fastsim_contract import _binding
from tests.plugin.test_navigation_world import _ROBOT, _Capture, _filter, _inline_entry, _planning, _pose


@pytest.mark.parametrize("value", [True, False, 0, -1, 5_000_001, 1.5, "1000000", None])
def test_projection_budget_rejects_noninteger_or_unbounded_limits(value: object) -> None:
    with pytest.raises(PluginContractError, match=r"navigation_projection\.max_polygons"):
        plugin_factory().create(_binding(config={"navigation_projection": {"max_polygons": value}}))


@pytest.mark.parametrize("value", [[], 1, {"max_cells": 100}])
def test_projection_budget_rejects_unknown_configuration(value: object) -> None:
    with pytest.raises(PluginContractError, match="navigation_projection"):
        plugin_factory().create(_binding(config={"navigation_projection": value}))


def test_projection_budget_defaults_and_boundaries() -> None:
    assert NavigationProjectionBudget.from_document(None).max_polygons == 500_000
    assert NavigationProjectionBudget.from_document({}).max_polygons == 500_000
    for limit in (1, 500_000, 2_000_000, 5_000_000):
        plugin_factory().create(_binding(config={"navigation_projection": {"max_polygons": limit}}))


def _build_world(limit: int):
    robot_filter = _filter("layer.robot", "layer.world")
    world_filter = _filter("layer.world", "layer.robot")
    planning = _planning((
        (_inline_entry("geometry.robot", _ROBOT, InlineSphere(0.3), robot_filter), _pose(0.0, 0.0, 0.3)),
        (_inline_entry("geometry.first", "objects.first", InlineBox((0.2, 0.2, 1.0)), world_filter),
         _pose(1.0, 0.0, 0.5)),
        (_inline_entry("geometry.second", "objects.second", InlineBox((0.2, 0.2, 1.0)), world_filter),
         _pose(1.5, 0.5, 0.5)),
    ))
    return asyncio.run(NavigationWorldBuilder(projection_budget=NavigationProjectionBudget(limit)).build(
        _Capture(planning), planning, robot_entity_id=_ROBOT,
        base_world=WorldSE2(0.0, 0.0, 0.0), goal_world=WorldSE2(2.0, 0.0, 0.0), context_revision=83,
    ))


def test_larger_projection_budget_preserves_every_occupied_cell() -> None:
    with pytest.raises(NavigationWorldError, match="raster limit") as caught:
        _build_world(1)
    assert caught.value.code is NavigationWorldErrorCode.COSTMAP_LIMIT
    exact = _build_world(2)
    default = _build_world(500_000)
    expanded = _build_world(2_000_000)
    assert exact.costmap == default.costmap == expanded.costmap
    assert exact.footprint == default.footprint == expanded.footprint
    assert exact.provenance.geometry_ids == default.provenance.geometry_ids == expanded.provenance.geometry_ids


def test_expanded_polygon_budget_keeps_independent_cell_work_limit(monkeypatch) -> None:
    import fastsim_plugin_mission.navigation_world as module

    monkeypatch.setattr(module, "_MAX_RASTER_CELL_TESTS", 1)
    with pytest.raises(NavigationWorldError, match="raster") as caught:
        _build_world(5_000_000)
    assert caught.value.code is NavigationWorldErrorCode.COSTMAP_LIMIT
