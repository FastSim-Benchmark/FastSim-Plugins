"""Fresh corridor admission remains exact and bounded at scene-scale density."""

from __future__ import annotations

import asyncio
import math
import random
from threading import Event

import pytest
from fastsim.api.geometry import InlineBox, InlineSphere

from fastsim_plugin_mission import navigation_world as nav
from tests.plugin.test_navigation_world import (
    _ROBOT,
    _advance_planning_envelope,
    _Capture,
    _filter,
    _inline_entry,
    _planning,
    _pose,
    _revalidate,
)


def _entry(index: int):
    return _inline_entry(
        f"geometry.static.{index}", f"objects.static.{index}", InlineBox((.1, .1, .1)), _filter("world", "robot")
    )


def _select(entries, planned, fresh, corridors, before=None, after=None, cancellation=None):
    before = nav._VerticalEnvelope(.0001, 2.0) if before is None else before
    if after is None:
        after = nav._VerticalEnvelope(before.lower_z_m, math.nextafter(before.upper_z_m, math.inf))
    return nav._changed_obstacles_near_path(
        entries, planned, fresh, corridors, before, after, {},
        nav._WorkCancellation(Event()) if cancellation is None else cancellation,
    )


def test_scene_scale_one_ulp_envelope_change_does_not_exhaust_corridor_budget():
    entries = tuple(_entry(index) for index in range(4524))
    poses = {entry.geometry_id: _pose(100, 100, .5) for entry in entries}
    corridors = tuple((index * .05 - .5, -.5, (index + 1) * .05 + .5, .5) for index in range(443))
    assert len(entries) * len(corridors) == 2_004_132 > nav._MAX_PATH_CORRIDOR_TESTS

    assert _select(entries, poses, poses, corridors) == ()


def test_changed_obstacles_inside_union_but_outside_all_segments_are_culled_spatially():
    entries = tuple(_entry(index) for index in range(4524))
    poses = {entry.geometry_id: _pose(0, 0, .5) for entry in entries}
    # The global union AABB contains the origin, but neither separated branch does.
    corridors = tuple(
        (side * 100 - .5, index * .01 - .5, side * 100 + .5, index * .01 + .5)
        for side in (-1, 1) for index in range(222)
    )
    assert _select(entries, poses, poses, corridors) == ()


@pytest.mark.parametrize("boundary_x", [-.55, .55])
def test_tangent_bounds_remain_candidates(boundary_x):
    entry = _entry(0)
    poses = {entry.geometry_id: _pose(boundary_x, 0, .5)}
    assert _select((entry,), poses, poses, ((-.5, -.5, .5, .5),)) == (entry,)


@pytest.mark.parametrize("height_changed", [False, True])
def test_spatial_candidates_match_exhaustive_closed_aabb_intersections(height_changed):
    rng = random.Random(20261016)
    entries = tuple(_entry(index) for index in range(120))
    fresh = {entry.geometry_id: _pose(rng.uniform(-5, 5), rng.uniform(-5, 5), rng.choice((.5, .7005, 1.0)))
             for entry in entries}
    planned = {entry.geometry_id: fresh[entry.geometry_id] if index % 3 == 0 else _pose(100, 100, .5)
               for index, entry in enumerate(entries)}
    corridors = tuple((x, y, x + w, y + h) for x, y, w, h in (
        (rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(0, 1), rng.uniform(0, 1)) for _ in range(97)
    ))
    before = nav._VerticalEnvelope(.0001, .65)
    after = nav._VerticalEnvelope(.0041, .654) if height_changed else before
    expected = []
    for entry in entries:
        if planned[entry.geometry_id] == fresh[entry.geometry_id] and before == after:
            continue
        bounds = nav._entry_world_xy_bounds(entry, fresh[entry.geometry_id], after, {})
        if bounds is not None and any(nav._bounds_intersect(bounds, corridor) for corridor in corridors):
            expected.append(entry)
    assert _select(entries, planned, fresh, corridors, before, after) == tuple(expected)


@pytest.mark.parametrize("unchanged", [True, False])
def test_no_tree_is_built_when_no_obstacle_needs_a_corridor_query(monkeypatch, unchanged):
    entry = _entry(0)
    old = {entry.geometry_id: _pose(0, 0, 5)}
    fresh = old if unchanged else {entry.geometry_id: _pose(1, 1, 5)}
    envelope = nav._VerticalEnvelope(.0001, 2)

    def unexpected_build(*_args):
        raise AssertionError("unchanged or height-disjoint obstacles need no corridor index")

    monkeypatch.setattr(nav, "_corridor_bounds_tree", unexpected_build)
    assert _select((entry,), old, fresh, ((-.5, -.5, .5, .5),), envelope, envelope) == ()


def test_empty_corridor_selects_nothing():
    entry = _entry(0)
    poses = {entry.geometry_id: _pose(0, 0, .5)}
    assert _select((entry,), poses, poses, ()) == ()


def test_index_traversal_retains_the_same_fixed_work_guard(monkeypatch):
    entry = _entry(0)
    poses = {entry.geometry_id: _pose(0, 0, .5)}
    monkeypatch.setattr(nav, "_MAX_PATH_CORRIDOR_TESTS", 0)
    message = "fresh obstacle path-corridor checks exceed the fixed work limit"
    with pytest.raises(nav.NavigationWorldError, match=message):
        _select((entry,), poses, poses, ((-.5, -.5, .5, .5),))


def test_cancelled_corridor_work_never_admits_candidates():
    entry = _entry(0)
    poses = {entry.geometry_id: _pose(0, 0, .5)}
    cancelled = Event()
    cancelled.set()
    with pytest.raises(nav._WorkerCancelled):
        _select((entry,), poses, poses, ((-.5, -.5, .5, .5),), cancellation=nav._WorkCancellation(cancelled))


@pytest.mark.parametrize("change", ["moves_into_path", "height_enters_envelope"])
def test_actual_new_obstacle_still_rejects_the_path(change):
    robot = _inline_entry("geometry.robot", _ROBOT, InlineSphere(.3), _filter("robot", "world"))
    obstacle = _inline_entry(
        "geometry.obstacle", "objects.obstacle", InlineBox((.1, .1, .002)), _filter("world", "robot")
    )
    old_obstacle = _pose(100, 100, .3) if change == "moves_into_path" else _pose(1, 0, .651)
    planned = _planning(((robot, _pose(0, 0, .3)), (obstacle, old_obstacle)))
    builder = nav.NavigationWorldBuilder()
    world = asyncio.run(builder.build(_Capture(planned), planned, robot_entity_id=_ROBOT,
        base_world=nav.WorldSE2(0, 0, 0), goal_world=nav.WorldSE2(2, 0, 0), context_revision=1))
    fresh_obstacle = _pose(1, 0, .3) if change == "moves_into_path" else old_obstacle
    fresh_robot_z = .3 if change == "moves_into_path" else .304
    fresh = _advance_planning_envelope(_planning(((robot, _pose(0, 0, fresh_robot_z)), (obstacle, fresh_obstacle))))

    outcome = _revalidate(builder, world, planned, fresh,
        base_world=nav.WorldSE2(0, 0, 0), goal_world=nav.WorldSE2(2, 0, 0))

    assert outcome.disposition is nav.NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is nav.NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED
    assert outcome.rebuild_required
