"""Task intent and actual geometry remain separate from native physical attachments."""
from __future__ import annotations

import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.geometry import InlineBox

from fastsim_plugin_mission.navigation_world import (
    NavigationLogicalPayload,
    NavigationWorldBuilder,
    NavigationWorldError,
    NavigationWorldErrorCode,
    NavigationWorldRevalidationCode,
    NavigationWorldRevalidationDisposition,
    WorldSE2,
)
from fastsim_plugin_mission.task.unisolver.navigation.types import NavigationPathValidationResult
from tests.plugin.test_navigation_world import (
    _ROBOT,
    _advance_planning_envelope,
    _Capture,
    _cell,
    _filter,
    _inline_entry,
    _planning,
    _pose,
    _revalidation_path,
)

_OBJECT = "objects.cup"
_ANCHOR = "robots.g2.gripper"


def _capture(*, object_xyz=(1.0, 0.0, 1.5), quaternion=(0.0, 0.0, 0.0, 1.0)):
    robot = _inline_entry("robot", _ROBOT, InlineBox((.4, .4, .5)), _filter("robot", "world", "payload"))
    payload = _inline_entry("cup", _OBJECT, InlineBox((.6, .2, .4)), _filter("payload", "robot", "world"))
    wall = _inline_entry("wall", "objects.wall", InlineBox((.2, .2, .2)), _filter("world", "robot", "payload"))
    planning = _planning(((robot, _pose(0, 0, .25)), (payload, _pose(*object_xyz, quaternion)),
                          (wall, _pose(1.5, 0, 1.5))))
    planning.scene_catalog = SimpleNamespace(
        links=(SimpleNamespace(link_id=_ANCHOR, entity_id=_ROBOT, frame_id="frame.gripper"),),
        entities=(SimpleNamespace(entity_id=_ROBOT, enabled=True, geometry_ids=("robot",)),
                  SimpleNamespace(entity_id=_OBJECT, enabled=True, geometry_ids=("cup",))),
    )
    planning.scene_state.entity_states = (SimpleNamespace(entity_id=_OBJECT, pose=_pose(*object_xyz, quaternion)),)
    planning.scene_state.link_states = (SimpleNamespace(link_id=_ANCHOR, pose=_pose(.6, 0, 1.4)),)
    return planning


def _selector(token=None, *, profile="curobo", anchor=_ANCHOR, robot=_ROBOT):
    return NavigationLogicalPayload(robot, _OBJECT, anchor, profile, object() if token is None else token)


def _build(planning, selectors):
    builder = NavigationWorldBuilder()
    world = asyncio.run(builder.build(_Capture(planning), planning, robot_entity_id=_ROBOT,
        base_world=WorldSE2(0, 0, 0), goal_world=WorldSE2(2, 0, 0), context_revision=1,
        logical_payloads=selectors))
    return builder, world


def _fresh(planning):
    return _advance_planning_envelope(planning)


def _revalidate(builder, world, planned, fresh, selectors):
    async def clear(request):
        return NavigationPathValidationResult(False, False, 0, request.costmap.revision)
    return asyncio.run(builder.revalidate(world, planned, _Capture(fresh),
        base_world=world.provenance.base_world, goal_world=world.provenance.goal_world,
        path=_revalidation_path(world), validate_path=clear, logical_payloads=selectors))


def test_logical_payload_uses_actual_geometry_height_and_excludes_it_once_from_obstacles():
    planning = _capture()
    original_transforms = planning.geometry_transforms.transforms
    original_revision = planning.geometry_transforms.attachment_revision
    _, world = _build(planning, (_selector(),))
    assert max(x for polygon in world.footprint.polygons for x, _ in polygon) > 1.3
    assert world.provenance.moving_max_z_m == pytest.approx(1.7)
    assert _cell(world.costmap, 1.0, 0) == 0
    assert _cell(world.costmap, 1.5, 0) == 254
    assert world.provenance.attached_payload_entity_ids == ()
    assert planning.geometry_transforms.attachments == ()
    assert planning.geometry_transforms.attachment_revision == original_revision
    assert planning.geometry_transforms.transforms is original_transforms
    assert world.logical_witnesses[0].anchor_T_object.xyz_m == pytest.approx((.4, 0, .1))


def test_zero_logical_payload_preserves_original_obstacle_and_footprint_behavior():
    _, world = _build(_capture(object_xyz=(1, 0, .25)), ())
    assert max(x for polygon in world.footprint.polygons for x, _ in polygon) < .3
    assert _cell(world.costmap, 1, 0) == 254
    assert world.logical_payloads == world.logical_witnesses == ()


def test_two_profiles_same_object_and_anchor_keep_both_fences_but_single_geometry():
    single = _selector()
    second = _selector(profile="curobo_place_waist")
    _, one = _build(_capture(), (single,))
    _, two = _build(_capture(), (second, single))
    assert two.footprint.polygons == one.footprint.polygons
    assert two.provenance.geometry_ids == one.provenance.geometry_ids
    assert len(two.logical_payloads) == 2 and len(two.logical_witnesses) == 1


def test_same_physical_and_logical_payload_is_not_projected_twice():
    planning = _capture()
    physical = SimpleNamespace(parent_entity_id=_ROBOT, child_entity_id=_OBJECT, geometry_ids=("cup",))
    planning.geometry_transforms.attachments = (physical,)
    _, one = _build(planning, ())
    _, both = _build(planning, (_selector(),))
    assert both.footprint.polygons == one.footprint.polygons
    assert both.provenance.geometry_ids == one.provenance.geometry_ids
    assert both.provenance.attached_payload_entity_ids == (_OBJECT,)
    assert planning.geometry_transforms.attachments == (physical,)


def test_real_native_attachment_below_logical_payload_closes_its_moving_geometry():
    planning = _capture()
    lid = _inline_entry("lid", "objects.lid", InlineBox((.4, .4, .4)), _filter("payload", "world", "robot"))
    entries = tuple((entry, transform.world_pose) for entry, transform in zip(
        planning.geometry_catalog.entries, planning.geometry_transforms.transforms, strict=True
    ))
    extra = _planning((*entries, (lid, _pose(2, 0, 2))), attachments=(SimpleNamespace(
        parent_entity_id=_OBJECT, child_entity_id="objects.lid", geometry_ids=("lid",)
    ),))
    extra.scene_catalog = planning.scene_catalog
    extra.scene_state.entity_states = planning.scene_state.entity_states
    extra.scene_state.link_states = planning.scene_state.link_states
    _, world = _build(extra, (_selector(),))
    assert max(x for polygon in world.footprint.polygons for x, _ in polygon) > 2.2
    assert world.provenance.moving_max_z_m == pytest.approx(2.2)
    assert world.provenance.attached_payload_entity_ids == ()
    assert "lid" in world.provenance.geometry_ids


def test_same_object_different_anchor_is_rejected():
    with pytest.raises(NavigationWorldError) as caught:
        _build(_capture(), (_selector(), _selector(profile="other", anchor="robots.g2.other")))
    assert caught.value.code is NavigationWorldErrorCode.INVALID_INPUT


@pytest.mark.parametrize("missing", ["entity", "link", "geometry", "wrong_owner", "wrong_robot"])
def test_logical_payload_requires_actual_same_owner_scoped_observations(missing):
    planning = _capture()
    selector = _selector()
    if missing == "entity":
        planning.scene_state.entity_states = ()
    elif missing == "link":
        planning.scene_state.link_states = ()
    elif missing == "geometry":
        planning.scene_catalog.entities[1].geometry_ids = ()
    elif missing == "wrong_owner":
        planning.scene_catalog.links[0].entity_id = "robots.other"
    else:
        selector = _selector(robot="robots.other")
    with pytest.raises(NavigationWorldError):
        _build(planning, (selector,))


@pytest.mark.parametrize("owner,field", [
    ("scene_catalog", "links"), ("scene_catalog", "entities"),
    ("scene_state", "link_states"), ("scene_state", "entity_states"),
])
def test_duplicate_actual_catalog_or_pose_ids_are_rejected_without_last_writer_wins(owner, field):
    planning = _capture()
    container = getattr(planning, owner)
    values = getattr(container, field)
    setattr(container, field, (*values, values[0]))
    with pytest.raises(NavigationWorldError) as caught:
        _build(planning, (_selector(),))
    assert caught.value.code is NavigationWorldErrorCode.CAPTURE_MISMATCH


def test_fresh_unchanged_actual_geometry_and_selection_remains_current():
    planned = _capture()
    token = object()
    builder, world = _build(planned, (_selector(token),))
    outcome = _revalidate(builder, world, planned, _fresh(_capture()), (_selector(token),))
    assert outcome.is_current


@pytest.mark.parametrize("change", ["detach", "reattach", "profile", "anchor"])
def test_task_state_change_and_same_object_ABA_invalidate_frozen_context(change):
    planned = _capture()
    selector = _selector()
    builder, world = _build(planned, (selector,))
    if change == "detach":
        fresh_selectors = ()
    elif change == "reattach":
        fresh_selectors = (_selector(),)
    elif change == "profile":
        fresh_selectors = (_selector(selector.selection_token, profile="other"),)
    else:
        fresh_selectors = (_selector(selector.selection_token, anchor="robots.g2.other"),)
    outcome = _revalidate(builder, world, planned, _fresh(_capture()), fresh_selectors)
    assert outcome.disposition is NavigationWorldRevalidationDisposition.STALE
    assert outcome.code is NavigationWorldRevalidationCode.ATTACHMENT_CHANGED


@pytest.mark.parametrize("change", ["drop", "slide", "rotate", "anchor_move"])
def test_fresh_actual_relative_geometry_drift_cannot_be_admitted_as_physical_holding(change):
    planned = _capture()
    selector = _selector()
    builder, world = _build(planned, (selector,))
    if change == "drop":
        fresh = _capture(object_xyz=(1, 0, 1.0))
    elif change == "slide":
        fresh = _capture(object_xyz=(1.01, 0, 1.5))
    elif change == "rotate":
        fresh = _capture(quaternion=(0, 0, math.sin(.002), math.cos(.002)))
    else:
        fresh = _capture()
        fresh.scene_state.link_states[0].pose = _pose(.61, 0, 1.4)
    outcome = _revalidate(builder, world, planned, _fresh(fresh), (selector,))
    assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED


def test_small_measured_relative_motion_inside_both_envelopes_is_current():
    planned = _capture()
    selector = _selector()
    builder, world = _build(planned, (selector,))
    outcome = _revalidate(builder, world, planned, _fresh(_capture(object_xyz=(1.0005, 0, 1.5))), (selector,))
    assert outcome.is_current


def test_antipodal_quaternion_is_same_actual_orientation():
    planned = _capture()
    selector = _selector()
    builder, world = _build(planned, (selector,))
    outcome = _revalidate(builder, world, planned, _fresh(_capture(quaternion=(0, 0, 0, -1))), (selector,))
    assert outcome.is_current


def test_duplicate_profile_or_untyped_selector_is_rejected():
    with pytest.raises(NavigationWorldError):
        _build(_capture(), (_selector(), _selector()))
    with pytest.raises(NavigationWorldError):
        _build(_capture(), ({"object_entity_id": _OBJECT},))
    with pytest.raises(ValueError):
        _selector("a serialized claim is not a retained Task selection instance")


def test_checkpoint_generation_change_rejects_even_with_same_object_and_token():
    planned = _capture()
    selector = _selector()
    builder, world = _build(planned, (selector,))
    fresh = _fresh(_capture())
    fresh.generation += 1
    fresh.geometry_catalog.generation = fresh.generation
    fresh.geometry_transforms.generation = fresh.generation
    fresh.scene_state.generation = fresh.generation
    outcome = _revalidate(builder, world, planned, fresh, (selector,))
    assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.GENERATION_MISMATCH


def test_regressed_native_observation_rejects_logical_view():
    planned = _capture()
    selector = _selector()
    builder, world = _build(planned, (selector,))
    fresh = _capture()
    fresh.scene_state.sim_tick -= 1
    fresh.geometry_transforms.sim_tick -= 1
    fresh.publication.sim_tick -= 1
    outcome = _revalidate(builder, world, planned, fresh, (selector,))
    assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.SOURCE_MISMATCH


def test_altered_C0_logical_witness_cannot_replace_observed_basis():
    planned = _capture()
    selector = _selector()
    builder, world = _build(planned, (selector,))
    forged = replace(world, logical_witnesses=())
    outcome = _revalidate(builder, forged, planned, _fresh(_capture()), (selector,))
    assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.SOURCE_MISMATCH
