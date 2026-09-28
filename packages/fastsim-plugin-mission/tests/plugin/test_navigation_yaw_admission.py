"""Measured yaw admission agrees with the existing physical path precision rule."""
import math
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.task.unisolver import FrameId
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationPlanRequest,
    NavigationPose2D,
)
from tests.plugin import test_navigation_runtime as runtime


def fixture(raw, lower=-6.2831854820251465, upper=6.2831854820251465):
    view = runtime._planning('yaw-admission', (0., 0., raw), collision_aware=True, sim_tick=1)
    joint = view.scene_catalog.articulations[0].joints[2]
    joint.lower, joint.upper = lower, upper
    target = SimpleNamespace(entity_id=runtime._ROBOT_ENTITY_ID,
                             joint_ids=('base_x', 'base_y', 'base_yaw'), position_units=('m', 'm', 'rad'))
    return view, target, joint


@pytest.mark.parametrize('direction', [-1., 1.])
def test_native_float32_boundary_observation_remains_exact_and_admitted(direction):
    raw = direction * 6.283185958862305
    view, target, joint = fixture(raw)
    world = math.atan2(math.sin(raw + .307390847674443), math.cos(raw + .307390847674443))
    bounds = runtime.mission_module.MissionPlugin._navigation_yaw_bounds(view, target, (0., 0., raw), world)
    request = NavigationPlanRequest(
        start=NavigationPose2D(FrameId.world(), 0., 0., world),
        goal=NavigationPose2D(FrameId.world(), .1, 0., world),
        footprint=CircleFootprint(.1), yaw_bounds=bounds,
    )
    assert request.start.yaw == world
    assert bounds[0 if direction < 0 else 1] == world
    assert (joint.lower, joint.upper) == (-6.2831854820251465, 6.2831854820251465)
    runtime.mission_module.MissionPlugin._validate_navigation_physical_bounds(
        view, target, ((0., 0., raw), (0., 0., 0.)))
    # The opposite endpoint is not expanded to buy a larger search interval.
    endpoint = joint.upper if direction < 0 else joint.lower
    assert bounds[1 if direction < 0 else 0] == world + (endpoint - raw)


@pytest.mark.parametrize('direction', [-1., 1.])
def test_start_outside_existing_physical_precision_rule_is_rejected(direction):
    raw = direction * (6.2831854820251465 + 2e-6)
    view, target, _ = fixture(raw)
    with pytest.raises(PluginContractError, match='captured physical'):
        runtime.mission_module.MissionPlugin._navigation_yaw_bounds(view, target, (0., 0., raw), .3)
    with pytest.raises(PluginContractError, match='captured physical'):
        runtime.mission_module.MissionPlugin._validate_navigation_physical_bounds(view, target, ((0., 0., raw),))


@pytest.mark.parametrize('raw,world', [(-6.2831854820251465, .3), (6.2831854820251465, -.3)])
def test_exact_boundary_mapping_does_not_lose_start_through_offset_cancellation(raw, world):
    view, target, _ = fixture(raw)
    lower, upper = runtime.mission_module.MissionPlugin._navigation_yaw_bounds(view, target, (0., 0., raw), world)
    assert lower <= world <= upper
    assert (lower if raw < 0 else upper) == world
