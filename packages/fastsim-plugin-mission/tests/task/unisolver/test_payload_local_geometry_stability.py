"""Rigid world motion must preserve the catalog's exact local collision mesh."""
import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace

from fastsim.api.geometry import GeometryTransform
from fastsim.api.scene import Pose

from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.task.unisolver.backends.curobo import capture as capture_module
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    DirectoryMeshArtifactStore,
    capture_curobo_projection,
)
from fastsim_plugin_mission.task.unisolver.core.models import Transform

from .test_curobo_capture import WORLD, _descriptor, _planning, _Resolver, _source


def test_world_rotation_does_not_reconstruct_or_round_local_geometry(tmp_path):
    planning, ref, payload, schema = _planning()
    owner = "objects.scaled-box"
    q = tuple(value / math.sqrt(.93) for value in (.2, .3, .4, .8))
    pose = Pose(WORLD, (4.123, -3.456, 1.321), q)
    planning.scene_state.entity_states = tuple(
        replace(state, pose=pose) if state.entity_id == owner else state
        for state in planning.scene_state.entity_states
    )
    entry = next(item for item in planning.geometry_catalog.entries if item.entity_id == owner)
    world = capture_module._compose_fastsim(pose, entry.local_pose)
    planning.geometry_transforms.transforms = tuple(
        GeometryTransform(item.geometry_id, world) if item.geometry_id == entry.geometry_id else item
        for item in planning.geometry_transforms.transforms
    )
    planning.frame_transforms = (SimpleNamespace(
        target_frame=WORLD, source_frame=entry.local_pose.frame_id, target_T_source=pose,
    ),)
    resolver = _Resolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload})
    result = asyncio.run(capture_curobo_projection(
        planning, resolver, NavigationEntityScales({}), robot_entity_id="robots.g2",
        alignment_source=_source(), mesh_store=DirectoryMeshArtifactStore(tmp_path),
    ))
    obj = next(item for item in result.collision_world.objects if item.object_id == owner)
    assert obj.links[0].object_from_link == Transform()
    assert obj.links[0].collisions[0].local_pose == Transform((.5, 0., 0.))
