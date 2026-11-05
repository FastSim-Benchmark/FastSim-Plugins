"""Synchronous native geometry reads mapped by Core, on the physics owner thread.

No worker calls the native world; no source geometry is replaced by bounds.
The normal Core value mapper and Mission surface reader enforce all identities.
"""
from __future__ import annotations
import asyncio
from dataclasses import replace
from types import SimpleNamespace
import time
from fastsim.application._planning_provider import _map_planning_snapshot, _locked_planning_frame_intents, _map_resource_descriptor
from fastsim.integrations.unirobosim._planning_raw import _RawPlanningSnapshot, _RawPlanningResource
from fastsim.api.geometry import GeometryCapabilities,GeometryRepresentation,GeometryStorageKind,GeometryContentProfile
from ..evaluation_scene import SceneQueryEvaluationSource
from .place_surface import PlaceSurfaceReader

class NativeGeometryEvidence:
    def __init__(self,world,plan,run_id,origin_tick,origin_time,atoms):
        self.world,self.plan,self.run_id=world,plan,run_id
        self.origin_tick,self.origin_time=origin_tick,origin_time
        self.intents=_locked_planning_frame_intents(plan);self.current=None
        self.capabilities=GeometryCapabilities(
            representations=tuple(x for x in sorted(GeometryRepresentation,key=str) if x is not GeometryRepresentation.HEIGHTFIELD),
            storage_kinds=(GeometryStorageKind.INLINE,GeometryStorageKind.PROVIDER_STREAM),
            content_profiles=tuple(x for x in sorted(GeometryContentProfile,key=str) if x is not GeometryContentProfile.HEIGHTFIELD_DENSE_RAW_LE_V1),
            max_catalog_entries=100000,max_subscription_capacity=1,max_resource_bytes=64*1024*1024,
            max_decoded_resource_bytes=64*1024*1024,supports_structural_deltas=False,supports_transform_deltas=False)
        self.refresh()
        self.scene=SimpleNamespace(catalog=lambda:self.current.scene_catalog,state=lambda:self.current.scene_state)
        # This is a synchronous owner-thread cut, not an asynchronous cache.
        # Judge freshness at its publication time; fence the native tick below.
        # CPU/GPU scheduling delays must not expire a world that cannot advance.
        self.source=SceneQueryEvaluationSource(self.scene,expected_run_id=run_id,
            clock_ns=lambda: self.current.scene_state.captured_monotonic_ns)
        self.reader=PlaceSurfaceReader(self,atoms,expected_run_id=run_id,expected_plan_digest=plan.digest)
        asyncio.run(self.reader.prepare())
    def refresh(self):
        from unirobosim import Tick
        before=self.world.tick
        catalog=self.world.planning_scene_catalog();state=self.world.planning_scene_state()
        if self.world.tick!=before or state.tick!=before:raise ValueError('Native geometry cut advanced')
        state=replace(state,tick=Tick(before.step_index-self.origin_tick,before.sim_time_seconds-self.origin_time))
        raw=_RawPlanningSnapshot(run_id=self.run_id,plan_digest=self.plan.digest,
            provider_id=state.provider_id,world_id=state.world_id,environment_index=state.environment_index,
            generation=state.generation,sim_tick=state.tick.step_index,sim_time_s=state.tick.sim_time_seconds,
            sequence=state.sequence,catalog_revision=state.catalog_revision,catalog_content_sha256=state.catalog_content_sha256,
            world_revision=state.world_revision,geometry_revision=state.geometry_revision,
            transform_revision=state.transform_revision,attachment_revision=state.attachment_revision,catalog=catalog,state=state)
        self.current=_map_planning_snapshot(raw,self.plan,self.intents,previous=self.current)
        # The mapper timestamps its publication using the local monotonic clock.
    def catalog(self):return self.current.geometry_catalog
    def transforms(self):return self.current.geometry_transforms
    async def resolve(self,geometry_id,representation):
        from unirobosim import PlanningGeometryRepresentation
        lease=self.world.resolve_planning_geometry(geometry_id,PlanningGeometryRepresentation(representation.value))
        d=lease.descriptor;c=self.current.geometry_catalog
        raw=_RawPlanningResource('native-owner-thread',c.generation,c.catalog_revision,c.content_sha256,c.geometry_revision,geometry_id,d.representation,d.sha256,d)
        try:descriptor=_map_resource_descriptor(raw,c)
        except BaseException:lease.close();raise
        return SimpleNamespace(descriptor=descriptor,read=lease.read,close=lease.close)
    def snapshot(self):
        before=self.world.tick
        self.refresh()
        # Geometry and scene values all originate from this same frozen cut.
        snapshot=asyncio.run(self.source.snapshot())
        evidence=self.reader.read(self.current.scene_catalog,self.current.scene_state,
                                 self.current.frame_catalog,self.current.frame_transforms)
        if self.world.tick!=before:
            raise ValueError('Native geometry cut advanced during evaluation')
        return replace(snapshot,surface_evidence=evidence)
