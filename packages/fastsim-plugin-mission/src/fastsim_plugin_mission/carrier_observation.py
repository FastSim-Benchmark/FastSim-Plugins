"""Invocation-scoped carrier position history from the public scene service."""

from __future__ import annotations

import asyncio
from collections import OrderedDict, deque
from contextlib import suppress

from fastsim.api.scene import SceneCatalogSnapshot, SceneQueryService, SceneStateSnapshot
from fastsim.api.services import ScopedObservationService, ScopedObservationSubscription
from fastsim.runtime.observations import ObservationGenerationBarrier

from .carrier_stationarity import CarrierRestEvidence, CarrierSample, measured_rest


class CarrierSceneHistory:
    """Keep a bounded history; admit only windows ending at an exact capture."""

    def __init__(self, service: SceneQueryService, entity_id: str,
                 names: tuple[str, str, str], timeout_s: float,
                 *, observations: ScopedObservationService) -> None:
        self.service = service
        self.entity_id = entity_id
        self.names = names
        self.timeout_s = timeout_s
        self.observations = observations
        self.samples: deque[CarrierSample] = deque(maxlen=256)
        self.task: asyncio.Task[None] | None = None
        self.subscription: ScopedObservationSubscription | None = None
        self.captured_evidence: OrderedDict[CarrierSample, CarrierRestEvidence] = OrderedDict()

    def _close_subscription(self) -> None:
        if self.subscription is not None:
            subscription, self.subscription = self.subscription, None
            subscription.close()

    def sample(self, catalog: SceneCatalogSnapshot, scene: SceneStateSnapshot) -> CarrierSample:
        if (catalog.run_id, catalog.generation) != (scene.run_id, scene.generation):
            raise ValueError("Carrier catalog and observation identities differ")
        articulations = [a for a in catalog.articulations if a.entity_id == self.entity_id]
        states = [a for a in scene.articulation_states if a.entity_id == self.entity_id]
        if len(articulations) != 1 or len(states) != 1:
            raise ValueError("Carrier articulation observation is missing or ambiguous")
        joints = {j.authored_name: j for j in articulations[0].joints}
        if len(joints) != len(articulations[0].joints) or not set(self.names) <= joints.keys():
            raise ValueError("Carrier authored joint layout is missing or ambiguous")
        ids = tuple(joints[name].joint_id for name in self.names)
        if tuple(joints[name].position_unit for name in self.names) != ("m", "m", "rad"):
            raise ValueError("Carrier observation requires an ordered SI planar layout")
        state = states[0]
        positions = dict(zip(state.joint_ids, state.positions, strict=True))
        units = dict(zip(state.joint_ids, state.position_units, strict=True))
        if len(positions) != len(state.joint_ids) or not set(ids) <= positions.keys():
            raise ValueError("Carrier observed joint layout is missing or ambiguous")
        if tuple(units[j] for j in ids) != ("m", "m", "rad"):
            raise ValueError("Carrier observed position units differ from the catalog")
        return CarrierSample(scene.run_id, scene.generation, self.entity_id,
                             (ids[0], ids[1], ids[2]), scene.sim_tick, scene.sim_time_s,
                             (positions[ids[0]], positions[ids[1]], positions[ids[2]]))

    def append(self, sample: CarrierSample) -> None:
        if self.samples:
            previous = self.samples[-1]
            if (sample.run_id, sample.generation, sample.entity_id, sample.joint_ids) != (
                previous.run_id, previous.generation, previous.entity_id, previous.joint_ids
            ):
                raise ValueError("Carrier history crossed an observation identity boundary")
            if sample.tick < previous.tick or sample.time_s < previous.time_s:
                raise ValueError("Carrier history clock moved backwards")
            if sample.tick == previous.tick:
                if sample != previous:
                    raise ValueError("Carrier state changed at the same committed tick")
                return
            if sample.time_s <= previous.time_s:
                raise ValueError("Carrier history time failed to advance")
        self.samples.append(sample)

    async def start(self) -> None:
        if self.task is not None:
            raise ValueError("Carrier history already started")
        subscription = self.observations.subscribe(capacity=16)
        self.subscription = subscription
        try:
            catalog = self.service.catalog()
            self.append(self.sample(catalog, self.service.state()))
        except BaseException:
            self._close_subscription()
            raise

        async def observe() -> None:
            try:
                while True:
                    delta = await subscription.get_async(timeout=self.timeout_s)
                    previous = self.samples[-1]
                    if isinstance(delta, ObservationGenerationBarrier):
                        raise ValueError("Carrier notification generation changed")
                    if (delta.run_id, delta.generation) != (previous.run_id, previous.generation):
                        raise ValueError("Carrier notification identity changed")
                    if delta.sim_time_s - previous.time_s >= 0.01 - 1e-12:
                        self.append(self.sample(catalog, self.service.state()))
            finally:
                self._close_subscription()

        self.task = asyncio.create_task(observe(), name="mission-carrier-position-history")

    def check(self) -> None:
        if self.task is not None and self.task.done():
            self.task.result()
            raise ValueError("Carrier observation task ended unexpectedly")

    def evidence(self, catalog: SceneCatalogSnapshot, scene: SceneStateSnapshot) -> CarrierRestEvidence:
        self.check()
        capture = self.sample(catalog, scene)
        if not self.samples:
            raise ValueError("Carrier observation history is empty")
        first = self.samples[0]
        if (capture.run_id, capture.generation, capture.joint_ids) != (
            first.run_id, first.generation, first.joint_ids
        ):
            raise ValueError("Carrier capture and history identities differ")
        if any(sample.tick == capture.tick and sample != capture for sample in self.samples):
            raise ValueError("Carrier capture conflicts with the same committed tick")
        if capture in self.captured_evidence:
            return self.captured_evidence[capture]
        # Never substitute a newer observation for the captured robot state.
        earlier = [s for s in self.samples if s.tick < capture.tick and s.time_s < capture.time_s]
        if earlier and capture.time_s - earlier[-1].time_s > 1 / 30 + 1e-12:
            raise ValueError("Carrier observation window has a coverage gap")
        anchors = [i for i, s in enumerate(earlier) if s.time_s <= capture.time_s - 0.2 + 1e-12]
        if not anchors:
            raise ValueError("Carrier capture lacks a complete preceding observation window")
        evidence = measured_rest((*earlier[anchors[-1]:], capture))
        if evidence.stationary:
            self.captured_evidence[capture] = evidence
            if len(self.captured_evidence) > 64:
                self.captured_evidence.popitem(last=False)
        return evidence

    async def close(self) -> None:
        try:
            if self.task is not None:
                self.task.cancel()
                with suppress(asyncio.CancelledError):
                    await self.task
        finally:
            self._close_subscription()
