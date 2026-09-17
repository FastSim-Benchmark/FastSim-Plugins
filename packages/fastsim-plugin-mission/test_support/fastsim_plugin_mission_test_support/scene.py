"""Committed scene snapshots for Mission plugin contract fixtures."""

import time
from dataclasses import replace

from fastsim.api.scene import (
    SCENE_QUERY_SERVICE_ID,
    ArticulationDescriptor,
    ArticulationState,
    EntityDescriptor,
    EntityState,
    JointDescriptor,
    LinkDescriptor,
    LinkState,
    Pose,
    SceneCatalogSnapshot,
    ScenePoseSnapshot,
    SceneStateSnapshot,
    Twist,
)


class JointScene:
    service_id = SCENE_QUERY_SERVICE_ID

    def __init__(self, descriptors):
        layouts = {}
        for target in descriptors:
            axes = layouts.setdefault(target.entity_id, {})
            axes.update(dict.fromkeys((axis.name for axis in target.command_spaces[0].axes), 0.4))
        units = {}
        for target in descriptors:
            units.setdefault(target.entity_id, {}).update(
                {axis.name: axis.units[0] for axis in target.command_spaces[0].axes}
            )
        entities, links, articulations, states = [], [], [], []
        pose, twist = Pose("world", (0, 0, 0), (0, 0, 0, 1)), Twist("world", (0, 0, 0), (0, 0, 0))
        for entity_id, joints in layouts.items():
            root_id, root_frame = f"{entity_id}.root", f"{entity_id}.root_frame"
            entity_links = [LinkDescriptor(root_id, entity_id, "root", root_frame)]
            joint_descriptors = []
            for axis in joints:
                child_id, child_frame = f"{entity_id}.{axis}.child", f"{entity_id}.{axis}.frame"
                entity_links.append(LinkDescriptor(child_id, entity_id, axis, child_frame, root_id))
                joint_descriptors.append(
                    JointDescriptor(
                        axis,
                        axis,
                        root_id,
                        child_id,
                        "prismatic" if units[entity_id][axis] == "m" else "revolute",
                        root_frame,
                        (0, 0, 1),
                        units[entity_id][axis],
                        -30,
                        30,
                    )
                )
            entities.append(
                EntityDescriptor(
                    entity_id,
                    entity_id,
                    "robot",
                    True,
                    "robot://test/arm",
                    "1.0.0",
                    link_ids=tuple(sorted(item.link_id for item in entity_links)),
                    frame_ids=tuple(sorted(item.frame_id for item in entity_links)),
                )
            )
            links.extend(entity_links)
            articulations.append(ArticulationDescriptor(entity_id, tuple(joint_descriptors)))
            states.append(
                ArticulationState(
                    entity_id,
                    tuple(joints),
                    tuple(joints.values()),
                    (0.0,) * len(joints),
                    tuple(units[entity_id][axis] for axis in joints),
                    tuple(units[entity_id][axis] + "/s" for axis in joints),
                )
            )
        links.sort(key=lambda item: item.link_id)
        self.static = SceneCatalogSnapshot(
            "run-mission",
            "a" * 64,
            1,
            1,
            "b" * 64,
            tuple(entities),
            tuple(links),
            tuple(articulations),
        )
        self.dynamic = SceneStateSnapshot(
            "run-mission",
            1,
            1,
            0.01,
            1,
            time.monotonic_ns(),
            1,
            1,
            "b" * 64,
            1,
            tuple(EntityState(entity.entity_id, pose, twist) for entity in entities),
            tuple(LinkState(link.link_id, pose, twist) for link in links),
            tuple(states),
            (),
        )
        self.reads = 0
        self.operations = []

    def catalog(self, query=None):
        assert query is None
        return self.static

    def state(self, query=None):
        assert query is None
        self.operations.append("scene.state")
        self.reads += 1
        return self.dynamic

    def pose_state(self, query=None):
        assert query is None
        self.operations.append("scene.pose_state")
        value = self.dynamic
        return ScenePoseSnapshot(
            run_id=value.run_id, generation=value.generation, sim_tick=value.sim_tick,
            sim_time_s=value.sim_time_s, captured_monotonic_ns=value.captured_monotonic_ns,
            catalog_revision=value.catalog_revision, catalog_content_sha256=value.catalog_content_sha256,
            entity_states=value.entity_states, link_states=value.link_states,
        )

    def set_positions(self, entity_id, positions):
        states = tuple(
            replace(
                state,
                positions=tuple(
                    positions.get(axis, old) for axis, old in zip(state.joint_ids, state.positions, strict=True)
                ),
            )
            if state.entity_id == entity_id
            else state
            for state in self.dynamic.articulation_states
        )
        self.dynamic = replace(
            self.dynamic,
            articulation_states=states,
            sim_tick=self.dynamic.sim_tick + 1,
            sequence=self.dynamic.sequence + 1,
            sim_time_s=self.dynamic.sim_time_s + 0.01,
            captured_monotonic_ns=time.monotonic_ns(),
        )

    def subscribe(self, query=None, capacity=16):
        raise AssertionError("direct control only reads committed full snapshots")
