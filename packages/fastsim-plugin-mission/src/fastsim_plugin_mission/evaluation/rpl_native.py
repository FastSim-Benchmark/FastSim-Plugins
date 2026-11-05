"""Read-only Mission scoring of an RPL-owned native world.

RPL owns simulation and policy execution. This adapter uses actual native
root/link poses and scalar joints; it never reconstructs motion from model
predictions, reads replay actions, checks assets, or issues commands. Metric
math and completion policy remain the existing AtomicEvaluator's responsibility.
"""
from __future__ import annotations

import hashlib
import json
import time
import uuid
from pathlib import Path
from types import SimpleNamespace

from .artifacts import write_json
from .atomic import AtomicEvaluator
from .completion_policy import physical_completion
from .models import AttachmentFact, EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact
from .snapshot_log import encode_snapshot, encode_catalog


def _identity(path):
    return path.value.strip('/').replace('/', '.')


def _path(entity):
    from unirobosim import EntityPath
    return EntityPath('/' + entity.replace('.', '/'))


class NativeMissionObservation:
    """One scoring instance per physical reset, called by the world owner thread."""
    def __init__(self, world, specification, output, *, plan=None):
        from unirobosim import KinematicTarget

        self.world, self.spec = world, dict(specification)
        self.output = Path(output)
        self.output.mkdir(parents=True, exist_ok=False)
        self.run_id = 'rpl-mission-' + uuid.uuid4().hex
        self.origin_tick = world.tick.step_index
        self.origin_time = world.tick.sim_time_seconds
        self.previous_native_tick = None
        self.completed = False
        self.finalized = False
        self.last_report = None
        self.geometry = None
        if any(a['kind'] == 'coffee' or (a['kind'] == 'place' and a.get('placement_policy') != 'position_only/2') for a in self.spec['atoms']):
            if plan is None:raise ValueError('Native Mission geometry needs the actual compiled execution plan')
            from .rpl_geometry import NativeGeometryEvidence
            self.geometry = NativeGeometryEvidence(world, plan, self.run_id, self.origin_tick, self.origin_time, self.spec['atoms'])
            self.catalog = self.geometry.current.scene_catalog
            self.engine = AtomicEvaluator(self.spec, self.catalog)
            # Persist the real mapped joint/link catalog for audited prefix settlement.
            write_json(self.output/'scene-catalog.json', json.loads(encode_catalog(self.catalog)))
            write_json(self.output/'scoring-bindings.json', dict(
                authority='native planning.scene@2 + Core mapper',
                links=[dict(entity_id=l.entity_id,link_id=l.link_id,authored_name=l.authored_name)
                       for l in self.catalog.links],
                joints=[dict(entity_id=a.entity_id,joint_id=j.joint_id,authored_name=j.authored_name,
                             position_unit=j.position_unit) for a in self.catalog.articulations for j in a.joints]))
            write_json(self.output/'specification.json', self.spec)
            write_json(self.output/'binding.json',dict(run_id=self.run_id,origin_native_tick=self.origin_tick,
                origin_native_time_s=self.origin_time,plan_digest=plan.digest,authority='native planning.scene@2 + Core mapper + Mission surface reader'))
            self.sample()
            return
        self.link_names = set()
        for atom in self.spec['atoms']:
            if atom.get('gripper_owner_link'):
                self.link_names.add((atom['robot_entity_id'], atom['gripper_owner_link']))
            if atom.get('goal_reference_link'):
                self.link_names.add((atom['goal_reference_entity_id'], atom['goal_reference_link']))
            rule = atom.get('support_surface') or {}
            if rule.get('support_entity_id') and rule.get('support_link_id'):
                self.link_names.add((rule['support_entity_id'], rule['support_link_id']))
        self.targets = tuple(KinematicTarget(entity + '/links/' + link, _path(entity), link)
                             for entity, link in sorted(self.link_names))
        first = world.scene_snapshot()
        self.entities = tuple(sorted(_identity(item.path) for item in first.entities))
        self.articulations = {}
        for item in first.entities:
            if item.joint_names:
                entity = _identity(item.path)
                self.articulations[entity] = world.resolve(item.path)
        arts = []
        self.joint_ids = {}
        for entity, handle in sorted(self.articulations.items()):
            reading = world.read_articulation(handle)
            joints = []
            for name, unit in zip(reading.joint_names, reading.joint_position_units, strict=True):
                identity = entity + '/joints/' + name
                self.joint_ids[entity, name] = identity
                # SI scalar length axes are translational. No unobserved joint
                # hierarchy or limits are invented for the evaluation catalog.
                joints.append(SimpleNamespace(authored_name=name, joint_id=identity,
                              position_unit=unit, joint_type='prismatic' if unit == 'm' else 'angular',
                              child_link_id=None))
            arts.append(SimpleNamespace(entity_id=entity, joints=tuple(joints)))
        links = tuple(SimpleNamespace(entity_id=entity, authored_name=link,
                        link_id=entity + '/links/' + link) for entity, link in sorted(self.link_names))
        self.catalog = SimpleNamespace(links=links, articulations=tuple(arts))
        catalog = dict(schema='mission-native-evaluation-catalog/1', authority='native_public_state',
                       entities=self.entities,
                       links=[vars(value) for value in links],
                       articulations=[dict(entity_id=a.entity_id, joints=[vars(j) for j in a.joints]) for a in arts])
        self.catalog_sha = hashlib.sha256(json.dumps(catalog, sort_keys=True).encode()).hexdigest()
        write_json(self.output / 'scene-catalog.json', catalog)
        write_json(self.output / 'specification.json', self.spec)
        write_json(self.output / 'binding.json', dict(schema='mission-rpl-native-binding/1',
                   run_id=self.run_id, origin_native_tick=self.origin_tick,
                   origin_native_time_s=self.origin_time, catalog_sha256=self.catalog_sha,
                   pose_source='world.scene_snapshot + world.read_selected_kinematics',
                   joint_source='world.read_articulation', scoring_owner='Mission.AtomicEvaluator',
                   model_predictions_used_as_evidence=False, recorded_actions_applied=False))
        self.engine = AtomicEvaluator(self.spec, self.catalog)
        self.sample()

    def sample(self):
        if self.finalized:
            return self.last_report
        before = self.world.tick
        if self.previous_native_tick == before.step_index:
            return self.last_report
        if self.geometry is not None:
            if self.previous_native_tick is not None and before.step_index-self.previous_native_tick < 6:
                return self.last_report
            snapshot = self.geometry.snapshot()
            return self._score(snapshot, before)
        roots = self.world.scene_snapshot()
        current_entities = tuple(sorted(_identity(item.path) for item in roots.entities))
        if current_entities != self.entities:
            raise ValueError('Native evaluation topology changed without a new scoring instance')
        poses = [PoseFact(_identity(item.path), None, 'frame.world', tuple(item.pose.position),
                         tuple(item.pose.orientation_xyzw), tuple(item.linear_velocity_m_s)) for item in roots.entities]
        links = self.world.read_selected_kinematics(self.targets)
        for (entity, name), reading in zip(sorted(self.link_names), links, strict=True):
            if reading.tick != before:
                raise ValueError('Native link evidence does not share the physical tick')
            poses.append(PoseFact(entity, entity + '/links/' + name, 'frame.world',
                         tuple(reading.pose.position), tuple(reading.pose.orientation_xyzw),
                         tuple(reading.linear_velocity_m_s)))
        joints = []
        for entity, handle in sorted(self.articulations.items()):
            reading = self.world.read_articulation(handle)
            if reading.tick != before:
                raise ValueError('Native joint evidence does not share the physical tick')
            for name, value, unit in zip(reading.joint_names, reading.joint_positions.values,
                                         reading.joint_position_units, strict=True):
                joints.append(JointFact(entity, self.joint_ids[entity, name], float(value), unit))
        # The pinned native adapter's attachment table is read on its owning
        # thread at this same tick. Absence is never inferred from hand motion.
        attachments = getattr(self.world, '_attachments', None)
        if attachments is None:
            raise ValueError('Native attachment inventory is unavailable')
        if attachments:
            raise ValueError('Native attachments require explicit parent-frame binding')
        if self.world.tick != before or roots.tick != before:
            raise ValueError('Physics advanced during the evaluation evidence read')
        stamp = EvidenceStamp(self.run_id, roots.generation, before.step_index-self.origin_tick,
                              float(before.sim_time_seconds-self.origin_time), before.step_index+1,
                              before.step_index+1, 1, self.catalog_sha, 1, time.monotonic_ns())
        snapshot = EvaluationSnapshot(stamp, self.entities,
                   tuple((link.link_id, link.entity_id) for link in self.catalog.links),
                   tuple(poses), tuple(joints), ())
        return self._score(snapshot, before)

    def _score(self, snapshot, before):
        report = self.engine.update(snapshot)
        self.previous_native_tick = before.step_index
        self.last_report = report
        self.completed = report.get('validity') == 'valid' and physical_completion(
            self.spec, report['actions'], require_lifecycle_ready=True)
        with (self.output / 'state-snapshots.jsonl').open('a') as stream:
            stream.write(encode_snapshot(snapshot) + '\n')
        with (self.output / 'scoring-timeline.jsonl').open('a') as stream:
            stream.write(json.dumps(report, ensure_ascii=False, allow_nan=False) + '\n')
        write_json(self.output / 'scoring-live.json', report)
        write_json(self.output / 'stage-events.json', self.engine.events)
        return report

    def finalize(self, status, *, controller_failure=None, error=None):
        if self.finalized:
            return self.last_report
        if self.previous_native_tick != self.world.tick.step_index:
            self.previous_native_tick = None
        self.sample()
        end = dict(status=status, sim_duration_s=self.world.tick.sim_time_seconds-self.origin_time)
        if controller_failure is not None:
            end['controller_failure'] = controller_failure
        if error is not None:
            end['error'] = error
        self.last_report = self.engine.report(end)
        self.finalized = True
        write_json(self.output / 'scoring-final.json', self.last_report)
        return self.last_report
