"""Native binding must grade measured state at one coherent physical tick."""
from types import SimpleNamespace as S
import pytest
from unirobosim import EntityPath
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.rpl_native import NativeMissionObservation

class World:
    def __init__(self):
        self.t=0; self._attachments={}; self.position=(1.,0.,0.); self.stale=False
    @property
    def tick(self):return S(step_index=self.t,sim_time_seconds=self.t/60)
    def scene_snapshot(self):
        return S(tick=self.tick,generation=1,entities=[S(path=EntityPath('/objects/item'),joint_names=(),
            pose=S(position=self.position,orientation_xyzw=(0,0,0,1)),linear_velocity_m_s=(0,0,0)),
            S(path=EntityPath('/robots/g2'),joint_names=('gripper',),
            pose=S(position=(0,0,0),orientation_xyzw=(0,0,0,1)),linear_velocity_m_s=(0,0,0))])
    def resolve(self,path):return path
    def read_articulation(self,handle):
        return S(tick=S(step_index=-1,sim_time_seconds=-1) if self.stale else self.tick,
            joint_names=('gripper',),joint_position_units=('m',),joint_positions=S(values=(.02,)))
    def read_selected_kinematics(self,targets):
        return tuple(S(tick=self.tick,pose=S(position=(0,0,0),orientation_xyzw=(0,0,0,1)),
            linear_velocity_m_s=(0,0,0)) for _ in targets)

def spec():
    return compile_spec(dict(evaluation=dict(atomic_tasks=[dict(id='put',kind='place',
        object_entity_id='objects.item',robot_entity_id='robots.g2',gripper_owner_link='tcp',
        goal_xyz_m=[0,0,0],placement_policy='position_only/2')])),sample_id='native-test',duration_s=1)

def test_live_measured_position_drives_score_and_early_completion(tmp_path):
    world=World();observer=NativeMissionObservation(world,spec(),tmp_path/'mission')
    assert not observer.completed
    assert observer.last_report['total_score'] is None
    world.t=1;world.position=(.07,0,0);observer.sample()
    assert observer.completed
    report=observer.finalize('mission.completed')
    assert report['total_score']==80 and report['success'] is True
    assert report['window_complete']
    assert (tmp_path/'mission/scoring-final.json').exists()
    assert len((tmp_path/'mission/state-snapshots.jsonl').read_text().splitlines())==2

def test_mixed_tick_joint_state_is_rejected(tmp_path):
    world=World();observer=NativeMissionObservation(world,spec(),tmp_path/'mission')
    world.t=1;world.stale=True
    with pytest.raises(ValueError,match='physical tick'):observer.sample()
    assert not observer.completed

def test_unobserved_attachment_inventory_is_not_assumed_empty(tmp_path):
    world=World();del world._attachments
    with pytest.raises(ValueError,match='inventory'):NativeMissionObservation(world,spec(),tmp_path/'mission')

def test_ik_failure_settles_unfinished_atom_as_failed(tmp_path):
    world=World();observer=NativeMissionObservation(world,spec(),tmp_path/'mission')
    world.t=1;observer.sample()
    report=observer.finalize('failed',controller_failure=dict(kind='ik_rejection'))
    assert report['total_score']==0 and report['success'] is False
    assert report['controller_failure']

@pytest.mark.parametrize('advance', [False, True])
def test_synchronous_geometry_cut_rejects_physical_tick_changes(monkeypatch, advance):
    from fastsim_plugin_mission.evaluation import rpl_geometry
    from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot
    native = rpl_geometry.NativeGeometryEvidence.__new__(rpl_geometry.NativeGeometryEvidence)
    native.world = S(tick=1)
    native.current = S(scene_catalog=None, scene_state=None, frame_catalog=None, frame_transforms=None)
    native.refresh = lambda: None
    async def snapshot():
        if advance:native.world.tick = 2
        return S()
    native.source = S(snapshot=snapshot)
    native.reader = S(read=lambda *args: ())
    monkeypatch.setattr(rpl_geometry, 'replace', lambda value, **fields: fields)
    if advance:
        with pytest.raises(ValueError, match='advanced during evaluation'):native.snapshot()
    else:
        assert native.snapshot() == {'surface_evidence': ()}


def test_operator_end_rescores_only_measured_prefix_and_keeps_completed_score(tmp_path):
    import json
    from fastsim_plugin_mission.evaluation.native_stop import settle
    root=tmp_path/'batch';case='case';rollout=root/'runs'/case/'cases'/case/'execution-0000/rollout'
    rollout.mkdir(parents=True)
    atoms=[dict(id='done',kind='place',object_entity_id='objects.item',robot_entity_id='robots.g2',
                gripper_owner_link='tcp',goal_xyz_m=[1,0,0],placement_policy='position_only/2'),
           dict(id='unfinished',kind='place',object_entity_id='objects.item',robot_entity_id='robots.g2',
                gripper_owner_link='tcp',goal_xyz_m=[3,0,0],placement_policy='position_only/2')]
    specification=compile_spec(dict(evaluation=dict(atomic_tasks=atoms)),sample_id=case,duration_s=300)
    observer=NativeMissionObservation(World(),specification,rollout/'mission-evaluation')
    assert not observer.completed
    (rollout/'manifest.json').write_text(json.dumps(dict(status='failed',error='KeyboardInterrupt')))
    (root/'state.json').write_text(json.dumps(dict(status='stopped_for_diagnosis',cases=[dict(
        id=case,output=str(root/'runs'/case),status='running',physical_task_score=None)])))
    source=rollout/'mission-evaluation/state-snapshots.jsonl';before=source.read_bytes()
    result=settle(root,case,'operator explicitly ended the unfinished physical task')
    assert result['validity']=='valid' and result['total_score']==50 and result['success'] is False
    assert result['actions']['done']['score']==100 and result['actions']['unfinished']['score']==0
    assert result['operator_confirmed_failure'] is True and source.read_bytes()==before
    assert (rollout/'manifest.before-operator-stop.json').is_file()
    with pytest.raises(ValueError,match='settled'):settle(root,case,'repeat')
