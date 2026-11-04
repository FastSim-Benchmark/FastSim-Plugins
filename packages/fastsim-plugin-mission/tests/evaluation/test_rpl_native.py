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
