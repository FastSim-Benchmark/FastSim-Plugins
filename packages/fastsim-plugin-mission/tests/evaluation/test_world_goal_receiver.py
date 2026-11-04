"""Receiver inference may bind unique authored geometry, never nearest names."""
from pathlib import Path
from types import SimpleNamespace as S
import numpy as np
import pytest
from fastsim_plugin_mission.evaluation.native_binding import infer_world_goal_receiver

@pytest.fixture
def context(monkeypatch,tmp_path):
    from pxr import Usd
    from fastsim_plugin_mission.evaluation import fruit_geometry
    monkeypatch.setattr(Usd,'Stage',S(Open=lambda _:object()))
    monkeypatch.setattr(fruit_geometry,'_collision_mesh_data',lambda stage,scale:(
        np.array([[0,0,0],[1,1,1]],dtype=float)*scale,np.empty((0,3,3)),[],[]))
    selected=S(manifest=S(variants={'isaaclab':{'resources':{'model':{'uri':'collision.usd','sha256':'a'*64}}}},source=str(tmp_path/'component.yaml')),variant_name='isaaclab',resource_source=str(tmp_path/'component.yaml'))
    return S(registry=S(resolve=lambda *args:selected),resolver=S(resolve=lambda *args,**kwargs:S(local_path=tmp_path/'collision.usd')))

def source(names):
    return {'scenario':{'scene':{'objects':{n:{'use':'object://arbitrary/'+n,'pose':{'xyz_m':[2,3,4],'quat_xyzw':[0,0,0,1]}} for n in names}}}}

def test_unique_passive_receiver_containing_all_goals(context):
    result=infer_world_goal_receiver(source(['payload','receiver']),context,[{'xyz_m':[2.3,3.2,4.1]},{'xyz_m':[2.9,3.5,4.2]}],{'objects.payload'})
    assert result['support_entity_id']=='objects.receiver'
    assert result['threshold_m']==.005
    assert result['provenance']['bounds_used_as_contact_evidence'] is False

def test_ambiguous_receivers_are_not_chosen_by_name_or_order(context):
    assert infer_world_goal_receiver(source(['first','second']),context,[{'xyz_m':[2.5,3.5,4.5]}],set()) is None

def test_every_authored_goal_candidate_must_match(context):
    assert infer_world_goal_receiver(source(['receiver']),context,[{'xyz_m':[2.5,3.5,4.5]},{'xyz_m':[5,5,5]}],set()) is None
