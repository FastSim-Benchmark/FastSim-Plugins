from dataclasses import replace
import pytest
from fastsim_plugin_replay.deformable_topology import restore_deformable_world_spec
from fastsim_plugin_replay.errors import ReplayInputError

def test_restore_replaces_native_nodes_before_world_build(monkeypatch):
    from unirobosim.api import WorldSpec, EntitySpec, EntityPath, EntityKind, DeformableBodySpec, DeformableTopology, ArrayValue
    import fastsim_plugin_replay.deformable_topology as module
    original=DeformableBodySpec(DeformableTopology.SURFACE,
        ArrayValue((3,3),(0.,0.,0.,1.,0.,0.,0.,1.,0.)),ArrayValue((1,3),(0,1,2),dtype='int32'))
    spec=WorldSpec('test',(EntitySpec(EntityPath('/soft'),EntityKind.SURFACE_DEFORMABLE,deformable=original),))
    table={'deformables.soft':dict(entity_id='deformables.soft',topology='surface',
        rest_positions_m=((0.,0.,0.),(1.,0.,0.),(0.,1.,0.),(1.,1.,0.)),
        surface_triangles=((0,1,2),(1,3,2)),tetrahedra=())}
    monkeypatch.setattr(module,'load_deformable_topologies',lambda *a,**k:table)
    restored=restore_deformable_world_spec(spec,'unused',entity_paths={'deformables.soft':'/soft'})
    assert restored.entities[0].deformable.rest_positions_m.shape==(4,3)
    assert spec.entities[0].deformable.rest_positions_m.shape==(3,3)
    with pytest.raises(ReplayInputError):
        restore_deformable_world_spec(spec,'unused',entity_paths={})
