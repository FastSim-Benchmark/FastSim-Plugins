import json
import struct
import zlib
from types import SimpleNamespace
import pytest
from fastsim_recording_format import encode_render_state_payload, decode_render_state_payload, FSRError
from fastsim_recording_format.render_state import _HEADER, _MAGIC, _MAGIC_V2

def test_soft_frame_preserves_exact_f32_bytes():
    positions = struct.pack('<6f', 0.1, -2., 1.e-30, 4., 5., 6.)
    frame = SimpleNamespace(articulations=(), rigids=(), particle_fluids=(), deformables=(
        SimpleNamespace(entity_id='deformables.cloth', node_count=2, positions_f32le=positions),))
    decoded = decode_render_state_payload(encode_render_state_payload(frame))
    assert decoded.deformables[0].positions_f32le == positions
    assert decoded.deformables[0].node_count == 2

def test_legacy_v1_particle_frame_reads_without_deformables():
    metadata = json.dumps(dict(schema='fastsim-render-state-frame/1', articulations=[], rigids=[],
        particle_fluids=[dict(entity_id='fluids.water', particle_count=1)])).encode()
    packed=struct.pack('<3f',1,2,3)
    decoded=decode_render_state_payload(zlib.compress(_HEADER.pack(_MAGIC,len(metadata))+metadata+packed))
    assert decoded.deformables == ()
    assert decoded.particle_fluids[0].positions_f32le == packed

@pytest.mark.parametrize('count,packed',[(2,struct.pack('<3f',1,2,3)),(1,struct.pack('<3f',float('nan'),2,3)),(0,b'')])
def test_invalid_soft_buffer_rejected(count,packed):
    metadata=json.dumps(dict(schema='fastsim-render-state-frame/2',articulations=[],rigids=[],particle_fluids=[],
        deformables=[dict(entity_id='deformables.cloth',node_count=count)])).encode()
    with pytest.raises(FSRError):
        decode_render_state_payload(zlib.compress(_HEADER.pack(_MAGIC_V2,len(metadata))+metadata+packed))

def test_native_topology_roundtrip_and_index_validation():
    topology = dict(entity_id='deformables.cloth', topology='surface',
        rest_positions_m=((0.,0.,0.),(1.,0.,0.),(0.,1.,0.)),surface_triangles=((0,1,2),),tetrahedra=())
    frame=SimpleNamespace(articulations=(),rigids=(),particle_fluids=(),
        deformables=(SimpleNamespace(entity_id='deformables.cloth',node_count=3,positions_f32le=struct.pack('<9f',*range(9))),),
        deformable_topologies=(topology,))
    decoded=decode_render_state_payload(encode_render_state_payload(frame))
    assert decoded.deformable_topologies[0]['surface_triangles'] == ((0,1,2),)
    topology['surface_triangles'] = ((0,1,3),)
    with pytest.raises(FSRError):
        encode_render_state_payload(frame)
