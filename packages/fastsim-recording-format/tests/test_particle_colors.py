import json,struct,zlib
from types import SimpleNamespace
import pytest
from fastsim_recording_format import encode_render_state_payload,decode_render_state_payload,FSRError
from fastsim_recording_format.render_state import _HEADER,_MAGIC_V2

def frame(colors):
    return SimpleNamespace(articulations=(),rigids=(),particle_fluids=(SimpleNamespace(
        entity_id='fluids.water',particle_count=2,positions_f32le=struct.pack('<6f',*range(6)),colors_rgba_f32le=colors),))

def test_each_frame_retains_each_particle_and_alpha_exactly():
    for channels in [(1.,0.,0.,.25,0.,1.,0.,.75),(.1,.2,.3,.4,.9,.8,.7,.6)]:
        packed=struct.pack('<8f',*channels)
        actual=decode_render_state_payload(encode_render_state_payload(frame(packed)))
        assert actual.particle_fluids[0].colors_rgba_f32le==packed

def test_legacy_v2_remains_colorless():
    meta=json.dumps(dict(schema='fastsim-render-state-frame/2',articulations=[],rigids=[],deformables=[],
        particle_fluids=[dict(entity_id='fluids.water',particle_count=2)])).encode()
    data=zlib.compress(_HEADER.pack(_MAGIC_V2,len(meta))+meta+struct.pack('<6f',*range(6)))
    assert decode_render_state_payload(data).particle_fluids[0].colors_rgba_f32le is None

@pytest.mark.parametrize('colors',[b'',struct.pack('<4f',1,0,0,1),struct.pack('<8f',1,0,0,1,1,0,0,float('nan')),struct.pack('<8f',1,0,0,1,1,0,0,1.1)])
def test_invalid_color_shape_or_range_rejected(colors):
    with pytest.raises(FSRError):encode_render_state_payload(frame(colors))

def test_multiple_fluids_keep_position_color_buffer_order():
    first=frame(struct.pack('<8f',1,0,0,.25,0,1,0,.75)).particle_fluids[0]
    second=SimpleNamespace(entity_id='fluids.other',particle_count=1,
        positions_f32le=struct.pack('<3f',7,8,9),colors_rgba_f32le=struct.pack('<4f',.1,.2,.3,.4))
    value=SimpleNamespace(articulations=(),rigids=(),particle_fluids=(first,second))
    decoded=decode_render_state_payload(encode_render_state_payload(value))
    for expected,actual in zip(value.particle_fluids,decoded.particle_fluids,strict=True):
        assert actual.entity_id==expected.entity_id
        assert actual.positions_f32le==expected.positions_f32le
        assert actual.colors_rgba_f32le==expected.colors_rgba_f32le
