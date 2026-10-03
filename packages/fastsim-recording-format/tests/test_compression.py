from io import BytesIO
import importlib.util
import json
import struct
import subprocess
import sys
from pathlib import Path
import zlib

import pytest
from fastsim_recording_format import FSRWriter, FSRReader, FSRTypedReader, FSRLimits, FSRFormatError, FSRIntegrityError, FSRLimitError
from fastsim_recording_format.finalization import read_finalization
from fastsim_recording_format._binary import decode_record_payload, decode_frame_prefix, FRAME_STRUCT
from _fixtures import build_sample

RAW = json.dumps({'robot': {'joints': [0.123456789012345]*1000}}).encode()

def build(compression='zlib', level=6, streams=None):
    p=BytesIO()
    w=FSRWriter(p, compression=compression, compression_level=level, compress_streams=streams)
    w.write_manifest({'original':True})
    w.define_schema('fastsim-observation/1', {'schema':'fastsim-observation/1'})
    w.define_stream('numeric', 'fastsim-observation/1', required=True, media_type='application/json', payload_codec='fastsim-observation-json-v1')
    w.define_stream('jpeg', 'fastsim-observation/1', required=False, media_type='image/jpeg')
    w.write_asset('asset', payload=b'original asset')
    for i in range(1,7):
        sid='numeric' if i%2 else 'jpeg'
        w.write_record(sid,record_sequence=i,source_sequence=(i+1)//2,generation=0,tick=i,sim_time_s=i/60,payload=RAW)
    w.finalize(completion={'status':'completed','custom_nested':{'source_footer':{'more':[1,2]}}},last_record_sequence=6)
    return p.getvalue()

@pytest.mark.parametrize('level',[0,1,3,6,9])
@pytest.mark.parametrize('validation',['full','finalized'])
def test_transparent_payload_random_access_jpeg_and_footer(level,validation):
    raw=build(level=level)
    r=FSRReader(BytesIO(raw),validation=validation)
    assert r.footer.binary_version==(1,3)
    assert read_finalization(BytesIO(raw))['footer']['completion']==r.footer.completion
    for ref in reversed(r.records()):
        assert r.read_payload(ref)==RAW
        assert r.seek(ref.stream_id,generation=0,tick=ref.tick,mode='exact')==ref
        header=decode_frame_prefix(raw[ref.offset:ref.offset+FRAME_STRUCT.size],allow_compression=True)
        if ref.stream_id=='jpeg':
            assert header.flags==0
            assert ref.payload_length==len(RAW)
        elif level:
            assert header.flags==1
            assert ref.payload_length<len(RAW)//5
    assert r.read_asset('asset')[1]==b'original asset'
    assert list(FSRTypedReader(r).iter_records('numeric'))


def test_default_is_original_binary():
    assert FSRReader(BytesIO(build(compression=None))).footer.binary_version==(1,2)
    assert all(decode_frame_prefix(build(streams=set())[r.offset:r.offset+FRAME_STRUCT.size],allow_compression=True).flags==0 for r in FSRReader(BytesIO(build(streams=set()))).records())

@pytest.mark.parametrize('bad',[b'',struct.pack('<Q',9)+zlib.compress(b'123'),struct.pack('<Q',3)+zlib.compress(b'123')+b'x',struct.pack('<Q',3)+zlib.compress(b'123')[:-1],struct.pack('<Q',2)+zlib.compress(b'123'),struct.pack('<Q',3)+b'garbage'])
def test_corrupt_payload_rejected(bad):
    with pytest.raises((FSRFormatError,FSRIntegrityError)):
        decode_record_payload(bad,flags=1,limits=FSRLimits())


def test_bomb_limit_checked_before_allocation():
    with pytest.raises(FSRLimitError):
        decode_record_payload(struct.pack('<Q',1000)+zlib.compress(b'a'*1000),flags=1,limits=FSRLimits(max_payload_bytes=100))







def test_frame_flags_and_legacy_compression_rejected():
    from fastsim_recording_format._binary import FrameKind,encode_frame_prefix
    with pytest.raises(FSRFormatError):
        decode_frame_prefix(encode_frame_prefix(FrameKind.RECORD,0,1,flags=1))
    with pytest.raises(FSRFormatError):
        decode_frame_prefix(encode_frame_prefix(FrameKind.RECORD,0,1,flags=2),allow_compression=True)
    with pytest.raises(FSRFormatError):
        decode_frame_prefix(encode_frame_prefix(FrameKind.ASSET,0,1,flags=1),allow_compression=True)
