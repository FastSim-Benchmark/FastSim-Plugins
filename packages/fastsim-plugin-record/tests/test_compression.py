from dataclasses import replace
from io import BytesIO

import pytest
from fastsim_recording_format import FSRReader, FSRWriter
from fastsim_recording_format._binary import FRAME_STRUCT, decode_frame_prefix

from fastsim_plugin_record.config import RecordConfig, RecordConfigurationError
from fastsim_plugin_record.compression import resolve_compression
from fastsim_plugin_record.merge_index import MergeIndexReader
from fastsim_plugin_record.model import LaneName
from fastsim_plugin_record.worker import RecordWorker
from test_config import defaults
from test_worker import FakeWriteLease, batching, finish, item, make_lane, spec


@pytest.mark.parametrize('integrity,policy,codec', [('structural','auto','zlib'),('fast','auto',None),('strong','auto',None),('structural','none',None),('structural','zlib','zlib')])
def test_policy_never_downgrades_integrity(integrity,policy,codec):
    assert resolve_compression(policy,integrity)==codec
    config=defaults();config.update(integrity=integrity,compression=policy)
    assert RecordConfig.from_mapping(config).compression==policy


@pytest.mark.parametrize('integrity',['fast','strong'])
def test_explicit_compression_conflicts_rejected(integrity):
    config=defaults();config.update(integrity=integrity,compression='zlib')
    with pytest.raises(RecordConfigurationError,match='requires structural'):
        RecordConfig.from_mapping(config)


@pytest.mark.parametrize('policy,version',[('auto',(1,3)),('none',(1,2))])
def test_worker_real_write_readback_default_and_compatibility(policy,version):
    lane=make_lane(LaneName.NUMERIC)
    payload=b'{"number":0.12345678901234567,"description":"duplicate metadata"}'*1000
    lane.try_publish(item('numeric',1,1,payload))
    lease=FakeWriteLease()
    worker=RecordWorker(lease=lease,lanes=(lane,),streams=(spec('numeric',LaneName.NUMERIC,required=True),),manifest={'run_id':'compression-test'},batching=batching(),compression=policy)
    worker.start();assert worker.wait_ready(2)
    reader=finish(worker,lease,cut=1)
    assert reader.footer.binary_version==version
    assert reader.read_payload(reader.records()[0])==payload
    assert reader.records()[0].payload_length < len(payload) if policy=='auto' else reader.records()[0].payload_length==len(payload)
    merged_reader=MergeIndexReader(BytesIO(lease.buffer.getvalue()))
    assert merged_reader.read_record(merged_reader.records()[0])==reader.read_record(reader.records()[0])


def test_merge_index_mixed_raw_compressed_and_asset():
    raw=b'repeated'*1000
    port=BytesIO();writer=FSRWriter(port,compression='zlib')
    writer.write_manifest({'run_id':'merge'});writer.define_schema('data',{})
    writer.define_stream('numeric','data',required=True)
    writer.define_stream('jpeg','data',required=False,media_type='image/jpeg')
    writer.write_asset('mesh',payload=raw)
    for seq,sid in enumerate(('numeric','jpeg'),1):
        writer.write_record(sid,record_sequence=seq,source_sequence=1,generation=0,tick=seq,sim_time_s=float(seq),payload=raw)
    writer.finalize(completion={'status':'complete'},last_record_sequence=2)
    reader=MergeIndexReader(BytesIO(port.getvalue()))
    assert all(reader.read_payload(ref)==raw for ref in reader.records())
    assert reader.read_asset('mesh')[1]==raw


def test_current_catalog_compile_selects_actual_release_and_compression(tmp_path):
    from fastsim.assets import ResourceResolver
    from fastsim.config import ComponentRegistry, ConfigCompiler
    from fastsim.plan import thaw
    from fastsim_plugin_record.catalog import component_index
    index=component_index().resolve()
    resolver=ResourceResolver(trusted_roots=(index.parent,tmp_path),cache_dir=tmp_path/'cache',offline=True)
    registry=ComponentRegistry();registry.load_index(index,resolver=resolver,provider='fastsim-plugin-record')
    compiled=ConfigCompiler(registry,resolver).compile_mapping({'schema':'fastsim/2','name':'compression-release','backend':'mujoco','scenario':{'scene':{}},'plugins':{'record':{'use':'plugin://fastsim/record','config':{'streams':{'observations':{'mode':'none'}}}}}})
    data=thaw(compiled.execution_plan.plugins)['record']
    assert data['component']['version']=='0.3.26'
    assert data['config']['compression']=='auto'
    assert RecordConfig.from_mapping(data['config']).compression=='auto'
