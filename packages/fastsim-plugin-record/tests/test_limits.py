"""Bounded regression tests: no runtime installation or GPU invocation."""
import io
import struct

import pytest
from fastsim_recording_format import FSRLimits, FSRReader

from fastsim_plugin_record.config import RecordConfig, RecordConfigurationError
from fastsim_plugin_record.model import LaneName, PublishStatus
from fastsim_plugin_record.worker import RecordWorker
from test_config import defaults
from test_worker import FakeReadbackLease, FakeWriteLease, batching, item, make_lane, spec


def test_limits_default_and_explicit_projection():
    assert RecordConfig.from_mapping(defaults()).limits == FSRLimits()
    value = defaults()
    value['limits'] = {'max_index_bytes': 1 << 30}
    config = RecordConfig.from_mapping(value)
    assert config.limits.max_index_bytes == 1 << 30
    assert config.limits.max_frames == FSRLimits().max_frames
    assert config.integrity == 'structural'
    assert config.streams.observation_mode == 'all_numeric'


@pytest.mark.parametrize('value', [True, 0, -1, 1.5, '1073741824', (1 << 30) + 1])
def test_invalid_or_unbounded_limits_rejected(value):
    config = defaults()
    config['limits'] = {'max_index_bytes': value}
    with pytest.raises(RecordConfigurationError, match='limits.max_index_bytes'):
        RecordConfig.from_mapping(config)


def test_limits_do_not_allow_arbitrary_reader_policy_replacement():
    value = defaults()
    value['limits'] = {'max_frames': 100}
    with pytest.raises(RecordConfigurationError, match='config.limits'):
        RecordConfig.from_mapping(value)


def run_worker(*, limits, integrity='structural', count=9000):
    # 30Hz and exact tick2 increments describe a synthetic 300s timeline.
    # This exercises the real index bound at a scaled size, not a GPU claim.
    lane = make_lane(LaneName.NUMERIC, items=count + 1)
    for i in range(1, count + 1):
        assert lane.try_publish(item('poses', i, i, struct.pack('<d', i / 30),
                                     tick=i * 2, sim_time_s=i / 30)) is PublishStatus.ACCEPTED
    lease = FakeWriteLease()
    worker = RecordWorker(lease=lease, lanes=(lane,),
                          streams=(spec('poses', LaneName.NUMERIC, required=True),),
                          manifest={'run_id': 'synthetic-300s-limit-regression'},
                          batching=batching(), integrity=integrity, limits=limits)
    worker.start()
    assert worker.wait_ready(5)
    worker.request_finalize(last_record_sequence=count, completion={'status': 'complete'})
    assert worker.wait_written(30)
    if worker.failure is None:
        worker.provide_readback(FakeReadbackLease(lease.buffer.getvalue()))
        assert worker.wait_validated(30)
    worker.join(30)
    assert not worker.is_alive
    return worker, lease


def test_real_writer_stops_without_sealing_when_configured_bound_is_exceeded():
    worker, _ = run_worker(limits=FSRLimits(max_index_bytes=32 << 10))
    assert worker.failure is not None
    assert 'index' in worker.failure.message
    assert worker.validation_receipt is None


@pytest.mark.parametrize('integrity', ['structural', 'fast', 'strong'])
def test_writer_and_readback_use_same_explicit_limits_without_losing_payloads(integrity, monkeypatch):
    from fastsim_plugin_record import worker as module
    limits = FSRLimits(max_index_bytes=8 << 20)
    observed = []
    if integrity == 'structural':
        original = module.read_finalization
        def read(port, **kwargs):
            observed.append(kwargs['limits'])
            return original(port, **kwargs)
        monkeypatch.setattr(module, 'read_finalization', read)
    else:
        original = module.FSRReader
        def read(port, **kwargs):
            observed.append(kwargs['limits'])
            return original(port, **kwargs)
        monkeypatch.setattr(module, 'FSRReader', read)
    worker, lease = run_worker(limits=limits, integrity=integrity)
    assert worker.failure is None
    assert observed == [limits]
    reader = FSRReader(io.BytesIO(lease.buffer.getvalue()), limits=limits, validation='full')
    assert reader.footer.primary_integrity == 'complete'
    assert reader.footer.gap_count == 0
    refs = reader.records()
    assert len(refs) == 9000
    assert refs[-1].sim_time_s == 300.0
    assert all(reader.read_payload(ref) == struct.pack('<d', (i + 1) / 30)
               for i, ref in enumerate(refs))


def test_retained_source_merge_preserves_the_explicit_writer_limit(monkeypatch):
    from fastsim_plugin_record import source_merge as module
    from test_source_merge import build_source, build_replay
    source, selected = build_source()
    replay, frames = build_replay(selected)
    limits = FSRLimits(max_index_bytes=1 << 20)
    seen = []
    original = module.FSRWriter
    def writer(port, **kwargs):
        seen.append(kwargs['limits'])
        return original(port, **kwargs)
    monkeypatch.setattr(module, 'FSRWriter', writer)
    out = io.BytesIO()
    result = module.merge_retained_source(source, replay, out, source_sha256='a' * 64,
                                          frames=frames, limits=limits)
    assert seen == [limits]
    reader = FSRReader(out, limits=limits, validation='full')
    assert len(reader.records()) == result['record_count']
    assert reader.footer.primary_integrity == 'complete'
