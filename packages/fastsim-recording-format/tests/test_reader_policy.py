"""Reader allocation defaults are independent; explicit policy is never widened."""
from dataclasses import asdict
import io
import pytest
from fastsim_recording_format import FSRLimits,FSRReader,FSRWriter,FSRLimitError
from fastsim_recording_format.finalization import read_finalization


def recording():
    p=io.BytesIO();w=FSRWriter(p,integrity='structural');w.write_manifest({'run_id':'policy'});w.define_schema('raw',{});w.define_stream('raw','raw',required=True)
    for n in range(1,21):w.write_record('raw',record_sequence=n,source_sequence=n,generation=1,tick=n,sim_time_s=n/60,payload=b'payload')
    w.finalize(completion={'status':'complete'},last_record_sequence=20)
    return p.getvalue()


def test_reading_policy_changes_only_bounded_index_allocation():
    writer=asdict(FSRLimits());reader=asdict(FSRLimits.for_reading())
    assert writer.pop('max_index_bytes')==256<<20
    assert reader.pop('max_index_bytes')==1<<30
    assert reader==writer


@pytest.mark.parametrize('mode',['full','finalized'])
def test_reader_explicit_small_index_cap_is_not_widened(mode):
    data=recording()
    with pytest.raises(FSRLimitError):FSRReader(io.BytesIO(data),validation=mode,limits=FSRLimits(max_index_bytes=1024))
    assert len(FSRReader(io.BytesIO(data),validation=mode).records())==20


def test_finalization_explicit_small_index_cap_is_not_widened():
    data=recording()
    with pytest.raises(FSRLimitError):read_finalization(io.BytesIO(data),limits=FSRLimits(max_index_bytes=1024))
    assert read_finalization(io.BytesIO(data))['footer']['data_record_count']==20


@pytest.mark.parametrize('consumer',['full','finalized','finalization'])
def test_default_factory_is_used_only_when_no_policy_was_supplied(monkeypatch,consumer):
    data=recording()
    monkeypatch.setattr(FSRLimits,'for_reading',classmethod(lambda cls:cls(max_index_bytes=1024)))
    def call(limits=None):
        p=io.BytesIO(data)
        return read_finalization(p,limits=limits) if consumer=='finalization' else FSRReader(p,limits=limits,validation=consumer)
    with pytest.raises(FSRLimitError):call()
    call(FSRLimits())


def test_writer_does_not_use_reader_default_factory(monkeypatch):
    def forbidden(cls):raise AssertionError('writer must not request reader defaults')
    monkeypatch.setattr(FSRLimits,'for_reading',classmethod(forbidden))
    assert recording()
