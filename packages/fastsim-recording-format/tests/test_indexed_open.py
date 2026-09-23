import io
import pytest
from fastsim_recording_format import FSRReader, FSRWriter
from fastsim_recording_format.errors import FSRIntegrityError


def recording(integrity):
    port = io.BytesIO()
    writer = FSRWriter(port, integrity=integrity)
    writer.write_manifest({"run_id": "test"})
    writer.define_schema("opaque", {})
    writer.define_stream("data", "opaque", required=True)
    writer.write_asset("asset", payload=b"asset-bytes")
    for i in range(1, 4):
        writer.write_record(
            "data",
            record_sequence=i,
            source_sequence=i,
            generation=1,
            tick=i,
            sim_time_s=i / 60,
            payload=b"data-payload",
        )
    writer.finalize(completion={"status": "complete"}, last_record_sequence=3)
    return port.getvalue()


@pytest.mark.parametrize("integrity", ["structural", "fast", "strong"])
def test_finalized_open_preserves_interface_and_defers_data_reads(integrity):
    data = recording(integrity)
    full = FSRReader(io.BytesIO(data))

    class Tracked(io.BytesIO):
        def __init__(self, data):
            super().__init__(data)
            self.reads = []

        def read(self, n=-1):
            start = self.tell()
            value = super().read(n)
            self.reads.append((start, self.tell()))
            return value

    port = Tracked(data)
    reader = FSRReader(port, validation="finalized")
    assert reader.validation_scope == "finalized"
    assert full.validation_scope == "full"
    assert reader.manifest == full.manifest and reader.footer == full.footer
    assert reader.streams == full.streams and reader.schemas == full.schemas
    for ref in full.records():
        assert not any(a < ref.offset + ref.size_bytes and b > ref.offset for a, b in port.reads)
    for ref, original in zip(reader.records(), full.records(), strict=True):
        assert reader.read_record(ref) == full.read_record(original)
        assert reader.seek("data", generation=1, tick=ref.tick, mode="exact") == ref
    assert reader.read_asset("asset") == full.read_asset("asset")


@pytest.mark.parametrize("integrity", ["fast", "strong"])
def test_selected_payload_digest_is_still_checked(integrity):
    data = bytearray(recording(integrity))
    strict = FSRReader(io.BytesIO(data))
    ref = strict.records()[1]
    data[ref.offset + ref.size_bytes - 1] ^= 1
    reader = FSRReader(io.BytesIO(data), validation="finalized")
    with pytest.raises(FSRIntegrityError):
        reader.read_payload(reader.records()[1])


def test_finalized_rejects_truncated_or_corrupt_index():
    data = bytearray(recording("structural"))
    from fastsim_recording_format.finalization import read_finalization

    evidence = read_finalization(io.BytesIO(data))
    data[evidence["footer"]["index_offset"] + 50] ^= 1
    with pytest.raises(FSRIntegrityError):
        FSRReader(io.BytesIO(data), validation="finalized")
    with pytest.raises(ValueError):
        FSRReader(io.BytesIO(), validation="silent")
