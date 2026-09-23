from io import BytesIO

import pytest
from _fixtures import build_sample

from fastsim_recording_format import FSRFormatError, FSRIntegrityError, FSRReader
from fastsim_recording_format._binary import HEADER_STRUCT, TRAILER_STRUCT
from fastsim_recording_format.finalization import read_finalization


class CountingPort(BytesIO):
    def __init__(self, data):
        super().__init__(data)
        self.ranges = []

    def read(self, size=-1):
        assert size >= 0
        start = self.tell()
        value = super().read(size)
        self.ranges.append((start, start + len(value)))
        return value


def test_reads_only_header_trailer_footer():
    data = build_sample()
    port = CountingPort(data)
    result = read_finalization(port)
    _, offset, length, digest, _ = TRAILER_STRUCT.unpack(data[-TRAILER_STRUCT.size :])
    assert port.ranges == [
        (0, HEADER_STRUCT.size),
        (len(data) - TRAILER_STRUCT.size, len(data)),
        (offset, offset + length),
    ]
    assert result["file_size"] == len(data)
    assert result["footer_identity"] == "sha256:" + digest.hex()
    assert result["footer"]["data_record_count"] == FSRReader(BytesIO(data)).footer.data_record_count


@pytest.mark.parametrize("removed", [1, 32, 128])
def test_rejects_truncated_finalization(removed):
    with pytest.raises((FSRFormatError, FSRIntegrityError)):
        read_finalization(BytesIO(build_sample()[:-removed]))


def test_rejects_corrupt_footer():
    data = bytearray(build_sample())
    _, offset, _, _, _ = TRAILER_STRUCT.unpack(data[-TRAILER_STRUCT.size :])
    data[offset + 40] ^= 1
    with pytest.raises(FSRIntegrityError, match="footer SHA-256"):
        read_finalization(BytesIO(data))
