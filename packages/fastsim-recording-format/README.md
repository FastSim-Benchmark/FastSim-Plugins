# FastSim Recording Format

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-recording-format` is the dependency-free implementation of the
`fastsim-recording/1` single-file container. It is intentionally independent of the
FastSim SDK and simulator adapters so recording files can be inspected and replayed
in small offline environments.

The writer appends canonical records to any seekable binary port. Finalization writes
a canonical index, SHA-256 inventories, a completion footer, and a fixed-size trailer.
The reader validates the complete container before exposing records and supports
offline lookup by stream, generation, tick, or simulation time.

Distribution version `0.1.1` adds the PEP 561 marker required by typed Python
consumers. It does not change the `fastsim-recording/1` bytes, the
`fastsim-fsr-cjson/1` canonical profile, or FSR v1 compatibility. A distribution
version and a recording-format version are intentionally separate identities.

```python
from io import BytesIO

from fastsim_recording_format import FSRReader, FSRWriter

port = BytesIO()
writer = FSRWriter(port)
writer.write_manifest({"run_id": "example"})
writer.define_schema("joint-state/1", {"type": "object"})
writer.define_stream("robot.joints", "joint-state/1", required=True)
writer.write_record(
    "robot.joints",
    record_sequence=1,
    source_sequence=1,
    generation=0,
    tick=0,
    sim_time_s=0.0,
    attributes={"dtype": "float32"},
    payload=b"binary sample",
)
writer.finalize(completion={"status": "succeeded"}, last_record_sequence=1)

reader = FSRReader(port)
record = reader.seek("robot.joints", generation=0, tick=0, mode="exact")
assert record is not None
assert reader.read_payload(record) == b"binary sample"
```

The package never extracts files, follows embedded paths, or inventories directories.
Artifact selection, path policy, and output transactions belong to FastSim Core and
the Record/Replay plugins.

## Canonical metadata profile

FSR v1 fixes its metadata profile as `fastsim-fsr-cjson/1`. This profile is separate
from FastSim Core's simulation-contract-digest canonicalizer. It uses UTF-8, no byte
order mark or whitespace, mapping keys in Unicode code-point order, source array order,
unescaped non-ASCII text, JSON's mandatory string escapes, decimal integer tokens, and
finite floating-point tokens in Python 3.11/3.12 `json` shortest-round-trip form.
Consequently the authoring distinction is retained for `1.0` and `-0.0`, and exponent
padding such as `1e-07` is normative in FSR v1. Non-Python implementations must
reproduce the package's published golden vectors byte for byte. A different numeric
profile requires a new FSR format version; it cannot silently change v1 bytes.

## Installation and verification

Python 3.11 and 3.12 are supported. The package has no runtime dependency on
FastSim, UniRoboSim, a simulator SDK, or NumPy.

```bash
python -m pip install "fastsim-recording-format==0.1.1"
```

From this repository:

```bash
python -m pytest packages/fastsim-recording-format/tests -q
python -m ruff check \
  packages/fastsim-recording-format/src \
  packages/fastsim-recording-format/tests
cd packages/fastsim-recording-format
python -m mypy --config-file pyproject.toml
python -m build
```

## License and authorship

Author: Hofee <lexhofee@gmail.com>

The package currently uses `LicenseRef-Pending` until the repository license is
finalized.
