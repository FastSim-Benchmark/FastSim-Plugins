from dataclasses import dataclass

import pytest
from fastsim_plugin_replay.plugin import _require_source_merge_consumer
from fastsim_plugin_replay.errors import ReplayCompatibilityError


@dataclass(frozen=True, slots=True)
class SlotManifest:
    plugins: tuple


def test_consumer_gate_accepts_slot_manifest_and_rejects_old_record():
    _require_source_merge_consumer(SlotManifest(({"identity": "plugin://fastsim/record", "version": "0.3.15"},)))
    with pytest.raises(ReplayCompatibilityError):
        _require_source_merge_consumer(SlotManifest(({"identity": "plugin://fastsim/record", "version": "0.3.14"},)))


def test_compact_requires_new_record_consumer():
    with pytest.raises(ReplayCompatibilityError, match='0.3.17'):
        _require_source_merge_consumer(SlotManifest(({'identity': 'plugin://fastsim/record', 'version': '0.3.16'},)), compact=True)
    _require_source_merge_consumer(SlotManifest(({'identity': 'plugin://fastsim/record', 'version': '0.3.17'},)), compact=True)


def test_compact_config_is_explicit_and_requires_retained_source():
    from pathlib import Path
    import yaml
    from fastsim_plugin_replay.config import ReplayConfig
    import fastsim_plugin_replay
    document = yaml.safe_load((Path(fastsim_plugin_replay.__file__).parent / 'catalog/replay.yaml').read_text())
    config = document['defaults']
    config['source'] = {'uri': 'artifact://recording', 'sha256': 'a' * 64}
    config['mode'] = 'render'
    assert ReplayConfig.from_mapping(config).render.timeline == 'source'
    config['render']['timeline'] = 'compact'
    with pytest.raises(ValueError, match='retained_frames'):
        ReplayConfig.from_mapping(config)
    config['render']['source_data'] = 'retained_frames'
    assert ReplayConfig.from_mapping(config).render.timeline == 'compact'


def test_compact_payload_clock_cannot_be_used_for_refiltering():
    from types import SimpleNamespace
    from fastsim_plugin_replay.control_intervals import load_control_intervals
    from fastsim_plugin_replay.errors import ReplayInputError
    with pytest.raises(ReplayInputError, match='control_only=false'):
        load_control_intervals(SimpleNamespace(manifest={'source_data': {'timeline': 'compact'}}))


def test_admitted_artifact_skips_duplicate_digest_but_standalone_keeps_it(tmp_path, monkeypatch):
    from _replay_fixtures import write_recording
    from fastsim_plugin_replay.offline import ReplayReader
    from fastsim_plugin_replay.errors import ReplayInputError
    from fastsim_recording_format import FSRReader
    path = write_recording(tmp_path / 'source.fsr')
    calls = []
    original = FSRReader.file_sha256
    def counted(reader):
        calls.append(True)
        return original.fget(reader)
    monkeypatch.setattr(FSRReader, 'file_sha256', property(counted))
    with ReplayReader.open(path, validation='finalized', expected_sha256='a' * 64, _artifact_verified=True):
        pass
    assert not calls
    with pytest.raises(ReplayInputError, match='digest'):
        ReplayReader.open(path, validation='finalized', expected_sha256='a' * 64)
    assert len(calls) == 1
