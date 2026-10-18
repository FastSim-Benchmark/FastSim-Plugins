import errno

from fastsim_plugin_mission.evaluation import resettle


def test_revision_report_mutation_never_modifies_original(tmp_path):
    source=tmp_path/'original.mp4';source.write_bytes(b'original video')
    target=tmp_path/'revised.mp4'
    resettle._copy_evidence_file(source,target)
    target.write_bytes(b'rebuilt video')
    assert source.read_bytes()==b'original video'


def test_evidence_can_be_revised_across_filesystem_volumes(tmp_path,monkeypatch):
    source=tmp_path/'original.fsr';source.write_bytes(b'immutable recording')
    target=tmp_path/'copied.fsr'
    def cross_device(*args):
        raise OSError(errno.EXDEV,'Cross-device link')
    monkeypatch.setattr(resettle.os,'link',cross_device)
    resettle._copy_evidence_file(source,target)
    assert target.read_bytes()==source.read_bytes()==b'immutable recording'
