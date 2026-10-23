import sys
import time

import pytest

from fastsim_plugin_mission.evaluation.dashboard_worker import wait_for_render


def test_completed_png_is_kept_when_owned_browser_cleanup_hangs(tmp_path):
    target, receipt = tmp_path/'image.png', tmp_path/'receipt.json'
    # The child models the boundary after a completed screenshot. It must be
    # reaped in bounded time without losing the completed output.
    script = "import pathlib,hashlib,json,time; p=pathlib.Path(%r); p.write_bytes(b'\\x89PNG\\r\\n\\x1a\\nverified'); pathlib.Path(%r).write_text(json.dumps({'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})); time.sleep(60)" % (str(target),str(receipt))
    started=time.monotonic()
    data,audit=wait_for_render([sys.executable,'-c',script],target,receipt,tmp_path/'worker.log',timeout_s=.4)
    assert time.monotonic()-started < 5
    assert audit['cleanup_timed_out'] is True and data.endswith(b'verified')


def test_timeout_without_verified_output_never_accepts_stale_image(tmp_path):
    target=tmp_path/'image.png';target.write_bytes(b'old PNG')
    with pytest.raises(RuntimeError,match='before producing verified output'):
        wait_for_render([sys.executable,'-c','import time; time.sleep(60)'],target,tmp_path/'absent.json',tmp_path/'worker.log',timeout_s=.3)


def test_renderer_isolates_simulator_libraries_without_changing_parent_environment(tmp_path, monkeypatch):
    import os
    target, receipt = tmp_path/'image.png', tmp_path/'receipt.json'
    monkeypatch.setenv('LD_PRELOAD', '/simulator/private/libstdc++.so')
    monkeypatch.setenv('LD_LIBRARY_PATH', '/simulator/cuda/lib')
    monkeypatch.setenv('HF_HOME', '/model/cache/unchanged')
    script = """import os,pathlib,hashlib,json
assert 'LD_PRELOAD' not in os.environ and 'LD_LIBRARY_PATH' not in os.environ
assert os.environ['HF_HOME']=='/model/cache/unchanged'
p=pathlib.Path(%r);p.write_bytes(b'\\x89PNG\\r\\n\\x1a\\nverified')
pathlib.Path(%r).write_text(json.dumps({'sha256':hashlib.sha256(p.read_bytes()).hexdigest()}))
""" % (str(target), str(receipt))
    _, audit = wait_for_render([sys.executable, '-c', script], target, receipt, tmp_path/'worker.log', timeout_s=3)
    assert audit['renderer_dynamic_library_environment_isolated'] is True
    assert os.environ['LD_PRELOAD'] == '/simulator/private/libstdc++.so'
    assert os.environ['LD_LIBRARY_PATH'] == '/simulator/cuda/lib'
