"""Bounded, isolated browser jobs; scoring never depends on browser liveness."""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import uuid
from pathlib import Path

from .artifacts import atomic_bytes, read_json, sha256, write_json


def _stop_owned_tree(process):
    import psutil

    try:
        children = psutil.Process(process.pid).children(recursive=True)
    except psutil.NoSuchProcess:
        children = []
    for child in reversed(children):
        try:
            child.kill()
        except psutil.NoSuchProcess:
            pass
    if process.poll() is None:
        process.kill()
    process.wait(timeout=5)
    psutil.wait_procs(children, timeout=2)


def wait_for_render(command, target, receipt, log, *, timeout_s=75):
    """Accept only this job's verified output, even if browser close stalls."""
    with Path(log).open('wb') as stream:
        # Isaac/CUDA launchers may preload a private libstdc++. Chromium and
        # Playwright's Node driver must use their normal loader environment;
        # inheriting simulator libraries can crash Chrome before page creation.
        # This changes only the short-lived renderer, never model/physics jobs.
        environment = dict(os.environ)
        for name in ('LD_PRELOAD', 'LD_LIBRARY_PATH'):
            environment.pop(name, None)
        process = subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT,
                                   start_new_session=True, env=environment)
        timed_out = False
        try:
            process.wait(timeout=timeout_s)
        except subprocess.TimeoutExpired:
            timed_out = True
            _stop_owned_tree(process)
    record = read_json(receipt, {})
    target = Path(target)
    if not target.is_file() or record.get('sha256') != sha256(target):
        raise RuntimeError('Dashboard browser failed or timed out before producing verified output; see '+str(log))
    data = target.read_bytes()
    if not data.startswith(b'\x89PNG\r\n\x1a\n'):
        raise RuntimeError('Dashboard browser output is not a PNG')
    return data, dict(record, cleanup_timed_out=timed_out, worker_return_code=process.returncode, log=str(log),
                     renderer_dynamic_library_environment_isolated=True)


def render_png(html, config):
    for attempt in range(2):
        folder = Path(html).parent / '.renders' / uuid.uuid4().hex
        folder.mkdir(parents=True)
        job = folder / 'job.json'
        target, receipt = folder / 'image.png', folder / 'receipt.json'
        write_json(job, dict(html=str(Path(html).resolve()), target=str(target.resolve()),
                             receipt=str(receipt.resolve()), config=dict(config)))
        command = [sys.executable, '-m', 'fastsim_plugin_mission.evaluation.dashboard_worker', '--job', str(job)]
        try:
            data, audit = wait_for_render(command, target, receipt, folder/'worker.log')
            return data, dict(audit, attempts=attempt+1)
        except RuntimeError:
            if attempt == 1:
                raise


def main():
    from .dashboard_capture import renderer

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--job', type=Path, required=True)
    args = parser.parse_args()
    job = read_json(args.job)
    with renderer(job['config']) as page:
        page.goto(Path(job['html']).as_uri(), wait_until='load', timeout=30000)
        page.wait_for_function("document.documentElement.dataset.dashboardReady === 'true'", timeout=30000)
        data = page.screenshot(full_page=True, animations='disabled', timeout=30000)
        target = Path(job['target'])
        atomic_bytes(target, data)
        # Receipt is durable before browser.close(), which can stall in native
        # Chromium. The parent can safely reap its own worker tree afterwards.
        write_json(job['receipt'], dict(sha256=sha256(target), html_sha256=sha256(Path(job['html']))))


if __name__ == '__main__':
    main()
