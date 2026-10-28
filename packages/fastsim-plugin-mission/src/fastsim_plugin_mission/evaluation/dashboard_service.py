"""A persistent local dashboard that follows successive completed/new batches."""

import fcntl
import os
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

from .artifacts import read_json, write_json
from .dashboard import DASHBOARD_SERVICE


def settings(value=None):
    value = {} if value is None else dict(value)
    unknown = set(value) - {"enabled", "port", "export_image", "browser_executable", "browser_sandbox"}
    if unknown:
        raise ValueError("Unknown dashboard settings: " + ", ".join(sorted(unknown)))
    result = dict(enabled=True, port=8766, export_image=True, browser_executable=None, browser_sandbox=True)
    result.update(value)
    for name in ("enabled", "export_image", "browser_sandbox"):
        if type(result[name]) is not bool:
            raise ValueError("dashboard." + name + " must be boolean")
    if type(result["port"]) is not int or not 1 <= result["port"] <= 65535:
        raise ValueError("dashboard.port must be a valid TCP port")
    if result["browser_executable"] is not None and not isinstance(result["browser_executable"], str):
        raise ValueError("dashboard.browser_executable must be a path")
    return result


def _health(url):
    import json

    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    try:
        with opener.open(url + "/health", timeout=1) as response:
            return json.load(response)
    except (OSError, ValueError, urllib.error.URLError):
        return None


def ensure_dashboard(output, config, *, adopt_member_outputs=None):
    output = Path(output).resolve()
    port = config["port"]
    url = f"http://127.0.0.1:{port}"
    runtime = Path(tempfile.gettempdir()) / f"fastsim-mission-dashboard-{os.getuid()}"
    runtime.mkdir(mode=0o700, exist_ok=True)
    if runtime.is_symlink() or runtime.stat().st_uid != os.getuid():
        raise ValueError("Dashboard runtime directory is not owned by this user")
    state = runtime / f"port-{port}.json"
    with (runtime / f"port-{port}.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        health = _health(url)
        if health is not None:
            if health.get("service") != DASHBOARD_SERVICE or health.get("state_file") != str(state):
                raise RuntimeError(f"Port {port} belongs to another service; choose dashboard.port")
            previous = Path(health["batch_directory"])
            status = read_json(previous / "runner-status.json", {})
            adopted = False
            if adopt_member_outputs is not None:
                manifest = read_json(output / "manifest.json", {})
                declared = {str(Path(item["output"]).resolve()): item for item in manifest.get("series_members", [])}
                requested = {str(Path(item).resolve()) for item in adopt_member_outputs}
                if manifest.get("series_schema") != "fastsim-evaluation-series/1" or not requested <= set(declared):
                    raise ValueError("Dashboard adoption is limited to this series' configured members")
                selected = declared.get(str(previous.resolve())) if str(previous.resolve()) in requested else None
                if selected is not None:
                    child = read_json(previous / "manifest.json", {})
                    adopted = child.get("configuration_sha256") == selected["config_sha256"]
            if previous != output and status.get("status") in {"running", "exporting"} and not adopted:
                raise RuntimeError(f"Port {port} is displaying an active evaluation; choose dashboard.port")
            write_json(state, dict(batch_directory=str(output)))
            pid = health["pid"]
        else:
            with socket.socket() as probe:
                if probe.connect_ex(("127.0.0.1", port)) == 0:
                    raise RuntimeError(f"Port {port} is occupied; choose dashboard.port")
            write_json(state, dict(batch_directory=str(output)))
            with (output / "dashboard-server.log").open("a") as log:
                process = subprocess.Popen(
                    [
                        sys.executable,
                        "-m",
                        "fastsim_plugin_mission.evaluation.batch_cli",
                        "serve",
                        str(output),
                        "--port",
                        str(port),
                        "--state-file",
                        str(state),
                    ],
                    stdin=subprocess.DEVNULL,
                    stdout=log,
                    stderr=subprocess.STDOUT,
                    start_new_session=True,
                    close_fds=True,
                )
            pid = process.pid
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                health = _health(url)
                if health and health.get("service") == DASHBOARD_SERVICE and health.get("pid") == pid:
                    break
                if process.poll() is not None:
                    raise RuntimeError("Dashboard did not start; see dashboard-server.log")
                time.sleep(0.05)
            else:
                raise RuntimeError("Dashboard startup timed out; see dashboard-server.log")
    receipt = dict(url=url + "/", pid=pid, state_file=str(state), batch_directory=str(output))
    write_json(output / "dashboard-service.json", receipt)
    return receipt
