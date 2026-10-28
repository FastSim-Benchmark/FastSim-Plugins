"""Execute the shipped link builders without a browser or a listening server."""

import json
import os
import re
import shutil
import subprocess

import pytest

from fastsim_plugin_mission.evaluation import dashboard


def _links(url, snapshot=None, *, ready=True):
    node = os.environ.get("FASTSIM_TEST_NODE") or shutil.which("node")
    if not node:
        pytest.skip("Optional JavaScript runtime is not installed")
    script = dashboard.template_bytes().decode().split("<script>", 1)[1].split("const states=", 1)[0]
    setup = "const location=new URL(" + json.dumps(url) + ");\n"
    setup += "const fixture=" + json.dumps(snapshot) + ";\n"
    setup += "const document={getElementById:()=>fixture?{textContent:JSON.stringify(fixture)}:null,querySelectorAll:()=>[]};\n"
    probe = "\nconsole.log(JSON.stringify({episode:episodeVideoLink({episode_id:1,validity:'valid'},"
    probe += json.dumps(dict(episodes={"1": ready}))
    probe += "),batch:batchVideoLink({batch:true})}));"
    result = subprocess.run([node, "-e", setup + script + probe], text=True, capture_output=True,
                            check=True, timeout=10)
    return {key: re.search(r'href="([^"]+)"', value).group(1)
            for key, value in json.loads(result.stdout).items()}


@pytest.mark.parametrize("url,base", [
    ("http://localhost:8766/", "/"),
    ("http://localhost:8766/dashboard.html", "/"),
    ("http://localhost:8766/episode/001/dashboard.html", "/"),
    ("http://localhost:8902/batches/batch-1/", "/batches/batch-1/"),
    ("http://localhost:8902/batches/batch-1/dashboard.html?view=report", "/batches/batch-1/"),
    ("http://localhost:8902/batches/batch-1/episode/001/dashboard.html", "/batches/batch-1/"),
])
def test_http_video_links_preserve_the_current_batch_prefix(url, base):
    assert _links(url) == dict(episode=base + "episode/001/evaluation.mp4",
                               batch=base + "all-episodes.mp4")


@pytest.mark.parametrize("prefix", ["", "../"])
def test_file_snapshot_video_links_keep_the_recorded_relative_prefix(prefix):
    assert _links("file:///results/episode-001/dashboard.html", {"artifact_prefix": prefix}, ready=False) == dict(
        episode=prefix + "episode-001/evaluation.mp4", batch=prefix + "all-episodes.mp4")


def test_http_snapshot_future_link_keeps_the_current_batch_prefix():
    assert _links("http://localhost:8902/batches/batch-1/episode/001/dashboard.html",
                  {"artifact_prefix": "../"}, ready=False) == dict(
        episode="/batches/batch-1/episode/001/evaluation.mp4",
        batch="/batches/batch-1/all-episodes.mp4")
