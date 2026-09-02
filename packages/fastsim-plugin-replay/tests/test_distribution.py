from __future__ import annotations

import subprocess
import sys
import zipfile
from pathlib import Path


def test_wheel_offline_reader_installs_without_fastsim_or_backend_sdk(tmp_path: Path) -> None:
    package_root = Path(__file__).resolve().parents[1]
    format_root = package_root.parent / "fastsim-recording-format"
    wheel_dir = tmp_path / "wheel"
    for root in (format_root, package_root):
        subprocess.run(
            [
                sys.executable,
                "-m",
                "build",
                "--wheel",
                "--no-isolation",
                "--outdir",
                str(wheel_dir),
            ],
            cwd=root,
            check=True,
            capture_output=True,
            text=True,
        )
    replay_wheel = next(wheel_dir.glob("fastsim_plugin_replay-*.whl"))
    format_wheel = next(wheel_dir.glob("fastsim_recording_format-*.whl"))
    with zipfile.ZipFile(replay_wheel) as archive:
        names = archive.namelist()
        metadata_name = next(name for name in names if name.endswith(".dist-info/METADATA"))
        metadata = archive.read(metadata_name).decode()
        assert "fastsim_plugin_replay/catalog/replay.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.1.0.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.0.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.1.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.2.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.3.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.4.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.5.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.6.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.7.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.8.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.9.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.10.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.11.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.12.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.13.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.14.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.15.yaml" in names
        assert "fastsim_plugin_replay/catalog/replay-0.2.16.yaml" in names
        assert "fastsim_plugin_replay/catalog/index.yaml" in names
        assert "fastsim_plugin_replay/py.typed" in names
        assert "Version: 0.2.17" in metadata
    runtime_requirements = [line for line in metadata.splitlines() if line.startswith("Requires-Dist:")]
    assert "Requires-Dist: fastsim-recording-format[images]==0.3.3" in runtime_requirements
    assert any(
        "fastsim<0.2,>=0.1.0a21" in line.replace(" ", "") and "managed" in line
        for line in runtime_requirements
    )

    with zipfile.ZipFile(format_wheel) as archive:
        format_metadata_name = next(name for name in archive.namelist() if name.endswith(".dist-info/METADATA"))
        format_metadata = archive.read(format_metadata_name).decode()
    assert "Version: 0.3.3" in format_metadata
    format_requirements = [line for line in format_metadata.splitlines() if line.startswith("Requires-Dist:")]
    assert any(line.lower().startswith("requires-dist: pillow") and "images" in line for line in format_requirements)

    environment = tmp_path / "isolated"
    subprocess.run([sys.executable, "-m", "venv", str(environment)], check=True, capture_output=True, text=True)
    python = environment / "bin" / "python"
    subprocess.run(
        [str(python), "-m", "pip", "install", "--no-deps", str(format_wheel), str(replay_wheel)],
        check=True,
        capture_output=True,
        text=True,
    )
    script = """
from pathlib import Path
import sys
from fastsim_recording_format import FSRWriter
from fastsim_plugin_replay import ReplayReader, __version__

assert "fastsim" not in sys.modules
assert "unirobosim" not in sys.modules
assert __version__ == "0.2.17"
path = Path("recording.fsr")
with path.open("w+b") as port:
    writer = FSRWriter(port)
    writer.write_manifest({"simulation_contract_digest": "a" * 64})
    writer.define_schema("observation/1", {"schema": "observation/1"})
    writer.define_stream(
        "observations.joints", "observation/1", required=False,
        media_type="application/json", payload_codec="fastsim-json-v1",
        attributes={"kind": "observation"},
    )
    writer.write_record(
        "observations.joints", record_sequence=1, source_sequence=1,
        generation=1, tick=0, sim_time_s=0.0, payload=b'{"value":1}',
    )
    writer.finalize(completion={"status": "succeeded"}, last_record_sequence=1)
with ReplayReader.open(path) as reader:
    assert len(tuple(reader.iter_observations())) == 1
assert "fastsim" not in sys.modules
assert "unirobosim" not in sys.modules
"""
    subprocess.run(
        [str(python), "-I", "-c", script],
        cwd=tmp_path,
        check=True,
        capture_output=True,
        text=True,
    )
